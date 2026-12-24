#!/usr/bin/env python3
"""End-to-end check of the OAK bring-up in simulation, no hardware.

    source install/setup.bash
    python3 src/asv_drivers/oak_tools/test/sim_integration.py

Starts `ros2 launch asv_bringup oak.launch.py sim:=true`, then checks that:
  1. camera_monitor reports the camera streaming and healthy;
  2. colour and depth arrive at their rates, with valid depth on the water;
  3. horizon_ae moved the auto-exposure region off its starting guess, follows big pitch
     changes, and never makes the camera see a window past the sensor edge (E-039);
  4. when the "driver" stops publishing, the watchdog restarts it and streaming resumes.
Prints PASS or FAIL per check and exits non-zero on any failure.
"""

import os
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from asv_interfaces.msg import CameraStatus
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger

results = []


def check(name, ok, detail=""):
    results.append(ok)
    print("[%s] %s %s" % ("PASS" if ok else "FAIL", name, detail), flush=True)


def main():
    launch = subprocess.Popen(["ros2", "launch", "asv_bringup", "oak.launch.py", "sim:=true"],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid)
    rclpy.init()
    node = rclpy.create_node("oak_sim_integration")
    status, counts, depth = [], {"rgb": 0, "stereo": 0}, []
    node.create_subscription(CameraStatus, "/oak/status", status.append, 10)
    node.create_subscription(CameraInfo, "/oak/rgb/camera_info",
                             lambda m: counts.__setitem__("rgb", counts["rgb"] + 1), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, "/oak/stereo/camera_info",
                             lambda m: counts.__setitem__("stereo", counts["stereo"] + 1), qos_profile_sensor_data)
    node.create_subscription(Image, "/oak/stereo/image_raw", lambda m: depth.append(m), qos_profile_sensor_data)
    diag_bad = []

    def on_diag(arr):
        for st in arr.status:
            for kv in st.values:
                if kv.key == "Out-of-range AE windows":
                    diag_bad.append(int(kv.value))
    node.create_subscription(DiagnosticArray, "/diagnostics", on_diag, 10)

    def spin_until(cond, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
            if cond():
                return True
        return False

    def streaming_ok():
        return bool(status) and status[-1].link == CameraStatus.LINK_STREAMING and status[-1].level == CameraStatus.LEVEL_OK

    try:
        ok = spin_until(streaming_ok, 40.0)
        check("monitor reports streaming, level OK", ok, status[-1].message if status else "no status")

        counts.update(rgb=0, stereo=0)
        t0 = time.time()
        spin_until(lambda: False, 10.0)
        el = time.time() - t0
        rgb_hz, d_hz = counts["rgb"] / el, counts["stereo"] / el
        check("colour rate", rgb_hz > 8.0, "%.1f Hz (sim 10)" % rgb_hz)
        check("depth rate", d_hz > 4.0, "%.1f Hz (sim 5)" % d_hz)
        if depth:
            m = depth[-1]
            d = np.frombuffer(bytes(m.data), dtype="<u2").reshape(m.height, m.width)
            frac = float((d > 0).mean())
            check("depth valid on the water, not the sky", 0.2 < frac < 0.95 and d[: m.height // 5].max() == 0,
                  "%.0f %% valid" % (100 * frac))
        else:
            check("depth images", False, "none received")

        cli = node.create_client(GetParameters, "/oak/get_parameters")
        cli.wait_for_service(timeout_sec=5.0)
        fut = cli.call_async(GetParameters.Request(names=["rgb.r_auto_exp_region_start_y", "rgb.r_auto_exp_region_height"]))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
        vals = tuple(v.integer_value for v in fut.result().values) if fut.result() else None
        check("horizon_ae set the exposure region", vals is not None and vals != (380, 500), "rows %s" % (vals,))

        # E-039: tilt the bow down, then up, so the window moves hundreds of rows each way. The
        # fake camera, like the real driver, gets a full window after every single parameter;
        # it counts those past the sensor edge and reports them in its diagnostics.
        setp = node.create_client(SetParameters, "/oak/set_parameters")
        setp.wait_for_service(timeout_sec=5.0)
        rows = []
        for deg in (10.0, -10.0, 10.0, 0.0):
            v = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=deg)
            f = setp.call_async(SetParameters.Request(parameters=[Parameter(name="wave.pitch_offset_deg", value=v)]))
            rclpy.spin_until_future_complete(node, f, timeout_sec=5.0)
            spin_until(lambda: False, 7.0)
            fut = cli.call_async(GetParameters.Request(names=["rgb.r_auto_exp_region_start_y",
                                                              "rgb.r_auto_exp_region_height"]))
            rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
            rows.append(tuple(v.integer_value for v in fut.result().values) if fut.result() else None)
        moved = len({r for r in rows if r}) >= 2
        check("exposure window follows big pitch changes", moved, "rows %s" % rows)
        spin_until(lambda: diag_bad and diag_bad[-1] is not None, 3.0)
        bad = diag_bad[-1] if diag_bad else None
        check("camera never got an out-of-range exposure window (E-039)", bad == 0, "%s windows past the edge" % bad)

        stop = node.create_client(Trigger, "/oak/stop_driver")
        stop.wait_for_service(timeout_sec=5.0)
        f = stop.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, f, timeout_sec=5.0)
        t_stop = time.time()
        went_stale = spin_until(lambda: status[-1].link in (CameraStatus.LINK_STALE, CameraStatus.LINK_RESTARTING), 5.0)
        check("monitor notices the camera stopped", went_stale, status[-1].message)
        recovered = spin_until(lambda: status[-1].restarts >= 1 and status[-1].link == CameraStatus.LINK_STREAMING, 30.0)
        check("watchdog restarted the driver and streaming resumed", recovered,
              "after %.0f s, restarts %d, outages %d" % (time.time() - t_stop, status[-1].restarts, status[-1].outages))
    finally:
        node.destroy_node()
        rclpy.shutdown()
        os.killpg(launch.pid, signal.SIGINT)
        try:
            launch.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)

    print("RESULT: %s" % ("PASS" if all(results) else "FAIL"))
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
