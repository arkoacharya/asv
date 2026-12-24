"""fake_oak: a stand-in for depthai_ros_driver_v3 when there is no camera.

Same node name ("oak"), topics, frame ids, services and AE parameters as the real driver
running the boat config, so everything downstream (camera_monitor, horizon_ae, later the
detector and ranging) runs unchanged with sim:=true:

  ~/rgb/image_raw        sensor_msgs/Image (bgr8)      the real driver sends H.265 here as
                                                       ~/rgb/image_raw/ffmpeg; the sim sends raw
  ~/rgb/camera_info      sensor_msgs/CameraInfo
  ~/stereo/image_raw     sensor_msgs/Image (16UC1, mm, aligned to rgb)
  ~/stereo/camera_info   sensor_msgs/CameraInfo
  /diagnostics           "oak: sys_logger" with a chip temperature
  ~/stop_driver, ~/start_driver   std_srvs/Trigger
  rgb.r_auto_exp_region_*         runtime parameters, as in the real driver

The image is ray-cast from the camera pose in TF (base_footprint -> camera), so with the
VN-200 simulator running the horizon rocks with the simulated waves and buoys sit exactly
where the pinhole model says. A first-order auto-exposure model meters the AE region, so
the effect of horizon_ae is visible: meter the sky and the water goes dark.
"""

import math
import os
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from . import lr_specs
from .geometry import intrinsics_from_hfov, quat_to_matrix, rpy_to_matrix
from .render import AutoExposure, Buoy, RayGrid, cast, depth_mm, radiance, to_bgr8


def load_scene(path):
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    return [Buoy(**b) for b in data.get("buoys", [])]


def camera_info(stamp, frame_id, w, h, fx, fy, cx, cy):
    m = CameraInfo()
    m.header.stamp = stamp
    m.header.frame_id = frame_id
    m.width, m.height = w, h
    m.distortion_model = "plumb_bob"
    m.d = [0.0] * 5
    m.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    m.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return m


def rot_to_quat(r):
    """3x3 rotation -> (x, y, z, w)."""
    tr = r[0, 0] + r[1, 1] + r[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return ((r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s, 0.25 * s)
    i = int(np.argmax([r[0, 0], r[1, 1], r[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + r[i, i] - r[j, j] - r[k, k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (r[j, i] + r[i, j]) / s
    q[k] = (r[k, i] + r[i, k]) / s
    q[3] = (r[k, j] - r[j, k]) / s
    return tuple(q)


class FakeOak(Node):

    def __init__(self):
        super().__init__("oak")
        p = self.declare_parameter
        self.frame_id = p("frame_id", "oak_rgb_camera_optical_frame").value
        self.level_frame = p("level_frame", "base_footprint").value
        self.fallback_frame = p("fallback_frame", "base_link").value
        # Rendered in Python on the CPU: 640x400 / 320x200 keep a Jetson Orin Nano at 10 / 5 Hz
        # (960x600 managed only 8 / 4 Hz there, E-008). Ranging noise still follows the real
        # 1280x800 stereo engine, and the exposure region is still given in sensor pixels.
        self.rgb_w, self.rgb_h = p("rgb.width", 640).value, p("rgb.height", 400).value
        self.d_w, self.d_h = p("stereo.width", 320).value, p("stereo.height", 200).value
        rgb_fps, d_fps = p("rgb.fps", 10.0).value, p("stereo.fps", 5.0).value
        hfov = p("hfov_deg", lr_specs.NOMINAL_HFOV_DEG).value
        self.latency_s = p("latency_ms", 40.0).value / 1000.0
        self.publish_attitude = p("publish_attitude", False).value
        self.roll_amp = math.radians(p("wave.roll_amp_deg", 6.0).value)
        self.pitch_amp = math.radians(p("wave.pitch_amp_deg", 4.0).value)
        self.wave_period = p("wave.period_s", 2.5).value
        # runtime: tilt the bow (deg, + = bow down) to move the horizon a lot, e.g. a big wave
        self.pitch_offset = math.radians(p("wave.pitch_offset_deg", 0.0).value)
        self.draw_ae = p("draw_ae_region", True).value
        self.stall_after_s = p("fault.stall_after_s", 0.0).value
        scene = p("scene_file", os.path.join(get_package_share_directory("oak_tools"), "config", "sim_scene.yaml")).value
        # Same runtime AE parameters as depthai_ros_driver_v3 (sensor coordinates).
        self.ae = {
            "rgb.r_set_auto_exp_region": p("rgb.r_set_auto_exp_region", True).value,
            "rgb.r_auto_exp_region_start_x": p("rgb.r_auto_exp_region_start_x", 0).value,
            "rgb.r_auto_exp_region_start_y": p("rgb.r_auto_exp_region_start_y", 380).value,
            "rgb.r_auto_exp_region_width": p("rgb.r_auto_exp_region_width", lr_specs.SENSOR_WIDTH).value,
            "rgb.r_auto_exp_region_height": p("rgb.r_auto_exp_region_height", 500).value,
        }
        self.bad_ae_windows = 0
        self.add_on_set_parameters_callback(self._on_params)

        self.buoys = load_scene(scene)
        self.rgb_k = intrinsics_from_hfov(self.rgb_w, self.rgb_h, hfov)
        self.d_k = intrinsics_from_hfov(self.d_w, self.d_h, hfov)
        self.rgb_grid = RayGrid(*self.rgb_k, self.rgb_w, self.rgb_h)
        self.d_grid = RayGrid(*self.d_k, self.d_w, self.d_h)
        self.f_stereo = lr_specs.focal_px(lr_specs.STEREO_WIDTH, hfov)
        self.baseline = lr_specs.BASELINE_CM[(lr_specs.SOCKET_LEFT, lr_specs.SOCKET_RIGHT)] / 100.0
        self.exposure = AutoExposure()
        self.rng = np.random.default_rng(7)

        self.rgb_pub = self.create_publisher(Image, "~/rgb/image_raw", 5)
        self.rgb_info_pub = self.create_publisher(CameraInfo, "~/rgb/camera_info", 5)
        self.d_pub = self.create_publisher(Image, "~/stereo/image_raw", 5)
        self.d_info_pub = self.create_publisher(CameraInfo, "~/stereo/camera_info", 5)
        self.diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.create_service(Trigger, "~/stop_driver", self._stop)
        self.create_service(Trigger, "~/start_driver", self._start)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.tf_pub = TransformBroadcaster(self) if self.publish_attitude else None
        self.running = True
        self.t0 = time.monotonic()
        self.stalled = False
        self._warned = set()
        self.create_timer(1.0 / rgb_fps, self._rgb_tick)
        self.create_timer(1.0 / d_fps, self._depth_tick)
        self.create_timer(1.0, self._diag_tick)
        if self.tf_pub:
            self.create_timer(0.02, self._attitude_tick)
        self.get_logger().info("fake OAK-D LR: rgb %dx%d @ %.0f Hz, depth %dx%d @ %.0f Hz, %d buoys" % (
            self.rgb_w, self.rgb_h, rgb_fps, self.d_w, self.d_h, d_fps, len(self.buoys)))

    # ------------------------------------------------------------- parameters
    def _on_params(self, params):
        for prm in params:
            if prm.name in self.ae:
                self.ae[prm.name] = prm.value
                self._check_ae_window(prm.name)
            elif prm.name == "wave.pitch_offset_deg":
                self.pitch_offset = math.radians(prm.value)
        return SetParametersResult(successful=True)

    def _check_ae_window(self, changed):
        # The real driver sends the camera a full window after each single parameter change,
        # built from the new value and the stored others (E-039). Count every window the
        # real camera would get that runs past the sensor edge; sim_integration expects none.
        a = self.ae
        x, y = a["rgb.r_auto_exp_region_start_x"], a["rgb.r_auto_exp_region_start_y"]
        w, h = a["rgb.r_auto_exp_region_width"], a["rgb.r_auto_exp_region_height"]
        if x < 0 or y < 0 or w < 1 or h < 1 or x + w > lr_specs.SENSOR_WIDTH or y + h > lr_specs.SENSOR_HEIGHT:
            self.bad_ae_windows += 1
            self.get_logger().error("out-of-range AE window after %s: x %d y %d w %d h %d (sensor %dx%d)" % (
                changed, x, y, w, h, lr_specs.SENSOR_WIDTH, lr_specs.SENSOR_HEIGHT))

    def _ae_region(self, w, h):
        if not self.ae["rgb.r_set_auto_exp_region"]:
            return None
        sx, sy = w / float(lr_specs.SENSOR_WIDTH), h / float(lr_specs.SENSOR_HEIGHT)
        return (int(self.ae["rgb.r_auto_exp_region_start_x"] * sx), int(self.ae["rgb.r_auto_exp_region_start_y"] * sy),
                int(self.ae["rgb.r_auto_exp_region_width"] * sx), int(self.ae["rgb.r_auto_exp_region_height"] * sy))

    # --------------------------------------------------------------- services
    def _stop(self, _req, res):
        self.running = False
        res.success, res.message = True, "stopped"
        self.get_logger().info("stop_driver")
        return res

    def _start(self, _req, res):
        self.running = True
        self.stalled = False
        self.t0 = time.monotonic()
        res.success, res.message = True, "started"
        self.get_logger().info("start_driver")
        return res

    def _active(self):
        if not self.running:
            return False
        if self.stall_after_s > 0 and time.monotonic() - self.t0 > self.stall_after_s:
            if not self.stalled:
                self.get_logger().warn("simulating a stuck camera (fault.stall_after_s)")
            self.stalled = True
        return not self.stalled

    # ------------------------------------------------------------------- pose
    def _attitude_tick(self):
        t = time.monotonic() - self.t0
        w = 2 * math.pi / self.wave_period
        roll = self.roll_amp * math.sin(w * t)
        pitch = self.pitch_offset + self.pitch_amp * math.sin(w * t * 0.83 + 1.0)
        q = rot_to_quat(rpy_to_matrix(roll, pitch, 0.0))
        m = TransformStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id, m.child_frame_id = "base_footprint", "base_link"
        m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w = q
        self.tf_pub.sendTransform(m)

    def _pose(self):
        for frame in (self.level_frame, self.fallback_frame):
            try:
                t = self.tf.lookup_transform(frame, self.frame_id, Time())
            except TransformException:
                continue
            if frame != self.level_frame and "fb" not in self._warned:
                self._warned.add("fb")
                self.get_logger().warn("no %s -> %s transform: rendering with the hull level" % (
                    self.level_frame, self.frame_id))
            q, tr = t.transform.rotation, t.transform.translation
            return quat_to_matrix(q.x, q.y, q.z, q.w), np.array([tr.x, tr.y, tr.z])
        if "tf" not in self._warned:
            self._warned.add("tf")
            self.get_logger().warn("no transform to %s yet (robot_state_publisher running?)" % self.frame_id)
        return None

    def _stamp(self):
        return (self.get_clock().now() - Duration(seconds=self.latency_s)).to_msg()

    # ----------------------------------------------------------------- frames
    def _rgb_tick(self):
        if not self._active():
            return
        pose = self._pose()
        if pose is None:
            return
        r, c = pose
        stamp = self._stamp()
        hit = cast(self.rgb_grid, r, c, self.buoys)
        rad = radiance(self.rgb_grid, r, hit, self.buoys, self.rng)
        region = self._ae_region(self.rgb_w, self.rgb_h)
        gain = self.exposure.step(rad, region)
        img = to_bgr8(rad, gain, self.rng)
        if self.draw_ae and region is not None:
            x, y, w, h = region
            y0, y1 = max(0, y), min(self.rgb_h - 1, y + h - 1)
            img[y0, :, :] = (0, 220, 255)
            img[y1, :, :] = (0, 220, 255)
        msg = Image()
        msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
        msg.height, msg.width, msg.encoding, msg.is_bigendian = self.rgb_h, self.rgb_w, "bgr8", 0
        msg.step = self.rgb_w * 3
        msg.data = img.tobytes()
        self.rgb_pub.publish(msg)
        self.rgb_info_pub.publish(camera_info(stamp, self.frame_id, self.rgb_w, self.rgb_h, *self.rgb_k))

    def _depth_tick(self):
        if not self._active():
            return
        pose = self._pose()
        if pose is None:
            return
        r, c = pose
        stamp = self._stamp()
        hit = cast(self.d_grid, r, c, self.buoys)
        # Noise follows the real 1280x800 stereo engine, whatever size the sim publishes.
        d = depth_mm(self.d_grid, hit, self.f_stereo, self.baseline, lr_specs.DISPARITY_SIGMA_PX, rng=self.rng)
        msg = Image()
        msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
        msg.height, msg.width, msg.encoding, msg.is_bigendian = self.d_h, self.d_w, "16UC1", 0
        msg.step = self.d_w * 2
        msg.data = d.astype("<u2").tobytes()
        self.d_pub.publish(msg)
        self.d_info_pub.publish(camera_info(stamp, self.frame_id, self.d_w, self.d_h, *self.d_k))

    def _diag_tick(self):
        if not self._active():
            return
        t = time.monotonic() - self.t0
        st = DiagnosticStatus(name="%s: sys_logger" % self.get_name(), message="System Information",
                              hardware_id="fake_oak", level=DiagnosticStatus.OK)
        temp = 52.0 + 6.0 * (1 - math.exp(-t / 120.0))
        st.values = [KeyValue(key="Average Chip Temperature", value="%.2f" % temp),
                     KeyValue(key="Leon CSS CPU Usage", value="21.0"),
                     KeyValue(key="Leon MSS CPU Usage", value="17.0"),
                     KeyValue(key="Ddr Memory Usage", value="120.0"),
                     KeyValue(key="Out-of-range AE windows", value=str(self.bad_ae_windows))]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [st]
        self.diag_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = FakeOak()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
