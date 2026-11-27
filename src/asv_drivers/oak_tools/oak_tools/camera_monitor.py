"""camera_monitor: health of a camera driver, and a watchdog that restarts it.

It never touches images. Every frame the driver publishes is paired with a CameraInfo
carrying the same header, so subscribing to the small camera_info topics measures rates,
gaps and timing at no cost. Device temperature and load come from the driver's own
"sys_logger" diagnostics.

Published:
  <status_topic>   asv_interfaces/CameraStatus      1 Hz (default /oak/status)
  /diagnostics     diagnostic_msgs/DiagnosticArray  1 Hz: "<camera>_monitor: streams|timing|device"

Watchdog: if any required stream is silent for restart_after_s (or never starts), it calls
the driver's ~/stop_driver then ~/start_driver services (depthai_ros_driver_v3 provides
both), with exponential backoff. A driver *crash* is handled by launch respawn instead;
this covers the driver that is alive but stuck (e.g. after a USB drop it did not notice).
"""

import math

import rclpy
from asv_interfaces.msg import CameraStatus, StreamStatus
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from std_srvs.srv import Trigger

from .stats import StreamStats, Watchdog, nearest_offsets_ms, percentile

OK, WARN, ERROR = 0, 1, 2  # DiagnosticStatus levels as ints; the message field is a byte
NAN = float("nan")


def _kv(k, v):
    return KeyValue(key=k, value=v if isinstance(v, str) else ("%.3f" % v if isinstance(v, float) else str(v)))


def _lvl(level):
    """int level -> the bytes value a DiagnosticStatus.level field needs in rclpy."""
    return bytes([level])


def _f(x):
    """Float for a message field; keeps NaN for unknown."""
    try:
        return float(x)
    except (TypeError, ValueError):
        return NAN


class CameraMonitor(Node):

    def __init__(self):
        super().__init__("camera_monitor")
        p = self.declare_parameter
        self.camera = p("camera", "oak").value
        names = list(p("streams", ["rgb", "stereo"]).value)
        topics = list(p("info_topics", ["/oak/rgb/camera_info", "/oak/stereo/camera_info"]).value)
        rates = [float(r) for r in p("expected_hz", [30.0, 10.0]).value]
        if not (len(names) == len(topics) == len(rates)):
            raise ValueError("streams, info_topics and expected_hz must have the same length")
        self.rgb_stream = p("rgb_stream", "rgb").value
        self.depth_stream = p("depth_stream", "stereo").value
        self.expected_frame_id = p("expected_frame_id", "oak_rgb_camera_optical_frame").value
        status_topic = p("status_topic", "/oak/status").value
        self.driver_diag = p("driver_diag_name", "oak: sys_logger").value
        driver = p("driver_node", "/oak").value.rstrip("/")
        self.restart_enabled = p("restart_enabled", True).value
        window = p("window_s", 10.0).value
        self.rate_warn = p("rate_warn_fraction", 0.9).value
        self.rate_error = p("rate_error_fraction", 0.5).value
        self.age_warn_ms = p("age_warn_ms", 250.0).value
        self.age_error_ms = p("age_error_ms", 1000.0).value
        self.temp_warn = p("temp_warn_c", 85.0).value
        self.temp_error = p("temp_error_c", 100.0).value
        self.dog = Watchdog(
            stale_s=p("stale_s", 1.0).value,
            restart_after_s=p("restart_after_s", 5.0).value,
            startup_grace_s=p("startup_grace_s", 30.0).value,
            restart_grace_s=p("restart_grace_s", 30.0).value,
            backoff_initial_s=p("backoff_initial_s", 10.0).value,
            backoff_max_s=p("backoff_max_s", 120.0).value)

        self.streams = []
        for name, topic, hz in zip(names, topics, rates):
            st = {"name": name, "topic": topic, "hz": hz, "stats": StreamStats(window),
                  "frame_id": "", "size": (0, 0), "calibrated": False}
            self.streams.append(st)
            self.create_subscription(CameraInfo, topic, lambda m, s=st: self._on_info(s, m),
                                     qos_profile_sensor_data)
        self.device = {}
        self.create_subscription(DiagnosticArray, "/diagnostics", self._on_diag, 10)
        self.status_pub = self.create_publisher(CameraStatus, status_topic, 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.stop_cli = self.create_client(Trigger, driver + "/stop_driver")
        self.start_cli = self.create_client(Trigger, driver + "/start_driver")
        self.outages = 0
        self._was_streaming = False
        self._restart_note = ""
        self.create_timer(1.0, self._tick)
        self.get_logger().info("watching %s: %s" % (self.camera, ", ".join(
            "%s (%s, %.0f Hz)" % (s["name"], s["topic"], s["hz"]) for s in self.streams)))

    # ------------------------------------------------------------------ inputs
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_info(self, st, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        st["stats"].add(self._now(), stamp)
        st["frame_id"] = msg.header.frame_id
        st["size"] = (msg.width, msg.height)
        st["calibrated"] = msg.k[0] > 0.0

    def _on_diag(self, msg):
        for s in msg.status:
            if s.name != self.driver_diag:
                continue
            vals = {kv.key: kv.value for kv in s.values}
            self.device = {
                "level": s.level[0] if isinstance(s.level, (bytes, bytearray)) else s.level,
                "message": s.message,
                "temp": _f(vals.get("Average Chip Temperature")),
                "css": _f(vals.get("Leon CSS CPU Usage")),
                "mss": _f(vals.get("Leon MSS CPU Usage")),
                "ddr": _f(vals.get("Ddr Memory Usage")),
                "t": self._now(),
            }

    # ----------------------------------------------------------------- restart
    def _restart(self):
        if not self.restart_enabled:
            self._restart_note = "restart disabled"
            return
        if not self.stop_cli.service_is_ready():
            self._restart_note = "driver services not available (process dead or hung): relying on respawn"
            self.get_logger().error("%s: %s" % (self.camera, self._restart_note))
            return
        self.get_logger().warn("%s: streams stale, restarting the driver (restart %d)" % (
            self.camera, self.dog.restarts))
        self._restart_note = "restart requested"

        def started(_):
            self._restart_note = "driver start requested"

        def stopped(_):
            self.start_cli.call_async(Trigger.Request()).add_done_callback(started)

        self.stop_cli.call_async(Trigger.Request()).add_done_callback(stopped)

    # ------------------------------------------------------------------ output
    def _tick(self):
        now = self._now()
        silences = [s["stats"].seconds_since_last(now) for s in self.streams]
        if self.dog.update(now, silences) == "restart":
            self._restart()
        streaming = self.dog.state == Watchdog.STREAMING
        if self._was_streaming and not streaming:
            self.outages += 1
        self._was_streaming = streaming

        msg = CameraStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.camera = self.camera
        msg.link = self.dog.state
        msg.restarts = self.dog.restarts
        msg.outages = self.outages
        dev = self.device if self.device and now - self.device["t"] < 10.0 else {}
        msg.chip_temperature_c = dev.get("temp", NAN)
        msg.css_cpu_percent = dev.get("css", NAN)
        msg.mss_cpu_percent = dev.get("mss", NAN)
        msg.ddr_used_mb = dev.get("ddr", NAN)

        problems, warnings = [], []
        diag_streams = DiagnosticStatus(name="%s_monitor: streams" % self.camera, hardware_id=self.camera)
        diag_timing = DiagnosticStatus(name="%s_monitor: timing" % self.camera, hardware_id=self.camera)
        ages_all = []
        by_name = {}
        for s in self.streams:
            st = s["stats"]
            rate = st.rate_hz(now)
            ages = st.ages_ms()
            p50 = percentile(ages, 50) if ages else NAN
            p95 = percentile(ages, 95) if ages else NAN
            ages_all += ages
            by_name[s["name"]] = st
            ss = StreamStatus(name=s["name"], topic=s["topic"], expected_hz=float(s["hz"]), rate_hz=float(rate),
                              max_gap_s=float(min(st.max_gap_s(now), 1e9)),
                              seconds_since_last=float(min(st.seconds_since_last(now), 1e9)),
                              age_p50_ms=float(p50), age_p95_ms=float(p95), frames=st.frames,
                              stamp_regressions=st.stamp_regressions)
            msg.streams.append(ss)
            silent = st.seconds_since_last(now)
            if silent > self.dog.stale_s:
                problems.append("%s silent %.1f s" % (s["name"], silent) if math.isfinite(silent)
                                else "%s: no data yet" % s["name"])
            elif rate < self.rate_error * s["hz"]:
                problems.append("%s %.1f Hz (expected %.0f)" % (s["name"], rate, s["hz"]))
            elif rate < self.rate_warn * s["hz"]:
                warnings.append("%s %.1f Hz (expected %.0f)" % (s["name"], rate, s["hz"]))
            if math.isfinite(p50) and p50 < -50.0:
                problems.append("%s stamped %.0f ms in the future: time mapping broken" % (s["name"], -p50))
            elif math.isfinite(p95) and p95 > self.age_error_ms:
                problems.append("%s latency p95 %.0f ms" % (s["name"], p95))
            elif math.isfinite(p95) and p95 > self.age_warn_ms:
                warnings.append("%s latency p95 %.0f ms" % (s["name"], p95))
            if st.stamp_regressions:
                warnings.append("%s: %d non-increasing stamps" % (s["name"], st.stamp_regressions))
            if s["frame_id"] and self.expected_frame_id and s["frame_id"] != self.expected_frame_id:
                warnings.append("%s frame_id %s (URDF expects %s)" % (s["name"], s["frame_id"], self.expected_frame_id))
            if st.frames and not s["calibrated"]:
                problems.append("%s camera_info has no intrinsics" % s["name"])
            diag_streams.values += [_kv("%s rate (Hz)" % s["name"], rate), _kv("%s expected (Hz)" % s["name"], float(s["hz"])),
                                    _kv("%s frames" % s["name"], st.frames),
                                    _kv("%s size" % s["name"], "%dx%d" % s["size"]),
                                    _kv("%s max gap (s)" % s["name"], float(ss.max_gap_s))]
            diag_timing.values += [_kv("%s age p50 (ms)" % s["name"], float(p50)),
                                   _kv("%s age p95 (ms)" % s["name"], float(p95)),
                                   _kv("%s stamp regressions" % s["name"], st.stamp_regressions)]

        offs = []
        if self.rgb_stream in by_name and self.depth_stream in by_name:
            offs = nearest_offsets_ms(by_name[self.rgb_stream].stamps(), by_name[self.depth_stream].stamps())
        msg.rgb_depth_offset_ms = float(percentile(offs, 50)) if offs else NAN
        diag_timing.values.append(_kv("rgb-depth offset p50 (ms)", msg.rgb_depth_offset_ms))

        diag_dev = DiagnosticStatus(name="%s_monitor: device" % self.camera, hardware_id=self.camera)
        t = msg.chip_temperature_c
        if dev:
            diag_dev.values = [_kv("chip temperature (C)", t), _kv("LEON CSS CPU (%)", msg.css_cpu_percent),
                               _kv("LEON MSS CPU (%)", msg.mss_cpu_percent), _kv("DDR used (MB)", msg.ddr_used_mb)]
            if math.isfinite(t) and t >= self.temp_error:
                problems.append("chip %.0f C: shade the camera" % t)
            elif math.isfinite(t) and t >= self.temp_warn:
                warnings.append("chip %.0f C" % t)
            if dev.get("level", 0) >= ERROR:
                warnings.append("driver reports: %s" % dev.get("message", ""))
            diag_dev.level, diag_dev.message = _lvl(OK), ("%.0f C" % t if math.isfinite(t) else "ok")
        else:
            diag_dev.level, diag_dev.message = _lvl(WARN), "no device diagnostics (driver pipeline_gen.i_enable_diagnostics)"

        link = Watchdog.NAMES[self.dog.state]
        if self.dog.state == Watchdog.STARTING:
            level, text = WARN, "starting: " + ("; ".join(problems) if problems else "waiting for frames")
        elif problems:
            level, text = ERROR, "; ".join(problems)
        elif warnings:
            level, text = WARN, "; ".join(warnings)
        else:
            level, text = OK, "%s streaming" % self.camera
        if self.dog.state == Watchdog.RESTARTING and self._restart_note:
            text += " (%s)" % self._restart_note
        msg.level = {OK: CameraStatus.LEVEL_OK, WARN: CameraStatus.LEVEL_WARN}.get(level, CameraStatus.LEVEL_ERROR)
        msg.message = text
        self.status_pub.publish(msg)

        diag_streams.level, diag_streams.message = _lvl(level), "%s: %s" % (link, text)
        diag_streams.values += [_kv("link", link), _kv("restarts", self.dog.restarts), _kv("outages", self.outages)]
        timing_level = OK
        diag_timing.message = "age p50 %.0f ms" % percentile(ages_all, 50) if ages_all else "no data"
        if any("future" in pr or "latency" in pr for pr in problems):
            timing_level = ERROR
        elif any("latency" in w or "stamps" in w for w in warnings):
            timing_level = WARN
        diag_timing.level = _lvl(timing_level)
        arr = DiagnosticArray()
        arr.header.stamp = msg.header.stamp
        arr.status = [diag_streams, diag_timing, diag_dev]
        self.diag_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = CameraMonitor()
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
