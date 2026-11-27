"""horizon_ae: keep the camera's auto-exposure metering on the water, not the sky.

On a sunny lake the sky is 2-4x brighter than the water. Whole-frame auto-exposure
therefore darkens the water and everything floating on it, which is exactly where the
buoys are. This node computes, from the live attitude (TF base_footprint -> camera), the
band of the image between `elev_top_deg` above the horizon and `elev_bottom_deg` below it,
smooths it over a few seconds of waves, and gives it to the driver as the AE region.

It talks to the driver only through its runtime parameters (rgb.r_auto_exp_region_*), so
the same node works with depthai_ros_driver_v3 and with fake_oak. The two edges are set
in two sequential calls on purpose: the driver rebuilds the region from its stored values
for each parameter, so setting both in one call would combine the new height with the
old start row.
"""

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, RegionOfInterest
from tf2_ros import Buffer, TransformException, TransformListener

from .geometry import BandSmoother, clip_band, k_from_camera_info, quat_to_matrix, water_band_rows


def _int_param(name, value):
    return Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=int(value)))


class HorizonAe(Node):

    def __init__(self):
        super().__init__("horizon_ae")
        p = self.declare_parameter
        self.enabled = p("enabled", True).value
        self.level_frame = p("level_frame", "base_footprint").value
        self.fallback_frame = p("fallback_frame", "base_link").value
        self.camera_frame = p("camera_frame", "oak_rgb_camera_optical_frame").value
        info_topic = p("camera_info_topic", "/oak/rgb/camera_info").value
        driver = p("driver_node", "/oak").value.rstrip("/")
        self.prefix = p("param_prefix", "rgb").value
        self.elev_top = p("elev_top_deg", 3.0).value
        self.elev_bottom = p("elev_bottom_deg", -14.0).value
        self.min_h_frac = p("min_height_fraction", 0.15).value
        self.sensor_w = p("sensor_width", 1920).value
        self.sensor_h = p("sensor_height", 1200).value
        self.smoother = BandSmoother(p("window_s", 3.0).value, p("deadband_px", 24).value)

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.info = None
        self.create_subscription(CameraInfo, info_topic, self._on_info, qos_profile_sensor_data)
        self.cli = self.create_client(SetParameters, driver + "/set_parameters")
        self.roi_pub = self.create_publisher(RegionOfInterest, "~/region", 10)
        self.busy = False
        self.busy_since = 0.0
        self.updates = 0
        self._warned = set()
        self.create_timer(1.0 / max(0.2, p("rate_hz", 2.0).value), self._tick)

    def _on_info(self, msg):
        if msg.k[0] > 0:
            self.info = msg

    def _warn_once(self, key, text):
        if key not in self._warned:
            self._warned.add(key)
            self.get_logger().warn(text)

    def _rotation(self):
        """R_level_cam from TF; falls back to the hull frame (assumed level) if the
        attitude transform is not being published yet."""
        for frame in (self.level_frame, self.fallback_frame):
            try:
                t = self.tf.lookup_transform(frame, self.camera_frame, Time())
            except TransformException:
                continue
            if frame != self.level_frame:
                self._warn_once("fallback", "no %s -> %s transform (attitude_tf not running?): "
                                "using %s, assumed level" % (self.level_frame, self.camera_frame, frame))
            q = t.transform.rotation
            return quat_to_matrix(q.x, q.y, q.z, q.w)
        return None

    def compute_region(self):
        """AE region (x, y, w, h) in sensor pixels from the current attitude, or None."""
        if self.info is None:
            return None
        r = self._rotation()
        if r is None:
            self._warn_once("tf", "no transform to %s yet" % self.camera_frame)
            return None
        k = k_from_camera_info(self.info.k)
        w, h = self.info.width, self.info.height
        band = water_band_rows(k, r, w, h, self.elev_top, self.elev_bottom)
        if band is None:
            return None
        self.smoother.add(self.get_clock().now().nanoseconds * 1e-9, *band)
        top, bottom = self.smoother.union()
        clipped = clip_band(top, bottom, h, self.min_h_frac * h)
        if clipped is None:
            return None
        sy = self.sensor_h / float(h)
        y = int(round(clipped[0] * sy))
        hh = int(round(clipped[1] * sy))
        y = max(0, min(y, self.sensor_h - 1))
        hh = max(1, min(hh, self.sensor_h - y))
        return 0, y, int(self.sensor_w), hh

    def _tick(self):
        if not self.enabled:
            return
        region = self.compute_region()
        if region is None:
            return
        roi = RegionOfInterest(x_offset=region[0], y_offset=region[1], width=region[2], height=region[3])
        self.roi_pub.publish(roi)
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.busy and now - self.busy_since > 5.0:
            # The driver blocks its executor while it re-connects to the camera; a call made
            # then may never be answered. Give up on it and try again.
            self.busy = False
        if self.busy or not self.smoother.update_due(region[1:4:2]):
            return
        if not self.cli.service_is_ready():
            self._warn_once("srv", "driver parameter service not available yet")
            return
        self.busy = True
        self.busy_since = now
        _, y, _, h = region

        def second(fut):
            self.busy = False
            if fut.result() is not None and all(r.successful for r in fut.result().results):
                self.smoother.mark_sent((y, h))
                self.updates += 1
                self.get_logger().debug("AE region rows %d-%d" % (y, y + h))

        def first(fut):
            if fut.result() is None:
                self.busy = False
                return
            req = SetParameters.Request(parameters=[_int_param(self.prefix + ".r_auto_exp_region_height", h)])
            self.cli.call_async(req).add_done_callback(second)

        req = SetParameters.Request(parameters=[_int_param(self.prefix + ".r_auto_exp_region_start_y", y)])
        self.cli.call_async(req).add_done_callback(first)


def main(args=None):
    rclpy.init(args=args)
    node = HorizonAe()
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
