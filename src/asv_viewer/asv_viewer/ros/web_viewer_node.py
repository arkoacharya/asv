"""web_viewer: live camera + depth in any browser on the boat's network.

    ros2 run asv_viewer web_viewer                 # then open http://<jetson-ip>:8080
    ros2 launch asv_bringup oak.launch.py viewer:=true

Thin ROS wrapper around asv_viewer.core: it keeps the newest colour, depth and camera status
(each in a StreamCache, so a dead stream shows as stale instead of a frozen picture), and
renders a downscaled JPEG only when a browser asks for one. With no browser connected it
costs one message copy per frame.
"""
import collections
import os
import threading
import time

import rclpy
from asv_common.stream_cache import StreamCache
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from ..core import overlay, transport
from ..core.recorder import Recorder
from ..core.video import VideoRecorder
from ..core.server import FrameCache, Source, ViewerServer

try:  # optional: camera health line
    from asv_interfaces.msg import CameraStatus
except ImportError:  # pragma: no cover
    CameraStatus = None

LEVEL_COLOUR = {0: (80, 220, 120), 1: (60, 190, 245), 2: (90, 90, 255)}  # BGR


class RateMeter:
    def __init__(self, window_s=3.0):
        self.window = window_s
        self.t = collections.deque()
        self.lock = threading.Lock()

    def tick(self):
        now = time.monotonic()
        with self.lock:
            self.t.append(now)
            while self.t and now - self.t[0] > self.window:
                self.t.popleft()

    def hz(self):
        now = time.monotonic()
        with self.lock:
            while self.t and now - self.t[0] > self.window:
                self.t.popleft()
            return (len(self.t) - 1) / (self.t[-1] - self.t[0]) if len(self.t) > 1 and self.t[-1] > self.t[0] else 0.0


class WebViewer(Node, Source):

    def __init__(self):
        super().__init__('web_viewer')
        p = self.declare_parameter
        self.colour_topic = p('colour_topic', '/oak/rgb/image_decoded').value
        self.depth_topic = p('depth_topic', '/oak/stereo/image_raw').value
        self.status_topic = p('status_topic', '/oak/status').value
        port = int(p('port', 8080).value)
        host = p('host', '0.0.0.0').value
        max_fps = float(p('max_fps', 10.0).value)
        self.width = int(p('stream_width', 960).value)
        self.quality = int(p('jpeg_quality', 75).value)
        self.min_m = float(p('depth_min_m', 0.5).value)
        self.max_m = float(p('depth_max_m', 20.0).value)
        max_age_s = float(p('max_age_s', 1.0).value)
        # Timed recordings from the page (ros2 bag record, MCAP). Bags are git-ignored.
        if p('record_enabled', True).value:
            min_free_gb = float(p('min_free_gb', 2.0).value)
            # Bag presets follow the camera mode: raw colour topic -> record it, never the
            # driver's on-demand encoders; decoded topic -> the camera's own H.265 (recorder.py).
            self.recorder = Recorder(p('bag_dir', '~/asv/data/bags').value, min_free_gb=min_free_gb,
                                     colour_raw=not self.colour_topic.endswith('image_decoded'))
            # MP4 of the colour feed, every received frame at full resolution (core/video.py).
            self.video = VideoRecorder(p('video_dir', '~/asv/data/videos').value,
                                       min_free_gb=min_free_gb,
                                       crf=int(p('video_crf', 18).value),
                                       preset=p('video_preset', 'ultrafast').value,
                                       threads=int(p('video_threads', 4).value),
                                       exact_colour=bool(p('video_exact_colour', True).value))
            # Test ffmpeg now (a 4-frame encode, ~0.3 s) in the background, so the page says why
            # recording cannot work before anyone presses Record (JetPack 7.2's ffmpeg: no libx264).
            threading.Thread(target=self._check_ffmpeg, daemon=True).start()

        age_ns = int(max_age_s * 1e9)
        self.colour = StreamCache(age_ns, max_future_ns=200_000_000)
        self.depth_cache = StreamCache(age_ns, max_future_ns=200_000_000)
        self.cam_status = StreamCache(int(3e9), max_future_ns=int(1e9))
        self.colour_rate, self.depth_rate = RateMeter(), RateMeter()
        self._errors = set()

        self.create_subscription(Image, self.colour_topic, self._on_colour, qos_profile_sensor_data)
        self.create_subscription(Image, self.depth_topic, self._on_depth, qos_profile_sensor_data)
        if CameraStatus is not None and self.status_topic:
            self.create_subscription(CameraStatus, self.status_topic, self._on_status, 10)

        self.frames = FrameCache(self._render, 1.0 / max(0.5, max_fps))
        self.server = ViewerServer(self, host=host, port=port, max_fps=max_fps)
        self.server.start()
        self.get_logger().info('live viewer on http://%s:%d  (colour %s, depth %s)' % (
            host if host != '0.0.0.0' else '<this machine>', self.server.port, self.colour_topic, self.depth_topic))
        # Full-size raw frames over DDS need tuned socket buffers (core/transport.py); say so once.
        self.transport_warning = transport.raw_image_warning(
            rclpy.get_rmw_implementation_identifier(), os.environ, transport.read_rmem_max())
        if self.transport_warning:
            self.get_logger().warning(self.transport_warning)

    # ------------------------------------------------------------- ROS input
    def _now_ns(self):
        return self.get_clock().now().nanoseconds

    @staticmethod
    def _stamp_ns(msg):
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    def _on_colour(self, msg):
        self.colour.put(msg, self._stamp_ns(msg))
        self.colour_rate.tick()
        if self.video is not None and self.video.wants_frames:
            if msg.encoding == 'bgr8' and msg.step == msg.width * 3:
                bgr = bytes(msg.data)                  # already what ffmpeg wants
            else:
                try:
                    bgr = overlay.to_bgr(bytes(msg.data), msg.width, msg.height, msg.encoding, msg.step).tobytes()
                except ValueError as e:
                    self._warn_once('video', 'video: %s' % e)
                    return
            self.video.add_frame(bgr, msg.width, msg.height, self._stamp_ns(msg))

    def video_fps_hint(self):
        hz = self.colour_rate.hz()
        return hz if hz > 1.0 else 30.0

    def _on_depth(self, msg):
        self.depth_cache.put(msg, self._stamp_ns(msg))
        self.depth_rate.tick()

    def _on_status(self, msg):
        self.cam_status.put(msg, self._now_ns())

    def _warn_once(self, key, text):
        if key not in self._errors:
            self._errors.add(key)
            self.get_logger().warning(text)

    def _colour_array(self, now):
        msg = self.colour.fresh(now)
        if msg is None:
            return None
        try:
            return overlay.to_bgr(bytes(msg.data), msg.width, msg.height, msg.encoding, msg.step)
        except ValueError as e:
            self._warn_once('colour', 'colour: %s' % e)
            return None

    def _depth_array(self, now):
        msg = self.depth_cache.fresh(now)
        if msg is None:
            return None, None
        try:
            return overlay.to_depth_mm(bytes(msg.data), msg.width, msg.height, msg.encoding, msg.step,
                                       bool(msg.is_bigendian)), msg
        except ValueError as e:
            self._warn_once('depth', 'depth: %s' % e)
            return None, None

    def _age_ms(self, cache, now):
        a = cache.age_ns(now)
        return None if a is None else int(round(a / 1e6))

    # ------------------------------------------------------------- Source API
    def _render(self, mode):
        now = self._now_ns()
        colour = self._colour_array(now)
        depth, _ = self._depth_array(now)
        img = overlay.compose(colour, depth, mode, self.width, self.min_m, self.max_m)
        if depth is not None:
            overlay.draw_centre_box(img, overlay.centre_median(depth))
        st = self.cam_status.fresh(now)
        lines = []
        if st is not None:
            lines.append(('%s: %s' % (st.camera or 'camera', st.message), LEVEL_COLOUR.get(st.level, (255, 255, 255))))
        ca, da = self._age_ms(self.colour, now), self._age_ms(self.depth_cache, now)
        lines.append(('colour %.1f Hz %s' % (self.colour_rate.hz(), 'STALE' if colour is None else '%d ms' % ca),
                      (255, 255, 255) if colour is not None else (90, 90, 255)))
        lines.append(('depth %.1f Hz %s' % (self.depth_rate.hz(), 'STALE' if depth is None else '%d ms' % da),
                      (255, 255, 255) if depth is not None else (90, 90, 255)))
        overlay.draw_hud(img, lines)
        return overlay.encode_jpeg(img, self.quality)

    def jpeg(self, mode):
        return self.frames.get(mode)

    def depth(self, u, v):
        return self._depth_reading(lambda d: overlay.depth_at(d, u, v))

    def _depth_reading(self, fn):
        now = self._now_ns()
        d, msg = self._depth_array(now)
        if d is None:
            return {'metres': None, 'valid_fraction': 0.0, 'age_ms': self._age_ms(self.depth_cache, now),
                    'stale': True}
        r = fn(d)
        return {'metres': None if r.metres is None else round(r.metres, 3),
                'valid_fraction': round(r.valid_fraction, 3), 'pixel': list(r.pixel),
                'age_ms': self._age_ms(self.depth_cache, now), 'stale': False}

    def status(self):
        now = self._now_ns()
        st = self.cam_status.fresh(now)
        return {
            'camera': st.camera if st is not None else '',
            'level': int(st.level) if st is not None else 2,
            'message': st.message if st is not None else 'no camera status (monitor not running?)',
            'colour_hz': round(self.colour_rate.hz(), 2), 'depth_hz': round(self.depth_rate.hz(), 2),
            'colour_age_ms': self._age_ms(self.colour, now), 'depth_age_ms': self._age_ms(self.depth_cache, now),
            'centre': self._depth_reading(overlay.centre_median),
        }

    def _check_ffmpeg(self):
        problem = self.video.probe_ffmpeg()
        if problem:
            self.get_logger().error('MP4 recording unavailable: ' + problem)

    def destroy_node(self):
        if self.recorder is not None:
            self.recorder.stop_all()   # close the bag cleanly before exiting
        if self.video is not None:
            self.video.stop_all()      # finish the MP4 before exiting
        self.server.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WebViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
