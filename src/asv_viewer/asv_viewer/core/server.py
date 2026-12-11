"""Tiny HTTP server for the live viewer. ROS-free, standard library only.

Endpoints:
  GET /                      the viewer page
  GET /stream.mjpg?mode=M    MJPEG stream (M = colour | blend | depth), capped at max_fps
  GET /frame.jpg?mode=M      one JPEG (for scripts and tests)
  GET /depth?u=..&v=..       JSON depth reading at normalized image coordinates
  GET /status                JSON status (rates, ages, camera health)
  GET /record                JSON state of the timed recorder + recent bags
  POST /record/start         {"seconds": 60, "label": "...", "preset": "camera"} -> starts one
  POST /record/stop          stops the running recording early (bag closed cleanly)
  GET /video                 JSON state of the MP4 recorder + recent videos
  POST /video/start          {"seconds": 60, "label": "..."}: colour feed -> MP4 for that long
  POST /video/stop           stops it early (the MP4 is still finished properly)
  GET /files/<file>          download a finished .mp4 or its _frames.csv

The server never touches ROS: it asks a `Source` for JPEG frames, depth readings and status.
One rendered frame per mode and period is shared by every client, so a second browser costs
only bandwidth.
"""
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable, Dict, Optional, Tuple
from urllib.parse import parse_qs, unquote, urlparse

from .page import PAGE

MODES = ('colour', 'blend', 'depth')


class Source:
    """What the server needs from the application. Override all three."""

    def jpeg(self, mode: str) -> Tuple[int, bytes]:
        """(sequence number, JPEG bytes) of the newest frame in `mode`."""
        raise NotImplementedError

    def depth(self, u: float, v: float) -> Dict:
        raise NotImplementedError

    def status(self) -> Dict:
        raise NotImplementedError

    # Optional: a core.recorder.Recorder (ros2 bag); None hides those choices.
    recorder = None
    # Optional: a core.video.VideoRecorder (MP4 of the colour feed).
    video = None
    # One sentence when this process's DDS setup loses large raw frames (core/transport.py).
    transport_warning = ''

    def video_fps_hint(self) -> float:
        """Current colour frame rate, used as the MP4's nominal rate (corrected at the end)."""
        return 30.0


class FrameCache:
    """Renders at most once per `period_s` per mode, whatever the number of clients."""

    def __init__(self, render: Callable[[str], bytes], period_s: float):
        self._render = render
        self._period = period_s
        self._lock = threading.Lock()
        self._frames: Dict[str, Tuple[float, int, bytes]] = {}

    def get(self, mode: str) -> Tuple[int, bytes]:
        with self._lock:
            now = time.monotonic()
            t, seq, data = self._frames.get(mode, (-1e9, 0, b''))
            if now - t >= self._period or not data:
                data = self._render(mode)
                seq += 1
                self._frames[mode] = (now, seq, data)
            return seq, data


class ViewerServer:

    def __init__(self, source: Source, host: str = '0.0.0.0', port: int = 8080,
                 max_fps: float = 10.0, title: str = 'ASV live viewer'):
        self.source = source
        self.max_fps = max(0.5, float(max_fps))
        self.title = title
        self._stop = threading.Event()
        handler = _make_handler(self)
        self.httpd = ThreadingHTTPServer((host, port), handler)
        self.httpd.daemon_threads = True
        self.thread: Optional[threading.Thread] = None

    @property
    def port(self) -> int:
        return self.httpd.server_address[1]

    def start(self) -> None:
        self.thread = threading.Thread(target=self.httpd.serve_forever, name='viewer-http', daemon=True)
        self.thread.start()

    def stop(self) -> None:
        self._stop.set()
        self.httpd.shutdown()
        self.httpd.server_close()

    @property
    def stopping(self) -> bool:
        return self._stop.is_set()


def _mode(q) -> str:
    m = q.get('mode', ['blend'])[0]
    return m if m in MODES else 'blend'


def _make_handler(server: ViewerServer):

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, fmt, *args):  # keep the node's log clean
            pass

        def _send(self, code, ctype, body: bytes, extra=None):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj, code=200):
            self._send(code, 'application/json', json.dumps(obj).encode())

        def do_GET(self):  # noqa: N802 (http.server API)
            url = urlparse(self.path)
            q = parse_qs(url.query)
            try:
                if url.path in ('/', '/index.html'):
                    page = PAGE.replace('{{TITLE}}', server.title)
                    self._send(200, 'text/html; charset=utf-8', page.encode())
                elif url.path == '/frame.jpg':
                    _, data = server.source.jpeg(_mode(q))
                    self._send(200, 'image/jpeg', data)
                elif url.path == '/stream.mjpg':
                    self._stream(_mode(q))
                elif url.path == '/depth':
                    u, v = float(q['u'][0]), float(q['v'][0])
                    if not (0.0 <= u <= 1.0 and 0.0 <= v <= 1.0):
                        raise ValueError('u and v must be in [0, 1]')
                    self._json(server.source.depth(u, v))
                elif url.path == '/status':
                    self._json(server.source.status())
                elif url.path == '/video':
                    vid = server.source.video
                    if vid is None:
                        self._json({'state': 'unavailable'})
                    else:
                        st = vid.state()
                        st['recent'] = vid.recent()
                        st['transport_warning'] = server.source.transport_warning
                        self._json(st)
                elif url.path.startswith('/files/'):
                    self._file(url.path[len('/files/'):])
                elif url.path == '/record':
                    rec = server.source.recorder
                    if rec is None:
                        self._json({'state': 'unavailable'})
                    else:
                        st = rec.state()
                        st['recent'] = rec.recent()
                        self._json(st)
                else:
                    self._json({'error': 'not found'}, 404)
            except (KeyError, ValueError) as e:
                self._json({'error': str(e)}, 400)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_POST(self):  # noqa: N802 (http.server API)
            url = urlparse(self.path)
            rec = server.source.recorder
            vid = server.source.video
            try:
                n = int(self.headers.get('Content-Length') or 0)
                if n > 4096:
                    raise ValueError('request too large')
                body = json.loads(self.rfile.read(n) or b'{}') if n else {}
                if not isinstance(body, dict):
                    raise ValueError('expected a JSON object')
                if url.path.startswith('/video/'):
                    if vid is None:
                        self._json({'error': 'video recording not available'}, 404)
                    elif url.path == '/video/start':
                        self._json(vid.start(body.get('seconds'), str(body.get('label', '')),
                                             server.source.video_fps_hint()))
                    elif url.path == '/video/stop':
                        self._json(vid.stop())
                    else:
                        self._json({'error': 'not found'}, 404)
                elif rec is None:
                    self._json({'error': 'recording not available'}, 404)
                elif url.path == '/record/start':
                    self._json(rec.start(body.get('seconds'), str(body.get('label', '')),
                                         str(body.get('preset', 'camera'))))
                elif url.path == '/record/stop':
                    self._json(rec.stop())
                else:
                    self._json({'error': 'not found'}, 404)
            except ValueError as e:
                self._json({'error': str(e)}, 400)
            except RuntimeError as e:
                self._json({'error': str(e)}, 409)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def _file(self, name):
            """Download a finished video or its frame CSV, in chunks (files can be GBs)."""
            vid = server.source.video
            path = vid.file_path(unquote(name)) if vid is not None else None
            if path is None:
                self._json({'error': 'no such file'}, 404)
                return
            self.send_response(200)
            self.send_header('Content-Type', 'video/mp4' if path.endswith('.mp4') else 'text/csv')
            self.send_header('Content-Length', str(os.path.getsize(path)))
            self.send_header('Content-Disposition', 'attachment; filename="%s"' % os.path.basename(path))
            self.end_headers()
            with open(path, 'rb') as f:
                while True:
                    chunk = f.read(1 << 20)
                    if not chunk:
                        break
                    self.wfile.write(chunk)

        def _stream(self, mode):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'close')
            self.end_headers()
            period = 1.0 / server.max_fps
            last_seq = -1
            try:
                while not server.stopping:
                    t0 = time.monotonic()
                    seq, data = server.source.jpeg(mode)
                    if seq != last_seq:
                        last_seq = seq
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n' % len(data))
                        self.wfile.write(data)
                        self.wfile.write(b'\r\n')
                        self.wfile.flush()
                    time.sleep(max(0.0, period - (time.monotonic() - t0)))
            except (BrokenPipeError, ConnectionResetError, OSError):
                return

    return Handler
