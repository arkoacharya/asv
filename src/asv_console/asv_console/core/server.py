"""HTTP server of the operator console. ROS-free, standard library only (as asv_viewer, C-013).

  GET  /                         the console (static files from web/)
  GET  /api/events?client=ID     Server-Sent Events (hub.py)
  POST /api/op                   {"op": ..., "client": ..., ...} -> {"ok", "msg", "data"}
  GET  /api/stream.mjpg?view=V   MJPEG of a camera view, capped at max_fps, width w=...
  GET  /api/frame.jpg?view=V     one JPEG of it
  GET  /api/depth?u=..&v=..      depth at normalized image coordinates (JSON)
  GET  /api/download?what=...    exports (params YAML, audit log, mission report)
  GET  /api/video?file=&dl=1      a recorded video, streamed in chunks; Range requests (seek)

The server only moves bytes. What an operation means, and whether it is allowed, is decided
by the application (`App.handle_op`, which asks `Authority`), never by the page.
"""
import json
import mimetypes
import os
import posixpath
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Optional
from urllib.parse import parse_qs, unquote, urlparse

from .hub import _clean

MAX_BODY = 1 << 20
VIEWS = ('colour', 'annotated', 'blend', 'depth')


class ConsoleServer:

    def __init__(self, app, web_dir: str, host: str = '0.0.0.0', port: int = 8090):
        self.app = app
        self.web_dir = os.path.abspath(web_dir)
        self._stop = threading.Event()
        self.httpd = ThreadingHTTPServer((host, port), _make_handler(self))
        self.httpd.daemon_threads = True
        self.thread: Optional[threading.Thread] = None

    @property
    def port(self) -> int:
        return self.httpd.server_address[1]

    def start(self) -> None:
        self.thread = threading.Thread(target=self.httpd.serve_forever, name='console-http', daemon=True)
        self.thread.start()

    def stop(self) -> None:
        self._stop.set()
        self.httpd.shutdown()
        self.httpd.server_close()

    @property
    def stopping(self) -> bool:
        return self._stop.is_set()

    def static_path(self, url_path: str) -> Optional[str]:
        """File under web_dir for a URL path, or None (no escaping the directory)."""
        p = posixpath.normpath(unquote(url_path))
        if p in ('/', '.'):
            p = '/index.html'
        full = os.path.abspath(os.path.join(self.web_dir, p.lstrip('/')))
        if not full.startswith(self.web_dir + os.sep) or not os.path.isfile(full):
            return None
        return full


def _q(q, key, default=None, cast=str):
    try:
        return cast(q[key][0])
    except (KeyError, IndexError, ValueError, TypeError):
        return default


def _make_handler(server: ConsoleServer):
    app = server.app

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        server_version = 'asv-console'

        def log_message(self, fmt, *args):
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
            try:
                body = json.dumps(obj, default=str, allow_nan=False)
            except ValueError:
                body = json.dumps(_clean(obj), default=str, allow_nan=False)
            self._send(code, 'application/json', body.encode())

        # -------------------------------------------------------------- GET
        def do_GET(self):  # noqa: N802
            url = urlparse(self.path)
            q = parse_qs(url.query)
            try:
                if url.path == '/api/events':
                    return self._events(_q(q, 'client', '') or self.client_address[0])
                if url.path == '/api/stream.mjpg':
                    return self._mjpeg(q)
                if url.path == '/api/frame.jpg':
                    view = _q(q, 'view', 'annotated')
                    app.image_lease(view)
                    frame = app.jpeg(view if view in VIEWS else 'annotated', _q(q, 'w', 960, int))
                    if frame is None:
                        return self._json({'error': 'no image yet'}, 503)
                    return self._send(200, 'image/jpeg', frame[1])
                if url.path == '/api/depth':
                    u, v = _q(q, 'u', -1.0, float), _q(q, 'v', -1.0, float)
                    if not (0.0 <= u <= 1.0 and 0.0 <= v <= 1.0):
                        return self._json({'error': 'u and v must be in [0, 1]'}, 400)
                    return self._json(app.depth(u, v))
                if url.path == '/api/video':
                    return self._video(_q(q, 'file', ''), _q(q, 'dl', '') == '1')
                if url.path == '/api/download':
                    got = app.download(_q(q, 'what', ''), {k: v[0] for k, v in q.items()})
                    if got is None:
                        return self._json({'error': 'nothing to download'}, 404)
                    ctype, body, fname = got
                    return self._send(200, ctype, body, {'Content-Disposition': f'attachment; filename="{fname}"'})
                if url.path.startswith('/api/'):
                    return self._json({'error': 'not found'}, 404)
                path = server.static_path(url.path)
                if path is None:
                    return self._json({'error': 'not found'}, 404)
                ctype = mimetypes.guess_type(path)[0] or 'application/octet-stream'
                if path.endswith('.js'):
                    ctype = 'text/javascript'
                with open(path, 'rb') as f:
                    body = f.read()
                self._send(200, ctype + ('; charset=utf-8' if ctype.startswith('text') else ''), body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def _video(self, fn, attachment):
            path = app.video.path(fn)
            if path is None or fn.endswith('.json'):
                return self._json({'error': 'no such video'}, 404)
            size = os.path.getsize(path)
            start, end = 0, size - 1
            rng = self.headers.get('Range', '')
            if rng.startswith('bytes='):
                a, _, b = rng[6:].split(',')[0].partition('-')
                try:
                    if a:
                        start, end = int(a), (int(b) if b else size - 1)
                    elif b:
                        start = max(0, size - int(b))
                except ValueError:
                    pass
                if start >= size or start > end:
                    self.send_response(416)
                    self.send_header('Content-Range', f'bytes */{size}')
                    self.end_headers()
                    return None
                end = min(end, size - 1)
            self.send_response(206 if rng.startswith('bytes=') else 200)
            ctype = 'video/mp4' if fn.endswith('.mp4') else 'application/octet-stream'
            self.send_header('Content-Type', ctype)
            self.send_header('Accept-Ranges', 'bytes')
            self.send_header('Content-Length', str(end - start + 1))
            if rng.startswith('bytes='):
                self.send_header('Content-Range', f'bytes {start}-{end}/{size}')
            if attachment:
                self.send_header('Content-Disposition', f'attachment; filename="{fn}"')
            self.end_headers()
            with open(path, 'rb') as f:
                f.seek(start)
                left = end - start + 1
                while left > 0:
                    chunk = f.read(min(1 << 20, left))
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    left -= len(chunk)
            return None

        def _events(self, cid):
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'close')
            self.send_header('X-Accel-Buffering', 'no')
            self.end_headers()
            client = app.hub.connect(cid)
            app.on_connect(cid)
            last_ping = 0.0
            try:
                self.wfile.write(b'retry: 1500\n\n')
                while not server.stopping and not client.closed:
                    frames = client.take(timeout=0.5)
                    now = time.monotonic()
                    if now - last_ping >= 1.0:
                        frames.append(b'event: ping\ndata: {"t":%.3f}\n\n' % time.time())
                        last_ping = now
                    for fr in frames:
                        self.wfile.write(fr)
                        client.sent += 1
                    if frames:
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                app.hub.disconnect(client)

        def _mjpeg(self, q):
            view = _q(q, 'view', 'annotated')
            view = view if view in VIEWS else 'annotated'
            width = max(160, min(1920, _q(q, 'w', 960, int)))
            fps = max(0.5, min(app.max_fps, _q(q, 'fps', app.max_fps, float)))
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'close')
            self.end_headers()
            last = -1
            try:
                while not server.stopping:
                    t0 = time.monotonic()
                    app.image_lease(view)
                    frame = app.jpeg(view, width)
                    if frame is not None and frame[0] != last:
                        last = frame[0]
                        data = frame[1]
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n' % len(data))
                        self.wfile.write(data)
                        self.wfile.write(b'\r\n')
                        self.wfile.flush()
                    time.sleep(max(0.0, 1.0 / fps - (time.monotonic() - t0)))
            except (BrokenPipeError, ConnectionResetError, OSError):
                return

        # -------------------------------------------------------------- POST
        def do_POST(self):  # noqa: N802
            url = urlparse(self.path)
            try:
                n = int(self.headers.get('Content-Length') or 0)
                if n > MAX_BODY:
                    return self._json({'ok': False, 'msg': 'request too large'}, 413)
                raw = self.rfile.read(n) if n else b'{}'
                try:
                    req = json.loads(raw.decode('utf-8'))
                except ValueError:
                    return self._json({'ok': False, 'msg': 'body is not JSON'}, 400)
                if url.path != '/api/op' or not isinstance(req, dict):
                    return self._json({'ok': False, 'msg': 'not found'}, 404)
                op = str(req.pop('op', ''))
                client = str(req.pop('client', '') or self.client_address[0])
                ok, msg, data = app.handle_op(op, req, client, peer=self.client_address[0])
                self._json({'ok': bool(ok), 'msg': msg, 'data': data})
            except (BrokenPipeError, ConnectionResetError):
                pass

    return Handler
