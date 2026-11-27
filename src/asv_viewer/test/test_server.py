import json
import urllib.request

import pytest

from asv_viewer.core import overlay
from asv_viewer.core.server import FrameCache, Source, ViewerServer

import numpy as np


class FakeSource(Source):
    def __init__(self):
        self.renders = 0
        self.cache = FrameCache(self._render, 10.0)

    def _render(self, mode):
        self.renders += 1
        return overlay.encode_jpeg(np.zeros((40, 64, 3), np.uint8))

    def jpeg(self, mode):
        return self.cache.get(mode)

    def depth(self, u, v):
        return {'metres': 1.5, 'valid_fraction': 1.0, 'u': u, 'v': v}

    def status(self):
        return {'level': 0, 'message': 'ok'}


@pytest.fixture
def server():
    s = ViewerServer(FakeSource(), host='127.0.0.1', port=0, max_fps=20)
    s.start()
    yield s
    s.stop()


def get(s, path):
    with urllib.request.urlopen('http://127.0.0.1:%d%s' % (s.port, path), timeout=5) as r:
        return r.status, r.headers.get('Content-Type'), r.read()


def test_page_and_endpoints(server):
    code, ctype, body = get(server, '/')
    assert code == 200 and ctype.startswith('text/html') and b'stream.mjpg' in body
    code, ctype, body = get(server, '/frame.jpg?mode=depth')
    assert ctype == 'image/jpeg' and body[:2] == b'\xff\xd8'
    assert json.loads(get(server, '/depth?u=0.5&v=0.25')[2])['v'] == 0.25
    assert json.loads(get(server, '/status')[2])['message'] == 'ok'


def test_bad_requests(server):
    for path in ('/depth?u=2&v=0.5', '/depth?u=0.5', '/nothing'):
        with pytest.raises(urllib.error.HTTPError) as e:
            get(server, path)
        assert e.value.code in (400, 404)


def test_stream_sends_multipart_jpegs(server):
    with urllib.request.urlopen('http://127.0.0.1:%d/stream.mjpg?mode=blend' % server.port, timeout=5) as r:
        assert r.headers.get('Content-Type').startswith('multipart/x-mixed-replace')
        chunk = b''
        while b'\xff\xd9' not in chunk:  # until the end of the first JPEG
            chunk += r.read1(4096)
    assert chunk.startswith(b'--frame') and b'image/jpeg' in chunk and b'\xff\xd8' in chunk


def test_frame_cache_renders_once_per_period(server):
    src = server.source
    before = src.renders
    for _ in range(5):
        get(server, '/frame.jpg?mode=colour')
    assert src.renders - before == 1
