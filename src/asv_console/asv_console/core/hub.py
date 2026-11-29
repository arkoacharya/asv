"""Event hub: fan-out of console events to browsers over Server-Sent Events.

ROS-free, standard library. Two kinds of event:

  latest   state-like frames (state, map, series, nodes, ...): each client keeps only the
           newest frame of each kind. A slow Wi-Fi link skips frames; it never queues stale
           ones, and the boat never waits for a browser.
  ring     log-like events (log, audit): kept in a ring, replayed to a client that connects,
           queued per client up to a bound; a client that falls that far behind is cut off
           and its EventSource reconnects with a fresh replay.

Every client also gets a `ping` each second, so the page can tell a dead link from a quiet
boat within ~2 s.
"""
import json
import math
import threading
import time
from collections import OrderedDict, deque
from typing import Any, Dict, List, Optional

RING_KINDS = ('log', 'audit')


def _clean(v: Any) -> Any:
    if isinstance(v, float):
        return v if math.isfinite(v) else None
    if isinstance(v, dict):
        return {k: _clean(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_clean(x) for x in v]
    return v


def encode(kind: str, payload: Any) -> bytes:
    try:
        data = json.dumps(payload, separators=(',', ':'), allow_nan=False, default=str)
    except ValueError:              # a NaN slipped through a producer: blank it, never fail the frame
        data = json.dumps(_clean(payload), separators=(',', ':'), allow_nan=False, default=str)
    return f'event: {kind}\ndata: {data}\n\n'.encode('utf-8')


class Client:

    def __init__(self, cid: str, max_ring: int = 400):
        self.id = cid
        self.latest: 'OrderedDict[str, bytes]' = OrderedDict()
        self.ring: deque = deque()
        self.max_ring = max_ring
        self.cond = threading.Condition()
        self.closed = False
        self.overflowed = False
        self.connected_at = time.time()
        self.sent = 0

    def offer_latest(self, kind: str, frame: bytes) -> None:
        with self.cond:
            self.latest.pop(kind, None)
            self.latest[kind] = frame
            self.cond.notify()

    def offer_ring(self, frame: bytes) -> None:
        with self.cond:
            if len(self.ring) >= self.max_ring:
                self.overflowed = True
                self.closed = True
            else:
                self.ring.append(frame)
            self.cond.notify()

    def take(self, timeout: float) -> List[bytes]:
        """Frames to send now (ring first, in order, then the newest of each latest kind)."""
        with self.cond:
            if not self.ring and not self.latest and not self.closed:
                self.cond.wait(timeout)
            out = list(self.ring)
            self.ring.clear()
            out += list(self.latest.values())
            self.latest.clear()
            return out

    def close(self) -> None:
        with self.cond:
            self.closed = True
            self.cond.notify()


class Hub:

    def __init__(self, ring_capacity: int = 1500):
        self._lock = threading.Lock()
        self._clients: Dict[str, Client] = {}
        self._rings: Dict[str, deque] = {k: deque(maxlen=ring_capacity) for k in RING_KINDS}
        self._latest: Dict[str, bytes] = {}

    def connect(self, cid: str) -> Client:
        c = Client(cid)
        with self._lock:
            old = self._clients.pop(cid, None)
            self._clients[cid] = c
            replay = []
            for k in RING_KINDS:
                items = list(self._rings[k])[-300:]
                if items:
                    replay.append(encode(k, {'items': items, 'replay': True}))
            latest = dict(self._latest)
        if old:
            old.close()
        for frame in replay:
            c.ring.append(frame)
        for kind, frame in latest.items():
            c.latest[kind] = frame
        return c

    def disconnect(self, c: Client) -> None:
        with self._lock:
            if self._clients.get(c.id) is c:
                del self._clients[c.id]
        c.close()

    def publish(self, kind: str, payload: Any, retain: bool = True) -> None:
        """A latest-wins frame for every client (and remembered for the next one)."""
        frame = encode(kind, payload)
        with self._lock:
            if retain:
                self._latest[kind] = frame
            clients = list(self._clients.values())
        for c in clients:
            c.offer_latest(kind, frame)

    def send_to(self, cid: str, kind: str, payload: Any) -> None:
        with self._lock:
            c = self._clients.get(cid)
        if c:
            c.offer_latest(kind, encode(kind, payload))

    def send_ring_to(self, cid: str, kind: str, payload: Any) -> None:
        """An in-order event for one client (incremental data such as plot points)."""
        with self._lock:
            c = self._clients.get(cid)
        if c:
            c.offer_ring(encode(kind, payload))

    def append(self, kind: str, item: Dict[str, Any]) -> None:
        """A ring event (log line, audit record) for every client, in order."""
        with self._lock:
            self._rings[kind].append(item)
            clients = list(self._clients.values())
        frame = encode(kind, {'items': [item]})
        for c in clients:
            c.offer_ring(frame)

    def clients(self) -> List[Dict[str, Any]]:
        with self._lock:
            return [{'id': c.id, 'since': c.connected_at, 'sent': c.sent} for c in self._clients.values()]

    def client_ids(self) -> List[str]:
        with self._lock:
            return list(self._clients)
