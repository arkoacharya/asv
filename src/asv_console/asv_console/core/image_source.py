"""Which image topic to show: the first candidate that actually delivers frames. ROS-free.

The camera's colour image reaches the console under different names depending on how the
camera was started:

    oak.launch.py (H.265, the boat mode) + a decoder   /oak/rgb/image_decoded
    oak.launch.py rgb:=raw                             /oak/rgb/image_raw

A fixed topic shows nothing in the other mode. A publisher is not proof of frames either: a
decoder started while the camera runs raw has a publisher on /oak/rgb/image_decoded and never
sends a frame (it has no H.265 to decode). So the picker subscribes to the best candidate that
has a publisher, and moves to the next one when the current one stays silent.

A candidate that went silent is not tried again until its publisher count rises (a decoder
or camera restarted): retrying it on a timer would black out a working picture every time. A
higher-ranked candidate whose publisher appears is tried at once (one short gap if it turns
out silent too).
"""
from typing import Dict, List, Optional


class SourcePicker:

    def __init__(self, candidates: List[str], silence_s: float = 4.0):
        seen = []
        for c in candidates:
            if c and c not in seen:
                seen.append(c)
        self.candidates = seen
        self.silence_s = float(silence_s)
        self.current: Optional[str] = None
        self.since = 0.0                          # when the current subscription started
        self.last_rx: Optional[float] = None      # newest frame on the current subscription
        self.failed: Dict[str, float] = {}        # topic -> when it was given up as silent
        self._pubs: Dict[str, int] = {}           # publisher counts at the previous update

    def received(self, now: float) -> None:
        self.last_rx = now

    def _switch(self, topic: Optional[str], now: float) -> None:
        if topic != self.current:
            self.current, self.since, self.last_rx = topic, now, None

    def update(self, now: float, publishers: Dict[str, int]) -> Optional[str]:
        """Call periodically with the image-publisher count of every candidate; returns the
        topic to be subscribed (None only with no candidates)."""
        for t in self.candidates:
            n = int(publishers.get(t, 0))
            if n > self._pubs.get(t, 0):          # a publisher (re)appeared: worth a new try
                self.failed.pop(t, None)
            self._pubs[t] = n
        if not self.candidates:
            return None
        live = [t for t in self.candidates if self._pubs[t] > 0]
        if self.current in live and self.current not in self.failed:
            quiet_since = self.last_rx if self.last_rx is not None else self.since
            if now - quiet_since > self.silence_s:
                self.failed[self.current] = now   # publishes nothing: give it up
        usable = [t for t in live if t not in self.failed]
        if usable:
            # the best one that has not gone silent; a higher-ranked source whose publisher
            # just appeared wins over the one showing now
            self._switch(usable[0], now)
        elif live:
            # every live candidate went silent: start over from the best one (nothing works
            # anyway, so cycling costs nothing and catches a source that recovered)
            self.failed.clear()
            self._switch(live[0], now)
        elif self.current is None:
            self._switch(self.candidates[0], now)   # nothing published yet: wait on the preferred one
        return self.current

    def status(self, now: float) -> str:
        """One line for the operator: what is shown, or why nothing is."""
        names = ' or '.join(self.candidates)
        if not self.candidates:
            return 'no image topic configured'
        live = [t for t in self.candidates if self._pubs.get(t, 0) > 0]
        if not live:
            return f'no image publisher on {names}: is the camera running?'
        if self.current and self.last_rx is not None and now - self.last_rx <= self.silence_s:
            return f'showing {self.current}'
        if self.current and self._pubs.get(self.current, 0) > 0:
            waited = now - (self.last_rx if self.last_rx is not None else self.since)
            hint = ''
            if self.current.endswith('image_decoded'):
                hint = ' (a decoder with no H.265 input: is the camera in raw mode?)'
            return f'{self.current} has a publisher but no frames for {waited:.0f} s{hint}'
        return f'waiting for {self.current}'
