"""StreamCache: latest sample of one input stream, age-checked on every read.

Same rules as include/asv_common/stream_cache.hpp: latest wins by stamp (older stamps are
rejected and counted), fresh(now) returns None when the sample is too old or too far in the
future. Stamps and `now` are integer nanoseconds of the same clock.
"""
import threading
from dataclasses import dataclass
from typing import Any, Generic, Optional, TypeVar

T = TypeVar('T')


@dataclass
class Sample(Generic[T]):
    value: T
    stamp_ns: int


@dataclass
class Stats:
    accepted: int = 0
    out_of_order: int = 0
    stale_reads: int = 0


class StreamCache(Generic[T]):

    def __init__(self, max_age_ns: int, max_future_ns: int = 50_000_000):
        if max_age_ns <= 0 or max_future_ns < 0:
            raise ValueError('StreamCache: max_age_ns must be > 0, max_future_ns >= 0')
        self.max_age_ns = max_age_ns
        self.max_future_ns = max_future_ns
        self._lock = threading.Lock()
        self._sample: Optional[Sample] = None
        self._stats = Stats()

    def put(self, value: Any, stamp_ns: int) -> bool:
        with self._lock:
            if self._sample is not None and stamp_ns < self._sample.stamp_ns:
                self._stats.out_of_order += 1
                return False
            self._sample = Sample(value, stamp_ns)
            self._stats.accepted += 1
            return True

    def latest(self) -> Optional[Sample]:
        with self._lock:
            return self._sample

    def fresh(self, now_ns: int) -> Optional[Any]:
        with self._lock:
            if self._sample is None:
                return None
            age = now_ns - self._sample.stamp_ns
            if age > self.max_age_ns or age < -self.max_future_ns:
                self._stats.stale_reads += 1
                return None
            return self._sample.value

    def age_ns(self, now_ns: int) -> Optional[int]:
        with self._lock:
            return None if self._sample is None else now_ns - self._sample.stamp_ns

    def stats(self) -> Stats:
        with self._lock:
            return Stats(**vars(self._stats))

    def clear(self) -> None:
        with self._lock:
            self._sample = None
