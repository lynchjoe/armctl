"""A thread-safe single-slot buffer holding only the most recent value. This is
how a slow/variable producer (data + processing) is decoupled from a steady
control loop: the loop always reads the freshest value and never backs up."""
from __future__ import annotations

import threading
import time
from typing import Generic, TypeVar

from .sources import Sample

T = TypeVar("T")


class LatestValue(Generic[T]):
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._sample: Sample | None = None

    def set(self, data: T) -> None:
        with self._lock:
            self._sample = Sample(data=data, timestamp=time.perf_counter())

    def get(self) -> Sample | None:
        with self._lock:
            return self._sample

    def age(self) -> float | None:
        """Seconds since the held value was written, or None if empty."""
        with self._lock:
            if self._sample is None:
                return None
            return time.perf_counter() - self._sample.timestamp
