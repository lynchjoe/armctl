"""The seam between the control loop and ANY external device, in both
directions. A device that produces data (e.g. an imaging instrument) satisfies
DataSource; a device that accepts commands (e.g. a steerable array) satisfies
DataSink; one object may implement both. Neither side needs to know anything
about robots."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Protocol, runtime_checkable


@dataclass
class Sample:
    """A unit of data from a source, tagged with the time it was acquired
    (time.perf_counter seconds) so the loop can detect staleness."""
    data: Any
    timestamp: float


@runtime_checkable
class DataSource(Protocol):
    """Minimal contract a data-producing device must satisfy."""

    def start(self) -> None: ...
    def stop(self) -> None: ...
    def latest(self) -> Sample | None:
        """Return the most recent Sample, or None if none has arrived yet.
        Must be non-blocking and safe to call from the control thread."""


@runtime_checkable
class DataSink(Protocol):
    """Minimal contract a command-accepting device must satisfy.

    Optional, not part of the Protocol: `abort()`, called by run_loop when a
    tick overruns max_tick_s. It may run on a watcher thread while the loop
    thread is stuck inside send(), so it must be thread-safe and non-blocking."""

    def start(self) -> None: ...
    def stop(self) -> None: ...
    def send(self, data: Any) -> None:
        """Deliver one command/update to the device. Called from the control
        thread once per tick at most, so it should return quickly; queue or
        hand off internally if delivery is slow."""
