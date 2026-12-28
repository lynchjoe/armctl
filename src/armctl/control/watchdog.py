"""Staleness watchdog. If fresh data stops arriving, the loop must fail SAFE
(stop the robot) rather than act on stale data or freeze."""
from __future__ import annotations

from ..core.exceptions import SafetyError


class Watchdog:
    def __init__(self, max_staleness_s: float) -> None:
        self.max_staleness_s = max_staleness_s

    def is_stale(self, age_s: float | None) -> bool:
        """True if there is no data, or the newest data is too old."""
        return age_s is None or age_s > self.max_staleness_s


def check_timestamp_age(age_s: float) -> None:
    """Raise SafetyError on an age no perf_counter() stamp can produce. A
    time.time() stamp gives about -1.7e9 s, which is_stale would read as fresh."""
    if age_s < -0.01 or age_s > 1e6:
        raise SafetyError(
            f"source timestamp must be time.perf_counter() (sample age {age_s:.3g} s)"
        )
