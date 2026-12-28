"""Convenience lifecycle helper for scripts that prefer an explicit block over
calling run_loop directly. Guarantees every device is stopped and the arm is
stopped on exit, even on error."""
from __future__ import annotations

from contextlib import contextmanager
from typing import Generator

from ..core.base import RobotArm
from ..utils.logging import get_logger
from .sources import DataSink, DataSource

logger = get_logger(__name__)


@contextmanager
def experiment(arm: RobotArm, *devices: DataSource | DataSink) -> Generator[RobotArm, None, None]:
    """Start every device on entry; stop the arm and every device on exit.

    Devices may be sources, sinks, or both — anything with start()/stop().
    """
    for dev in devices:
        dev.start()
    try:
        yield arm
    finally:
        try:
            arm.stop()
        finally:
            for dev in devices:
                try:
                    dev.stop()
                except Exception:
                    logger.exception("error stopping device %r", dev)
