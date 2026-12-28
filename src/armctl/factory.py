"""Backend selection. Callers pick a robot by name and never import a backend
module directly. Backends are imported lazily inside each builder so an
uninstalled vendor SDK does not break import of this package."""
from __future__ import annotations

from typing import Any, Callable

from .core.base import RobotArm
from .core.exceptions import ConfigurationError


def _build_ur(**kwargs: Any) -> RobotArm:
    from .backends.universal_robots import URArm
    from .backends.universal_robots.config import URConfig
    return URArm(URConfig(**kwargs))


def _build_xarm(**kwargs: Any) -> RobotArm:
    from .backends.ufactory import XArmArm
    from .backends.ufactory.config import XArm5Config
    return XArmArm(XArm5Config(**kwargs))


_REGISTRY: dict[str, Callable[..., RobotArm]] = {
    "ur": _build_ur,
    "universal_robots": _build_ur,
    "xarm": _build_xarm,
    "ufactory": _build_xarm,
}


def available_backends() -> list[str]:
    return sorted(_REGISTRY)


def connect_arm(robot: str, **kwargs: Any) -> RobotArm:
    """Return an (unconnected) RobotArm for the named robot.

    Use it as a context manager to connect/disconnect automatically:

        with connect_arm("ur", host="192.168.1.1") as arm:
            ...
    """
    try:
        builder = _REGISTRY[robot.lower()]
    except KeyError:
        raise ConfigurationError(
            f"Unknown robot {robot!r}. Available: {available_backends()}"
        ) from None
    return builder(**kwargs)
