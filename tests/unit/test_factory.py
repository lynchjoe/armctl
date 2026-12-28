import pytest

from armctl import available_backends, connect_arm
from armctl.core.exceptions import ConfigurationError


def test_known_backends_registered():
    for name in ("ur", "xarm", "universal_robots", "ufactory"):
        assert name in available_backends()


def test_unknown_backend_raises():
    with pytest.raises(ConfigurationError):
        connect_arm("does_not_exist", host="x")
