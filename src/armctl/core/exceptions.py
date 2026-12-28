"""Exception hierarchy. Backends wrap vendor errors in these so callers can
write one `except ArmError` regardless of which robot is connected."""


class ArmError(Exception):
    """Base class for every error raised by this package."""


class ArmConnectionError(ArmError):
    """Could not establish or maintain a connection to the robot."""


class MotionError(ArmError):
    """A motion command failed or was rejected by the controller."""


class SafetyError(ArmError):
    """A safety condition was violated (e.g. stale data in a control loop)."""


class ConfigurationError(ArmError):
    """Invalid or missing configuration (bad robot name, missing host, ...)."""


class BackendUnavailableError(ArmError):
    """The vendor SDK for a backend is not installed. The message tells the
    user which optional extra to install."""
