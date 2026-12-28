from __future__ import annotations

from dataclasses import dataclass

from ...core.units import deg2rad


@dataclass
class XArm5Config:
    """Connection and levelling parameters for a UFactory **xArm5**.

    The levelling geometry below (one usable wrist axle, J4 at index 3) is
    specific to the 5-axis chain. An xArm6/7 needs its own config class and
    levelling routine; driver.connect() refuses any arm whose SDK-reported
    axis count differs from `axes`.
    """
    host: str
    axes: int = 5
    """Joint count the SDK must report (XArmAPI.axis). The joint tuple is
    always 7 long regardless of model, so this is the only reliable check."""
    # NOTE: the xArm SDK speaks degrees and millimetres; the driver converts
    # to/from this package's SI convention at the boundary.

    # -- treatment-head levelling ---------------------------------------
    # Geometry. Unit directions; head_axis in the TOOL frame, level_axis and
    # j4_axis_n0 in the BASE frame.
    head_axis: tuple[float, float, float] = (0.0, 0.0, 1.0)
    """Direction the head points, in the tool frame. Default is the flange
    normal: xArm tool z points out of the flange (probe 2026-10-02: tool z
    read (-0.0075, -0.0005, -1.0) in base with the head hanging down)."""

    level_axis: tuple[float, float, float] = (0.0, 0.0, -1.0)
    """Where head_axis should point, in the ROBOT BASE frame. A tilted table
    is invisible to the robot's own pose readout, so to level against gravity
    on a leaned mount, enter the measured gravity direction here."""

    j4_axis_n0: tuple[float, float, float] = (0.0, 1.0, 0.0)
    """J4 hinge-pin direction in the base frame when J1 == 0. J2/J3/J4 are
    parallel and only J1 swings them, so the live pin is rotz(q1) @ this.
    SIGN UNVERIFIED on hardware: the capped first step in
    driver.level_treatment_head() aborts if it is wrong; flip to (0, -1, 0)."""

    # Guards. See universal_robots/config.py for the reasoning; same policy.
    level_tol_rad: float = deg2rad(0.2)
    """Below this correctable tilt the head counts as level."""

    level_max_tilt_rad: float = deg2rad(15.0)
    """Refuse to level at all if the head starts further off than this (total tilt)."""

    level_max_joint_delta_rad: float = deg2rad(20.0)
    """Refuse any single J4 step larger than this."""

    level_probe_rad: float = deg2rad(1.5)
    """Cap on the first J4 step: a wrong j4_axis_n0 sign tilts the head the
    wrong way by at most this much before the did-not-take check aborts."""

    level_max_iters: int = 3
    """A single-axle correction is exact, so iteration 2+ only mops up J4
    positioning error. More than this means something else is wrong."""

    level_max_residual_rad: float = deg2rad(1.0)
    """Tilt about the horizontal axis lying IN the arm plane. No xArm5 joint
    rotates about it, so it is reported, never corrected; above this limit
    the call raises after correcting what it can."""


# -- other models: NOT IMPLEMENTED ---------------------------------------
# Placeholders so the model split is visible at the config layer. Neither has
# a driver: XArmArm.connect() refuses any arm whose SDK axis count is not 5,
# and the xArm5 levelling (one usable wrist axle, J4 at index 3) does not
# transfer. An xArm6 wrist is roll-pitch-roll with a 76 mm offset, so its
# levelling is the UR-style 3x3 solve (universal_robots/driver.py), not a
# projection; an xArm7 adds a redundant joint on top of that.

@dataclass
class XArm6Config:
    """NOT IMPLEMENTED. Connection params only; no levelling geometry yet."""
    host: str
    axes: int = 6


@dataclass
class XArm7Config:
    """NOT IMPLEMENTED. Connection params only; no levelling geometry yet."""
    host: str
    axes: int = 7
