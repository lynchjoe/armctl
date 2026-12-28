from __future__ import annotations

from dataclasses import dataclass

from ...core.units import deg2rad


@dataclass
class URConfig:
    host: str
    frequency: float = 125.0   # RTDE control frequency (Hz); up to 500 on e-series
    heartbeat_hz: float = 10.0
    """Rate Python writes the watchdog register. Keep well above
    robot_watchdog_hz; connect() warns below 3x."""

    robot_watchdog_hz: float = 1.0
    """Mirror of ARMCTL_WATCHDOG_HZ in polyscope/armctl_lib.script (the controller
    stops the program after 1/this seconds without a heartbeat packet).
    Informational only: the script's constant is what the robot enforces.
    1 Hz (1 s trip) since a 0.30 s heartbeat stall nearly tripped 2 Hz."""

    fault_reset_timeout_s: float = 2.0

    state_timeout_s: float = 1.0
    """How long the RTDE reader may go without a fresh packet before the
    connection counts as lost. Also the ceiling on any blocking state read."""

    heartbeat_warn_gap_s: float = 0.5
    """Warn when this long passes between heartbeat writes. Half of
    1/robot_watchdog_hz so a starved heartbeat shows up in the log before the
    controller stops the program on it."""

    dashboard_port: int = 29999
    """UR Dashboard server port (dashboard.py)."""

    program_name: str = "armctl.urp"
    """Basename of the pendant program connect() expects to be loaded before it
    presses Play. Anything else is refused: load it on the pendant."""

    start_program_on_connect: bool = True
    """connect() presses Play via the Dashboard once RTDE and the heartbeat are
    live (guards: program_name, safety mode NORMAL/REDUCED, not PAUSED). With
    False, connect() only warns when the program is not PLAYING."""

    stop_program_on_disconnect: bool = True
    """disconnect() stops the pendant program via the Dashboard before the
    heartbeat stops, so a clean exit never trips the firmware watchdog
    (C207A0). With False, disconnect() leaves the program running and the
    watchdog protective-stops it ~0.5 s later."""

    # -- treatment-head levelling ---------------------------------------
    # Geometry. All three are unit directions; head_axis and flange_axis are
    # expressed in the TOOL frame, level_axis in the BASE frame.
    head_axis: tuple[float, float, float] = (0.0, 0.0, -1.0)
    """The head's acoustic axis in the tool frame. Absorbs a head that is
    bolted to the flange at an angle.

    Set to match flange_axis on the assumption the head points straight out of
    the flange. UNVERIFIED — confirm with examples/ur_level_head.py, which
    prints this axis in the base frame and the tilt it implies before moving
    anything. A tilt near 180 deg means this has the wrong sign."""

    level_axis: tuple[float, float, float] = (0.0, 0.0, -1.0)
    """Where head_axis should point in the base frame. Note this only means
    'level' if the robot base is mounted gravity-aligned."""

    flange_axis: tuple[float, float, float] = (0.0, 0.0, -1.0)
    """The J6 rotation axis in the tool frame — the flange normal, pointing out
    of the flange. Measured on hardware 2026-08-31 as (-0.001, +0.001, -1.000):
    the configured TCP carries a rotational offset that puts tool +z back
    towards the robot, so this is -z rather than the bare-flange +z."""

    # Wrist axis convention, measured on hardware 2026-08-31 over two runs.
    # Re-run examples/ur_calibrate_wrist_axes.py if the TCP or tool changes.
    wrist_axis_n0: tuple[float, float, float] = (0.0, -1.0, 0.0)
    """Direction of the J4 axis in the base frame when q1 = 0. J2/J3/J4 are
    rigidly parallel and only ever swung about vertical by J1, so the live J4
    axis is always Rz(q1) @ n0 — no link lengths involved.

    Measured as (+0.004, -1.000, +0.008) and (+0.004, -1.000, +0.006); the
    off-axis components are ~0.4 deg of probe noise against an axis that is
    horizontal by construction, so the ideal vector is used."""

    wrist_axis_5_sign: float = 1.0
    """Sign convention for J5. J5 is perpendicular to both its neighbours, so
    its direction comes from cross(z4, z6) — but that cross product equals
    sin(q5) * z5, so the driver already folds in sign(sin q5) from the live
    joint state. This constant is only the fixed +/-1 on top of that."""

    # Guards. Levelling is a 'good faith' operation: the head is assumed to be
    # close to level already, and anything outside these bounds is refused
    # rather than swung through in a confined space.
    level_tol_rad: float = deg2rad(0.2)
    """Below this residual tilt the head counts as level and the call no-ops."""

    level_max_tilt_rad: float = deg2rad(15.0)
    """Refuse to level at all if the head starts further off than this."""

    level_max_wrist_delta_rad: float = deg2rad(20.0)
    """Refuse any single joint step larger than this."""

    level_probe_rad: float = deg2rad(1.5)
    """The first iteration is capped to this. If an axis convention is wrong
    the head tilts the wrong way by at most this much before the residual
    check aborts."""

    level_max_iters: int = 4
    level_min_wrist_sin: float = 0.15
    """Minimum |cross(z4, z6)|, which works out to exactly |sin q5| — so this is
    a floor of ~8.6 deg on how close J5 may sit to 0 or 180 deg. Inside it the
    wrist is at its singularity, J5's direction is ill-conditioned, and
    levelling would demand huge wrist travel for a tiny tilt."""
