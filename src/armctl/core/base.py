"""The contract every robot backend must satisfy. Callers and the control loop
depend only on this interface, never on a vendor SDK. This is what makes the
two robot families interchangeable."""
from __future__ import annotations

import itertools
import logging
import math
import time
from abc import ABC, abstractmethod
from typing import Any, Iterable

from .exceptions import ArmConnectionError, MotionError, SafetyError
from .transforms import rotvec_angle_between
from .types import JointState, MotionParams, Pose, ServoLimits

# stdlib logging, not utils.logging: core/ imports nothing outside itself.
logger = logging.getLogger(__name__)


class ServoGuard:
    """First-setpoint and per-step jump checks for streamed Poses, on
    translation and on relative rotation angle. Shared by stream_poses and
    run_loop."""

    def __init__(self, arm: "RobotArm", limits: ServoLimits, rate_hz: float) -> None:
        self._arm = arm
        self.max_first_step_m = limits.max_first_step_m
        self.max_step_m = limits.step_limit_m(rate_hz)
        self.max_first_step_rad = limits.max_first_step_rad
        self.max_step_rad = limits.step_limit_rad(rate_hz)
        self._prev: Pose | None = None

    def check(self, target: Pose) -> None:
        """Raise SafetyError if target jumps too far; otherwise remember it."""
        if self._prev is None:
            ref, lim_m, lim_rad, what = (self._arm.get_pose(), self.max_first_step_m,
                                         self.max_first_step_rad, "arm's current pose")
        else:
            ref, lim_m, lim_rad, what = (self._prev, self.max_step_m,
                                         self.max_step_rad, "previous setpoint")
        d = math.dist((ref.x, ref.y, ref.z), (target.x, target.y, target.z))
        if d > lim_m:
            raise SafetyError(
                f"setpoint is {d * 1e3:.2f} mm from the {what}, over the "
                f"{lim_m * 1e3:.2f} mm limit (ServoLimits); not sent."
            )
        a = rotvec_angle_between((ref.rx, ref.ry, ref.rz), (target.rx, target.ry, target.rz))
        if a > lim_rad:
            raise SafetyError(
                f"setpoint is rotated {math.degrees(a):.2f} deg from the {what}, over the "
                f"{math.degrees(lim_rad):.2f} deg limit (ServoLimits); not sent."
            )
        self._prev = target


class RobotArm(ABC):
    """Abstract base for all arms.

    Backends may also expose a `.native` attribute giving direct access to the
    underlying vendor handle, as an escape hatch for vendor-specific features
    this interface does not cover.
    """

    # -- lifecycle -------------------------------------------------------
    @abstractmethod
    def connect(self) -> None: ...

    @abstractmethod
    def disconnect(self) -> None: ...

    @property
    @abstractmethod
    def is_connected(self) -> bool: ...

    @abstractmethod
    def enable(self) -> None:
        """Power on / release brakes / clear minor errors as the vendor needs."""

    @abstractmethod
    def disable(self) -> None: ...

    # -- discrete motion -------------------------------------------------
    @abstractmethod
    def move_joints(self, target: JointState, params: MotionParams) -> None: ...

    @abstractmethod
    def move_pose(self, target: Pose, params: MotionParams) -> None: ...

    # -- streamed real-time setpoints (servo mode) -----------------------
    # Backends set _servo_active True once the controller is in servo mode,
    # and False in end_servo() and stop(). servo_* call _require_servo().
    _servo_active: bool = False
    # True if servo_pose() itself blocks until the controller's next state
    # packet (UR: RTDE wait_fresh), so that wait is the stream's pacing.
    # stream_poses then adds no sleep of its own; a second clock slid against
    # the packet clock and dropped 7-8% of UR cycles.
    paces_servo_on_feedback: bool = False
    # Interval between those state packets (s); run_loop's pacing rule uses
    # it. None = unknown (run_loop then treats every rate as the packet rate).
    feedback_period_s: float | None = None

    @property
    def servo_active(self) -> bool:
        return self._servo_active

    @abstractmethod
    def begin_servo(self, *, period_s: float | None = None) -> None:
        """Enter streaming servo mode, seeding the setpoint with the current
        pose so the first servo cycle is a no-op. After this, servo_pose /
        servo_joints only write setpoints.

        period_s: expected interval between servo_* calls (1/rate_hz); None =
        backend default. Backends whose servo command has a duration use it."""

    @abstractmethod
    def end_servo(self) -> None:
        """Leave servo mode with a controlled stop, back to the mode move_*
        need. Must be safe to call when servo mode is not active."""

    def _require_servo(self, call: str) -> None:
        if not self._servo_active:
            raise MotionError(f"{call}() needs servo mode; call begin_servo() first.")

    @abstractmethod
    def servo_joints(self, target: JointState) -> None:
        """Write one streamed joint setpoint. Requires begin_servo(); raises
        MotionError otherwise. Real-time fidelity differs by vendor."""

    @abstractmethod
    def servo_pose(self, target: Pose) -> None:
        """Write one streamed Cartesian setpoint. Requires begin_servo();
        raises MotionError otherwise."""

    def stream_poses(self, poses: Iterable[Any], rate_hz: float = 125,
                     limits: ServoLimits | None = None) -> None:
        """Stream poses at rate_hz inside begin_servo()/end_servo(). Each item
        goes through Pose.coerce (Pose, .x...rz attributes, or 6 numbers).

        The first pose is checked against get_pose() before servo mode is
        entered, and each later pose against the one before it (ServoLimits);
        a violation raises SafetyError.

        Pacing: if paces_servo_on_feedback, servo_pose's own wait is the
        clock; otherwise sleep to an absolute schedule t0 + i*dt (reset, not
        caught up in a burst, when behind)."""
        dt = 1.0 / rate_hz
        guard = ServoGuard(self, limits or ServoLimits(), rate_hz)
        it = map(Pose.coerce, poses)
        first = next(it, None)
        if first is not None:
            guard.check(first)
        self.begin_servo(period_s=dt)
        try:
            if first is not None:
                paced = self.paces_servo_on_feedback
                next_t = time.perf_counter()
                for i, target in enumerate(itertools.chain([first], it)):
                    if i:
                        guard.check(target)
                    self.servo_pose(target)
                    if paced:
                        continue
                    next_t += dt
                    now = time.perf_counter()
                    if next_t > now:
                        time.sleep(next_t - now)
                    else:
                        next_t = now
            self.settle()
        finally:
            self.end_servo()

    def settle(self, timeout: float = 2.0, threshold: float = 0.001) -> None:
        """Wait for every joint speed to stay under threshold (rad/s) for a
        few reads. Raises MotionError on timeout; returns at once if the
        backend reports no velocities."""
        t0 = time.perf_counter()
        quiet = 0
        while time.perf_counter() < t0 + timeout:
            velocities = self.get_joint_state().velocities
            if velocities is None:
                logger.info("%s reports no joint velocities; not waiting for the arm to settle",
                            type(self).__name__)
                return
            if all(abs(jv) < threshold for jv in velocities):
                quiet += 1
                if quiet > 3:
                    return
            else:
                quiet = 0
            time.sleep(0.005)
        raise MotionError(f"arm did not settle (all joints < {threshold} rad/s) within {timeout} s")

    _settle = settle  # old private name

    @abstractmethod
    def level_treatment_head(self, params: MotionParams) -> None:
        """Bring the treatment head level, assuming it is already close. Each
        backend chooses the joints it moves; see the driver for what it will
        and will not displace."""

    # -- state -----------------------------------------------------------
    @abstractmethod
    def get_joint_state(self) -> JointState: ...

    @abstractmethod
    def get_pose(self) -> Pose: ...

    def get_state_age(self) -> float | None:
        """Seconds since the controller produced the state that get_pose() /
        get_joint_state() return, or None if the backend cannot tell."""
        return None

    # -- digital IO ------------------------------------------------------
    @abstractmethod
    def set_digital_output(self, index: int, value: bool) -> None: ...

    @abstractmethod
    def get_digital_input(self, index: int) -> bool: ...

    # -- safety ----------------------------------------------------------
    @abstractmethod
    def stop(self) -> None:
        """Bring the robot to a controlled stop. Must be safe to call anytime.
        Ends servo mode (backends clear _servo_active)."""

    # -- context manager: connect on enter, stop + disconnect on exit ----
    def __enter__(self) -> "RobotArm":
        self.connect()
        return self

    def __exit__(self, exc_type: object, exc: object, tb: object) -> None:
        """stop() then disconnect(). With an exception already propagating, an
        ArmConnectionError from either is logged and suppressed so the original
        exception surfaces; on a clean exit it is raised, since the arm may
        not have been stopped."""
        unwinding = exc_type is not None
        try:
            try:
                self.stop()
            finally:
                self.disconnect()
        except ArmConnectionError:
            if not unwinding:
                raise
            logger.exception("%s teardown failed while handling %r", type(self).__name__, exc)
