"""UFactory xArm adapter, built on the xArm Python SDK (XArmAPI).

Only this file knows the xArm SDK. Remember: the SDK uses DEGREES and
MILLIMETRES — convert with core.units at every boundary."""
from __future__ import annotations

import contextlib
import io
import time
import logging
from typing import Any

import numpy as np

from ...core.base import RobotArm
from ...core.exceptions import ArmConnectionError, BackendUnavailableError, MotionError
from ...core.transforms import normalize, rotation_between, rotvec_to_matrix, rotz
from ...core.types import JointState, MotionParams, Pose
from ...core.units import deg2rad, m2mm, mm2m, rad2deg
from ...utils.logging import get_logger
from .config import XArm5Config

logger = get_logger(__name__)

class XARMModes():
    POSITION_CONTROL                        = 0 # for default moves
    SERVO                                   = 1 # for servo moves
    JOINT_TEACH                             = 2
    
    JOINT_VEL_CONTROL                       = 4
    CARTESIAN_VEL_CONTROL                   = 5
    JOINT_ONLINE_TRAJECTORY_PLANNING        = 6
    CARTESIAN_ONLINE_TRAJECTORY_PLANNING    = 7

class XARMStates():
    MOTION     = 0
    PAUSE      = 3
    STOP       = 4
    DECEL_STOP = 6

# The SDK's "origin.print" logger defaults to INFO and emits state-change
# chatter (e.g. "[motion_enable], xArm is ready to move") on every call.
logging.getLogger("origin.print").setLevel(logging.WARNING)


def _load_sdk():
    try:
        from xarm.wrapper import XArmAPI  # type: ignore
    except ImportError as exc:  # pragma: no cover - depends on optional dep
        raise BackendUnavailableError(
            "UFactory support requires xarm-python-sdk. Install the `xarm` extra "
            "(`pip install -e '.[xarm]'` from the armctl checkout), or the SDK itself: "
            "pip install xarm-python-sdk"
        ) from exc
    return XArmAPI


class XArmArm(RobotArm):
    paces_servo_on_feedback = False  # servo_pose returns at once; stream_poses sleeps

    def __init__(self, config: XArm5Config) -> None:
        self.config = config
        self.native: Any = None  # XArmAPI instance after connect(); the SDK is untyped
        self._connected = False

    def connect(self) -> None:
        with contextlib.redirect_stdout(io.StringIO()): # swallow prints from vendor api
            XArmAPI = _load_sdk()
            self.native = XArmAPI(self.config.host)
        self.native.clean_error()
        self.native.motion_enable(True)
        self.native.set_mode(XARMModes.POSITION_CONTROL)
        self.native.set_state(XARMStates.MOTION)
        self.native.connect()
        axes = self.native.axis
        if axes != self.config.axes:
            self.native.disconnect()
            raise ArmConnectionError(
                f"arm at {self.config.host} reports {axes} axes (device_type "
                f"{self.native.device_type}); this backend and its levelling are "
                f"written for the {self.config.axes}-axis xArm5. Add a config/driver "
                "for the other model rather than forcing this one."
            )
        # Every call above returns 0 even on a faulted controller, which then
        # publishes all-zero joints and the matching FK pose (seen 2026-10-20:
        # Servo-1 "Joint Communication failure" after an e-stop). Refuse early.
        err = self.native.error_code
        if err:
            detail = ""
            try:
                _, servos = self.native.get_servo_debug_msg()
                faults = [f"{d['name']}: {d['title']}" for d in servos if d.get("status")]
                detail = "; ".join(faults)
            except Exception:  # pragma: no cover - diagnostic only
                pass
            self.native.disconnect()
            raise ArmConnectionError(
                f"xArm controller reports error code {err}"
                + (f" ({detail})" if detail else "")
                + ". Clear it on the controller (power-cycle via e-stop if a joint "
                "reports a communication failure) and reconnect."
            )
        self._connected = True
        logger.info("Connected to UFactory arm @%s", self.config.host)

    def disconnect(self) -> None:
        self._connected = False
        self._servo_active = False
        if self.native is not None:
            self.native.disconnect()
        logger.info("Disconnected from UFactory arm")

    @property
    def is_connected(self) -> bool:
        return self._connected

    # Raw controller codes the SDK treats as "fine, but a flag is set"
    # (UxbusState ERR_CODE=1, WAR_CODE=2, STATE_NOT_READY=9; xarm/x3/base.py
    # _check_code). clean_warn/clean_error return them raw; the others map them to 0.
    _FLAG_CODES = (1, 2, 9)

    def enable(self) -> None:
        """Re-arm after stop() or a clearable error: connect()'s arming sequence
        plus clean_warn, with every code checked. The GUI's Enable button calls
        this after STOP (benched on the xArm5 2026-10-20)."""
        n = self.native
        for call, fn in (("clean_warn()", n.clean_warn),
                         ("clean_error()", n.clean_error),
                         ("motion_enable(True)", lambda: n.motion_enable(True)),
                         ("set_mode(POSITION_CONTROL)",
                          lambda: n.set_mode(XARMModes.POSITION_CONTROL)),
                         ("set_state(MOTION)", lambda: n.set_state(XARMStates.MOTION))):
            code = fn()
            if code and code not in self._FLAG_CODES:
                raise MotionError(
                    f"xArm enable failed at {call}: SDK code {code} "
                    "(xarm/x3/code.py APIState; -1 = not connected, 3/8 = no reply).\n"
                    "Check the network link to the controller, then press Enable "
                    "again or reconnect."
                )
        _, state = n.get_state()
        err = n.error_code
        if err or state not in (0, 1, 2):
            raise MotionError(
                f"xArm still not ready after enable: state {state}, error code {err}.\n"
                "An error that clean_error() cannot clear is a hardware fault: fix it "
                "on the controller (e-stop power-cycle if a joint reports a "
                "communication failure) and reconnect."
            )

    def disable(self) -> None:
        self._check_code(self.native.motion_enable(False), "motion_enable(False)")

    def freedrive(self, on: bool) -> None:
        """Enter (``on``) or leave the controller's joint teach mode, in which
        the arm is gravity-compensated and pushed by hand. Joint and pose reads
        keep working meanwhile. Leaving restores position control, the same
        mode connect() and enable() set; stop() in teach mode holds the arm
        but leaves the mode, which enable() then clears."""
        mode = XARMModes.JOINT_TEACH if on else XARMModes.POSITION_CONTROL
        self._check_code(self.native.set_mode(mode), f"set_mode({mode})")
        self._check_code(self.native.set_state(XARMStates.MOTION), "set_state(MOTION)")
        self._await_mode(mode, f"{'enter' if on else 'leave'} teach mode")

    def _await_mode(self, mode: int, what: str, timeout: float = 2.0) -> None:
        """Block until the controller reports `mode` and a ready state.

        set_mode is acknowledged before it takes effect, and native.mode is
        the value the controller's report stream last pushed, which trails
        the command by 100-200 ms (benched 2026-10-24: 0.11-0.21 s to
        settle over six toggles). Wait for it rather than read it once."""
        deadline = time.monotonic() + timeout
        while True:
            _, state = self.native.get_state()
            if self.native.mode == mode and state in (0, 1, 2):
                return
            if time.monotonic() > deadline:
                break
            time.sleep(0.02)
        raise MotionError(
            f"xArm did not {what} within {timeout:g} s: mode "
            f"{self.native.mode}, state {state}, error code {self.native.error_code}."
        )

    def move_joints(self, target: JointState, params: MotionParams) -> None:
        code = self.native.set_servo_angle(
                angle=target.positions, is_radian=True,
                speed=params.velocity, mvacc=params.acceleration,
                radius=params.blend_radius, wait=True
            )
        self._check_code(code, "set_servo_angle")

    def move_pose(self, target: Pose, params: MotionParams) -> None:
        x = m2mm(target.x)
        y = m2mm(target.y)
        z = m2mm(target.z)
        rx = rad2deg(target.rx)
        ry = rad2deg(target.ry)
        rz = rad2deg(target.rz)
        aa_pose = [x,y,z,rx,ry,rz]

        code = self.native.set_position_aa(
                axis_angle_pose=aa_pose, speed=m2mm(params.velocity),
                mvacc=m2mm(params.acceleration),radius=m2mm(params.blend_radius),
                wait=True
            )
        self._check_code(code, "set_position_aa")

    def _check_code(self, code: int, call: str) -> None:
        """SDK motion calls return 0 on success; anything else means the move
        was refused or aborted (state/mode/error). Silent before 2026-10-20."""
        if code:
            raise MotionError(
                f"xArm {call} returned code {code} (state={self.native.state}, "
                f"mode={self.native.mode}, error={self.native.error_code}, "
                f"warn={self.native.warn_code})"
            )

    def begin_servo(self, *, period_s: float | None = None) -> None:
        """Enter servo mode (mode 1), then seed it by servoing to the current
        pose: a zero-length first step that also proves the controller accepts
        servo commands before any real setpoint is sent.

        period_s is ignored: set_servo_cartesian_aa takes no duration; the
        controller just tracks the newest setpoint as it arrives."""
        n = self.native
        try:
            self._check_code(n.set_mode(XARMModes.SERVO), "set_mode(SERVO)")
            self._check_code(n.set_state(XARMStates.MOTION), "set_state(MOTION)")
            self._await_mode(XARMModes.SERVO, "enter servo mode")
            self._servo_active = True
            self.servo_pose(self.get_pose())
        except BaseException:
            self.end_servo()
            raise

    def end_servo(self) -> None:
        """Stop (state 4), then back to position control + MOTION so move_*
        work again. Safe to call when not in servo mode."""
        n = self.native
        self._servo_active = False
        try:
            self._check_code(n.set_state(XARMStates.STOP), "set_state(STOP)")
        finally:
            try:
                self._check_code(n.set_mode(XARMModes.POSITION_CONTROL), "set_mode(POSITION_CONTROL)")
            finally:
                self._check_code(n.set_state(XARMStates.MOTION), "set_state(MOTION)")

    def servo_joints(self, target: JointState) -> None:
        self._require_servo("servo_joints")
        raise NotImplementedError("TODO: set_servo_angle_j (servo mode)")

    def servo_pose(self, target: Pose) -> None:
        self._require_servo("servo_pose")
        aa_pose = [m2mm(target.x), m2mm(target.y), m2mm(target.z),
                   rad2deg(target.rx), rad2deg(target.ry), rad2deg(target.rz)]
        self._check_code(self.native.set_servo_cartesian_aa(axis_angle_pose=aa_pose),
                         "set_servo_cartesian_aa")

    # -- treatment-head levelling ---------------------------------------
    # Joint indices into the SDK's 7-long joint vector (last two frozen at 0).
    _J4 = 3

    def level_treatment_head(self, params: MotionParams, verbose: bool = True) -> None:
        """Level the treatment head using J4 only.

        Assumes good faith: the head is already close to level. Anything
        further off than `level_max_tilt_rad` is refused rather than swung
        through.

        Near level an xArm5 has exactly one useful axle. J1 is vertical and
        the needed correction is horizontal; J5 spins the head about its own
        axis; J2/J3/J4 share one horizontal pin. So the 3-D correction `r`
        splits into a part along that pin, which one J4 move removes exactly
        (one axle, no small-angle sum), and a residual about the in-plane
        horizontal that no joint can touch. The residual is reported and, above
        `level_max_residual_rad`, raised AFTER correcting what can be corrected.

        Raises MotionError if the head starts too far off, if a step fails to
        reduce the correctable tilt (a wrong `j4_axis_n0` sign), or if the
        residual is over its limit.
        """
        cfg = self.config
        pose_start = self.get_pose()
        q_start = np.asarray(self.get_joint_state().positions, dtype=float)

        r, dq4, corr, resid = self._level_measurement()
        tilt = float(np.linalg.norm(r))
        if verbose:
            print(f"[level] start: tilt {rad2deg(tilt):.3f} deg = "
                  f"correctable {rad2deg(corr):.3f} + residual {rad2deg(resid):.3f} deg  "
                  f"(tol {rad2deg(cfg.level_tol_rad):.2f}, limit {rad2deg(cfg.level_max_tilt_rad):.1f}, "
                  f"residual limit {rad2deg(cfg.level_max_residual_rad):.2f} deg)")

        if tilt > cfg.level_max_tilt_rad:
            raise MotionError(
                f"head is {rad2deg(tilt):.2f} deg off level, beyond the "
                f"{rad2deg(cfg.level_max_tilt_rad):.2f} deg limit. Bring it closer to "
                "level by hand before calling, or raise level_max_tilt_rad if this "
                "pose really is safe to swing through."
            )

        # step=0 on the first pass: nothing was commanded, so only the
        # within-tolerance / residual branches can fire.
        done = self._level_step_done(step=0.0, prev_corr=corr, new_corr=corr, resid=resid)
        moves = 0
        while not done:
            if moves >= cfg.level_max_iters:
                raise MotionError(
                    f"levelling did not converge within {cfg.level_max_iters} moves; "
                    f"correctable tilt is {rad2deg(corr):.3f} deg against a "
                    f"{rad2deg(cfg.level_tol_rad):.3f} deg tolerance."
                )
            # Cap the first step so a wrong pin sign costs at most the probe.
            step = min(corr, cfg.level_probe_rad) if moves == 0 else corr
            dq = dq4 * (step / corr)
            if abs(dq) > cfg.level_max_joint_delta_rad:
                raise MotionError(
                    f"levelling needs a {rad2deg(abs(dq)):.2f} deg J4 step, beyond the "
                    f"{rad2deg(cfg.level_max_joint_delta_rad):.2f} deg limit."
                )

            q = np.asarray(self.get_joint_state().positions, dtype=float)
            q_target = q.copy()
            q_target[self._J4] += dq
            if verbose:
                print(f"[level] move {moves + 1}: J4 {rad2deg(dq):+.4f} deg "
                      f"(commanding {rad2deg(step):.3f} of {rad2deg(corr):.3f} deg)")
            self.move_joints(JointState.from_vec(tuple(q_target)), params)
            moves += 1

            prev_corr = corr
            r, dq4, corr, resid = self._level_measurement()
            if verbose:
                print(f"[level]   correctable {rad2deg(prev_corr):.3f} -> {rad2deg(corr):.3f} deg, "
                      f"residual {rad2deg(resid):.3f} deg")
            done = self._level_step_done(step=step, prev_corr=prev_corr, new_corr=corr, resid=resid)

        pose_end = self.get_pose()
        q_end = np.asarray(self.get_joint_state().positions, dtype=float)
        dp = np.array([pose_end.x - pose_start.x, pose_end.y - pose_start.y, pose_end.z - pose_start.z])
        dq_total = q_end - q_start
        if verbose:
            print(f"[level] done in {moves} move(s): correctable {rad2deg(corr):.3f} deg, "
                  f"residual {rad2deg(resid):.3f} deg (not correctable by any joint)")
            print(f"[level] J4 total {rad2deg(dq_total[self._J4]):+.3f} deg; "
                  f"TCP moved {1000 * np.linalg.norm(dp):.2f} mm "
                  f"(dx={1000 * dp[0]:+.2f}, dy={1000 * dp[1]:+.2f}, dz={1000 * dp[2]:+.2f} mm)")

        # Sanity check on the premise: a J4-only move leaves every other joint alone.
        others = np.delete(dq_total, self._J4)
        drift = float(np.max(np.abs(others))) if others.size else 0.0
        if drift > 1e-3:
            logger.warning("a joint other than J4 moved %.4f deg during levelling; "
                           "expected a J4-only move", rad2deg(drift))

    @staticmethod
    def _tool_matrix(pose: Pose) -> np.ndarray:
        """Tool orientation as a rotation matrix mapping tool -> base frame."""
        return rotvec_to_matrix((pose.rx, pose.ry, pose.rz))

    def _level_measurement(self) -> tuple[np.ndarray, float, float, float]:
        """One read of the arm -> (r, dq4, tilt_correctable, tilt_residual).

        r is the minimal rotation vector carrying the head axis onto
        level_axis (core/transforms.py::rotation_between); the rest is its
        split about the J4 pin (_split_correction)."""
        cfg = self.config
        a = self._tool_matrix(self.get_pose()) @ normalize(cfg.head_axis)
        r = rotation_between(a, normalize(cfg.level_axis))
        q = np.asarray(self.get_joint_state().positions, dtype=float)
        dq4, corr, resid = self._split_correction(r, q)
        return r, dq4, corr, resid

    def _split_correction(self, r: np.ndarray, q: np.ndarray) -> tuple[float, float, float]:
        """Split the needed rotation `r` about the J4 hinge pin.

        Returns (dq4, tilt_correctable, tilt_residual), all in radians:
        dq4 is the signed J4 delta that supplies the component of `r` along
        the pin, tilt_correctable is |dq4|, and tilt_residual is the length of
        what is left, a rotation about the in-plane horizontal that no xArm5
        joint can produce. The pin is config.j4_axis_n0 swung by J1
        (config.py docstring on j4_axis_n0)."""
        z4 = rotz(float(q[0])) @ normalize(self.config.j4_axis_n0)
        dq4 = float(r @ z4)
        residual_vec = r - dq4 * z4
        return dq4, abs(dq4), float(np.linalg.norm(residual_vec))

    def _level_step_done(self, step: float, prev_corr: float, new_corr: float,
                         resid: float) -> bool:
        """Decide what the latest measurement means, after a J4 move of
        `step` radians took the correctable tilt from prev_corr to new_corr.

        Returns True when the correctable tilt is within level_tol_rad, and
        at that point enforces level_max_residual_rad (option A: correct
        first, then refuse on an oversize residual). Returns False to keep
        iterating. Raises MotionError("... did not take ...") when the move
        bought less than a quarter of what it commanded: that is what a wrong
        j4_axis_n0 sign looks like, and it is checked only when NOT inside
        tolerance so slow final convergence is never mistaken for it."""
        cfg = self.config
        if new_corr <= cfg.level_tol_rad:
            if resid > cfg.level_max_residual_rad:
                raise MotionError(
                    f"correctable tilt is level but the residual tilt of "
                    f"{rad2deg(resid):.3f} deg (about the in-plane horizontal, which no "
                    f"xArm5 joint can rotate) exceeds the {rad2deg(cfg.level_max_residual_rad):.2f} "
                    "deg limit. Shim the head bracket, or set level_axis if the target is "
                    "deliberately non-vertical."
                )
            return True
        if (prev_corr - new_corr) < 0.25 * step:
            raise MotionError(
                f"levelling step did not take: commanded {rad2deg(step):.3f} deg of J4 "
                f"correction but correctable tilt moved only {rad2deg(prev_corr):.3f} -> "
                f"{rad2deg(new_corr):.3f} deg. A wrong j4_axis_n0 sign is the likely cause: "
                "flip it in XArm5Config and retry."
            )
        return False


    # get_* are request/reply RPCs; on a nonzero code the SDK returns its
    # cached last value instead (xarm/x3/base.py get_position_aa), so refuse it.
    def get_joint_state(self) -> JointState:
        code, j = self.native.get_servo_angle(is_radian=True)
        if code:
            raise ArmConnectionError(f"xArm get_servo_angle returned code {code}")
        return JointState.from_vec(j)

    def get_pose(self) -> Pose:
        code, pose = self.native.get_position_aa()
        if code:
            raise ArmConnectionError(f"xArm get_position_aa returned code {code}")
        return Pose(
            x=mm2m(pose[0]),y=mm2m(pose[1]),z=mm2m(pose[2]),
            rx=deg2rad(pose[3]),ry=deg2rad(pose[4]),rz=deg2rad(pose[5]),
        )

    def set_digital_output(self, index: int, value: bool) -> None:
        raise NotImplementedError("TODO: set_tgpio_digital / set_cgpio_digital")

    def get_digital_input(self, index: int) -> bool:
        raise NotImplementedError("TODO: get_tgpio_digital")

    def get_state_age(self) -> float | None:
        # The SDK exposes no state timestamp (only the private
        # _last_report_time of its push stream, which get_* do not use).
        # get_* are synchronous RPCs whose codes are checked above, so the
        # value is fresh as of the reply, but that is not a measured age.
        return None

    def stop(self) -> None:
        self._servo_active = False
        self.native.set_state(XARMStates.STOP)
        
