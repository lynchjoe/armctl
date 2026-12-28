"""UR backend over a custom RTDE-register protocol.

The robot side is polyscope/armctl_lib.script; its header holds the register map
and the command handshake. In short: Python writes target + params + cmd_mode,
then bumps cmd_seq; the robot echoes the seq as ack_seq when it starts and as
done_seq (after writing the outcome) when it finishes. Writing cmd_mode = IDLE
halts a running command within one controller cycle.
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any, Callable, Iterable

import numpy as np

from ...core.base import RobotArm
from ...core.exceptions import (
    ArmConnectionError,
    ArmError,
    BackendUnavailableError,
    MotionError,
    SafetyError,
)
from ...core.transforms import (
    angle_between,
    normalize,
    rotation_between,
    rotvec_to_matrix,
    rotz,
)
from ...core.types import JointState, MotionParams, Pose, ServoLimits
from ...core.units import rad2deg
from ...utils.logging import get_logger
from .config import URConfig
from .dashboard import Dashboard

if TYPE_CHECKING:
    from rtde import serialize as rtde_serialize

logger = get_logger(__name__)


class URRobotState:
    """output_int_register_0: outcome of the last command (armctl_lib.script)."""
    IDLE     = 0
    RUNNING  = 1
    DONE     = 2
    STOPPED  = 3   # interrupted: cmd_mode or cmd_seq changed mid-command
    REJECTED = 4   # not started: a fault is latched, or the mode was unknown


class URRobotFault:
    """output_int_register_1: latched until reset_faults()."""
    NO_FAULT    = 0
    BAD_COMMAND = 2


class URMoveModes:
    """input_int_register_1. Only these are implemented in armctl_lib.script."""
    IDLE   = 0
    MOVEL  = 1
    MOVEJ  = 3
    SERVOJ = 6


class URRuntimeState:
    """RTDE runtime_state (program state)."""
    STOPPING = 0
    STOPPED  = 1
    PLAYING  = 2
    PAUSING  = 3
    PAUSED   = 4
    RESUMING = 5


class URRobotMode:
    RUNNING = 7


class URSafetyMode:
    NORMAL  = 1
    REDUCED = 2
    PROTECTIVE_STOP = 3
    RECOVERY = 4
    SAFEGUARD_STOP = 5
    SYSTEM_EMERGENCY_STOP = 6
    ROBOT_EMERGENCY_STOP = 7
    VIOLATION = 8
    FAULT = 9


# REDUCED is a configured slow zone, not a stop; the arm still obeys commands.
_SAFETY_OK = (URSafetyMode.NORMAL, URSafetyMode.REDUCED)
_SEQ_MAX = 2**31 - 1                     # INT32 register

# Default _wait_for_done timeout = estimate / slider * scale + margin, floored.
MOVE_TIMEOUT_SCALE = 1.5
MOVE_TIMEOUT_MARGIN_S = 1.0
MOVE_TIMEOUT_FLOOR_S = 3.0
MIN_SPEED_FRACTION = 0.05     # clamp so a slider near 0 can't make the timeout explode
DEFAULT_SERVO_PERIOD_S = 1.0 / 125.0

# Post-move settle: DONE is written when movel/movej returns
# (polyscope/armctl_lib.script), before the arm stops; at slider 100% get_pose()
# read then was 0.3 mm short. Wait for N consecutive fresh packets with every
# |actual_qd| under the threshold (RobotArm.settle's threshold, core/base.py).
SETTLE_QD_RAD_S = 1e-3
SETTLE_PACKETS = 4            # 4 x 8 ms at 125 Hz
SETTLE_TIMEOUT_S = 2.0        # then warn and return


@dataclass
class URServoParams:
    """Tuning parameters for streamed servo moves (CB3 servoj ranges)."""
    lookahead_time: float = 0.1   # seconds (0.03–0.2): trajectory smoothing window
    gain: int = 300               # proportional gain (100–2000): setpoint tracking stiffness

    def validate(self) -> None:
        # Out-of-range values are a runtime error in servoj, which stops the program.
        if not 0.03 <= self.lookahead_time <= 0.2:
            raise ValueError(f"lookahead_time {self.lookahead_time} outside [0.03, 0.2] s")
        if not 100 <= self.gain <= 2000:
            raise ValueError(f"gain {self.gain} outside [100, 2000]")


CONFIG = Path(__file__).parent / "recipes.xml"


class URTimeoutError(MotionError):
    """The robot did not report the expected handshake in time."""


def trapezoid_time(distance: float, v: float, a: float) -> float:
    """Duration of a rest-to-rest move under a trapezoidal (or triangular)
    velocity profile."""
    if distance <= 0.0:
        return 0.0
    if v <= 0.0 or a <= 0.0:
        raise ValueError(f"velocity and acceleration must be positive (got v={v}, a={a})")
    if distance >= v * v / a:                   # reaches cruise speed
        return distance / v + v / a
    return 2.0 * math.sqrt(distance / a)


def _rotation_angle(r1, r2) -> float:
    R = rotvec_to_matrix(tuple(r1)).T @ rotvec_to_matrix(tuple(r2))
    return float(np.arccos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)))


def move_timeout(estimate_s: float, speed_fraction: float = 1.0) -> float:
    """The pendant slider stretches every move by 1/fraction; the trapezoid
    estimate assumes 100%."""
    t = estimate_s / max(speed_fraction, MIN_SPEED_FRACTION)
    return max(t * MOVE_TIMEOUT_SCALE + MOVE_TIMEOUT_MARGIN_S, MOVE_TIMEOUT_FLOOR_S)


class _StateBuffer:
    """Single-slot buffer holding the newest RTDE state packet.

    The reader thread is the only producer; every other thread reads here
    instead of touching the socket. This mirrors what RTDE.receive() already
    does on its own — it discards buffered packets and returns only the newest
    — so callers that used to poll receive() see the same values they always
    did, minus the competition for them.
    """

    def __init__(self) -> None:
        self._cv = threading.Condition()
        self._state = None
        self._stamp = 0.0
        self._seq = 0
        self._error: BaseException | None = None
        self._closed = False

    # -- producer -------------------------------------------------------
    def publish(self, state) -> None:
        with self._cv:
            self._state = state
            self._stamp = time.perf_counter()
            self._seq += 1
            self._cv.notify_all()

    def fail(self, exc: BaseException) -> None:
        """Record the reader's terminal error, so consumers raise it instead of
        blocking forever on a stream that has stopped."""
        with self._cv:
            self._error = exc
            self._cv.notify_all()

    def close(self) -> None:
        with self._cv:
            self._closed = True
            self._cv.notify_all()

    # -- consumers ------------------------------------------------------
    def latest(self):
        """Newest packet without blocking; None only before the first arrives."""
        with self._cv:
            self._check()
            return self._state

    def age(self) -> float | None:
        """Seconds since the newest packet landed, or None if none has."""
        with self._cv:
            return None if self._state is None else time.perf_counter() - self._stamp

    def wait_fresh(self, timeout: float = 1.0):
        """Block until a packet newer than the one on hand arrives, then return
        it.

        This is what paces streamed setpoints off the robot's own RTDE clock
        rather than off time.sleep()'s scheduler jitter. servoj interpolates
        against an expected cadence, so jitter in setpoint arrival turns into
        velocity ripple — worth preserving even now that the reader, not the
        caller, is what drains the socket.
        """
        with self._cv:
            self._check()
            seq = self._seq
            if not self._cv.wait_for(
                lambda: self._seq != seq or self._error is not None or self._closed,
                timeout,
            ):
                raise ArmConnectionError(
                    f"no RTDE packet within {timeout}s; the robot stopped streaming"
                )
            self._check()
            return self._state

    def _check(self) -> None:
        if self._error is not None:
            raise ArmConnectionError("RTDE reader stopped") from self._error
        if self._closed:
            raise ArmConnectionError("RTDE reader has shut down")


def _load_sdk():
    try:
        from rtde import rtde
        from rtde import rtde_config
        from rtde import serialize as rtde_serialize
    except ImportError as exc:  # pragma: no cover - depends on optional dep
        raise BackendUnavailableError(
            "Universal Robots support requires UR's RTDE Python Client Library "
            "(module `rtde`; not on PyPI, and not `ur_rtde`). Install the `ur` extra "
            "(`pip install -e '.[ur]'` from the armctl checkout), or the client itself: "
            "pip install git+https://github.com/UniversalRobots/RTDE_Python_Client_Library.git"
        ) from exc
    return rtde, rtde_config, rtde_serialize


class URArm(RobotArm):
    paces_servo_on_feedback = True  # servo_pose blocks on wait_fresh (one RTDE packet)

    def __init__(self, config: URConfig) -> None:
        self.config = config # this is what's passed by the user
        self.feedback_period_s = 1.0 / config.frequency  # RTDE packet interval
        self.native = None  # will hold the rtde handles after connect()
        self._connected = False
        self._con: Any = None
        self._rtde_exc_cls: type[BaseException] = OSError  # replaced on connect()

        # Reads and writes take separate locks. The RTDE client's read path
        # (__recv / __recv_to_buffer) touches the socket and its own __buf; the
        # write path (__sendall) touches only the socket, and TCP is full
        # duplex. One shared lock would park every servo write behind the
        # reader's blocking select().
        self._write_lock = threading.Lock()

        self._states = _StateBuffer()
        self._reader_stop = threading.Event()
        self._reader_thread: threading.Thread | None = None

        self._heartbeat_stop = threading.Event()
        self._heartbeat_thread: threading.Thread | None = None

        self._recipe_list: list = []
        self._target_recipes: list = []
        self._seq = 0                        # last cmd_seq written
        self._servo_seq: int | None = None   # seq of the active servo command
        # servo_params for the begin_servo() called by the base stream_poses,
        # which passes only period_s.
        self._servo_params_default: URServoParams | None = None
        self._play_sent = False   # connect(): whether teardown must stop the program

    def connect(self) -> None:
        rtde, rtde_config, _ = _load_sdk()
        self._rtde_exc_cls = rtde.RTDEException  # covers RTDETimeoutException too
        self._con = rtde.RTDE(hostname=self.config.host, port=30004)
        self._con.connect()
        try:
            self._setup_recipes(rtde_config.ConfigFile(str(CONFIG)))
        except BaseException:
            self._con.disconnect()
            raise

        # _connected must flip before _reset_registers(), since that goes
        # through _send() which refuses to write while disconnected.
        self._connected = True

        # Start the reader before anything reads state: it is the only thread
        # that may call receive(). The first packet proves the stream is live
        # before we write a single register. The buffer is rebuilt rather than
        # reused — the previous reader closed the old one on its way out, and a
        # closed buffer raises on every read.
        self._states = _StateBuffer()
        self._reader_stop.clear()
        self._reader_thread = threading.Thread(
            target=self._reader_loop,
            name="URArm-rtde-reader",
            daemon=True,
        )
        self._reader_thread.start()
        self._state = self._states.wait_fresh(self.config.state_timeout_s)

        # Continue from the robot's last-seen seq so the next command is a change.
        self._seq = int(self._state.output_int_register_2)
        self._servo_seq = None
        self._reset_registers()

        if self.config.heartbeat_hz < 3 * self.config.robot_watchdog_hz:
            logger.warning(
                "heartbeat_hz=%.1f leaves little margin over the %.1f Hz robot watchdog",
                self.config.heartbeat_hz, self.config.robot_watchdog_hz,
            )

        logger.info("Connected to Universal Robot arm @%s", self.config.host)

        # Start the heartbeat once the socket, the reader and the registers are
        # all live, and BEFORE play: the program arms the watchdog on start and
        # trips C207A0 ~0.5 s later without heartbeat packets.
        self._heartbeat_stop.clear()
        self._heartbeat_thread = threading.Thread(
            target=self._heartbeat_loop,
            args=(1.0 / self.config.heartbeat_hz,),
            name="URArm-heartbeat",
            daemon=True,
        )
        self._heartbeat_thread.start()

        if not self.config.start_program_on_connect:
            self._warn_if_not_playing()
            return
        self._play_sent = False
        try:
            self._start_program()
        except BaseException:
            # Stop the program only if play was sent; a refusal before play
            # leaves the pendant exactly as the operator left it.
            self._teardown(
                stop_program=self._play_sent and self.config.stop_program_on_disconnect
            )
            raise

    def _setup_recipes(self, cfg) -> None:
        """Register every recipe with the controller; raise on any refusal."""
        names, types = cfg.get_recipe("state")
        if not self._con.send_output_setup(names, types, frequency=self.config.frequency):
            raise ArmConnectionError(
                f"RTDE refused the state recipe at {self.config.frequency} Hz "
                "(CB3 caps at 125 Hz; a field may not exist on this software version)"
            )

        def inp(key: str):
            names, types = cfg.get_recipe(key)
            obj = self._con.send_input_setup(names, types)
            if obj is None:
                raise ArmConnectionError(
                    f"RTDE refused input recipe {key!r}; a register may be held by "
                    "another RTDE client or the fieldbus"
                )
            return obj

        self._setp = inp("setp")
        self._setj = inp("setj")
        self._motion_params = inp("kinematics")
        self._servo_params = inp("servo_params")
        self._heartbeat = inp("heartbeat")
        self._reset_faults = inp("reset_faults")
        self._move_mode = inp("move_mode")
        self._cmd_seq = inp("cmd_seq")

        # Zeroed on connect and teardown. _move_mode FIRST so a running command
        # is halted before anything under it changes. cmd_seq is never zeroed:
        # any change to it starts a command.
        self._recipe_list = [
            self._move_mode,
            self._reset_faults,
            self._motion_params,
        ]
        # Zeroed ONLY on teardown, after _move_mode. A zeroed setp under a live
        # servo is a command to the origin, inside the base.
        self._target_recipes = [
            self._setj,
            self._setp,
        ]

        if not self._con.send_start():
            raise ArmConnectionError("RTDE refused to start synchronisation")

    def disconnect(self) -> None:
        """Stop program -> heartbeat off -> RTDE closed, so a clean exit never
        trips the watchdog.

        The firmware watchdog protective-stops (C207A0) ~0.5 s after the
        heartbeat stops, even on a clean exit, so with
        config.stop_program_on_disconnect the pendant program is stopped via the
        Dashboard first. A Dashboard failure is logged, never raised. Then:
        stop every writer, clear the registers while the socket is still up,
        stop the reader, close.
        """
        self._teardown(stop_program=self.config.stop_program_on_disconnect)

    def _teardown(self, stop_program: bool) -> None:
        if stop_program and self._con is not None:
            try:
                with self._dashboard() as dash:
                    dash.stop_program()
            except (ArmError, OSError) as exc:
                logger.error(
                    "could not stop the pendant program via the dashboard (%s); "
                    "the watchdog will protective-stop it when the heartbeat ends", exc,
                )

        self._heartbeat_stop.set()
        self._join_thread(self._heartbeat_thread, "heartbeat")
        self._heartbeat_thread = None

        # Best effort even if _connected is already False: the socket may still
        # carry the write, and an IDLE that lands beats one never sent.
        if self._con is not None:
            self._reset_registers(include_targets=True, best_effort=True)
        self._servo_seq = None
        self._servo_active = False

        # receive() can sit in select() for up to the client's DEFAULT_TIMEOUT
        # (1 s), so the reader needs more than that to notice the stop flag.
        self._reader_stop.set()
        self._join_thread(self._reader_thread, "rtde reader", timeout=1.5)
        self._reader_thread = None

        try:
            if self._con is not None:
                self._con.disconnect()
                logger.info("Disconnected from Universal Robot arm")
        except (BrokenPipeError, OSError):
            pass
        finally:
            self._connected = False

    @staticmethod
    def _join_thread(thread: threading.Thread | None, name: str,
                     timeout: float = 2.0) -> None:
        """Join a worker, warning rather than hanging if it overruns. An
        overrun is worth logging: it means teardown is racing a live writer."""
        if thread is None:
            return
        thread.join(timeout=timeout)
        if thread.is_alive():
            logger.warning("%s thread did not stop within %.1fs", name, timeout)

    # -- dashboard ------------------------------------------------------------
    def _dashboard(self) -> Dashboard:
        """A fresh, unconnected Dashboard session (one per call; the server
        accepts several clients, so nothing is held open between calls)."""
        return Dashboard(self.config.host, port=self.config.dashboard_port)

    def program_state(self) -> tuple[str, str]:
        """Dashboard programState: ('PLAYING' | 'STOPPED' | 'PAUSED', program)."""
        with self._dashboard() as dash:
            return dash.program_state()

    def safety_mode(self) -> str:
        """Dashboard safetymode, e.g. 'NORMAL' or 'PROTECTIVE_STOP'."""
        with self._dashboard() as dash:
            return dash.safety_mode()

    def _start_program(self) -> None:
        """Press Play on the pendant program, with guards. Sets _play_sent.

        Refuses (raises) on: a loaded program other than config.program_name,
        PAUSED (resuming is the operator's call), or a safety mode other than
        NORMAL/REDUCED. Then waits for RTDE runtime_state == PLAYING.
        """
        cfg = self.config
        with self._dashboard() as dash:
            loaded = dash.loaded_program()
            name = loaded.rsplit("/", 1)[-1] if loaded else None
            if name != cfg.program_name:
                raise MotionError(
                    f"loaded pendant program is {loaded!r}, expected {cfg.program_name!r}; "
                    "load it on the pendant"
                )
            state, _ = dash.program_state()
            if state == "PLAYING":
                return
            if state == "PAUSED":
                raise MotionError(
                    f"pendant program {name!r} is PAUSED; resume or stop it on the pendant"
                )
            mode = dash.safety_mode()
            if mode not in ("NORMAL", "REDUCED"):
                raise SafetyError(
                    f"safety mode is {mode}; not pressing Play. Clear it on the pendant"
                )
            self._play_sent = True
            dash.play_program()
        self._wait_for(
            lambda s: s.runtime_state == URRuntimeState.PLAYING, 2.0,
            "RTDE runtime_state PLAYING after dashboard play", check=False,
        )
        logger.info("pendant program %r started via dashboard play", name)

    def _warn_if_not_playing(self) -> None:
        """Log, never raise. Only used with start_program_on_connect=False,
        where the operator presses Play after connect."""
        try:
            state, name = self.program_state()
        except (ArmError, OSError) as exc:
            logger.warning("dashboard unreachable, program state unknown: %s", exc)
            return
        if state != "PLAYING":
            logger.warning(
                "pendant program %r is %s; press Play before commanding motion", name, state
            )

    @property
    def is_connected(self) -> bool:
        return self._connected

    def enable(self) -> None:
        raise NotImplementedError("TODO")

    def disable(self) -> None:
        raise NotImplementedError("TODO")

    def get_pose(self) -> Pose:
        self._state = self._current_state()
        tcp = self._state.actual_TCP_pose
        return Pose.from_vec(tcp)

    def get_joint_state(self) -> JointState:
        self._state = self._current_state()
        return JointState(positions=tuple(self._state.actual_q),velocities=tuple(self._state.actual_qd))

    def move_joints(self, target: JointState, params: MotionParams,
                    settle: bool = True) -> None:
        """movej; with settle, also wait for the arm to stop (_settle_after_move)."""
        state = self._ready_state()
        dq = max(abs(t - q) for t, q in zip(target.positions, state.actual_q))
        timeout = self._default_timeout(
            trapezoid_time(dq, params.velocity, params.acceleration), state)
        self._set_motion_params(params)
        self._set_joint_registers(self._setj, target)
        seq = self._command(URMoveModes.MOVEJ, state)
        self._wait_for_done(seq, timeout)
        if settle:
            self._settle_after_move()

    def move_pose(self, target: Pose, params: MotionParams,
                  settle: bool = True) -> None:
        """movel; with settle, also wait for the arm to stop (_settle_after_move)."""
        state = self._ready_state()
        timeout = self._default_timeout(
            self._movel_estimate(state.actual_TCP_pose, target, params), state)
        self._set_motion_params(params)
        self._set_pose_registers(self._setp, target)
        seq = self._command(URMoveModes.MOVEL, state)
        self._wait_for_done(seq, timeout)
        if settle:
            self._settle_after_move()

    def speed_fraction(self) -> float:
        """Pendant speed slider, 0..1 (RTDE target_speed_fraction); 1.0 if unknown."""
        return self._speed_fraction(self._current_state())

    @staticmethod
    def _speed_fraction(state) -> float:
        f = getattr(state, "target_speed_fraction", None)
        if f is None or not f > 0:
            logger.warning(
                "target_speed_fraction is %r; assuming slider 100%% for move timeouts", f)
            return 1.0
        return float(f)

    def _default_timeout(self, estimate_s: float, state) -> float:
        fraction = self._speed_fraction(state)
        timeout = move_timeout(estimate_s, fraction)
        logger.debug("move timeout %.2fs (estimate %.2fs, speed fraction %.2f)",
                     timeout, estimate_s, fraction)
        return timeout

    @staticmethod
    def _movel_estimate(start, target: Pose, params: MotionParams) -> float:
        """Trapezoidal time for the xyz path; a rotation-only movel is timed on
        its angle with the same v/a, so it cannot get a 1 s timeout."""
        d = math.dist(tuple(start[:3]), (target.x, target.y, target.z))
        t = trapezoid_time(d, params.velocity, params.acceleration)
        ang = _rotation_angle(start[3:6], (target.rx, target.ry, target.rz))
        return max(t, trapezoid_time(ang, params.velocity, params.acceleration))

    def level_treatment_head(self, params: MotionParams, verbose: bool = True) -> None:
        """Level the treatment head using the wrist joints only.

        Assumes good faith: the head is already close to level when this is
        called. Anything further off than `level_max_tilt_rad` is refused
        rather than swung through.

        The UR wrist is spherical, so driving only J4/J5/J6 rotates the tool
        about a *fixed* wrist centre — base, shoulder and elbow do not move at
        all, and the TCP sweeps a small arc whose radius is the wrist-centre-
        to-TCP distance. That is what makes this safe to run with the head in a
        confined space; the cost is a small head displacement, reported at the
        end. (move_pose() to a re-oriented pose would instead hold the TCP
        perfectly still and let Polyscope's IK swing the elbow.)

        Raises MotionError if the head starts too far off level, if the wrist
        sits near its singularity, or if a step fails to reduce the tilt —
        which is what a wrong axis convention looks like.
        """
        cfg = self.config
        head_axis = normalize(cfg.head_axis)
        level_axis = normalize(cfg.level_axis)

        pose_start = self.get_pose()
        q_start = np.asarray(self.get_joint_state().positions, dtype=float)
        tilt = angle_between(self._tool_matrix(pose_start) @ head_axis, level_axis)

        if verbose:
            print(f"[level] start: tilt {rad2deg(tilt):.3f} deg  "
                  f"(tolerance {rad2deg(cfg.level_tol_rad):.3f} deg, "
                  f"limit {rad2deg(cfg.level_max_tilt_rad):.2f} deg)")

        if tilt <= cfg.level_tol_rad:
            if verbose:
                print("[level] already level — nothing to do")
            return

        if tilt > cfg.level_max_tilt_rad:
            raise MotionError(
                f"head is {rad2deg(tilt):.2f} deg off level, beyond the "
                f"{rad2deg(cfg.level_max_tilt_rad):.2f} deg limit. Bring it closer to "
                "level by hand before calling, or raise level_max_tilt_rad if this "
                "pose really is safe to swing through."
            )

        for i in range(1, cfg.level_max_iters + 1):
            q = np.asarray(self.get_joint_state().positions, dtype=float)
            R = self._tool_matrix(self.get_pose())
            a = R @ head_axis

            # Minimal correction: no component about the head's own axis, so no
            # wrist travel is spent spinning the head about itself.
            r = rotation_between(a, level_axis)

            # |r| IS the current tilt. Take it from the pose just read rather
            # than from the previous iteration's post-move measurement, so the
            # scaling below can never disagree with the correction it scales.
            tilt = float(np.linalg.norm(r))
            if tilt <= cfg.level_tol_rad:
                break

            # Cap the first step. If an axis convention is wrong the head tilts
            # the WRONG way by at most this much before the residual check below
            # aborts, instead of driving the full correction backwards.
            step = min(tilt, cfg.level_probe_rad) if i == 1 else tilt
            r_step = r * (step / tilt)

            # Small-angle map from wrist joint deltas to tool rotation:
            #   [z4 z5 z6] @ dq = r        (exact in the limit, hence iterating)
            A, sin_wrist = self._wrist_axes(q, R)
            dq = np.linalg.solve(A, r_step)

            worst = float(np.max(np.abs(dq)))
            if worst > cfg.level_max_wrist_delta_rad:
                raise MotionError(
                    f"levelling needs a {rad2deg(worst):.2f} deg wrist step, beyond the "
                    f"{rad2deg(cfg.level_max_wrist_delta_rad):.2f} deg limit "
                    f"(|z4 x z6| = {sin_wrist:.3f}). Re-orient the wrist and retry."
                )

            q_target = q.copy()
            q_target[3:] += dq

            if verbose:
                axis = r / tilt
                print(f"[level] iter {i}: correcting {rad2deg(step):.3f} deg about "
                      f"({axis[0]:+.3f}, {axis[1]:+.3f}, {axis[2]:+.3f})")
                print(f"[level]   head axis (base) = ({a[0]:+.4f}, {a[1]:+.4f}, {a[2]:+.4f})"
                      f"   |z4 x z6| = {sin_wrist:.3f}")
                print(f"[level]   dq (deg): J4={rad2deg(dq[0]):+.4f}  "
                      f"J5={rad2deg(dq[1]):+.4f}  J6={rad2deg(dq[2]):+.4f}")

            self.move_joints(JointState.from_vec(tuple(q_target)), params)

            new_tilt = angle_between(
                self._tool_matrix(self.get_pose()) @ head_axis, level_axis
            )
            if verbose:
                print(f"[level]   tilt {rad2deg(tilt):.3f} -> {rad2deg(new_tilt):.3f} deg")

            tilt, prev_tilt = new_tilt, tilt
            if tilt <= cfg.level_tol_rad:
                break

            # Only meaningful if we did NOT land inside tolerance: a step that
            # buys less than a quarter of what it commanded means the geometry
            # is wrong, not that we are merely converging slowly.
            if (prev_tilt - tilt) < 0.25 * step:
                raise MotionError(
                    f"levelling step did not take: commanded {rad2deg(step):.3f} deg of "
                    f"correction but tilt moved only {rad2deg(prev_tilt):.3f} -> "
                    f"{rad2deg(tilt):.3f} deg. A wrong wrist axis convention is the "
                    "likely cause — run examples/ur_calibrate_wrist_axes.py and update "
                    "wrist_axis_n0 / wrist_axis_5_sign in URConfig."
                )
        else:
            raise MotionError(
                f"levelling did not converge within {cfg.level_max_iters} iterations; "
                f"tilt is {rad2deg(tilt):.3f} deg against a "
                f"{rad2deg(cfg.level_tol_rad):.3f} deg tolerance."
            )

        pose_end = self.get_pose()
        q_end = np.asarray(self.get_joint_state().positions, dtype=float)
        dp = np.array([pose_end.x - pose_start.x,
                       pose_end.y - pose_start.y,
                       pose_end.z - pose_start.z])
        dq_total = q_end - q_start

        if verbose:
            print(f"[level] done in {i} step(s): tilt {rad2deg(tilt):.3f} deg")
            print(f"[level] wrist totals (deg): J4={rad2deg(dq_total[3]):+.3f}  "
                  f"J5={rad2deg(dq_total[4]):+.3f}  J6={rad2deg(dq_total[5]):+.3f}")
            print(f"[level] TCP moved {1000 * np.linalg.norm(dp):.2f} mm  "
                  f"(dx={1000 * dp[0]:+.2f}, dy={1000 * dp[1]:+.2f}, "
                  f"dz={1000 * dp[2]:+.2f} mm)")

        # Sanity check on the whole premise: a wrist-only move must leave the
        # first three joints untouched.
        arm_drift = float(np.max(np.abs(dq_total[:3])))
        if arm_drift > 1e-3:
            logger.warning(
                "base/shoulder/elbow moved %.4f deg during levelling; expected a "
                "wrist-only move", rad2deg(arm_drift),
            )

    @staticmethod
    def _tool_matrix(pose: Pose) -> np.ndarray:
        """Tool orientation as a rotation matrix mapping tool -> base frame."""
        return rotvec_to_matrix((pose.rx, pose.ry, pose.rz))

    def _wrist_axes(self, q, R_tool: np.ndarray) -> tuple[np.ndarray, float]:
        """Unit vectors of the J4/J5/J6 rotation axes in the base frame, as the
        columns of a 3x3 matrix, plus |sin| of the angle between J4 and J6.

        No DH parameters or link lengths are needed anywhere here:
          * J6 IS the flange normal, read straight off the measured TCP
            orientation.
          * J2/J3/J4 are rigidly parallel and only ever swung about vertical by
            J1, so the live J4 axis is a fixed horizontal direction rotated by
            q1 — true regardless of the shoulder offset.
          * J5 is perpendicular to both its neighbours, so it is their cross
            product, up to a sign. That sign is NOT a constant: the identity is
            cross(z4, z6) == sin(q5) * z5, so it flips with the sign of q5 and
            has to be taken from the live joint state.

        |cross(z4, z6)| is therefore exactly |sin(q5)|, and det of the returned
        matrix is +/- that, so the singularity check below is simultaneously the
        conditioning check on the solve.
        """
        z6 = R_tool @ normalize(self.config.flange_axis)
        z4 = rotz(float(q[0])) @ normalize(self.config.wrist_axis_n0)

        c = np.cross(z4, z6)
        s = float(np.linalg.norm(c))
        if s < self.config.level_min_wrist_sin:
            raise MotionError(
                f"wrist is near its singularity (|sin q5| = {s:.3f} < "
                f"{self.config.level_min_wrist_sin}, q5 = {rad2deg(float(q[4])):.2f} deg): "
                "the J5 direction is ill-conditioned and levelling would demand large "
                "wrist travel for a small tilt. Move J5 away from 0/180 deg and retry."
            )
        q5_sign = float(np.sign(np.sin(float(q[4])))) or 1.0
        z5 = self.config.wrist_axis_5_sign * q5_sign * c / s
        return np.column_stack((z4, z5, z6)), s


    def servo_joints(self, target: JointState) -> None:
        raise NotImplementedError("TODO: rtde_control.servoJ")

    # -- streaming servo --------------------------------------------------
    def begin_servo(self, servo_params: URServoParams | None = None, *,
                    period_s: float | None = None) -> None:
        """Enter streaming servo mode. servo_pose() then only writes setpoints.

        period_s is the interval between servo_pose() calls (None = 1/125 s);
        the robot's servoj t is set to it so each setpoint is reached over one
        period instead of in 8 ms followed by a hold.
        """
        params = servo_params or self._servo_params_default or URServoParams()
        params.validate()
        period = float(DEFAULT_SERVO_PERIOD_S if period_s is None else period_s)
        if period <= 0.0:
            raise ValueError(f"period_s must be positive (got {period})")
        if self._servo_active:
            raise MotionError("already in servo mode; call end_servo() first")

        state = self._ready_state()
        self._set_servo_params(params, period)
        # Seed setp with where the arm is BEFORE the command starts: the robot
        # servos toward setp from its first cycle, and a stale or zeroed setp
        # (the origin, inside the base) faults as unreachable.
        self._set_pose_registers(self._setp, Pose.from_vec(state.actual_TCP_pose))
        seq = self._command(URMoveModes.SERVOJ, state)
        self._servo_seq = seq
        try:
            self._wait_for(
                lambda s: s.output_int_register_2 == seq
                or s.output_int_register_3 == seq,
                self.config.state_timeout_s,
                f"robot to enter servo mode (seq {seq})",
            )
            state = self._states.latest()
            if state.output_int_register_3 == seq:
                self._raise_outcome(seq, state)
        except BaseException:
            self._servo_seq = None
            self._abort_quietly()
            raise
        self._servo_active = True

    def servo_pose(self, target: Pose) -> None:
        # Deceptively important line. Blocking on a fresh packet paces the
        # setpoint stream off the robot's own RTDE clock instead of off
        # time.sleep(); servoj interpolates against an expected cadence, so
        # arrival jitter becomes velocity ripple.
        self._require_servo("servo_pose")
        self._state = state = self._states.wait_fresh(self.config.state_timeout_s)
        seq = self._servo_seq
        self._check_state(state)
        if state.output_int_register_3 == seq:
            raise MotionError(
                f"robot left servo mode (outcome {state.output_int_register_0}); "
                "a stop() or another command ended it"
            )
        self._set_pose_registers(self._setp, target)

    def end_servo(self) -> None:
        """Leave servo mode and wait for the robot to confirm it has. Safe to
        call when not in servo mode."""
        seq = self._servo_seq
        self._servo_active = False
        if seq is None:
            return
        self._servo_seq = None
        self._set_move_mode(URMoveModes.IDLE)
        self._wait_for(
            lambda s: s.output_int_register_3 == seq,
            self.config.state_timeout_s,
            f"robot to leave servo mode (seq {seq})",
        )

    def stream_poses(self, poses: Iterable[Pose], rate_hz: float = 125,
                     limits: ServoLimits | None = None,
                     servo_params: URServoParams | None = None) -> None:
        """RobotArm.stream_poses (servoj t = 1/rate_hz), with optional servo
        tuning handed to the begin_servo() it calls."""
        self._servo_params_default = servo_params
        try:
            super().stream_poses(poses, rate_hz, limits)
        finally:
            self._servo_params_default = None

    def get_state_age(self) -> float | None:
        """Seconds since the newest RTDE packet arrived (reader buffer)."""
        return self._states.age()

    def set_digital_output(self, index: int, value: bool) -> None:
        raise NotImplementedError("TODO: rtde_io.setStandardDigitalOut")

    def get_digital_input(self, index: int) -> bool:
        raise NotImplementedError("TODO: rtde_receive.getDigitalInState")

    # -- safety -------------------------------------------------------------
    def stop(self) -> None:
        """Halt any running command: armctl_lib.script kills the motion thread and
        decelerates within one controller cycle of seeing IDLE.

        Does not wait for the robot. Raises ArmConnectionError if the write
        failed or the connection was already marked lost, since then the stop
        may not have reached the robot.
        """
        was_connected = self._connected
        self._servo_active = False
        self._servo_seq = None
        self._set_move_mode(URMoveModes.IDLE, force=True)
        if not was_connected:
            raise ArmConnectionError(
                "stop written, but the connection was already marked lost; "
                "it may not have reached the robot"
            )

    def reset_faults(self, timeout: float | None = None) -> None:
        """Clear the robot-side latched fault register (output_int_register_1).

        Operator-initiated only. Does not clear protective stops or restart a
        stopped program (e.g. after a watchdog trip): do that on the pendant.
        """
        timeout = self.config.fault_reset_timeout_s if timeout is None else timeout
        self._reset_faults.input_int_register_3 = 1
        self._send(self._reset_faults)
        try:
            self._wait_for(
                lambda s: s.output_int_register_1 == URRobotFault.NO_FAULT,
                timeout, "fault register to clear", check=False,
            )
        finally:
            self._reset_faults.input_int_register_3 = 0
            self._send(self._reset_faults)

    def _abort_quietly(self) -> None:
        """stop() for cleanup paths where another exception is already in flight."""
        try:
            self.stop()
        except ArmError as exc:
            logger.error("stop during cleanup failed: %s", exc)

    # -- state checks ---------------------------------------------------------
    def _check_state(self, state) -> None:
        """Raise if the robot cannot be executing our commands."""
        if state.safety_mode not in _SAFETY_OK:
            raise SafetyError(
                f"robot safety_mode={state.safety_mode} (1 normal, 3 protective stop, "
                "5 safeguard stop, 6/7 e-stop); clear it on the pendant"
            )
        if state.runtime_state != URRuntimeState.PLAYING:
            raise MotionError(
                f"Polyscope program not playing (runtime_state={state.runtime_state}). "
                "The RTDE watchdog stops it if the heartbeat lapses; check the "
                "pendant log, then reconnect (connect() presses Play)"
            )
        if state.robot_mode != URRobotMode.RUNNING:
            raise MotionError(f"robot_mode={state.robot_mode}; arm is not powered and running")
        if state.output_int_register_1 != URRobotFault.NO_FAULT:
            raise MotionError(
                f"robot-side fault {state.output_int_register_1} latched; "
                "call reset_faults() once the cause is understood"
            )

    def _ready_state(self):
        state = self._current_state()
        self._check_state(state)
        return state

    def _raise_outcome(self, seq: int, state) -> None:
        outcome = state.output_int_register_0
        if outcome == URRobotState.STOPPED:
            raise MotionError(f"command {seq} was interrupted (stop() or a newer command)")
        if outcome == URRobotState.REJECTED:
            self._check_state(state)
            raise MotionError(f"command {seq} rejected by the robot")
        raise MotionError(f"command {seq} ended with unexpected outcome {outcome}")

    # -- command handshake ----------------------------------------------------
    def _command(self, mode: int, state) -> int:
        """Write mode, then bump cmd_seq; returns the seq to wait on. The seq
        is written last so the robot sees targets and params first."""
        self._seq = (max(self._seq, int(state.output_int_register_2)) % _SEQ_MAX) + 1
        self._set_move_mode(mode)
        self._cmd_seq.input_int_register_4 = self._seq
        self._send(self._cmd_seq)
        return self._seq

    def _wait_for(self, pred: Callable, timeout: float, what: str,
                  check: bool = True):
        """Block on fresh packets until pred(state); MotionError on timeout."""
        deadline = time.perf_counter() + timeout
        while True:
            state = self._states.wait_fresh(self.config.state_timeout_s)
            self._state = state
            if pred(state):
                return state
            if check:
                self._check_state(state)
            if time.perf_counter() > deadline:
                raise URTimeoutError(f"timed out after {timeout:.2f}s waiting for {what}")

    def _wait_for_done(self, seq: int, timeout: float) -> None:
        """Block until the robot reports done_seq == seq.

        On timeout, stop the arm (best effort) and raise MotionError.
        """
        try:
            state = self._wait_for(
                lambda s: s.output_int_register_3 == seq, timeout, f"command {seq} to finish",
            )
        except URTimeoutError:
            self._abort_quietly()
            raise
        if state.output_int_register_0 != URRobotState.DONE:
            self._raise_outcome(seq, state)

    def _settle_after_move(self) -> None:
        """Block until SETTLE_PACKETS consecutive fresh packets have every
        |actual_qd| < SETTLE_QD_RAD_S. On SETTLE_TIMEOUT_S, warn and return.
        Safety/program faults still raise (_check_state)."""
        t0 = time.perf_counter()
        quiet = 0
        while True:
            state = self._states.wait_fresh(self.config.state_timeout_s)
            self._state = state
            self._check_state(state)
            if all(abs(v) < SETTLE_QD_RAD_S for v in state.actual_qd):
                quiet += 1
                if quiet >= SETTLE_PACKETS:
                    logger.debug("settled %.3fs after DONE", time.perf_counter() - t0)
                    return
            else:
                quiet = 0
            if time.perf_counter() - t0 > SETTLE_TIMEOUT_S:
                logger.warning(
                    "arm still moving %.1fs after DONE (max |qd| %.4f rad/s); returning anyway",
                    SETTLE_TIMEOUT_S, max(abs(v) for v in state.actual_qd))
                return

    # -- register writes ----------------------------------------------------
    def _set_move_mode(self, move_mode: int, force: bool = False) -> None:
        self._move_mode.input_int_register_1 = move_mode
        self._send(self._move_mode, force=force)

    def _set_servo_params(self, params: URServoParams, period_s: float) -> None:
        self._servo_params.input_double_register_43 = period_s
        self._servo_params.input_double_register_47 = params.lookahead_time
        self._servo_params.input_int_register_2 = params.gain
        self._send(self._servo_params)

    def _set_motion_params(self, params: MotionParams) -> None:
        # Single moves always blend 0: with r > 0 movel returns as it enters
        # the blend, so DONE would be reported before the arm arrives.
        if params.blend_radius:
            logger.warning("blend_radius=%g ignored for a single move; using 0",
                           params.blend_radius)
        self._motion_params.input_double_register_44 = params.velocity
        self._motion_params.input_double_register_45 = params.acceleration
        self._motion_params.input_double_register_46 = 0.0
        self._send(self._motion_params)

    def _set_pose_registers(self, recipe: rtde_serialize.DataObject, target: Pose) -> None:
        ''' sets and sends pose registers '''
        regs = sorted(k for k in recipe.__dict__ if k.startswith('input_double_register_'))
        for reg, val in zip(regs, (target.x, target.y, target.z, target.rx, target.ry, target.rz)):
            setattr(recipe, reg, val)
        self._send(recipe)

    def _set_joint_registers(self, recipe: rtde_serialize.DataObject, target: JointState) -> None:
        ''' sets and sends joint registers '''
        regs = sorted(k for k in recipe.__dict__ if k.startswith('input_double_register_'))
        for reg, val in zip(regs, (p for p in target.positions)):
            setattr(recipe, reg, val)
        self._send(recipe)

    def _reset_registers(self, include_targets: bool = False,
                         best_effort: bool = False) -> None:
        ''' zero the reset-able recipes, _move_mode first.

        Targets are opt-in: zeroing setp/setj is only safe once the mode is
        IDLE for good. best_effort (teardown) writes even when disconnected and
        logs instead of raising, stopping at the first failure.
        '''
        recipes = self._recipe_list + (self._target_recipes if include_targets else [])
        for recipe in recipes:
            for reg in list(recipe.__dict__.keys()):
                if reg.startswith('input_'):
                    setattr(recipe, reg, 0)
            try:
                self._send(recipe, force=best_effort)
            except ArmConnectionError as exc:
                if not best_effort:
                    raise
                logger.warning("could not reset registers on teardown: %s", exc)
                return

    def _send(self, recipe: rtde_serialize.DataObject, force: bool = False) -> None:
        ''' the only place that writes to the RTDE socket. force writes even if
        the connection is marked lost (stop, teardown). Any failure marks the
        connection lost and raises ArmConnectionError. '''
        if not force and not self._connected:
            raise ArmConnectionError("UR connection lost; reconnect before sending.")
        if self._con is None:
            raise ArmConnectionError("UR not connected")
        try:
            with self._write_lock:
                ok = self._con.send(recipe)
        except (OSError, self._rtde_exc_cls) as exc:
            self._connected = False
            raise ArmConnectionError(f"RTDE write failed: {exc}") from exc
        if ok is not True:  # rtde.send returns None/False when not started or socket gone
            self._connected = False
            raise ArmConnectionError("RTDE write failed (client not started or socket gone)")

    def _current_state(self):
        ''' newest state packet, at most one RTDE cycle (~8 ms at 125 Hz) old '''
        if not self._connected:
            raise ArmConnectionError("UR connection lost; reconnect before receiving.")
        state = self._states.latest()
        if state is None:
            return self._states.wait_fresh(self.config.state_timeout_s)
        return state

    def _reader_loop(self) -> None:
        ''' the ONLY caller of RTDE.receive(); everything else reads _states.

        It cannot outrun the robot: receive() blocks in select() until the
        controller sends. It cannot fall behind: receive() returns the newest
        packet and discards the backlog.
        '''
        while not self._reader_stop.is_set():
            try:
                state = self._con.receive()
            except (BrokenPipeError, OSError, self._rtde_exc_cls) as exc:
                if not self._reader_stop.is_set():
                    logger.warning("RTDE reader stopped: %s", exc)
                    self._connected = False
                    self._states.fail(exc)
                break
            if state is None:
                # Client-side select timeout. Staleness is the heartbeat's call
                # to make, not ours — keep reading.
                continue
            self._states.publish(state)
        self._states.close()

    def _heartbeat_loop(self, interval_s: float) -> None:
        ''' write the watchdog register at heartbeat_hz.

        The robot side is the firmware watchdog (rtde_set_watchdog in
        armctl_lib.script): it stops the program if these packets stop. This thread
        also declares the connection lost when RTDE state goes stale. Any exit
        other than disconnect() marks the connection lost.
        '''
        counter = 0
        last_ping = time.perf_counter()
        try:
            while not self._heartbeat_stop.wait(interval_s):
                age = self._states.age()
                if age is None or age > self.config.state_timeout_s:
                    logger.error(
                        "no RTDE state for %s s; connection lost",
                        "inf" if age is None else f"{age:.2f}",
                    )
                    return

                counter = (counter % _SEQ_MAX) + 1
                self._heartbeat.input_int_register_0 = counter
                self._send(self._heartbeat)

                now = time.perf_counter()
                gap = now - last_ping
                if gap > self.config.heartbeat_warn_gap_s:
                    logger.warning(
                        "%.2fs between heartbeat writes; the robot stops the program "
                        "after %.2fs", gap, 1.0 / self.config.robot_watchdog_hz,
                    )
                last_ping = now
        except Exception:
            logger.exception("heartbeat thread died")
        finally:
            if not self._heartbeat_stop.is_set():
                self._connected = False
                logger.error("heartbeat stopped; connection marked lost. The robot "
                             "watchdog will stop the program")
