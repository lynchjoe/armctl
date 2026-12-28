"""The control loop the experiment script hands its components to. It owns the
timing, the staleness check, lifecycle, and fail-safe behaviour, and calls the
user's control function once per tick. The user never touches threads.

The loop is direction-agnostic: give it a `source` and the device drives the
robot; give it a `sink` plus `observe=("pose",)` and the robot drives the
device; give it both and you have a full two-way street. Who controls whom is
decided entirely by what the control function reads from its Tick and what it
puts in the Command it returns."""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Iterable, Literal

from ..core.base import RobotArm, ServoGuard
from ..core.exceptions import MotionError, SafetyError
from ..core.types import JointState, Pose, ServoLimits
from ..utils.logging import get_logger
from .sources import DataSink, DataSource
from .watchdog import Watchdog, check_timestamp_age

logger = get_logger(__name__)


@dataclass
class Tick:
    """Everything the control function may see on one tick. Fields are None
    unless the corresponding input was configured on run_loop."""
    data: Any | None            # freshest device data (source configured)
    pose: Pose | None = None    # arm TCP pose ("pose" in observe)
    joints: JointState | None = None  # arm joints ("joints" in observe)
    t: float = 0.0              # seconds since the loop started
    seq: int = 0                # 0, 1, 2, ... per call of control_fn
    data_seq: int = 0           # distinct source samples seen (by timestamp); 0 = none yet.
                                # A change since the last tick means tick.data is new.


@dataclass
class Command:
    """What the control function wants done this tick. Either side may be
    None, meaning: send nothing there. done=True ends run_loop after this
    tick's arm/device commands are applied; run_loop then returns
    LoopResult(reason="done")."""
    arm: Pose | JointState | None = None  # setpoint to servo
    device: Any | None = None             # payload for sink.send()
    done: bool = False


@dataclass(frozen=True)
class LoopResult:
    """How run_loop ended. "error" is never returned: it is attached to the
    propagating exception as `exc.loop_result`."""
    reason: Literal["done", "interrupted", "error"]
    ticks: int          # calls of control_fn
    elapsed_s: float    # since the loop started (after devices started)


# control_fn maps a Tick to a Command; a bare Pose/JointState/None is shorthand
# for Command(arm=...).
ControlFn = Callable[[Tick], "Command | Pose | JointState | None"]
ApplyFn = Callable[[RobotArm, Any], None]


def _as_command(ret: object) -> Command:
    if isinstance(ret, Command):
        return ret
    if ret is None:
        return Command()
    if isinstance(ret, (Pose, JointState)):
        return Command(arm=ret)
    if all(hasattr(ret, f) for f in ("x", "y", "z", "rx", "ry", "rz")):
        return Command(arm=Pose.coerce(ret))  # duck-typed pose; bare sequences are not
    raise TypeError(
        f"control_fn returned {type(ret).__name__}; expected Command, Pose, JointState or None."
    )


def _settle_before_end(arm: RobotArm) -> None:
    """A trajectory ending at speed stops short by servo lag x speed unless
    the arm settles before end_servo() (1.15 mm measured on the UR). Bounded
    by RobotArm.settle's timeout."""
    t0 = time.perf_counter()
    try:
        arm.settle()
    except MotionError as exc:
        logger.warning("%s; ending servo mode anyway", exc)
        return
    logger.info("arm settled %.0f ms after the last setpoint", (time.perf_counter() - t0) * 1e3)


def _coerce_arm(target: object) -> Pose | JointState:
    """JointState as is; anything else through Pose.coerce."""
    if isinstance(target, JointState):
        return target
    try:
        return Pose.coerce(target)
    except TypeError:
        raise TypeError(
            f"control_fn returned {type(target).__name__} for the arm; expected "
            "Pose (or an object with x, y, z, rx, ry, rz, or 6 numbers), JointState, "
            "or None (or pass a custom apply_fn)."
        ) from None


def _default_apply(arm: RobotArm, cmd: "Command") -> None:
    if cmd.arm is None:
        return
    target = _coerce_arm(cmd.arm)
    if isinstance(target, Pose):
        arm.servo_pose(target)
    else:
        arm.servo_joints(target)


class _TickDeadline:
    """Times one tick's work and trips once it runs past max_tick_s. A
    watcher thread trips it while the tick is still running, so a hung
    control_fn or sink.send still gets on_trip (stop the arm) called; the
    loop thread raises if and when the tick returns."""

    def __init__(self, max_tick_s: float, on_trip: Callable[[float], None]) -> None:
        self.max_tick_s = max_tick_s
        self._on_trip = on_trip
        self._lock = threading.Lock()
        self._t0: float | None = None   # start of the running segment
        self._spent = 0.0               # earlier segments of this tick
        self.tripped = False
        self._closed = threading.Event()
        poll = max(min(max_tick_s / 4, 0.01), 0.001)
        self._thread = threading.Thread(target=self._watch, args=(poll,),
                                        name="run_loop-tick-deadline", daemon=True)
        self._thread.start()

    def _elapsed(self) -> float:
        running = 0.0 if self._t0 is None else time.perf_counter() - self._t0
        return self._spent + running

    def start(self) -> None:
        with self._lock:
            self._t0, self._spent, self.tripped = time.perf_counter(), 0.0, False

    def suspend(self) -> None:
        with self._lock:
            self._spent = self._elapsed()
            self._t0 = None

    def resume(self) -> None:
        with self._lock:
            self._t0 = time.perf_counter()

    def finish(self) -> float:
        """End the tick; trip (if the watcher has not) when over. Returns elapsed s."""
        with self._lock:
            elapsed = self._elapsed()
            self._t0, self._spent = None, 0.0
        if elapsed > self.max_tick_s:
            self.trip(elapsed)
        return elapsed

    def trip(self, elapsed: float) -> None:
        with self._lock:
            if self.tripped:
                return
            self.tripped = True
        try:
            self._on_trip(elapsed)
        except Exception:
            logger.exception("tick-deadline handler failed")

    def _watch(self, poll: float) -> None:
        while not self._closed.wait(poll):
            with self._lock:
                elapsed = self._elapsed() if self._t0 is not None else 0.0
            if elapsed > self.max_tick_s:
                self.trip(elapsed)

    def close(self) -> None:
        with self._lock:
            self._t0 = None  # an interrupted tick must not trip during cleanup
        self._closed.set()
        self._thread.join(timeout=1.0)


def run_loop(
    arm: RobotArm,
    control_fn: ControlFn,
    *,
    source: DataSource | None = None,
    sink: DataSink | None = None,
    observe: Iterable[str] = (),
    rate_hz: float = 30.0,
    max_staleness_s: float = 0.2,
    apply_fn: ApplyFn = _default_apply,
    manage_devices: bool = True,
    limits: ServoLimits | None = None,
    max_tick_s: float | None = None,
    tick_deadline_action: Literal["stop", "warn"] = "stop",
    max_pose_age_s: float | None = None,
    stop_event: threading.Event | None = None,
) -> LoopResult:
    """Run a control loop between the arm and an external device.

    Each tick (at `rate_hz`) the loop builds a Tick from the configured inputs —
    the freshest Sample from `source` and/or the arm state named in `observe`
    ("pose", "joints") — and passes it to `control_fn`. The returned Command's
    `arm` setpoint is servoed via `apply_fn` and its `device` payload is passed
    to `sink.send()`. control_fn may also return a bare Pose/JointState/None.

    Servo mode: arm.begin_servo(period_s=1/rate_hz) is called on the first tick whose Command
    has an `arm` setpoint, and arm.end_servo() on exit, before arm.stop(). On a
    done=True exit the loop first waits for the arm to settle (arm.settle(),
    bounded, logged on timeout) so the last setpoint is reached; on error or
    Ctrl-C it stops at once.
    A non-JointState `arm` setpoint goes through Pose.coerce, so any object
    with x, y, z, rx, ry, rz (or 6 numbers in Command.arm) works; a bare
    return must be a Pose, JointState or such an attribute object.
    Pose setpoints are checked against `limits` (ServoLimits; first vs
    arm.get_pose(), then step vs previous setpoint, translation and rotation
    angle) before they are sent.

    Pacing: ticks follow an absolute schedule t0 + k/rate_hz. Exception, when
    arm.paces_servo_on_feedback (UR), servo mode is on, and 1/rate_hz is <=
    one feedback period (arm.feedback_period_s; None = always): the loop does
    not sleep and re-anchors the schedule to now, so servo_pose's wait for
    the next state packet is the clock (125 Hz on a 125 Hz UR). Slower rates
    (30 Hz) still sleep to the schedule; servo_pose then takes the next packet.

    Ends when a Command has done=True (reason "done"), on Ctrl-C, or when
    `stop_event` is set (both reason "interrupted", no settle); returns a
    LoopResult. KeyboardInterrupt is only ever raised in the main thread, so
    a caller running run_loop on a worker thread must stop it through
    `stop_event` (checked at the start of every tick and during its sleep).
    Any exception propagates after cleanup, carrying `exc.loop_result`
    (reason "error"). SafetyError is raised:
      - if `source` data goes stale beyond `max_staleness_s`, or its
        timestamp is not time.perf_counter();
      - if one tick's work takes longer than `max_tick_s` (default 2 periods)
        and tick_deadline_action="stop": the arm is stopped and
        `sink.abort()` called if the sink defines it, from a watcher thread,
        so this also fires while the tick is hung. "warn" only logs;
      - if `observe` is set and arm.get_state_age() exceeds `max_pose_age_s`
        (default 2 periods). Backends returning None are not checked.
    The arm is always stopped on exit; `source`/`sink` are started inside the
    same cleanup and stopped after it unless `manage_devices=False`.
    """
    if not arm.is_connected:
        raise RuntimeError("arm must be connected before run_loop (use 'with connect_arm(...)').")

    observe = tuple(observe)
    unknown = set(observe) - {"pose", "joints"}
    if unknown:
        raise ValueError(f"observe contains {sorted(unknown)}; valid entries are 'pose', 'joints'.")
    if tick_deadline_action not in ("stop", "warn"):
        raise ValueError(f"tick_deadline_action must be 'stop' or 'warn', not {tick_deadline_action!r}.")

    watchdog = Watchdog(max_staleness_s)
    period = 1.0 / rate_hz
    max_tick_s = 2 * period if max_tick_s is None else max_tick_s
    max_pose_age_s = 2 * period if max_pose_age_s is None else max_pose_age_s
    guard = ServoGuard(arm, limits or ServoLimits(), rate_hz)
    # Loop at (or above) the arm's packet rate: servo_pose's packet wait paces it.
    # A rule on time-left-to-tick instead is a coin toss at ~1 packet and, after
    # re-anchoring, ran slower rates (62.5 Hz) at the packet rate.
    feedback_period = period if arm.feedback_period_s is None else arm.feedback_period_s
    feedback_paced = arm.paces_servo_on_feedback and period <= feedback_period * 1.01

    # a single object may serve as both source and sink; start/stop it once
    devices: list[DataSource | DataSink] = []
    for dev in (source, sink):
        if dev is not None and all(dev is not seen for seen in devices):
            devices.append(dev)

    def on_deadline(elapsed: float) -> None:
        if tick_deadline_action == "warn":
            logger.warning("tick took %.1f ms (> %.1f ms deadline)", elapsed * 1e3, max_tick_s * 1e3)
            return
        logger.error("tick took %.1f ms (> %.1f ms deadline); stopping arm",
                     elapsed * 1e3, max_tick_s * 1e3)
        try:
            arm.stop()
        finally:
            abort = getattr(sink, "abort", None)
            if callable(abort):
                abort()

    deadline = _TickDeadline(max_tick_s, on_deadline)

    def _raise_if_tripped() -> None:
        if deadline.tripped and tick_deadline_action == "stop":
            raise SafetyError(f"tick ran past max_tick_s ({max_tick_s * 1e3:.1f} ms); arm stopped.")
    attempted: list[DataSource | DataSink] = []  # start() called, even if it raised
    servo_on = False
    ticks = 0
    data_seq = 0
    last_ts: float | None = None
    warned_no_age = False
    reason: Literal["done", "interrupted"] = "done"
    finished = False  # left through Command(done=True)
    started = time.perf_counter()
    try:
        if manage_devices:
            for dev in devices:
                attempted.append(dev)
                dev.start()

        next_tick = time.perf_counter()
        started = time.perf_counter()
        while True:
            if stop_event is not None and stop_event.is_set():
                logger.info("stop_event set; stopping robot")
                reason = "interrupted"
                break
            deadline.start()
            try:
                run_control = True
                sample = None
                if source is not None:
                    sample = source.latest()
                    age = None if sample is None else time.perf_counter() - sample.timestamp
                    if age is not None:
                        check_timestamp_age(age)
                    if sample is not None and sample.timestamp != last_ts:
                        data_seq += 1
                        last_ts = sample.timestamp

                    # allow a startup grace equal to one staleness window for first data
                    if sample is None and (time.perf_counter() - started) < max_staleness_s:
                        run_control = False  # waiting for first sample; do not command anything
                    elif watchdog.is_stale(age):
                        arm.stop()
                        raise SafetyError(
                            f"Data stale ({age=}s > {max_staleness_s}s); robot stopped."
                        )

                command = Command()
                if run_control:
                    tick = Tick(
                        data=None if sample is None else sample.data,
                        pose=arm.get_pose() if "pose" in observe else None,
                        joints=arm.get_joint_state() if "joints" in observe else None,
                        t=time.perf_counter() - started,
                        seq=ticks,
                        data_seq=data_seq,
                    )
                    if observe:
                        state_age = arm.get_state_age()
                        if state_age is None:
                            if not warned_no_age:
                                logger.warning("%s does not report state age; tick.pose/joints "
                                               "staleness is unchecked", type(arm).__name__)
                                warned_no_age = True
                        elif state_age > max_pose_age_s:
                            raise SafetyError(
                                f"arm state is {state_age * 1e3:.0f} ms old "
                                f"(> max_pose_age_s {max_pose_age_s * 1e3:.0f} ms)."
                            )

                    command = _as_command(control_fn(tick))
                    ticks += 1
                    _raise_if_tripped()  # the watcher may have stopped the arm meanwhile

                    if command.arm is not None:
                        command.arm = _coerce_arm(command.arm)
                        if isinstance(command.arm, Pose):
                            guard.check(command.arm)
                        if not servo_on:
                            deadline.suspend()  # mode switch may take 100s of ms on xArm
                            arm.begin_servo(period_s=period)
                            servo_on = True
                            deadline.resume()
                    apply_fn(arm, command)
                    _raise_if_tripped()
                    if command.device is not None:
                        if sink is None:
                            raise RuntimeError(
                                "control_fn returned a device command but run_loop "
                                "was given no sink."
                            )
                        sink.send(command.device)
            except SafetyError:
                deadline.finish()
                raise
            except Exception as exc:
                deadline.finish()
                if deadline.tripped and tick_deadline_action == "stop":
                    raise SafetyError("tick ran past max_tick_s; arm stopped.") from exc
                raise
            elapsed = deadline.finish()
            if deadline.tripped and tick_deadline_action == "stop":
                raise SafetyError(
                    f"tick took {elapsed * 1e3:.1f} ms (> max_tick_s {max_tick_s * 1e3:.1f} ms); "
                    "arm stopped."
                )

            if command.done:
                finished = True
                break

            next_tick += period
            now = time.perf_counter()
            sleep = next_tick - now
            if feedback_paced and servo_on:
                # servo_pose's packet wait is the clock; re-anchor to it
                # (sleeping as well slid two clocks and dropped UR cycles).
                if sleep < -feedback_period:
                    logger.warning("control loop running behind by %.1f ms", -sleep * 1000)
                next_tick = now
            elif sleep > 0:
                if stop_event is not None:
                    stop_event.wait(sleep)  # wakes at once on set()
                else:
                    time.sleep(sleep)
            else:
                logger.warning("control loop running behind by %.1f ms", -sleep * 1000)
                next_tick = time.perf_counter()
    except KeyboardInterrupt:
        logger.info("interrupted; stopping robot")
        reason = "interrupted"
    except BaseException as exc:
        try:
            exc.loop_result = LoopResult("error", ticks, time.perf_counter() - started)  # type: ignore[attr-defined]
        except Exception:
            pass
        raise
    finally:
        deadline.close()
        try:
            try:
                if servo_on:
                    try:
                        if finished:
                            _settle_before_end(arm)
                    finally:
                        arm.end_servo()
            finally:
                arm.stop()
        finally:
            for dev in reversed(attempted):
                try:
                    dev.stop()
                except Exception:
                    logger.exception("error stopping device %r", dev)
    return LoopResult(reason, ticks, time.perf_counter() - started)
