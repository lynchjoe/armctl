"""Servo mode, jump guards, run_loop endings and watchdog hardening."""
from __future__ import annotations

import time

import pytest

from armctl.control.loop import Command, LoopResult, run_loop
from armctl.control.sources import Sample
from armctl.core.exceptions import ArmConnectionError, MotionError, SafetyError
from armctl.core.types import JointState, Pose, ServoLimits

P0 = Pose(0.4, 0.0, 0.3, 0.0, 0.0, 0.0)


def at_rest(arm):
    """FakeArm reporting zero joint speeds, so _settle() returns."""
    arm.get_joint_state = lambda: JointState(positions=(0.0,) * 6, velocities=(0.0,) * 6)
    return arm


@pytest.fixture
def arm(fake_arm):
    fake_arm.connect()
    fake_arm.pose = P0
    return at_rest(fake_arm)


def servo_calls(arm) -> list[str]:
    return [c for c in arm.commands if c in ("begin_servo", "servo_pose", "end_servo", "stop")]


# -- servo mode -------------------------------------------------------------

def test_servo_pose_without_begin_servo_raises(arm):
    with pytest.raises(MotionError, match="begin_servo"):
        arm.servo_pose(P0)


def test_stop_ends_servo_mode(arm):
    arm.begin_servo()
    arm.stop()
    with pytest.raises(MotionError):
        arm.servo_pose(P0)


def test_stream_poses_wraps_stream_in_begin_end(arm):
    arm.stream_poses([P0, P0.translated(dx=1e-4)], rate_hz=1000)
    assert servo_calls(arm) == ["begin_servo", "servo_pose", "servo_pose", "end_servo"]
    assert not arm.servo_active


def test_stream_poses_passes_period_to_begin_servo(arm):
    arm.stream_poses([P0], rate_hz=500)
    assert arm.servo_periods == [pytest.approx(1 / 500)]


class FakeClock:
    """Stands in for core/base.py's `time`: sleep advances perf_counter."""

    def __init__(self) -> None:
        self.now = 0.0
        self.sleeps: list[float] = []

    def perf_counter(self) -> float:
        return self.now

    def sleep(self, s: float) -> None:
        self.sleeps.append(s)
        self.now += s


@pytest.fixture
def clock(monkeypatch):
    import armctl.core.base as base
    c = FakeClock()
    monkeypatch.setattr(base, "time", c)
    return c


def timed_servo(arm, clock, costs):
    """servo_pose records its start time and takes costs[i] seconds."""
    starts: list[float] = []
    inner = arm.servo_pose

    def servo_pose(target):
        starts.append(clock.now)
        inner(target)
        clock.now += costs[len(starts) - 1]
    arm.servo_pose = servo_pose
    return starts


def test_stream_poses_paced_backend_adds_no_sleep(fake_arm, clock):
    # UR: servo_pose's own RTDE packet wait is the clock
    fake_arm.connect()
    fake_arm.paces_servo_on_feedback = True
    dt = 1 / 125
    starts = timed_servo(fake_arm, clock, [dt] * 10)
    fake_arm.stream_poses([Pose(0, 0, 0, 0, 0, 0)] * 10, rate_hz=125)
    assert clock.sleeps == []
    assert starts == pytest.approx([i * dt for i in range(10)])


def test_stream_poses_unpaced_backend_sleeps_to_absolute_schedule(fake_arm, clock):
    fake_arm.connect()
    dt = 0.01
    costs = [0.001, 0.006, 0.003, 0.009, 0.0, 0.002]
    starts = timed_servo(fake_arm, clock, costs)
    fake_arm.stream_poses([Pose(0, 0, 0, 0, 0, 0)] * len(costs), rate_hz=1 / dt)
    assert starts == pytest.approx([i * dt for i in range(len(costs))])  # no drift
    assert len(clock.sleeps) == len(costs)


def test_stream_poses_unpaced_resets_schedule_when_behind(fake_arm, clock):
    fake_arm.connect()
    dt = 0.01
    costs = [0.001, 0.035, 0.001, 0.001]  # second call overruns by 2.5 periods
    starts = timed_servo(fake_arm, clock, costs)
    fake_arm.stream_poses([Pose(0, 0, 0, 0, 0, 0)] * len(costs), rate_hz=1 / dt)
    gaps = [b - a for a, b in zip(starts, starts[1:])]
    assert gaps == pytest.approx([dt, 0.035, dt])  # one late step, no catch-up burst


def test_run_loop_settles_before_end_servo_on_done(arm):
    reads = []
    speeds = [(0.01,) * 6] * 3 + [(0.0,) * 6] * 10

    def joint_state():
        reads.append(len(arm.commands))
        return JointState(positions=(0.0,) * 6, velocities=speeds[min(len(reads), len(speeds)) - 1])
    arm.get_joint_state = joint_state
    run_loop(arm, lambda tick: Command(arm=P0, done=tick.seq >= 2), rate_hz=200)
    end = arm.commands.index("end_servo")
    assert len(reads) >= 7 and all(n <= end for n in reads)


def test_run_loop_settle_timeout_still_ends_servo(arm, monkeypatch, caplog):
    def no_settle(*a, **k):
        raise MotionError("arm did not settle")
    monkeypatch.setattr(arm, "settle", no_settle)
    result = run_loop(arm, lambda tick: Command(arm=P0, done=True), rate_hz=200)
    assert result.reason == "done"
    assert servo_calls(arm)[-2:] == ["end_servo", "stop"]
    assert "ending servo mode anyway" in caplog.text


def test_run_loop_does_not_settle_on_error(arm):
    called = []
    arm.settle = lambda *a, **k: called.append(1)

    def fn(tick):
        if tick.seq == 2:
            raise ValueError("boom")
        return Command(arm=P0)
    with pytest.raises(ValueError):
        run_loop(arm, fn, rate_hz=200)
    assert called == [] and servo_calls(arm)[-2:] == ["end_servo", "stop"]


def test_run_loop_passes_period_to_begin_servo(arm):
    run_loop(arm, lambda tick: Command(arm=P0, done=tick.seq >= 1), rate_hz=30)
    assert arm.servo_periods == [pytest.approx(1 / 30)]


def test_stream_poses_ends_servo_on_error(arm):
    def poses():
        yield P0
        raise RuntimeError("boom")

    with pytest.raises(RuntimeError):
        arm.stream_poses(poses(), rate_hz=1000)
    assert arm.commands[-1] == "end_servo"


def test_run_loop_enters_servo_once_and_leaves_before_stop(arm):
    n = {"i": 0}

    def control(tick):
        n["i"] += 1
        if n["i"] == 1:
            return None  # no arm command yet: servo mode must not be entered
        return Command(arm=P0, done=n["i"] >= 4)

    run_loop(arm, control, rate_hz=500)
    calls = servo_calls(arm)
    assert calls.count("begin_servo") == 1
    assert calls == ["begin_servo"] + ["servo_pose"] * 3 + ["end_servo", "stop"]


def test_run_loop_without_arm_commands_never_enters_servo(arm):
    run_loop(arm, lambda tick: Command(done=True), rate_hz=500)
    assert "begin_servo" not in arm.commands and "end_servo" not in arm.commands
    assert arm.commands[-1] == "stop"


# -- jump guards ------------------------------------------------------------

def test_stream_poses_first_step_guard_raises_before_servo(arm):
    with pytest.raises(SafetyError, match="current pose"):
        arm.stream_poses([P0.translated(dz=0.006)])
    assert "begin_servo" not in arm.commands


def test_stream_poses_first_step_limit_is_configurable(arm):
    arm.stream_poses([P0.translated(dz=0.006)], rate_hz=1000,
                     limits=ServoLimits(max_first_step_m=0.01))
    assert "servo_pose" in arm.commands


def test_stream_poses_per_step_guard(arm):
    # default at 100 Hz, 0.1 m/s: 1.5 mm per step
    poses = [P0, P0.translated(dx=0.001), P0.translated(dx=0.001 + 0.002)]
    with pytest.raises(SafetyError, match="previous setpoint"):
        arm.stream_poses(poses, rate_hz=100)
    assert arm.commands.count("servo_pose") == 2
    assert arm.commands[-1] == "end_servo"


def test_step_limit_override():
    assert ServoLimits().step_limit_m(100) == pytest.approx(0.0015)
    assert ServoLimits(max_step_m=0.01).step_limit_m(100) == 0.01


def test_run_loop_first_step_guard(arm):
    with pytest.raises(SafetyError, match="current pose"):
        run_loop(arm, lambda tick: P0.translated(dy=0.02), rate_hz=500)
    assert "begin_servo" not in arm.commands and "servo_pose" not in arm.commands
    assert arm.commands[-1] == "stop"


def test_run_loop_per_step_guard(arm):
    targets = iter([P0, P0.translated(dx=0.05)])
    with pytest.raises(SafetyError, match="previous setpoint"):
        run_loop(arm, lambda tick: next(targets), rate_hz=500)
    assert arm.commands.count("servo_pose") == 1
    assert arm.commands[-2:] == ["end_servo", "stop"]


# -- endings and shorthand --------------------------------------------------

def test_done_returns_loop_result(arm):
    result = run_loop(arm, lambda tick: Command(done=tick.seq == 2), rate_hz=500)
    assert isinstance(result, LoopResult)
    assert result.reason == "done" and result.ticks == 3 and result.elapsed_s > 0


def test_keyboard_interrupt_returns_interrupted(arm):
    def control(tick):
        raise KeyboardInterrupt

    result = run_loop(arm, control, rate_hz=500)
    assert result.reason == "interrupted" and result.ticks == 0
    assert arm.commands[-1] == "stop"


def test_exception_propagates_with_loop_result(arm):
    def control(tick):
        if tick.seq == 1:
            raise ValueError("bad")

    with pytest.raises(ValueError) as info:
        run_loop(arm, control, rate_hz=500)
    assert info.value.loop_result.reason == "error"
    assert info.value.loop_result.ticks == 1


def test_shorthand_returns(arm):
    seen = []

    def control(tick):
        seen.append(tick.seq)
        if tick.seq == 0:
            return None
        if tick.seq == 1:
            return P0
        raise KeyboardInterrupt

    run_loop(arm, control, rate_hz=500)
    assert seen == [0, 1, 2]
    assert arm.commands.count("servo_pose") == 1


def test_shorthand_joint_state(arm):
    q = JointState(positions=(0.0,) * 6)
    run_loop(arm, lambda tick: q if tick.seq == 0 else Command(done=True), rate_hz=500)
    assert "servo_joints" in arm.commands


def test_bad_return_type_raises(arm):
    with pytest.raises(TypeError, match="control_fn returned"):
        run_loop(arm, lambda tick: 42, rate_hz=500)


# -- watchdog hardening -----------------------------------------------------

class StampSource:
    def __init__(self, stamp_fn):
        self.stamp_fn = stamp_fn
        self.started = False

    def start(self):
        self.started = True

    def stop(self):
        self.started = False

    def latest(self):
        return Sample(data=0.0, timestamp=self.stamp_fn())


def test_wall_clock_timestamp_rejected(arm):
    with pytest.raises(SafetyError, match="perf_counter"):
        run_loop(arm, lambda tick: None, source=StampSource(time.time), rate_hz=500)
    assert arm.commands[-1] == "stop"


def test_zero_timestamp_rejected(arm):
    # an uptime over 1e6 s would make age > 1e6; force it with a fake stamp
    src = StampSource(lambda: time.perf_counter() - 2e6)
    with pytest.raises(SafetyError, match="perf_counter"):
        run_loop(arm, lambda tick: None, source=src, rate_hz=500)


class AbortSink:
    def __init__(self):
        self.aborted = False
        self.sent = []

    def start(self): ...
    def stop(self): ...

    def send(self, data):
        self.sent.append(data)

    def abort(self):
        self.aborted = True


def test_slow_tick_stops_arm_and_aborts_sink(arm):
    sink = AbortSink()

    def control(tick):
        time.sleep(0.05)
        return Command(device=1)

    with pytest.raises(SafetyError, match="max_tick_s"):
        run_loop(arm, control, sink=sink, rate_hz=200, max_tick_s=0.01)
    assert sink.aborted
    assert sink.sent == []  # tripped before send
    assert "stop" in arm.commands


def test_hung_tick_stops_arm_while_still_hung(arm):
    """The watcher thread must act during the hang, not after it."""
    sink = AbortSink()
    seen = {}

    def control(tick):
        time.sleep(0.1)
        seen["stopped_during_hang"] = "stop" in arm.commands
        seen["aborted_during_hang"] = sink.aborted

    with pytest.raises(SafetyError):
        run_loop(arm, control, sink=sink, rate_hz=200, max_tick_s=0.01)
    assert seen == {"stopped_during_hang": True, "aborted_during_hang": True}


def test_slow_tick_warn_only(arm):
    def control(tick):
        time.sleep(0.02)
        return Command(done=tick.seq == 1)

    result = run_loop(arm, control, rate_hz=200, max_tick_s=0.005,
                      tick_deadline_action="warn")
    assert result.reason == "done"


class Dev:
    def __init__(self, fail=False):
        self.fail = fail
        self.started = False
        self.stopped = False

    def start(self):
        if self.fail:
            raise OSError("no device")
        self.started = True

    def stop(self):
        self.stopped = True

    def latest(self):
        return Sample(data=0.0, timestamp=time.perf_counter())

    def send(self, data): ...


def test_device_start_failure_stops_earlier_device(arm):
    src, snk = Dev(), Dev(fail=True)
    with pytest.raises(OSError):
        run_loop(arm, lambda tick: None, source=src, sink=snk, rate_hz=500)
    assert src.started and src.stopped
    assert arm.commands[-1] == "stop"


def test_stale_arm_state_raises(arm):
    arm.get_state_age = lambda: 1.0
    with pytest.raises(SafetyError, match="arm state"):
        run_loop(arm, lambda tick: None, observe=("pose",), rate_hz=500)


def test_unknown_arm_state_age_is_not_checked(arm):
    arm.get_state_age = lambda: None
    result = run_loop(arm, lambda tick: Command(done=True), observe=("pose",), rate_hz=500)
    assert result.reason == "done"


def test_data_seq_counts_only_new_samples(arm):
    stamps = iter([1.0, 1.0, 2.0, 2.0, 2.0, 3.0])
    base = time.perf_counter()

    class Src:
        def start(self): ...
        def stop(self): ...
        def latest(self):
            return Sample(data=0.0, timestamp=base + next(stamps) * 1e-3)

    seen = []

    def control(tick):
        seen.append((tick.seq, tick.data_seq))
        return Command(done=tick.seq == 5)

    run_loop(arm, control, source=Src(), rate_hz=500, max_staleness_s=1.0)
    assert seen == [(0, 1), (1, 1), (2, 2), (3, 2), (4, 2), (5, 3)]


# -- context manager teardown ------------------------------------------------

def test_exit_suppresses_connection_error_while_unwinding(fake_arm, caplog):
    fake_arm.stop_error = ArmConnectionError("link down")
    with pytest.raises(ValueError, match="original"):
        with fake_arm:
            raise ValueError("original")
    assert not fake_arm.is_connected                     # disconnect still ran
    assert "teardown failed" in caplog.text


def test_exit_raises_connection_error_on_clean_exit(fake_arm):
    fake_arm.stop_error = ArmConnectionError("link down")
    with pytest.raises(ArmConnectionError):
        with fake_arm:
            pass
    assert not fake_arm.is_connected


def test_exit_does_not_suppress_other_errors(fake_arm):
    fake_arm.stop_error = RuntimeError("bug")
    with pytest.raises(RuntimeError, match="bug"):
        with fake_arm:
            raise ValueError("original")


# -- Pose duck-typing ----------------------------------------------------------

class DuckPose:
    def __init__(self, x, y, z, rx, ry, rz):
        self.x, self.y, self.z, self.rx, self.ry, self.rz = x, y, z, rx, ry, rz


def test_pose_coerce():
    import numpy as np
    assert Pose.coerce(P0) is P0
    assert Pose.coerce(DuckPose(*P0)) == P0
    assert Pose.coerce(list(P0)) == P0
    assert Pose.coerce(np.array(list(P0))) == P0
    assert Pose.from_vec((1, 2, 3, 4, 5, 6)) == Pose(1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
    for bad in (None, 3.0, "abcdef", [0.0] * 5, object()):
        with pytest.raises(TypeError, match="cannot make a Pose"):
            Pose.coerce(bad)


def test_stream_poses_accepts_duck_poses(arm):
    arm.stream_poses([DuckPose(*P0), list(P0.translated(dx=1e-4))], rate_hz=1000)
    assert arm.commands.count("servo_pose") == 2
    assert arm.pose == P0.translated(dx=1e-4)


def test_run_loop_accepts_duck_poses(arm):
    seen = []
    inner = arm.servo_pose
    arm.servo_pose = lambda t: (seen.append(t), inner(t))
    targets = iter([DuckPose(*P0), Command(arm=list(P0.translated(dx=1e-4)), done=True)])
    run_loop(arm, lambda tick: next(targets), rate_hz=500)
    assert seen == [P0, P0.translated(dx=1e-4)]
    assert all(type(t) is Pose for t in seen)


def test_run_loop_duck_pose_still_guarded(arm):
    with pytest.raises(SafetyError, match="current pose"):
        run_loop(arm, lambda tick: DuckPose(*P0.translated(dz=0.02)), rate_hz=500)


def test_run_loop_rejects_non_pose_arm_setpoint(arm):
    with pytest.raises(TypeError, match="for the arm"):
        run_loop(arm, lambda tick: Command(arm="nope"), rate_hz=500)


# -- run_loop pacing on feedback-paced backends --------------------------------

PACKET = 1 / 125


@pytest.fixture
def loop_clock(monkeypatch):
    import armctl.control.loop as loop
    c = FakeClock()
    c.now = 0.003  # off the packet grid, as on the real arm
    monkeypatch.setattr(loop, "time", c)
    return c


def packet_servo(arm, clock):
    """servo_pose blocks until the next packet (multiples of PACKET), like UR's
    wait_fresh. Returns the list of packet indices each call consumed."""
    packets: list[int] = []
    inner = arm.servo_pose

    def servo_pose(target):
        k = int(clock.now / PACKET + 1e-9) + 1  # epsilon: k*PACKET/PACKET may floor to k-1
        clock.now = k * PACKET
        packets.append(k)
        inner(target)
    arm.servo_pose = servo_pose
    return packets


def run_paced(arm, rate_hz, n=20):
    return run_loop(arm, lambda tick: Command(arm=P0, done=tick.seq == n - 1),
                    rate_hz=rate_hz, max_tick_s=1.0)


@pytest.mark.parametrize("paced", [True, False])
def test_run_loop_125hz_feedback_paced_skips_sleep(arm, loop_clock, paced):
    arm.paces_servo_on_feedback = paced
    arm.feedback_period_s = PACKET if paced else None
    packets = packet_servo(arm, loop_clock)
    run_paced(arm, 125)
    if paced:
        assert loop_clock.sleeps == []
    else:
        assert len(loop_clock.sleeps) == 19  # the double pacing paced mode avoids
    assert packets == list(range(packets[0], packets[0] + 20))  # no packet skipped


@pytest.mark.parametrize("paced", [True, False])
def test_run_loop_30hz_keeps_absolute_schedule(arm, loop_clock, paced):
    arm.paces_servo_on_feedback = paced
    arm.feedback_period_s = PACKET
    packets = packet_servo(arm, loop_clock)
    run_paced(arm, 30)
    assert len(loop_clock.sleeps) == 19
    assert all(s > 0.02 for s in loop_clock.sleeps)  # ~24 ms between ticks
    # mean rate stays 30 Hz: 19 periods span ~19/30 s of packets
    assert (packets[-1] - packets[0]) * PACKET == pytest.approx(19 / 30, abs=PACKET)


def test_run_loop_paced_without_feedback_period_uses_loop_period(arm, loop_clock):
    arm.paces_servo_on_feedback = True  # feedback_period_s None
    packet_servo(arm, loop_clock)
    run_paced(arm, 125)
    assert loop_clock.sleeps == []


# -- orientation jump guard -----------------------------------------------------

def rotated(p: Pose, deg: float, axis: str = "x") -> Pose:
    import numpy as np

    from armctl.core.transforms import matrix_to_rotvec, rotvec_to_matrix, rotx, roty, rotz
    R = rotvec_to_matrix([p.rx, p.ry, p.rz]) @ {"x": rotx, "y": roty, "z": rotz}[axis](np.radians(deg))
    return Pose(p.x, p.y, p.z, *matrix_to_rotvec(R))


def test_rot_step_limit_default():
    assert ServoLimits().step_limit_rad(125) == pytest.approx(1.5 * 0.5 / 125)
    assert ServoLimits(max_step_rad=0.1).step_limit_rad(125) == 0.1


def test_constant_orientation_passes(arm):
    tilted = Pose(0.4, 0.0, 0.3, 2.9, 0.4, -0.1)  # tool roughly facing down
    arm.pose = tilted
    arm.stream_poses([tilted.translated(dx=i * 1e-4) for i in range(20)], rate_hz=125)
    assert arm.commands.count("servo_pose") == 20


def test_orientation_near_pi_sign_flip_passes(arm):
    import math
    a = Pose(0.4, 0.0, 0.3, math.pi - 1e-3, 0.0, 0.0)
    b = Pose(0.4, 0.0, 0.3, -(math.pi + 1e-3), 0.0, 0.0)  # same rotation
    arm.pose = a
    arm.stream_poses([a, b, a], rate_hz=125)
    assert arm.commands.count("servo_pose") == 3


def test_first_pose_wrist_snap_raises(arm):
    with pytest.raises(SafetyError, match=r"rotated 5\.00 deg from the arm's current pose"):
        arm.stream_poses([rotated(P0, 5, "z")], rate_hz=125)
    assert "begin_servo" not in arm.commands


def test_per_step_rotation_jump_raises(arm):
    poses = [P0, rotated(P0, 0.2), rotated(rotated(P0, 0.2), 2.0, "y")]
    with pytest.raises(SafetyError, match=r"rotated 2\.00 deg from the previous setpoint"):
        arm.stream_poses(poses, rate_hz=125)
    assert arm.commands.count("servo_pose") == 2


def test_run_loop_per_step_rotation_jump_raises(arm):
    targets = iter([P0, rotated(P0, 2.0)])
    with pytest.raises(SafetyError, match="deg from the previous setpoint"):
        run_loop(arm, lambda tick: next(targets), rate_hz=125)
    assert arm.commands.count("servo_pose") == 1
