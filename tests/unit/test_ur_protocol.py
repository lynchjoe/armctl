"""URArm against a fake RTDE connection that models armctl_lib.script.

FakeRTDE stands in for rtde.RTDE; its receive() advances a small model of the
robot program one controller cycle per call: seq handshake, a motion that
finishes after a few cycles (or never), stop on a cmd_mode/cmd_seq change,
latched faults, and program/safety state. The real rtde_config and serialize
modules parse recipes.xml, so the register map is exercised too.
"""
from __future__ import annotations

import threading
import time
from collections import defaultdict
from types import SimpleNamespace

import pytest
from rtde import rtde_config
from rtde import serialize as rtde_serialize

from armctl.backends.universal_robots import driver
from armctl.backends.universal_robots.config import URConfig
from armctl.backends.universal_robots.driver import (
    URArm,
    URMoveModes,
    URRobotFault,
    URRobotState,
    URRuntimeState,
    URSafetyMode,
    move_timeout,
    trapezoid_time,
)
from armctl.core.exceptions import ArmConnectionError, MotionError, SafetyError
from armctl.core.types import MotionParams, Pose

MODE = "input_int_register_1"
SEQ = "input_int_register_4"
RESET = "input_int_register_3"
HEARTBEAT = "input_int_register_0"
SETP = [f"input_double_register_{i}" for i in range(6)]

START_POSE = [0.4, -0.1, 0.3, 0.0, 3.14, 0.0]
PARAMS = MotionParams(velocity=0.1, acceleration=1.0, blend_radius=0.0)


class FakeRTDE:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.regs: dict[str, float] = defaultdict(int)
        self.out = {0: 0, 1: 0, 2: 7, 3: 7}      # program already acked seq 7
        self.regs[SEQ] = 7
        self.last_seq = 7
        self.runtime_state = URRuntimeState.PLAYING
        self.robot_mode = 7
        self.safety_mode = URSafetyMode.NORMAL
        self.fault = 0
        self.pose = list(START_POSE)
        self.speed_fraction: float | None = 1.0   # None: field absent from the packet
        self.move_cycles = 3
        self.finish = True
        self.active: list | None = None          # [seq, mode, cycles_left]
        self.commands: list[tuple[int, int, list[float]]] = []  # (seq, mode, setp at start)
        self.sent: list[dict] = []               # every input packet, in order
        self.send_hook = None
        self.frequency = None
        self.output_ok = True
        self.start_ok = True
        self.refuse: set[str] = set()
        self._recipe_id = 0
        self.settle_cycles = 0                   # packets of nonzero qd after DONE
        self._coasting = 0
        self.packets = 0
        self.quiet_since: int | None = None      # first qd==0 packet after coasting

    # -- rtde.RTDE surface --------------------------------------------------
    def connect(self):
        pass

    def disconnect(self):
        pass

    def send_output_setup(self, names, types, frequency=125):
        self.frequency = frequency
        return self.output_ok

    def send_input_setup(self, names, types):
        if any(n in self.refuse for n in names):
            return None
        self._recipe_id += 1
        return rtde_serialize.DataObject.create_empty(names, self._recipe_id)

    def send_start(self):
        return self.start_ok

    def send(self, obj):
        if self.send_hook is not None:
            r = self.send_hook(obj)
            if r is not None:
                return r
        fields = {k: v for k, v in obj.__dict__.items() if k.startswith("input_")}
        with self.lock:
            self.regs.update(fields)
            self.sent.append(fields)
        return True

    def receive(self):
        time.sleep(0.002)
        with self.lock:
            self.step()
            self.packets += 1
            qd = 0.0
            if self._coasting > 0:
                qd = 0.01
                self._coasting -= 1
                if self._coasting == 0:
                    self.quiet_since = self.packets + 1
            extra = ({} if self.speed_fraction is None
                     else {"target_speed_fraction": self.speed_fraction})
            return SimpleNamespace(
                **extra,
                timestamp=time.perf_counter(),
                runtime_state=self.runtime_state,
                robot_mode=self.robot_mode,
                safety_mode=self.safety_mode,
                actual_q=[0.0] * 6,
                actual_qd=[qd] * 6,
                packet=self.packets,
                actual_TCP_force=[0.0] * 6,
                actual_TCP_pose=list(self.pose),
                actual_TCP_speed=[0.0] * 6,
                output_int_register_0=self.out[0],
                output_int_register_1=self.fault,
                output_int_register_2=self.out[2],
                output_int_register_3=self.out[3],
            )

    # -- robot program model (armctl_main / armctl_run) -------------------
    def _finish(self, seq, outcome):
        self.out[0] = outcome
        self.out[3] = seq
        self.active = None

    def step(self):
        if self.runtime_state != URRuntimeState.PLAYING:
            return
        if self.fault and self.regs[RESET]:
            self.fault = 0
        if self.active is not None:
            seq, mode, left = self.active
            if self.regs[MODE] != mode or self.regs[SEQ] != seq:
                self._finish(seq, URRobotState.STOPPED)
            elif mode != URMoveModes.SERVOJ and self.finish:
                self.active[2] = left - 1
                if self.active[2] <= 0:
                    if mode == URMoveModes.MOVEL:
                        self.pose = [self.regs[r] for r in SETP]
                    self._finish(seq, URRobotState.DONE)
                    self._coasting = self.settle_cycles
            return
        seq = self.regs[SEQ]
        if seq == self.last_seq:
            return
        self.last_seq = seq
        mode = self.regs[MODE]
        self.commands.append((seq, mode, [self.regs[r] for r in SETP]))
        if self.fault:
            self.out[2] = seq
            self._finish(seq, URRobotState.REJECTED)
        elif mode in (URMoveModes.MOVEL, URMoveModes.MOVEJ, URMoveModes.SERVOJ):
            self.out[0] = URRobotState.RUNNING
            self.out[2] = seq
            self.active = [seq, mode, self.move_cycles]
        elif mode == URMoveModes.IDLE:
            self.out[2] = seq
            self._finish(seq, URRobotState.IDLE)
        else:
            self.fault = URRobotFault.BAD_COMMAND
            self.out[2] = seq
            self._finish(seq, URRobotState.REJECTED)


@pytest.fixture
def fake(monkeypatch) -> FakeRTDE:
    fk = FakeRTDE()
    exc = type("RTDEException", (Exception,), {})
    mod = SimpleNamespace(RTDE=lambda hostname, port: fk, RTDEException=exc)
    monkeypatch.setattr(driver, "_load_sdk", lambda: (mod, rtde_config, rtde_serialize))
    monkeypatch.setattr(driver, "Dashboard", _StubDashboard)  # no network (test_ur_dashboard.py)
    return fk


class _StubDashboard:
    def __init__(self, host, port=29999, timeout_s=2.0): ...
    def __enter__(self): return self
    def __exit__(self, *exc): ...
    def program_state(self): return ("PLAYING", "armctl.urp")
    def loaded_program(self): return "/programs/armctl.urp"
    def stop_program(self, timeout_s=3.0): ...


@pytest.fixture
def arm(fake):
    a = URArm(URConfig(host="sim", heartbeat_hz=50.0, state_timeout_s=0.5))
    a.connect()
    yield a
    a.disconnect()


def wait_until(pred, timeout=1.0):
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < timeout:
        if pred():
            return True
        time.sleep(0.005)
    return False


def target(dx=0.01) -> Pose:
    return Pose.from_vec(START_POSE).translated(dx=dx)


# --------------------------------------------------------------------------
# connect / setup
# --------------------------------------------------------------------------

def test_connect_passes_frequency_and_continues_from_robot_seq(fake):
    a = URArm(URConfig(host="sim", frequency=100.0))
    a.connect()
    try:
        assert fake.frequency == 100.0
        assert a._seq == 7
    finally:
        a.disconnect()


@pytest.mark.parametrize("breakage", ["output", "input", "start"])
def test_connect_raises_when_rtde_refuses_setup(fake, breakage):
    if breakage == "output":
        fake.output_ok = False
    elif breakage == "input":
        fake.refuse.add(SEQ)
    else:
        fake.start_ok = False
    with pytest.raises(ArmConnectionError):
        URArm(URConfig(host="sim")).connect()


def test_send_returning_false_raises(arm, fake):
    fake.send_hook = lambda obj: False
    with pytest.raises(ArmConnectionError):
        arm.move_pose(target(), PARAMS)
    assert not arm.is_connected


# --------------------------------------------------------------------------
# seq handshake
# --------------------------------------------------------------------------

def test_move_pose_waits_for_its_own_seq(arm, fake):
    arm.move_pose(target(), PARAMS)
    assert [c[:2] for c in fake.commands] == [(8, URMoveModes.MOVEL)]
    assert fake.out[3] == 8
    assert arm.get_pose().x == pytest.approx(target().x)


def test_move_pose_returns_after_quiet_packets(arm, fake):
    """DONE then a few packets of nonzero qd: return only after SETTLE_PACKETS quiet."""
    fake.settle_cycles = 5
    arm.move_pose(target(), PARAMS)
    assert fake.quiet_since is not None
    assert arm._state.packet >= fake.quiet_since + driver.SETTLE_PACKETS - 1
    assert all(v == 0.0 for v in arm._state.actual_qd)


def test_move_joints_settles_too(arm, fake):
    from armctl.core.types import JointState
    fake.settle_cycles = 5
    arm.move_joints(JointState(positions=(0.1,) * 6), PARAMS)
    assert arm._state.packet >= fake.quiet_since + driver.SETTLE_PACKETS - 1


def test_settle_false_returns_at_done(arm, fake):
    fake.settle_cycles = 50
    arm.move_pose(target(), PARAMS, settle=False)
    assert fake.quiet_since is None


def test_settle_timeout_warns_and_returns(arm, fake, monkeypatch, caplog):
    monkeypatch.setattr(driver, "SETTLE_TIMEOUT_S", 0.05)
    fake.settle_cycles = 10_000
    with caplog.at_level("WARNING"):
        arm.move_pose(target(), PARAMS)
    assert "still moving" in caplog.text
    assert arm.get_pose().x == pytest.approx(target().x)


def test_target_lands_before_seq(arm, fake):
    """The robot reads setp when it sees the seq change, so setp must be first."""
    t = target(0.02)
    arm.move_pose(t, PARAMS)
    assert fake.commands[0][2] == pytest.approx(list(t))


def test_back_to_back_moves_both_execute(arm, fake):
    """R3: no IDLE in between, no sleep — the seq change alone triggers each."""
    arm.move_pose(target(0.01), PARAMS)
    arm.move_pose(target(0.02), PARAMS)
    arm.move_pose(target(0.01), PARAMS)
    assert [c[0] for c in fake.commands] == [8, 9, 10]


def test_single_moves_force_blend_zero(arm, fake):
    arm.move_pose(target(), MotionParams(velocity=0.1, acceleration=1.0, blend_radius=0.05))
    assert fake.regs["input_double_register_46"] == 0.0


def test_wait_for_done_times_out_and_stops(arm, fake, monkeypatch):
    monkeypatch.setattr(driver, "MOVE_TIMEOUT_MARGIN_S", 0.05)
    monkeypatch.setattr(driver, "MOVE_TIMEOUT_FLOOR_S", 0.0)
    fake.finish = False
    t0 = time.perf_counter()
    with pytest.raises(MotionError, match="timed out"):
        arm.move_pose(target(0.01), PARAMS)
    elapsed = time.perf_counter() - t0
    assert elapsed < 1.0
    assert fake.regs[MODE] == URMoveModes.IDLE            # stop was sent
    assert wait_until(lambda: fake.out[0] == URRobotState.STOPPED)


def test_trapezoid_time():
    # triangular: never reaches v
    assert trapezoid_time(0.001, 0.1, 1.0) == pytest.approx(2 * (0.001 / 1.0) ** 0.5)
    # trapezoidal: d/v + v/a
    assert trapezoid_time(0.5, 0.1, 1.0) == pytest.approx(5.0 + 0.1)
    assert trapezoid_time(0.0, 0.1, 1.0) == 0.0
    assert move_timeout(2.0) == pytest.approx(2.0 * 1.5 + 1.0)
    assert move_timeout(0.1) == 3.0                       # floor
    assert move_timeout(2.0, 0.0) == pytest.approx(2.0 / 0.05 * 1.5 + 1.0)
    with pytest.raises(ValueError):
        trapezoid_time(0.1, 0.0, 1.0)


def _timeout_of_move(arm, monkeypatch, params, dx=0.01) -> float:
    seen = []
    real = arm._wait_for_done
    monkeypatch.setattr(arm, "_wait_for_done", lambda seq, t: (seen.append(t), real(seq, t)))
    arm.move_pose(target(dx), params)
    return seen[0]


SLOW = MotionParams(velocity=0.02, acceleration=0.1, blend_radius=0.0)  # the hardware case


def test_timeout_scales_with_the_speed_slider(arm, fake, monkeypatch):
    est = trapezoid_time(0.01, 0.02, 0.1)
    fake.speed_fraction = 0.2
    assert wait_until(lambda: arm.speed_fraction() == 0.2)
    t = _timeout_of_move(arm, monkeypatch, SLOW)
    assert t == pytest.approx(est * 5 * 1.5 + 1.0)
    assert t > 3.5                                        # observed hardware duration


def test_timeout_falls_back_when_speed_fraction_missing(arm, fake, monkeypatch, caplog):
    fake.speed_fraction = None
    assert wait_until(lambda: not hasattr(arm._states.latest(), "target_speed_fraction"))
    with caplog.at_level("WARNING"):
        t = _timeout_of_move(arm, monkeypatch, PARAMS, dx=0.5)
    assert t == pytest.approx(trapezoid_time(0.5, 0.1, 1.0) * 1.5 + 1.0)
    assert "target_speed_fraction" in caplog.text


def test_timeout_floor_applies_to_a_tiny_move(arm, fake, monkeypatch):
    assert _timeout_of_move(arm, monkeypatch, PARAMS, dx=0.0005) == 3.0


def test_rotation_only_move_gets_a_rotation_based_timeout():
    start = list(START_POSE)
    rotated = Pose(*start[:3], 0.0, 3.14 - 1.0, 0.0)    # 1 rad about y
    est = URArm._movel_estimate(start, rotated, PARAMS)
    assert est == pytest.approx(trapezoid_time(1.0, 0.1, 1.0), rel=1e-3)


# --------------------------------------------------------------------------
# stop
# --------------------------------------------------------------------------

def test_stop_interrupts_a_running_move(arm, fake):
    fake.finish = False
    errors: list[BaseException] = []

    def mover():
        try:
            arm.move_pose(target(0.2), PARAMS)
        except BaseException as e:      # noqa: BLE001 - collected for the assert
            errors.append(e)

    th = threading.Thread(target=mover)
    th.start()
    assert wait_until(lambda: fake.active is not None)
    arm.stop()
    th.join(2.0)
    assert not th.is_alive()
    assert len(errors) == 1 and isinstance(errors[0], MotionError)
    assert "interrupted" in str(errors[0])


def test_stop_raises_when_the_write_fails(arm, fake):
    def boom(obj):
        raise OSError("socket gone")
    fake.send_hook = boom
    with pytest.raises(ArmConnectionError):
        arm.stop()


def test_stop_writes_but_raises_when_already_disconnected(arm, fake):
    arm._connected = False
    with pytest.raises(ArmConnectionError, match="may not have reached"):
        arm.stop()
    assert fake.sent[-1] == {MODE: URMoveModes.IDLE}


# --------------------------------------------------------------------------
# program / safety / fault awareness
# --------------------------------------------------------------------------

def test_program_not_playing_refuses_moves(arm, fake):
    fake.runtime_state = URRuntimeState.STOPPED
    time.sleep(0.01)
    with pytest.raises(MotionError, match="not playing"):
        arm.move_pose(target(), PARAMS)
    assert fake.commands == []                            # nothing was triggered


def test_program_stopping_mid_move_raises(arm, fake):
    fake.finish = False
    threading.Timer(0.05, lambda: setattr(fake, "runtime_state",
                                          URRuntimeState.STOPPED)).start()
    with pytest.raises(MotionError, match="not playing"):
        arm.move_pose(target(0.2), PARAMS)


def test_protective_stop_raises_safety_error(arm, fake):
    fake.safety_mode = URSafetyMode.PROTECTIVE_STOP
    time.sleep(0.01)
    with pytest.raises(SafetyError):
        arm.move_pose(target(), PARAMS)


def test_latched_fault_blocks_moves_until_reset(arm, fake):
    fake.fault = URRobotFault.BAD_COMMAND
    time.sleep(0.01)
    with pytest.raises(MotionError, match="reset_faults"):
        arm.move_pose(target(), PARAMS)
    arm.reset_faults(timeout=0.5)
    assert fake.fault == 0
    assert fake.regs[RESET] == 0                          # not left latched high
    arm.move_pose(target(), PARAMS)


def test_reset_faults_times_out_and_clears_register(arm, fake):
    fake.fault = URRobotFault.BAD_COMMAND
    fake.runtime_state = URRuntimeState.STOPPED          # robot cannot clear it
    with pytest.raises(MotionError, match="timed out"):
        arm.reset_faults(timeout=0.05)
    assert fake.regs[RESET] == 0


# --------------------------------------------------------------------------
# heartbeat
# --------------------------------------------------------------------------

def test_heartbeat_pings_the_watchdog_register(arm, fake):
    assert wait_until(lambda: fake.regs[HEARTBEAT] >= 3)


def test_heartbeat_thread_death_marks_connection_lost(arm, fake, caplog):
    def boom(obj):
        if HEARTBEAT in obj.__dict__:
            raise RuntimeError("unexpected")
    fake.send_hook = boom
    assert wait_until(lambda: not arm.is_connected)
    assert not arm._heartbeat_thread.is_alive()
    with pytest.raises(ArmConnectionError):
        arm.move_pose(target(), PARAMS)


# --------------------------------------------------------------------------
# servo
# --------------------------------------------------------------------------

def test_begin_servo_seeds_setp_before_entering_servo_mode(arm, fake):
    fake.sent.clear()
    arm.begin_servo(period_s=0.01)
    try:
        seed = next(i for i, p in enumerate(fake.sent) if SETP[0] in p)
        mode = next(i for i, p in enumerate(fake.sent) if p.get(MODE) == URMoveModes.SERVOJ)
        assert seed < mode
        assert fake.commands[-1][2] == pytest.approx(START_POSE)
        assert fake.regs["input_double_register_43"] == pytest.approx(0.01)
        assert arm.servo_active
    finally:
        arm.end_servo()


def test_servo_pose_requires_begin_servo(arm):
    with pytest.raises(MotionError, match="begin_servo"):
        arm.servo_pose(target())


def test_end_servo_waits_for_the_robot_and_is_idempotent(arm, fake):
    arm.begin_servo()
    arm.servo_pose(target(0.001))
    assert fake.regs[SETP[0]] == pytest.approx(target(0.001).x)
    seq = fake.commands[-1][0]
    arm.end_servo()
    assert fake.out[3] == seq and fake.out[0] == URRobotState.STOPPED
    assert not arm.servo_active
    arm.end_servo()                                       # second call is a no-op
    with pytest.raises(MotionError):
        arm.servo_pose(target())


def test_servo_pose_raises_when_program_stops(arm, fake):
    arm.begin_servo()
    fake.runtime_state = URRuntimeState.STOPPED
    with pytest.raises(MotionError, match="not playing"):
        for _ in range(5):
            arm.servo_pose(target(0.001))
    arm._servo_active = False                             # skip end_servo's wait
    arm._servo_seq = None


def test_stream_poses_sets_servoj_t_from_rate(arm, fake):
    poses = [target(0.0005 * i) for i in range(5)]
    arm.stream_poses(poses, rate_hz=100)
    assert fake.regs["input_double_register_43"] == pytest.approx(0.01)
    assert fake.commands[-1][1] == URMoveModes.SERVOJ
    assert fake.out[0] == URRobotState.STOPPED            # left servo mode
    assert not arm.servo_active


def test_run_loop_sets_servoj_t_from_loop_rate(arm, fake):
    from armctl.control.loop import Command, run_loop

    def control(tick):
        return Command(arm=target(0.0005), done=tick.seq >= 2)

    run_loop(arm, control, rate_hz=30, max_tick_s=1.0)
    assert fake.regs["input_double_register_43"] == pytest.approx(1 / 30)
    assert not arm.servo_active


def test_stop_ends_servo_mode(arm, fake):
    arm.begin_servo()
    arm.stop()
    assert not arm.servo_active
    assert wait_until(lambda: fake.out[0] == URRobotState.STOPPED)


# --------------------------------------------------------------------------
# teardown
# --------------------------------------------------------------------------

def test_disconnect_zeros_registers_even_when_marked_disconnected(fake):
    a = URArm(URConfig(host="sim"))
    a.connect()
    a.move_pose(target(), PARAMS)
    seq = fake.regs[SEQ]
    a._connected = False
    a.disconnect()
    assert fake.regs[MODE] == 0
    assert all(fake.regs[r] == 0 for r in SETP)
    assert fake.regs[SEQ] == seq                          # never zeroed
