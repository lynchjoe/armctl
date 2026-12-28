import pytest

from armctl.control.loop import Command, run_loop
from armctl.core.exceptions import SafetyError
from armctl.core.types import Pose


def _stop_after(ticks: dict, n: int) -> None:
    ticks["n"] += 1
    if ticks["n"] >= n:
        raise KeyboardInterrupt  # exit the loop cleanly after a few ticks


TARGET = Pose(0.4, 0.0, 0.3, 0.0, 0.0, 0.0)


def test_device_drives_arm(fake_arm, fake_source):
    fake_arm.connect()
    fake_arm.pose = TARGET  # within the first-step guard
    ticks = {"n": 0}

    def control(tick):
        _stop_after(ticks, 3)
        assert tick.data == 0.0  # sample data reaches the control fn
        return Command(arm=TARGET)

    run_loop(fake_arm, control, source=fake_source, rate_hz=200, max_staleness_s=1.0)

    assert "servo_pose" in fake_arm.commands  # setpoint was applied
    assert fake_arm.commands[-1] == "stop"     # always stops on exit
    assert not fake_source.started             # source stopped on exit


def test_arm_drives_device(fake_arm, fake_device):
    fake_arm.connect()
    ticks = {"n": 0}

    def control(tick):
        _stop_after(ticks, 3)
        assert tick.data is None  # no source configured
        return Command(device=(tick.pose.x, tick.pose.y, tick.pose.z))

    run_loop(fake_arm, control, sink=fake_device, observe=("pose",), rate_hz=200)

    assert fake_device.sent == [(0, 0, 0), (0, 0, 0)]
    assert "servo_pose" not in fake_arm.commands  # nothing commanded to the arm
    assert fake_arm.commands[-1] == "stop"


def test_two_way_street(fake_arm, fake_device):
    fake_arm.connect()
    fake_arm.pose = TARGET
    ticks = {"n": 0}

    def control(tick):
        _stop_after(ticks, 3)
        return Command(
            arm=TARGET,
            device={"frame": tick.data, "joints": tick.joints.positions},
        )

    run_loop(
        fake_arm, control,
        source=fake_device, sink=fake_device, observe=("joints",),
        rate_hz=200, max_staleness_s=1.0,
    )

    assert "servo_pose" in fake_arm.commands
    assert len(fake_device.sent) == 2
    assert fake_device.sent[0] == {"frame": 0.0, "joints": (0.0,) * 6}
    assert not fake_device.started  # shared source/sink stopped exactly once


def test_stale_source_stops_arm(fake_arm):
    fake_arm.connect()

    class NeverSource:
        def start(self) -> None: ...
        def stop(self) -> None: ...
        def latest(self):
            return None

    with pytest.raises(SafetyError):
        run_loop(
            fake_arm, lambda tick: None,
            source=NeverSource(), rate_hz=500, max_staleness_s=0.01,
        )
    assert fake_arm.commands[-1] == "stop"


def test_device_command_without_sink_raises(fake_arm, fake_source):
    fake_arm.connect()

    with pytest.raises(RuntimeError, match="no sink"):
        run_loop(
            fake_arm, lambda tick: Command(device=1),
            source=fake_source, rate_hz=200, max_staleness_s=1.0,
        )
    assert fake_arm.commands[-1] == "stop"


def test_stop_event_ends_loop_on_worker_thread(fake_arm, fake_device):
    """KeyboardInterrupt only reaches the main thread; stop_event is the
    off-main-thread stop, through the same cleanup."""
    import threading
    import time

    fake_arm.connect()
    fake_arm.pose = TARGET
    stop = threading.Event()
    out = {}

    def control(tick):
        return Command(arm=TARGET, device=tick.seq)

    def target():
        out["r"] = run_loop(fake_arm, control, source=fake_device, sink=fake_device,
                            rate_hz=100, max_staleness_s=1.0, stop_event=stop)

    th = threading.Thread(target=target, name="armctl-control", daemon=True)
    th.start()
    time.sleep(0.1)
    t0 = time.perf_counter()
    stop.set()
    th.join(timeout=1.0)
    assert not th.is_alive() and time.perf_counter() - t0 < 0.1
    assert out["r"].reason == "interrupted" and out["r"].ticks > 0
    assert fake_arm.commands[-2:] == ["end_servo", "stop"]  # no settle on interrupt
    assert not fake_device.started


def test_stop_event_set_before_start(fake_arm):
    import threading
    fake_arm.connect()
    stop = threading.Event()
    stop.set()
    r = run_loop(fake_arm, lambda tick: None, rate_hz=100, stop_event=stop)
    assert r.reason == "interrupted" and r.ticks == 0
    assert fake_arm.commands[-1] == "stop"
