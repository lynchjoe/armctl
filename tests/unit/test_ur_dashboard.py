"""Dashboard client against a fake socket, and URArm.disconnect() ordering.

FakeServer models the Dashboard server's line protocol (greeting, one reply
line per command line) and a program that leaves PLAYING a few polls after
`stop`. socket.create_connection is monkeypatched; nothing touches the network.
"""
from __future__ import annotations

import socket
import threading
from types import SimpleNamespace

import pytest
from rtde import rtde_config
from rtde import serialize as rtde_serialize

from armctl.backends.universal_robots import dashboard as dash_mod
from armctl.backends.universal_robots import driver
from armctl.backends.universal_robots.config import URConfig
from armctl.backends.universal_robots.dashboard import ALLOWED_COMMANDS, Dashboard
from armctl.backends.universal_robots.driver import URArm, URRuntimeState
from armctl.core.exceptions import ArmConnectionError, MotionError, SafetyError
from tests.unit.test_ur_protocol import FakeRTDE

GREETING = b"Connected: Universal Robots Dashboard Server\n"


class FakeServer:
    def __init__(self) -> None:
        self.state = "PLAYING"
        self.program = "armctl.urp"
        self.safety = "NORMAL"
        self.robot = "RUNNING"
        self.loaded: str | None = "/programs/armctl.urp"
        self.polls_to_stop = 2        # programState replies still PLAYING after stop
        self.never_stops = False
        self.received: list[str] = []
        self.connections = 0
        self.chunked = False          # deliver replies one byte per recv()
        self.on_command = None        # callback(cmd) for ordering tests
        self.play_fails = False       # reply "Failed to execute: play"
        self._pending_stop: int | None = None

    def reply(self, cmd: str) -> str:
        self.received.append(cmd)
        if self.on_command:
            self.on_command(cmd)
        if cmd == "programState":
            if self._pending_stop is not None:
                if self._pending_stop <= 0 and not self.never_stops:
                    self.state, self._pending_stop = "STOPPED", None
                else:
                    self._pending_stop -= 1
            return f"{self.state} {self.program}"
        if cmd == "stop":
            if self.state == "STOPPED":
                return "Failed to execute: stop"
            self._pending_stop = self.polls_to_stop
            return "Stopped"
        if cmd == "play":
            if self.play_fails or self.safety not in ("NORMAL", "REDUCED"):
                return "Failed to execute: play"
            self.state = "PLAYING"
            return "Starting program"
        if cmd == "safetymode":
            return f"Safetymode: {self.safety}"
        if cmd == "robotmode":
            return f"Robotmode: {self.robot}"
        if cmd == "get loaded program":
            return f"Loaded program: {self.loaded}" if self.loaded else "No program loaded"
        return f"could not understand: '{cmd}'"


class FakeSocket:
    def __init__(self, server: FakeServer) -> None:
        self.server = server
        self.out = bytearray(GREETING)
        self.inbuf = b""
        self.closed = False

    def settimeout(self, t): ...

    def sendall(self, data: bytes) -> None:
        self.inbuf += data
        while b"\n" in self.inbuf:
            line, self.inbuf = self.inbuf.split(b"\n", 1)
            self.out += self.server.reply(line.decode()).encode() + b"\n"

    def recv(self, n: int) -> bytes:
        if not self.out:
            raise socket.timeout("timed out")
        k = 1 if self.server.chunked else n
        chunk, self.out = bytes(self.out[:k]), self.out[k:]
        return chunk

    def close(self) -> None:
        self.closed = True


@pytest.fixture
def server(monkeypatch) -> FakeServer:
    srv = FakeServer()

    def create_connection(addr, timeout=None):
        srv.connections += 1
        srv.addr = addr
        return FakeSocket(srv)

    monkeypatch.setattr(dash_mod.socket, "create_connection", create_connection)
    return srv


@pytest.fixture
def unreachable(monkeypatch):
    def create_connection(addr, timeout=None):
        raise ConnectionRefusedError(61, "Connection refused")

    monkeypatch.setattr(dash_mod.socket, "create_connection", create_connection)


# --------------------------------------------------------------------------
# client
# --------------------------------------------------------------------------

@pytest.mark.parametrize("chunked", [False, True])
def test_greeting_is_consumed_before_first_reply(server, chunked):
    server.chunked = chunked
    with Dashboard("ur", port=29999) as d:
        assert d.greeting.startswith("Connected: Universal Robots Dashboard Server")
        assert d.program_state() == ("PLAYING", "armctl.urp")
    assert server.addr == ("ur", 29999)
    assert server.received == ["programState"]


def test_parses_each_reply(server):
    server.safety, server.robot = "PROTECTIVE_STOP", "IDLE"
    server.state, server.program = "PAUSED", "<unnamed>"
    with Dashboard("ur") as d:
        assert d.program_state() == ("PAUSED", "<unnamed>")
        assert d.safety_mode() == "PROTECTIVE_STOP"
        assert d.robot_mode() == "IDLE"
        assert d.loaded_program() == "/programs/armctl.urp"
        server.loaded = None
        assert d.loaded_program() is None


def test_program_name_with_spaces(server):
    server.program = "my prog.urp"
    with Dashboard("ur") as d:
        assert d.program_state() == ("PLAYING", "my prog.urp")


def test_unexpected_reply_raises(server):
    server.state = "BOGUS"
    with Dashboard("ur") as d, pytest.raises(ArmConnectionError, match="unexpected"):
        d.program_state()


@pytest.mark.parametrize("cmd", [
    "power on", "power off", "brake release", "unlock protective stop",
    "close safety popup", "close popup", "pause", "load /programs/x.urp",
    "shutdown", "stop\nunlock protective stop",
])
def test_allow_list_refuses_before_touching_the_socket(server, cmd):
    d = Dashboard("ur")
    with pytest.raises(ValueError, match="not allowed"):
        d.send(cmd)
    assert server.connections == 0
    assert server.received == []


def test_allow_list_is_exactly_the_documented_set():
    assert ALLOWED_COMMANDS == {
        "stop", "play", "programState", "safetymode", "robotmode", "get loaded program",
    }


def test_unreachable_raises_connection_error(unreachable):
    with pytest.raises(ArmConnectionError, match="unreachable"):
        Dashboard("ur").program_state()


def test_missing_reply_raises_connection_error(server):
    with Dashboard("ur") as d:
        d._sock.sendall = lambda data: None               # server never answers
        with pytest.raises(ArmConnectionError, match="programState"):
            d.send("programState")
    assert d._sock is None


def test_stop_program_waits_until_stopped(server):
    server.polls_to_stop = 3
    with Dashboard("ur") as d:
        d.stop_program(timeout_s=1.0, poll_s=0.001)
    assert server.state == "STOPPED"
    assert server.received[:2] == ["programState", "stop"]
    assert server.received.count("programState") == 1 + 4


def test_stop_program_is_a_noop_when_already_stopped(server):
    server.state = "STOPPED"
    with Dashboard("ur") as d:
        d.stop_program(timeout_s=0.1)
    assert server.received == ["programState"]


def test_stop_program_times_out(server):
    server.never_stops = True
    with Dashboard("ur") as d, pytest.raises(MotionError, match="still PLAYING"):
        d.stop_program(timeout_s=0.05, poll_s=0.005)


def test_play_program_waits_until_playing(server):
    server.state = "STOPPED"
    with Dashboard("ur") as d:
        assert d.send("play") == "Starting program"
        assert d.program_state()[0] == "PLAYING"
    server.state = "STOPPED"
    with Dashboard("ur") as d:
        d.play_program(timeout_s=0.1, poll_s=0.001)
    assert server.received[-2:] == ["play", "programState"]


def test_play_program_failure_reply_raises(server):
    server.state, server.play_fails = "STOPPED", True
    with Dashboard("ur") as d, pytest.raises(MotionError, match="Failed to execute: play"):
        d.play_program(timeout_s=0.1)


def test_stop_program_unreachable(unreachable):
    with pytest.raises(ArmConnectionError):
        Dashboard("ur").stop_program()


# --------------------------------------------------------------------------
# URArm integration
# --------------------------------------------------------------------------

@pytest.fixture
def rtde(monkeypatch) -> FakeRTDE:
    fk = FakeRTDE()
    exc = type("RTDEException", (Exception,), {})
    mod = SimpleNamespace(RTDE=lambda hostname, port: fk, RTDEException=exc)
    monkeypatch.setattr(driver, "_load_sdk", lambda: (mod, rtde_config, rtde_serialize))
    return fk


class _LoggingEvent(threading.Event):
    def __init__(self, log: list[str]) -> None:
        super().__init__()
        self.log = log

    def set(self) -> None:
        self.log.append("heartbeat_stop")
        super().set()


def _arm(**kw) -> URArm:
    return URArm(URConfig(host="ur", heartbeat_hz=50.0, state_timeout_s=0.5, **kw))


def test_disconnect_stops_program_before_heartbeat_and_rtde(server, rtde):
    events: list[str] = []
    a = _arm()
    a.connect()
    a._heartbeat_stop = _LoggingEvent(events)
    hb_thread = a._heartbeat_thread

    def on_command(cmd):
        if cmd == "stop":
            events.append("dashboard_stop")
            assert hb_thread.is_alive()                   # still pinging the watchdog
        elif cmd == "programState" and server.state == "STOPPED":
            events.append("program_stopped")

    server.on_command = on_command
    server.received.clear()
    rtde.disconnect = lambda: events.append("rtde_closed")
    a.disconnect()

    assert server.received[:2] == ["programState", "stop"]
    assert events.index("dashboard_stop") < events.index("heartbeat_stop")
    assert events.index("heartbeat_stop") < events.index("rtde_closed")
    assert server.state == "STOPPED"
    assert rtde.regs["input_int_register_1"] == 0          # registers still zeroed


def test_disconnect_continues_when_dashboard_unreachable(unreachable, rtde, caplog):
    a = _arm(start_program_on_connect=False)
    a.connect()
    closed = []
    rtde.disconnect = lambda: closed.append(True)
    a.disconnect()                                        # must not raise
    assert closed == [True]
    assert not a.is_connected
    assert a._heartbeat_thread is None
    assert "could not stop the pendant program" in caplog.text


def test_disconnect_continues_when_stop_times_out(server, rtde, caplog, monkeypatch):
    server.never_stops = True
    orig = Dashboard.stop_program
    monkeypatch.setattr(Dashboard, "stop_program",
                        lambda self, timeout_s=3.0: orig(self, 0.05, 0.005))
    a = _arm()
    a.connect()
    a.disconnect()
    assert not a.is_connected
    assert "still PLAYING" in caplog.text


def test_disconnect_skips_dashboard_when_disabled(server, rtde):
    a = _arm(stop_program_on_disconnect=False)
    a.connect()
    server.received.clear()
    a.disconnect()
    assert "stop" not in server.received


def test_connect_warns_when_program_not_playing(server, rtde, caplog):
    server.state = "STOPPED"
    a = _arm(start_program_on_connect=False)
    a.connect()
    try:
        assert a.is_connected
        assert "is STOPPED; press Play" in caplog.text
        assert "play" not in server.received
    finally:
        a.disconnect()


def test_connect_plays_after_heartbeat_is_running(server, rtde):
    server.state = "STOPPED"
    rtde.runtime_state = URRuntimeState.STOPPED
    a = _arm()
    seen = {}

    def on_command(cmd):
        if cmd == "play":
            hb = a._heartbeat_thread
            seen["hb_alive"] = hb is not None and hb.is_alive()
            rtde.runtime_state = URRuntimeState.PLAYING

    server.on_command = on_command
    a.connect()
    try:
        assert seen == {"hb_alive": True}
        assert a.is_connected
        assert server.state == "PLAYING"
        assert server.received.index("safetymode") < server.received.index("play")
    finally:
        a.disconnect()


def test_connect_already_playing_sends_no_play(server, rtde):
    a = _arm()
    a.connect()
    try:
        assert a.is_connected
        assert "play" not in server.received
    finally:
        a.disconnect()


@pytest.mark.parametrize("loaded", ["/programs/other.urp", None])
def test_connect_refuses_wrong_program(server, rtde, loaded):
    server.state, server.loaded = "STOPPED", loaded
    a = _arm()
    with pytest.raises(MotionError, match="expected 'armctl.urp'; load it on the pendant"):
        a.connect()
    assert "play" not in server.received
    assert "stop" not in server.received                  # pendant left as found
    assert not a.is_connected
    assert a._heartbeat_thread is None and a._reader_thread is None


def test_connect_refuses_protective_stop(server, rtde):
    server.state, server.safety = "STOPPED", "PROTECTIVE_STOP"
    a = _arm()
    with pytest.raises(SafetyError, match="PROTECTIVE_STOP"):
        a.connect()
    assert "play" not in server.received
    assert not a.is_connected


def test_connect_refuses_paused(server, rtde):
    server.state = "PAUSED"
    a = _arm()
    with pytest.raises(MotionError, match="PAUSED"):
        a.connect()
    assert "play" not in server.received
    assert not a.is_connected


def test_connect_stops_program_if_play_fails(server, rtde):
    server.state, server.play_fails = "STOPPED", True
    a = _arm()
    with pytest.raises(MotionError, match="Failed to execute: play"):
        a.connect()
    assert server.received[-1] == "programState"           # teardown checked/stopped it
    assert not a.is_connected


def test_connect_raises_when_dashboard_unreachable(unreachable, rtde):
    a = _arm()
    with pytest.raises(ArmConnectionError, match="unreachable"):
        a.connect()
    assert not a.is_connected


def test_connect_survives_unreachable_dashboard(unreachable, rtde, caplog):
    a = _arm(start_program_on_connect=False)
    a.connect()
    try:
        assert a.is_connected
        assert "program state unknown" in caplog.text
    finally:
        a.disconnect()


def test_program_state_and_safety_mode_wrappers(server, rtde):
    server.safety = "REDUCED"
    a = _arm(dashboard_port=30000)
    assert a.program_state() == ("PLAYING", "armctl.urp")
    assert a.safety_mode() == "REDUCED"
    assert server.addr == ("ur", 30000)
