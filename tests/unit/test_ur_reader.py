"""Covers the single-reader plumbing: the state buffer every consumer reads
from, and which registers a connect-time reset may touch.

No hardware and no RTDE socket — _StateBuffer is pure Python.
"""
from __future__ import annotations

import threading
import time
from types import SimpleNamespace

import pytest

from armctl.backends.universal_robots.config import URConfig
from armctl.backends.universal_robots.driver import (
    URArm,
    URRobotFault,
    _StateBuffer,
)
from armctl.core.exceptions import ArmConnectionError


def packet(fault: int = URRobotFault.NO_FAULT) -> SimpleNamespace:
    return SimpleNamespace(output_int_register_1=fault)


# --------------------------------------------------------------------------
# _StateBuffer
# --------------------------------------------------------------------------

def test_latest_is_none_before_the_first_packet():
    assert _StateBuffer().latest() is None


def test_publish_then_latest():
    buf = _StateBuffer()
    p = packet()
    buf.publish(p)
    assert buf.latest() is p
    assert buf.age() < 1.0


def test_wait_fresh_blocks_until_a_new_packet_lands():
    buf = _StateBuffer()
    buf.publish(packet())
    later = packet()

    threading.Timer(0.05, lambda: buf.publish(later)).start()
    t0 = time.perf_counter()
    got = buf.wait_fresh(timeout=2.0)

    assert got is later
    assert time.perf_counter() - t0 >= 0.04     # it really waited


def test_wait_fresh_returns_only_the_newest():
    """Mirrors RTDE.receive(), which discards backlog and returns the newest.
    A consumer must never be handed a stale packet."""
    buf = _StateBuffer()
    buf.publish(packet())
    newest = packet()

    def burst():
        for _ in range(5):
            buf.publish(packet())
        buf.publish(newest)

    threading.Timer(0.02, burst).start()
    assert buf.wait_fresh(timeout=2.0) is newest


def test_wait_fresh_times_out_rather_than_hanging():
    buf = _StateBuffer()
    buf.publish(packet())
    with pytest.raises(ArmConnectionError, match="stopped streaming"):
        buf.wait_fresh(timeout=0.05)


def test_reader_failure_reaches_consumers():
    """A dead reader must surface as an error, not an indefinite block."""
    buf = _StateBuffer()
    buf.publish(packet())
    buf.fail(OSError("socket died"))

    with pytest.raises(ArmConnectionError, match="reader stopped"):
        buf.latest()
    with pytest.raises(ArmConnectionError, match="reader stopped"):
        buf.wait_fresh(timeout=1.0)


def test_close_wakes_a_blocked_consumer():
    buf = _StateBuffer()
    buf.publish(packet())
    threading.Timer(0.05, buf.close).start()
    with pytest.raises(ArmConnectionError, match="shut down"):
        buf.wait_fresh(timeout=2.0)


# --------------------------------------------------------------------------
# register resets (handshake, fault reset and servo entry: test_ur_protocol.py)
# --------------------------------------------------------------------------

def test_connect_time_reset_leaves_target_registers_alone():
    """Zeroing setp/setj is only safe once the move mode is idle for good."""
    arm = URArm(URConfig(host="sim"))
    arm._connected = True
    arm._move_mode = SimpleNamespace(input_int_register_1=7)
    arm._reset_faults = SimpleNamespace(input_int_register_3=1)
    arm._motion_params = SimpleNamespace(input_double_register_44=1.0)
    arm._setp = SimpleNamespace(input_double_register_0=0.5)
    arm._setj = SimpleNamespace(input_double_register_10=1.5)
    arm._recipe_list = [arm._move_mode, arm._reset_faults, arm._motion_params]
    arm._target_recipes = [arm._setj, arm._setp]
    arm._send = lambda recipe, force=False: None

    arm._reset_registers()                       # as connect() does
    assert arm._setp.input_double_register_0 == 0.5
    assert arm._setj.input_double_register_10 == 1.5
    assert arm._move_mode.input_int_register_1 == 0

    arm._reset_registers(include_targets=True)   # as disconnect() does
    assert arm._setp.input_double_register_0 == 0
    assert arm._setj.input_double_register_10 == 0
