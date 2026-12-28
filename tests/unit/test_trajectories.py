"""examples/ur_servo_circle.py:circle, the servo-pass trajectory."""
from __future__ import annotations

import math

import pytest

from armctl import Pose
from examples.ur_servo_circle import circle

START = Pose(0.4, -0.1, 0.2, math.pi, 0.0, 0.0)


@pytest.mark.parametrize("n_laps,rate_hz,t_ramp,z_amp", [
    (1, 125, 1.0, 0.0), (2, 125, 3.0, 0.0), (1, 100, 0.37, 0.0), (1, 125, 1.0, 0.004),
])
def test_circle_completes_laps_and_ends_at_rest(n_laps, rate_hz, t_ramp, z_amp):
    radius, period = 0.01, 10.0
    poses = list(circle(START, radius, period, n_laps, rate_hz,
                        z_amplitude=z_amp, z_period=period / 4, t_ramp=t_ramp))
    assert poses[0] == START
    last = poses[-1]
    for a, b in zip(tuple(last), tuple(START)):
        assert a == pytest.approx(b, abs=1e-9)

    steps = [math.dist(tuple(p)[:3], tuple(q)[:3]) for p, q in zip(poses, poses[1:])]
    v_peak = math.hypot(2 * math.pi * radius / period, 2 * math.pi * z_amp / (period / 4))
    assert max(steps) <= 1.5 * v_peak / rate_hz
    tiny = max(steps) / (rate_hz * t_ramp)  # first step = v_peak*dt * dt/(2 t_ramp)
    assert steps[0] < tiny and steps[-1] < tiny

    cx, cy = START.x - radius, START.y
    ang = [math.atan2(p.y - cy, p.x - cx) for p in poses]
    span = sum((b - a + math.pi) % (2 * math.pi) - math.pi for a, b in zip(ang, ang[1:]))
    assert span == pytest.approx(2 * math.pi * n_laps, abs=1e-9)


def test_circle_rejects_ramp_longer_than_path():
    with pytest.raises(ValueError):
        list(circle(START, 0.01, 1.0, 1, 125, t_ramp=2.0))
