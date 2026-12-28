"""Stream a circle on the UR. `circle()` is importable; the robot is only touched
under __main__."""
import math
from typing import Iterator

from armctl import Pose, connect_arm

HOST    = "192.168.1.1"
RADIUS  = 0.03   # metres
PERIOD  = 20.0    # seconds per lap
N_LAPS  = 1
RATE_HZ = 125
Z_AMP   = 0.005
T_RAMP  = 3.0    # seconds to ease in from rest, and out to rest at the end


def circle(
    start: Pose,
    radius: float,
    period: float,
    n_laps: int,
    rate_hz: float,
    z_amplitude: float = 0.0,
    z_period: float = 1.0,
    t_ramp: float = 1.0,
) -> Iterator[Pose]:
    """n_laps laps of a base-frame xy circle through `start` (theta = 0), one
    pose per 1/rate_hz, first pose == start.

    Angular speed ramps linearly 0 -> cruise over t_ramp and back to 0 over the
    last t_ramp, so the first and last steps are tiny and the last pose is
    `start` (its z too only if period*n_laps is a multiple of z_period).
    Duration period*n_laps + t_ramp, rounded up to whole samples; the cruise
    rate absorbs that rounding so the angle is exactly 2*pi*n_laps."""
    if not 0.0 <= t_ramp <= period * n_laps:
        raise ValueError(f"t_ramp {t_ramp} s must be in [0, period*n_laps = {period * n_laps} s]")
    # centre is offset so that start is the first point on the circle (theta=0)
    cx      = start.x - radius
    cy      = start.y
    z_omega = 2 * math.pi / z_period
    dt      = 1.0 / rate_hz
    n       = math.ceil((period * n_laps + t_ramp) * rate_hz - 1e-9)  # steps
    t_end   = n * dt
    tau_end = t_end - t_ramp      # each ramp loses t_ramp/2 of cruise time
    omega   = 2 * math.pi * n_laps / tau_end
    for i in range(n + 1):
        t = i * dt
        # warped time: tau' = speed / cruise speed, linear in t on the ramps
        if t < t_ramp:
            tau = t * t / (2 * t_ramp)
        elif t > t_end - t_ramp:
            u = t_end - t
            tau = tau_end - u * u / (2 * t_ramp)
        else:
            tau = t - t_ramp / 2
        theta = omega * tau
        yield Pose(
            x  = cx + radius * math.cos(theta),
            y  = cy + radius * math.sin(theta),
            z  = start.z + z_amplitude * math.sin(z_omega * tau),
            rx = start.rx,
            ry = start.ry,
            rz = start.rz,
        )


if __name__ == "__main__":
    with connect_arm("ur", host=HOST) as arm:
        print(arm.get_pose())
        # rate_hz must match the generator's RATE_HZ: it also sets servoj t
        arm.stream_poses(circle(arm.get_pose(), RADIUS, PERIOD, N_LAPS, RATE_HZ, Z_AMP,
                                t_ramp=T_RAMP),
                         rate_hz=RATE_HZ)
        print(arm.get_pose())
