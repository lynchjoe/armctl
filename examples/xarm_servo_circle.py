"""Stream a circle on the xArm, using the circle() of examples/ur_servo_circle.py.
Run it from a checkout: python examples/xarm_servo_circle.py"""
from armctl import connect_arm

from ur_servo_circle import circle  # sibling example; found when run as a script

HOST    = "192.168.1.1"
RADIUS  = 0.05   # metres
PERIOD  = 8.0    # seconds per lap
N_LAPS  = 2
RATE_HZ = 125
Z_AMP   = 0.005
T_RAMP  = 1.0    # seconds to ease in from rest, and out to rest at the end


if __name__ == "__main__":
    with connect_arm("xarm", host=HOST) as arm:
        print(arm.get_pose())
        # rate_hz must match the rate the poses were generated for
        arm.stream_poses(circle(arm.get_pose(), RADIUS, PERIOD, N_LAPS, RATE_HZ, Z_AMP,
                                t_ramp=T_RAMP),
                         rate_hz=RATE_HZ)
        print(arm.get_pose())
