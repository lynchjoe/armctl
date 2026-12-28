"""Minimal point-to-point move on a UFactory xArm: 1 cm up, then back."""
from armctl import MotionParams, connect_arm

HOST = "192.168.1.1"

# Cartesian move: velocity in m/s, acceleration in m/s^2.
params = MotionParams(
    velocity        = 0.2,
    acceleration    = 0.2,
    blend_radius    = 0
)

with connect_arm("xarm", host=HOST) as arm:
    start = arm.get_pose()
    print(start)

    arm.move_pose(start.translated(dz=0.01), params)
    print(arm.get_pose())

    arm.move_pose(start, params)
