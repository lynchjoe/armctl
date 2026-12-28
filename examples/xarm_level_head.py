"""Level the treatment head on the xArm5 using J4 only.

Two independent checks are printed around the call. On an xArm5 the flange
pitches by exactly J2+J3+J4, so that sum is the in-plane tilt and should go
to ~0. The total tilt from the native roll/pitch, hypot(180-|roll|, pitch),
should drop to the driver's reported residual. (Native pitch ALONE is not a
check: the roll/pitch split rotates with yaw; seen 2026-10-20 at yaw 102 deg.)

If the first move makes the tilt worse the driver raises after one capped
step: flip XArm5Config.j4_axis_n0 to (0, -1, 0) and rerun.
Verified on hardware 2026-10-20: j4_axis_n0 = (0, 1, 0) is correct.
"""
import numpy as np

from armctl import MotionParams, connect_arm

HOST = "192.168.1.1"
params = MotionParams(velocity=0.1, acceleration=0.5, blend_radius=0.0)


def report(arm, label: str) -> None:
    q = np.degrees(arm.get_joint_state().positions)
    _, (_x, _y, _z, roll, pitch, _yaw) = arm.native.get_position(is_radian=False)
    print(f"{label}: J2+J3+J4 = {q[1] + q[2] + q[3]:+.3f} deg, "
          f"total tilt (RPY) = {np.hypot(180 - abs(roll), pitch):.3f} deg")


with connect_arm("xarm", host=HOST) as arm:
    report(arm, "before")
    arm.level_treatment_head(params)
    report(arm, "after ")
