"""Level the treatment head with a wrist-only move.

The wrist axis constants in URConfig were measured on hardware 2026-08-31;
re-run examples/ur_calibrate_wrist_axes.py if the TCP or the tool changes.

CHECK THE PRINTED TILT BEFORE LETTING IT MOVE. head_axis is inferred, not
measured: it assumes the head points straight out of the flange. If the tilt
prints near 180 deg, head_axis has the wrong sign — flip it in URConfig.

Bring the head close to level by hand before running; anything more than
level_max_tilt_rad (15 deg by default) is refused rather than swung through.
"""
import numpy as np

from armctl import MotionParams, connect_arm
from armctl.core.transforms import angle_between, rotvec_to_matrix
from armctl.core.units import rad2deg

HOST = "192.168.1.1"

# Joint-space move: velocity is rad/s, acceleration rad/s^2. Keep it slow —
# these are small corrections next to whatever the head is confined by.
params = MotionParams(
    velocity     = 0.10,
    acceleration = 0.30,
    blend_radius = 0.0,
)

with connect_arm("ur", host=HOST) as arm:
    pose = arm.get_pose()
    joints = arm.get_joint_state()
    print(pose)
    print(joints)

    head = rotvec_to_matrix((pose.rx, pose.ry, pose.rz)) @ np.array(arm.config.head_axis)
    print(f"\nhead axis (base frame): ({head[0]:+.4f}, {head[1]:+.4f}, {head[2]:+.4f})")
    print(f"tilt from level:        "
          f"{rad2deg(angle_between(head, arm.config.level_axis)):.3f} deg\n")

    arm.level_treatment_head(params)

    # Uncomment to check repeatability — a second call should report
    # "already level" and command no motion at all.
    # arm.level_treatment_head(params)
