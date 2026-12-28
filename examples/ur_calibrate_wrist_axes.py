"""Measure the UR wrist axis convention that level_treatment_head() depends on.

Run this ONCE, in free space, then paste the printed values into URConfig.
It removes the only guesswork in the levelling maths: rather than assuming a
DH/URDF convention, it jogs one wrist joint at a time and observes which axis
the tool actually rotates about.

WHAT IT DOES: three 2-degree wrist jogs (J4, J5, J6), each undone immediately.
The arm must be free to move that much. Nothing else moves.

START POSE: anywhere well away from the wrist singularity — J5 should be at
least ~20 degrees from zero, and the head roughly in its working orientation.
"""
import numpy as np

from armctl import JointState, MotionParams, connect_arm
from armctl.core.transforms import matrix_to_rotvec, normalize, rotz
from armctl.core.units import deg2rad, rad2deg

HOST = "192.168.1.1"
JOG = deg2rad(2.0)          # per-joint probe angle
PARAMS = MotionParams(velocity=0.15, acceleration=0.5, blend_radius=0.0)


def tool_matrix(arm):
    from armctl.core.transforms import rotvec_to_matrix
    p = arm.get_pose()
    return rotvec_to_matrix((p.rx, p.ry, p.rz))


def measure_axis(arm, joint_index: int) -> np.ndarray:
    """Jog one joint and return the base-frame axis the tool rotated about.

    R1 = dR @ R0, so dR = R1 @ R0.T is the rotation applied in the BASE frame,
    and its axis is exactly that joint's axis. Sign included: a positive jog
    gives a positive rotation about the axis we want.
    """
    q_home = list(arm.get_joint_state().positions)
    R0 = tool_matrix(arm)

    q = list(q_home)
    q[joint_index] += JOG
    arm.move_joints(JointState.from_vec(tuple(q)), PARAMS)
    R1 = tool_matrix(arm)

    arm.move_joints(JointState.from_vec(tuple(q_home)), PARAMS)  # undo

    r = matrix_to_rotvec(R1 @ R0.T)
    measured = rad2deg(float(np.linalg.norm(r)))
    print(f"  J{joint_index + 1}: commanded {rad2deg(JOG):.2f} deg, "
          f"observed {measured:.2f} deg of tool rotation")
    if abs(measured - rad2deg(JOG)) > 0.5:
        print("    WARNING: observed rotation does not match the jog. The arm may "
              "not have reached the target, or the TCP is misconfigured.")
    return normalize(r)


with connect_arm("ur", host=HOST) as arm:
    q = arm.get_joint_state().positions
    q1, q5 = q[0], q[4]
    print(f"\nStart joints (deg): {tuple(round(rad2deg(j), 2) for j in q)}")
    print(f"Base joint q1 = {rad2deg(q1):.3f} deg, wrist joint q5 = {rad2deg(q5):.3f} deg")
    if abs(np.sin(q5)) < 0.34:
        print("WARNING: q5 is within ~20 deg of the wrist singularity. Move it away "
              "and re-run — the J5 axis is ill-conditioned here.\n")

    print("Probing wrist axes:")
    z4 = measure_axis(arm, 3)
    z5 = measure_axis(arm, 4)
    z6 = measure_axis(arm, 5)

    # --- the two constants the driver needs ---------------------------------
    # J4's axis is Rz(q1) @ n0, so undo the base rotation to recover n0.
    n0 = rotz(-q1) @ z4

    # The driver builds J5 as  wrist_axis_5_sign * sign(sin q5) * cross(z4, z6),
    # because cross(z4, z6) == sin(q5) * z5. Recover the fixed part of the sign.
    c = np.cross(z4, z6)
    s = float(np.linalg.norm(c))
    sign = float(np.sign(np.dot(z5, c / s)) * np.sign(np.sin(q5))) if s > 1e-6 else np.nan

    print("\n--- paste into URConfig -------------------------------------------")
    print(f"wrist_axis_n0: tuple = ({n0[0]:+.4f}, {n0[1]:+.4f}, {n0[2]:+.4f})")
    print(f"wrist_axis_5_sign: float = {sign:+.1f}")
    print("-------------------------------------------------------------------")

    # --- consistency checks -------------------------------------------------
    print("\nChecks:")
    print(f"  n0 horizontal?      z component {n0[2]:+.4f} (want ~0)")
    print(f"  |z4 x z6| = {s:.4f} vs |sin q5| = {abs(np.sin(q5)):.4f} "
          f"(these must agree — it is the same quantity)")
    print(f"  z5 perpendicular to z4? dot = {np.dot(z5, z4):+.4f} (want ~0)")
    print(f"  z5 perpendicular to z6? dot = {np.dot(z5, z6):+.4f} (want ~0)")
    reconstructed = sign * np.sign(np.sin(q5)) * c / s
    print(f"  |z5 - reconstructed| = {np.linalg.norm(z5 - reconstructed):.4f} (want ~0)")

    # z6 should be the flange normal. If this disagrees with the tool z axis,
    # the configured TCP carries a rotational offset and URConfig.flange_axis
    # needs to hold the J6 axis expressed in the tool frame.
    flange_in_tool = tool_matrix(arm).T @ z6
    print(f"\n  flange_axis (J6 axis in the TOOL frame) = "
          f"({flange_in_tool[0]:+.4f}, {flange_in_tool[1]:+.4f}, "
          f"{flange_in_tool[2]:+.4f})")
    print("    Expect (0, 0, 1). If it is not, set URConfig.flange_axis to this "
          "value —\n    your TCP has a rotational offset.")
