"""Hardware checks for xArm5 one-axle levelling. Usage: python xarm_level_hardware_checks.py [HOST]

Never moves J1. Every deliberate tilt is <= 3 deg and every check restores the
start pose. Guards are exercised by temporarily tightening the limits on
arm.config (restored in `finally`), not by swinging the arm to the real ones.
Expected TCP travel per check is ~2 mm/deg for J4, ~12 mm/deg for J3, ~20 mm/deg
for J2 at the usual working reach. Levels once first so "start" is level.
"""
from __future__ import annotations

import sys
import traceback

import numpy as np

from armctl import JointState, MotionParams, connect_arm
from armctl.core.exceptions import MotionError
from armctl.core.units import deg2rad, rad2deg

HOST = sys.argv[1] if len(sys.argv) > 1 else "192.168.1.1"
PARAMS = MotionParams(velocity=0.1, acceleration=0.5, blend_radius=0.0)
J2, J3, J4, J5 = 1, 2, 3, 4
JOINT_TOL_DEG = 0.03      # joint readback repeatability on these arms
results: list[tuple[str, bool, str]] = []


def joints(arm) -> np.ndarray:
    return np.asarray(arm.get_joint_state().positions, dtype=float)


def goto(arm, q) -> None:
    arm.move_joints(JointState.from_vec(tuple(q)), PARAMS)


def measure(arm) -> tuple[float, float]:
    """(correctable, residual) in degrees, straight from the driver's split."""
    _r, _dq4, corr, resid = arm._level_measurement()
    return rad2deg(corr), rad2deg(resid)


def only_j4_changed(before, after) -> bool:
    other = np.delete(np.abs(after - before), J4)
    return bool(np.all(rad2deg(other) < JOINT_TOL_DEG))


def check(name: str, ok: bool, detail: str) -> None:
    results.append((name, ok, detail))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")


def count_moves(arm) -> dict:
    """Wrap move_joints so each check can count what the driver commanded."""
    counter = {"n": 0}
    original = arm.move_joints

    def wrapped(target, params):
        counter["n"] += 1
        return original(target, params)

    arm.move_joints = wrapped
    return counter


def expect_raise(arm, match: str, counter: dict) -> tuple[bool, str]:
    n0 = counter["n"]
    try:
        arm.level_treatment_head(PARAMS, verbose=False)
    except MotionError as exc:
        hit = match in str(exc)
        kind = "expected" if hit else "UNEXPECTED"
        return hit, f"raised {kind} MotionError ({str(exc)[:70]}...), moves={counter['n'] - n0}"
    return False, f"did NOT raise, moves={counter['n'] - n0}"


with connect_arm("xarm", host=HOST) as arm:
    cfg = arm.config
    counter = count_moves(arm)
    tol_deg = rad2deg(cfg.level_tol_rad)
    print(f"joints at entry (deg): {np.round(rad2deg(joints(arm)), 3)}")

    # 0. Baseline: level once so the start pose is level, then remember it.
    arm.level_treatment_head(PARAMS, verbose=False)
    q0 = joints(arm)
    corr0, resid0 = measure(arm)
    check("baseline level", corr0 < tol_deg, f"correctable {corr0:.3f} deg, residual {resid0:.3f} deg")

    def run(name, body) -> None:
        try:
            body()
        except Exception as exc:
            check(name, False, f"exception {type(exc).__name__}: {exc}")
            traceback.print_exc()
        finally:
            goto(arm, q0)

    # 1. J5 roll changes nothing about where the head points.
    def t_roll() -> None:
        q = q0.copy()
        q[J5] += deg2rad(10.0)
        goto(arm, q)
        corr, _ = measure(arm)
        n = counter["n"]
        arm.level_treatment_head(PARAMS, verbose=False)
        check("J5 roll is not tilt", corr < tol_deg and counter["n"] == n,
              f"correctable after +10 deg J5 = {corr:.3f} deg, moves={counter['n'] - n}")

    # 2. Tilt introduced at the elbow is removed by J4 alone.
    def t_elbow() -> None:
        q = q0.copy()
        q[J3] += deg2rad(2.0)
        goto(arm, q)
        corr_before, _ = measure(arm)
        qb = joints(arm)
        arm.level_treatment_head(PARAMS, verbose=False)
        qa = joints(arm)
        corr, _ = measure(arm)
        dj4 = rad2deg(qa[J4] - qb[J4])
        ok = (abs(corr_before - 2.0) < 0.1 and corr < tol_deg
              and only_j4_changed(qb, qa) and abs(dj4 + 2.0) < 0.1)
        check("elbow tilt fixed by J4 only", ok,
              f"J3 +2 deg gave correctable {corr_before:.3f}; J4 moved {dj4:+.3f} deg; "
              f"others unchanged={only_j4_changed(qb, qa)}; final correctable {corr:.3f}")

    # 3. Shoulder and wrist tilts combine; still only J4 moves.
    def t_shoulder() -> None:
        q = q0.copy()
        q[J2] -= deg2rad(1.5)
        q[J4] += deg2rad(0.5)
        goto(arm, q)
        corr_before, _ = measure(arm)
        qb = joints(arm)
        arm.level_treatment_head(PARAMS, verbose=False)
        qa = joints(arm)
        corr, _ = measure(arm)
        ok = abs(corr_before - 1.0) < 0.1 and corr < tol_deg and only_j4_changed(qb, qa)
        check("shoulder+wrist tilt fixed by J4 only", ok,
              f"J2 -1.5, J4 +0.5 gave correctable {corr_before:.3f}; J4 moved "
              f"{rad2deg(qa[J4] - qb[J4]):+.3f} deg; others unchanged={only_j4_changed(qb, qa)}")

    # 4. Too far off level: refuse before moving (gate tightened to 2 deg).
    def t_too_far() -> None:
        q = q0.copy()
        q[J4] += deg2rad(3.0)
        goto(arm, q)
        saved = cfg.level_max_tilt_rad
        cfg.level_max_tilt_rad = deg2rad(2.0)
        try:
            ok, detail = expect_raise(arm, "off level", counter)
        finally:
            cfg.level_max_tilt_rad = saved
        check("too far off refuses without moving", ok and detail.endswith("moves=0"), detail)

    # 5. Single step too large: refuse before moving (delta limit tightened to
    #    1 deg, below the 1.5 deg probe cap).
    def t_step() -> None:
        q = q0.copy()
        q[J4] += deg2rad(3.0)
        goto(arm, q)
        saved = cfg.level_max_joint_delta_rad
        cfg.level_max_joint_delta_rad = deg2rad(1.0)
        try:
            ok, detail = expect_raise(arm, "beyond the", counter)
        finally:
            cfg.level_max_joint_delta_rad = saved
        check("oversize step refuses without moving", ok and detail.endswith("moves=0"), detail)

    # 6. Wrong pin sign: one capped probe the wrong way, then abort, then recover.
    def t_sign() -> None:
        q = q0.copy()
        q[J4] += deg2rad(2.0)
        goto(arm, q)
        corr_before, _ = measure(arm)
        saved = cfg.j4_axis_n0
        cfg.j4_axis_n0 = (0.0, -1.0, 0.0)
        try:
            ok, detail = expect_raise(arm, "did not take", counter)
        finally:
            cfg.j4_axis_n0 = saved
        corr_after, _ = measure(arm)
        grew = corr_after - corr_before
        ok = ok and detail.endswith("moves=1") and abs(grew - rad2deg(cfg.level_probe_rad)) < 0.1
        check("wrong sign caught after one probe", ok,
              f"{detail}; correctable {corr_before:.3f} -> {corr_after:.3f} deg (grew {grew:+.3f})")
        arm.level_treatment_head(PARAMS, verbose=False)
        corr, _ = measure(arm)
        check("recovery after wrong-sign abort", corr < tol_deg, f"correctable {corr:.3f} deg")

    # 7. Residual limit tightened below the arm's real residual: refuse, no move.
    def t_resid() -> None:
        saved = cfg.level_max_residual_rad
        cfg.level_max_residual_rad = deg2rad(0.05)
        try:
            ok, detail = expect_raise(arm, "residual", counter)
        finally:
            cfg.level_max_residual_rad = saved
        check("residual over limit refuses without moving", ok and detail.endswith("moves=0"),
              f"{detail} (arm residual {resid0:.3f} deg vs 0.05 deg limit)")

    for name, body in [
        ("J5 roll is not tilt", t_roll),
        ("elbow tilt fixed by J4 only", t_elbow),
        ("shoulder+wrist tilt fixed by J4 only", t_shoulder),
        ("too far off refuses without moving", t_too_far),
        ("oversize step refuses without moving", t_step),
        ("wrong sign caught after one probe", t_sign),
        ("residual over limit refuses without moving", t_resid),
    ]:
        run(name, body)

    goto(arm, q0)
    print(f"\nrestored start pose; joints now (deg): {np.round(rad2deg(joints(arm)), 3)}")

failed = [r for r in results if not r[1]]
summary = f"\n{len(results) - len(failed)}/{len(results)} checks passed"
if failed:
    summary += ": FAILURES " + ", ".join(r[0] for r in failed)
print(summary)
sys.exit(1 if failed else 0)
