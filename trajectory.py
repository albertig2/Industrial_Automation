import numpy as np
import roboticstoolbox as rtb
from spatialmath import SE3
import safety

def ik_down(model, x, y, z_tip, q_seed):
    """Cup-down joint angles (deg) at (x, y, z_tip), safe, and closest to q_seed."""
    q_seed = np.asarray(q_seed, dtype=float)
    T = SE3(x, y, z_tip) * SE3.Rx(np.pi)
    rng = np.random.default_rng(0)
    starts = [np.radians(q_seed)] + [rng.uniform(-np.pi, np.pi, 6) for _ in range(20)]
    best = None
    for q0 in starts:
        sol = model.ikine_LM(T, q0=q0, mask=[1, 1, 1, 1, 1, 0], joint_limits=True)
        if not sol.success:
            continue
        q = (np.degrees(sol.q) + 180) % 360 - 180
        q[5] = q_seed[5]                      # joint 6 only spins the cup
        if safety.check_pose(model, q):       # non-empty list = unsafe
            continue
        if best is None or np.abs(q - q_seed)[:5].sum() < np.abs(best - q_seed)[:5].sum():
            best = q
    if best is None:
        raise ValueError(f"({x:.0f}, {y:.0f}, {z_tip:.0f}) mm is unreachable or unsafe")
    return best


def joint_move(model, q_from, q_to, n=30):
    """Check the joint-space path that MovJ will drive."""
    path = np.degrees(rtb.jtraj(np.radians(q_from), np.radians(q_to), n).q)
    safety.check_path(model, path)


def plan_block(model, q_now, pick_xy, place_xy, z_pick, z_place, z_travel):
    q_pick_up  = ik_down(model, *pick_xy,  z_travel, q_now)
    q_pick     = ik_down(model, *pick_xy,  z_pick,   q_pick_up)
    q_place_up = ik_down(model, *place_xy, z_travel, q_pick_up)
    q_place    = ik_down(model, *place_xy, z_place,  q_place_up)
    joint_move(model, q_now, q_pick_up)
    joint_move(model, q_pick_up, q_place_up)
    steps = [("joint", q_pick_up), ("linear", q_pick), ("vacuum", True), ("linear", q_pick_up),
             ("joint", q_place_up), ("linear", q_place), ("vacuum", False), ("linear", q_place_up)]
    return steps, q_place_up

