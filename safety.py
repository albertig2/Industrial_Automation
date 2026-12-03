import numpy as np
import config
import robot_model

def is_safe(P):
    """Geometric checks on the points P (7x3, mm). Returns a list of broken rules."""
    arm = np.vstack([P[:6], (P[:-1] + P[1:]) / 2])     # joint origins + link midpoints
    errors = []
    if np.any(arm[:, 2] < config.Z_TABLE + config.MARGIN_Z):
        errors.append("arm too close to table")
    if P[6, 2] < config.Z_TABLE + config.TIP_MARGIN:
        errors.append("suction cup too close to table")
    if P[6, 2] > config.Z_MAX:
        errors.append("above z_max")
    if np.any(np.hypot(P[4:, 0], P[4:, 1]) < config.R_MIN):
        errors.append("inside base cylinder")
    if np.linalg.norm(P[6] - config.SHOULDER) > config.R_MAX:
        errors.append("beyond r_max")
    return errors


def is_in_task_area(P):
    """True if the cup tip (last row of P) is inside the task area."""
    x, y = P[6, 0], P[6, 1]
    return config.AREA_X[0] <= x <= config.AREA_X[1] and config.AREA_Y[0] <= y <= config.AREA_Y[1]


def check_pose(model, q_deg):
    """Everything for one set of joint angles (degrees): joint limits + is_safe."""
    q_deg = np.asarray(q_deg, dtype=float)
    errors = []
    if np.any(q_deg < config.Q_MIN) or np.any(q_deg > config.Q_MAX):
        errors.append("joint limit")
    P = robot_model.positions(model, np.radians(q_deg))
    return errors + is_safe(P)


def check_path(model, path_deg):
    """Check every point of a trajectory before sending any of it."""
    for k, q in enumerate(path_deg):
        errors = check_pose(model, q)
        if errors:
            raise ValueError(f"Unsafe point {k}: {errors}")



