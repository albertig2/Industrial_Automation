"""Trajectory control (Parte 2): move_j and move_l replace MovJ and MovL.
Each move is planned here as a list of joint angles, every point is checked with safety.check_pose,
and only then streamed to the robot with ServoJ. Positions are flange positions (mm), as in
pick_and_place, with the suction cup pointing down."""
import time

import numpy as np
import roboticstoolbox as rtb
from spatialmath import SE3

import config
import safety

def get_angles(robot):
    """Current joint angles (deg): GetAngle() answers with the text "j1,j2,j3,j4,j5,j6"."""
    return np.array(robot.GetAngle()[1].strip("{}").split(","), dtype=float)


def run(robot, model, path):
    """Check every point of the path (deg), then send one point every config.DT seconds with ServoJ."""
    safety.check_path(model, path)                       # raises before anything moves
    if np.abs(np.diff(path, axis=0)).max() > config.MAX_STEP:
        raise ValueError("the path has a jump: the arm would flip")
    t0 = time.perf_counter()
    for k, q in enumerate(path):
        robot.ServoJ(*q.round(3), t=config.DT)
        time.sleep(max(0.0, t0 + (k + 1) * config.DT - time.perf_counter()))   # fixed rate
    for _ in range(60):                                   # wait up to 3 s until it is at the last point
        if np.abs(get_angles(robot) - path[-1]).max() < 0.5:
            return
        time.sleep(config.DT)
    raise RuntimeError("the robot did not reach the end of the path")


def move_j(robot, model, x, y, z):
    """Joint move (like MovJ) to flange position (x, y, z): smooth path in joint space (jtraj)."""
    q0 = get_angles(robot)
    T = SE3(x, y, z - config.LG) * SE3.Rx(np.pi)          # the model's end is the cup tip, LG below the flange
    sol = model.ikine_LM(T, q0=np.radians(q0), mask=[1, 1, 1, 1, 1, 0], ilimit=100)   # round cup: spin is free
    if not sol.success:
        raise ValueError(f"({x:.0f}, {y:.0f}, {z:.0f}) is out of reach")
    q1 = q0 + (np.degrees(sol.q) - q0 + 180) % 360 - 180  # same pose, angles closest to the current ones
    q1[5] = q0[5]                                         # joint 6 only spins the cup
    n = int(np.abs(q1 - q0).max() / config.JOINT_SPEED / config.DT) + 2
    run(robot, model, rtb.jtraj(q0, q1, n).q)


def move_l(robot, model, x, y, z):
    """Straight-line move (like MovL) to flange position (x, y, z), keeping the cup orientation (ctraj)."""
    q = get_angles(robot)
    T0 = model.fkine(np.radians(q))
    T1 = SE3.Rt(T0.R, [x, y, z - config.LG])
    n = int(np.linalg.norm(T1.t - T0.t) / config.LINEAR_SPEED / config.DT) + 2
    path = []
    for T in rtb.ctraj(T0, T1, n):
        sol = model.ikine_LM(T, q0=np.radians(q), slimit=1)   # start from the previous point: no flips
        if not sol.success:
            raise ValueError(f"no straight line to ({x:.0f}, {y:.0f}, {z:.0f})")
        q = np.degrees(sol.q)
        path.append(q)
    run(robot, model, np.array(path))
