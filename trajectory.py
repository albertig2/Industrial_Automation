"""Trajectory control (Parte 2): move_j and move_l plan a move like MovJ and MovL do,
check every point of it with safety.check_path, and only then send it to the robot as
one MovJ or MovL command. The robot's controller interpolates the move and DobotTCP
waits until it is done. Positions are flange positions (mm), as in pick_and_place,
with the suction cup pointing down.

The robot's firmware has no ServoJ, so the moves cannot be streamed point by point;
the old ServoJ version is kept in not_used_yet/trajectory_servoj.py."""
import numpy as np
import roboticstoolbox as rtb
from spatialmath import SE3

import config
import safety

MAX_ANGLE_ERROR = 0.5     # deg: a MovJ must end this close to its target
MAX_POSITION_ERROR = 2.0  # mm: a MovL must end this close to its target


def get_angles(robot):
    """Current joint angles (deg): GetAngle() answers with the text "j1,j2,j3,j4,j5,j6"."""
    return np.array(robot.GetAngle()[1].strip("{}").split(","), dtype=float)


def get_pose(robot):
    """Current flange pose [x, y, z, rx, ry, rz] (mm, deg): GetPose() answers like GetAngle()."""
    return np.array(robot.GetPose()[1].strip("{}").split(","), dtype=float)


def check(model, path):
    """Check every point of the planned path (deg); raises before anything moves."""
    safety.check_path(model, path)
    if np.abs(np.diff(path, axis=0)).max() > config.MAX_STEP:
        raise ValueError("the path has a jump: the arm would flip")


def move_j(robot, model, x, y, z):
    """Joint move (MovJ) to flange position (x, y, z).

    MovJ moves in a straight line in joint space, so the jtraj path checked here is
    the path the robot takes. The checked joint angles are sent, not the pose, so
    the robot cannot choose another arm configuration."""
    q0 = get_angles(robot)
    T = SE3(x, y, z - config.LG) * SE3.Rx(np.pi)          # the model's end is the cup tip, LG below the flange
    sol = model.ikine_LM(T, q0=np.radians(q0), mask=[1, 1, 1, 1, 1, 0], ilimit=100)   # round cup: spin is free
    if not sol.success:
        raise ValueError(f"({x:.0f}, {y:.0f}, {z:.0f}) is out of reach")
    q1 = q0 + (np.degrees(sol.q) - q0 + 180) % 360 - 180  # same pose, angles closest to the current ones
    q1[5] = q0[5]                                         # joint 6 only spins the cup
    n = int(np.abs(q1 - q0).max() / config.JOINT_SPEED / config.DT) + 2
    check(model, rtb.jtraj(q0, q1, n).q)

    robot.MovJ("joint={" + ",".join(f"{angle:.3f}" for angle in q1) + "}")   # waits until the robot is there
    error = np.abs(get_angles(robot) - q1).max()
    if error > MAX_ANGLE_ERROR:
        raise RuntimeError(f"MovJ ended {error:.1f} deg from its target {q1.round(1)}")


def move_l(robot, model, x, y, z):
    """Straight-line move (MovL) to flange position (x, y, z), keeping the cup orientation.

    The straight line is planned point by point with the model (ctraj + IK) and checked
    before the robot is sent the target pose."""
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
    check(model, np.array(path))

    rx, ry, rz = get_pose(robot)[3:]                     # keep the orientation the robot has now
    robot.MovL(f"pose={{{x:.3f},{y:.3f},{z:.3f},{rx:.3f},{ry:.3f},{rz:.3f}}}")   # waits until the robot is there
    error = np.linalg.norm(get_pose(robot)[:3] - [x, y, z])
    if error > MAX_POSITION_ERROR:
        raise RuntimeError(f"MovL ended {error:.1f} mm from its target ({x:.0f}, {y:.0f}, {z:.0f})")
