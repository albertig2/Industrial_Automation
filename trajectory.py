"""Trajectory control (Parte 2): move_j and move_l plan a move like MovJ and MovL do,
check every point of it with safety.check_path, and only then send the checked points
to the robot, one MovJ or MovL per point (send_points). The robot passes through our
checked joint angles instead of making its own route. Positions are flange positions
(mm), as in pick_and_place, with the suction cup pointing down.

The robot's firmware has no ServoJ, so the points cannot be streamed with a fixed time
step (the old ServoJ version is in not_used_yet/trajectory_servoj.py). Instead they are
put in the robot's motion queue and blended (cp), so the arm does not stop at each one."""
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


def send_points(robot, command, path):
    """Send the checked path (deg) to the robot, one command (robot.MovJ or robot.MovL) per point.

    A checked point is sent each time the joints have moved config.WAYPOINT_STEP degrees since the
    last sent one, and the last point is always sent.
    The commands are queued without waiting and blended with cp = config.CP_RATE, so the arm does not
    stop at every point; the last one has cp = 0 so the move ends exactly on the target.
    Returns when the robot has finished the last point."""
    points, last = [], path[0]                            # path[0] is where the robot is now
    for q in path[1:]:
        if np.abs(q - last).max() >= config.WAYPOINT_STEP:
            points.append(q)
            last = q
    if not points or np.any(points[-1] != path[-1]):
        points.append(path[-1])
    if len(points) > config.MAX_WAYPOINTS:
        raise ValueError(f"{len(points)} points is too many for the robot's queue: raise WAYPOINT_STEP")

    robot.SetWaitForMotion(False)                         # queue the moves instead of waiting for each one
    try:
        for k, q in enumerate(points):
            cp = 0 if k == len(points) - 1 else config.CP_RATE
            command("joint={" + ",".join(f"{angle:.3f}" for angle in q) + "}", f"cp={cp}")
    finally:
        robot.SetWaitForMotion(True)
    robot.WaitForMotion()                                 # until the last point is reached; raises on robot errors


def move_j(robot, model, x, y, z):
    """Joint move (MovJ) to flange position (x, y, z).

    The path is a straight line in joint space (jtraj). Every point is checked, and the
    checked joint angles are sent point by point, so the robot follows this path and
    cannot choose another arm configuration."""
    q0 = get_angles(robot)
    T = SE3(x, y, z - config.LG) * SE3.Rx(np.pi)          # the model's end is the cup tip, LG below the flange
    sol = model.ikine_LM(T, q0=np.radians(q0), mask=[1, 1, 1, 1, 1, 0], ilimit=100)   # round cup: spin is free
    if not sol.success:
        raise ValueError(f"({x:.0f}, {y:.0f}, {z:.0f}) is out of reach")
    q1 = q0 + (np.degrees(sol.q) - q0 + 180) % 360 - 180  # same pose, angles closest to the current ones
    q1[5] = q0[5]                                         # joint 6 only spins the cup
    n = int(np.abs(q1 - q0).max() / config.JOINT_SPEED / config.DT) + 2
    path = rtb.jtraj(q0, q1, n).q
    check(model, path)

    send_points(robot, robot.MovJ, path)
    error = np.abs(get_angles(robot) - q1).max()
    if error > MAX_ANGLE_ERROR:
        raise RuntimeError(f"MovJ ended {error:.1f} deg from its target {q1.round(1)}")


def move_l(robot, model, x, y, z):
    """Straight-line move (MovL) to flange position (x, y, z), keeping the cup orientation.

    The straight line is planned point by point with the model (ctraj + IK) and checked.
    The checked joint angles are sent point by point with MovL: each piece is a straight
    line that ends on our joint angles, so the robot keeps our arm configuration."""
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
    path = np.array(path)
    check(model, path)

    send_points(robot, robot.MovL, path)
    error = np.linalg.norm(get_pose(robot)[:3] - [x, y, z])
    if error > MAX_POSITION_ERROR:
        raise RuntimeError(f"MovL ended {error:.1f} mm from its target ({x:.0f}, {y:.0f}, {z:.0f})")
