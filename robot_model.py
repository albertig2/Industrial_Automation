"""Dobot Magician E6 model and safe workspace, using Peter Corke's Robotics Toolbox.
Units: mm and radians
Run it directly to plot the robot at q = 0 and the workspace.
"""
import numpy as np
import matplotlib.pyplot as plt
import roboticstoolbox as rtb
from spatialmath import SE3

import config

def model():
    """Return the E6 as a modified-DH robot with the gripper as tool."""
    L1 = config.L1
    L2 = config.L2
    L3 = config.L3
    L4 = config.L4
    L5 = config.L5
    L6 = config.L6
    LG = config.LG
    h = np.pi / 2
    links = [
        rtb.RevoluteMDH(d=L1, a=0,  alpha=0,  offset=0,  qlim=np.radians([-360, 360])),
        rtb.RevoluteMDH(d=L2, a=0,  alpha=h,  offset=h,  qlim=np.radians([-135, 135])),
        rtb.RevoluteMDH(d=0,  a=L3, alpha=0,  offset=0,  qlim=np.radians([-154, 154])),
        rtb.RevoluteMDH(d=0,  a=L4, alpha=0,  offset=-h, qlim=np.radians([-160, 160])),
        rtb.RevoluteMDH(d=L5, a=0,  alpha=-h, offset=0,  qlim=np.radians([-173, 173])),
        rtb.RevoluteMDH(d=L6, a=0,  alpha=h,  offset=0,  qlim=np.radians([-360, 360])),
    ]
    return rtb.DHRobot(links, name="E6", tool=SE3.Tz(LG))



def positions(model, q):
    """7x3 array: origins of frames 1-6 and the gripper tip (mm)."""
    frames = model.fkine_all(q)              # base frame + one frame per link
    P = np.array([T.t for T in frames])[1:7]
    tip = model.fkine(q).t                   # includes the tool
    return np.vstack([P, tip])