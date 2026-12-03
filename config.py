import numpy as np
# ---- Connection ----
ROBOT_IP = "192.168.5.1"
PORT = 29999  # Dashboard port


# ---- Robot model ----
L1, L2, L3, L4, L5, L6 = 167, 86, 189, 160, 101, 65 # Dimensions (mm)
LG = 70                      # measured: flange face to end of suction cup (mm)

# ---- Robot ----
SPEED = 20                   # % speed factor for every MovJ/MovL (move_j/move_l send MovJ/MovL)

# ---- Safety limits (PLACE HOLDERS) ----
Q_MIN = np.array([-180, -90, -140, -140, -150, -180])   # degrees
Q_MAX = -Q_MIN
Z_TABLE = 6                  # top of the mat in robot base frame (mm), same as safety.py
MARGIN_Z = 20                # clearance above the mat (mm)
TIP_MARGIN = 0     # how close the suction cup tip may get to the mat (mm): 0 = it may touch

R_MIN = 100                  # keep-out radius around the base axis (mm)
R_MAX = 480                  # max tip distance from the shoulder (mm)
SHOULDER = np.array([0, 0, L1])
Z_MAX = 350                  # highest tip position needed for the task (mm)


# ---- Task area ----
AREA_X = (-250, 150)         # task area on the table (mm)
AREA_Y = (180, 450)


# ---- Positions ----
Q_HOME = [-10, 5, -110, 15, 90, 0]  # rest: arm folded beside the mat, out of the photo (same as TP final)
Q_READY = [-96.6, 18.0, 94.7, -22.7, -90.0, 0.0]  # cup down above the task area: passes safety.check_pose
# Home <-> ready is a fixed MovJ without safety checks. Checked once offline (simulated): cup tip never
# below 150 mm, but it passes above Z_MAX. Every move_j / move_l starts from ready, in the same arm configuration.
STACK_XY = [-112, 250]
TRAVEL_Z = 170         # flange height while travelling (mm): the carried block clears a full 4-block stack


# ---- Vaccum ----
USE_TOOL = True     # vacuum on the tool flange output
VACUUM = 1          # which output switches the vacuum
PICK_DELAY = 1.0       # s to let the cup grip
RELEASE_DELAY = 0.5    # s to let go


# ---- Trajectories (trajectory.py) ----
# These only set how closely each planned move is checked (about 1.5 deg / 2 mm between
# checked points); the robot's speed is SPEED.
DT = 0.05            # s between checked points (with the speeds below: 1.5 deg / 2 mm)
JOINT_SPEED = 30     # deg/s, average speed of the joint that moves the most
LINEAR_SPEED = 40    # mm/s, average speed of the suction cup in a straight move
MAX_STEP = 5.0       # deg, largest joint change between two points (more = the arm would flip)
WAYPOINT_STEP = 5.0  # deg: a checked point is sent to the robot (one MovJ / MovL) each time the joints have moved this much
CP_RATE = 50         # blending between the sent points, 0-100 (0 = the arm stops exactly at every point)
MAX_WAYPOINTS = 60   # refuse a move with more sent points (the robot's queue length is not documented)


# ---- Camera ----
CAM = 1
CAM_WARMUP = 10      # frames read and thrown away before the photo, so auto-exposure can settle


# ---- Vision ----
BLUR_SIGMA = 2           # Gaussian blur before thresholding (pixels)
CIRCULARITY_TOL = 0.1    # a blob is a cube if its circularity is pi/4 (a square) +- this


# ---- Blocks ----
BLOCK_H = 11
N_BLOCKS = 4
PLACE_GAP = 5
PRESS_DEPTH = 4      # mm the cup is pushed into the block top so it seals
CLEARANCE = 20

