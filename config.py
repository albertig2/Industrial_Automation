import numpy as np
# ---- Connection ----
ROBOT_IP = "192.168.5.1"
PORT = 29999  # Dashboard port


# ---- Robot model ----
L1, L2, L3, L4, L5, L6 = 167, 86, 189, 160, 101, 65 # Dimensions (mm)
LG = 70                      # measured: flange face to end of suction cup (mm)

# ---- Robot ----
SPEED = 20                   # % speed factor for MovJ/MovL (move_j/move_l use the trajectory speeds below)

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
Q_HOME = [0, 0, 0, 0, 0, 0]
STACK_XY = [-200, 200]
TRAVEL_Z = 220         # flange height while travelling (mm): the carried block clears a 2-block stack


# ---- Vaccum ----
USE_TOOL = True     # vacuum on the tool flange output
VACUUM = 1          # which output switches the vacuum
PICK_DELAY = 1.0       # s to let the cup grip
RELEASE_DELAY = 0.3    # s to let go


# ---- Trajectories (trajectory.py) ----
DT = 0.05            # s between points sent to the robot
JOINT_SPEED = 30     # deg/s, average speed of the joint that moves the most
LINEAR_SPEED = 40    # mm/s, average speed of the suction cup in a straight move
MAX_STEP = 5.0       # deg, largest joint change between two points (more = the arm would flip)


# ---- Camera ----
CAM = 1
CAM_WARMUP = 1       # frames read and thrown away before the photo, so auto-exposure can settle


# ---- Vision ----
BLUR_SIGMA = 2           # Gaussian blur before thresholding (pixels)
CIRCULARITY_TOL = 0.1    # a blob is a cube if its circularity is pi/4 (a square) +- this


# ---- Blocks ----
BLOCK_H = 40
N_BLOCKS = 3
PLACE_GAP = 2
CLEARANCE = 20

