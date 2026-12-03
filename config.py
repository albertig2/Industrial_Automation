import numpy as np
# ---- Connection ----
ROBOT_IP = "192.168.5.1"
PORT = 29999  # Dashboard port


# ---- Robot model ----
L1, L2, L3, L4, L5, L6 = 167, 86, 189, 160, 101, 65 # Dimensions (mm)
LG = 70                      # measured: flange face to end of suction cup (mm)

# ---- Robot ----
SPEED = 20                   # % speed factor, keep low while testing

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


# ---- Vaccum ----
USE_TOOL = True     # vacuum on the tool flange output
VACUUM = 1          # which output switches the vacuum
TRAVEL_Z = 220         # flange height while travelling (mm): the carried block clears a 2-block stack
PICK_DELAY = 1.0       # s to let the cup grip
RELEASE_DELAY = 0.3    # s to let go


# ---- Camera ----
CAM = 1


# ---- Blocks ----
BLOCK_H = 40
N_BLOCKS = 3
PLACE_GAP = 2
CLEARANCE = 20

