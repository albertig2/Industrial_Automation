import time
import config
import suction
from trajectory import move_j, move_l


def pick_and_place(robot, model, pick, place, travel_z=config.TRAVEL_Z):
    """pick, place: (x, y, z) flange positions in mm."""
    px, py, pz = pick
    dx, dy, dz = place

    move_j(robot, model, px, py, travel_z)        # above the block
    move_l(robot, model, px, py, pz)         # straight down
    suction.set_vacuum(robot, True, config.USE_TOOL, config.VACUUM)
    time.sleep(config.PICK_DELAY)          # let it grip
    move_l(robot, model, px, py, travel_z)   # straight up

    move_j(robot, model, dx, dy, travel_z)        # above the drop-off point
    move_l(robot, model, dx, dy, dz)         # straight down
    suction.set_vacuum(robot, False, config.USE_TOOL, config.VACUUM)
    time.sleep(config.RELEASE_DELAY)       # let go
    move_l(robot, model, dx, dy, travel_z)   # straight up
