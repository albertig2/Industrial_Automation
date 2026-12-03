import time
import config
import suction


def pose(x, y, z, rx=180, ry=0, rz=0):
    """Pose string for MovJ/MovL, cup pointing down by default."""
    return f"pose={{{x:.1f},{y:.1f},{z:.1f},{rx},{ry},{rz}}}"


def pick_and_place(robot, pick, place, travel_z=config.TRAVEL_Z):
    """pick, place: (x, y, z) flange positions in mm."""
    px, py, pz = pick
    dx, dy, dz = place

    robot.MovJ(pose(px, py, travel_z))     # above the block
    robot.MovL(pose(px, py, pz))           # straight down
    suction.set_vacuum(robot, True, config.USE_TOOL, config.VACUUM)
    time.sleep(config.PICK_DELAY)          # let it grip
    robot.MovL(pose(px, py, travel_z))     # straight up

    robot.MovJ(pose(dx, dy, travel_z))     # above the drop-off point
    robot.MovL(pose(dx, dy, dz))           # straight down
    suction.set_vacuum(robot, False, config.USE_TOOL, config.VACUUM)
    time.sleep(config.RELEASE_DELAY)       # let go
    robot.MovL(pose(dx, dy, travel_z))     # straight up