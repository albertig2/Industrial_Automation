from DobotTCP import Dobot
import calibrate
import robot_model
def main():
    image = camera.take_picture("calibration")
    H = calibrate.calibrate(image, calibrate.ask_robot_points())
    # H = calibrate.load_calibration()
    
    model = robot_model.model()            # kinematic model, built once
    robot = Dobot(ip=config.ROBOT_IP, port=config.PORT)   # the real arm
    ...
    errors = safety.check_pose(model, q)
    # Either her or another place an analytics file for showing and answering the task 1 (workspace, robot model plot) 
    
    
    # CALIBRATE
    # arguments for calibration, and points robot and obtaining points pixels by a click, returning H
    # return H
    
    # VISION
    # identify objects, use pixel_to_robot(H, u, v)
    # Give pickup point, but probably also drop off points
    # return points of interests
    
    # Enable robot
    # check for connection 
    
    # PICK AND PLACE
    # use pick_and_place(robot, pick, place, travel_z=config.TRAVEL_Z)
    # repeat if necessary (depending on how many pickup points we have)
    
    # Return home, disable robot
    # Disable robot
    # Return 
    
    return
    
    



if __name__ == "__main__":
    main()
    
    
    """
    Command-line options: --dry-run (no robot: plan, check and plot only), --recalibrate, --image FILE (skip the camera).
 1. model = robot_model.model()
 2. Robot (skipped in dry run): Dobot(ip, port), Connect(), fail if robot.connection is None, then ClearError, EnableRobot, SpeedFactor(config.SPEED).
    - Model check: read GetAngle() and GetPose() (parsed with the regex from move_to_image_point.py:305). Compare robot_model.positions(model, q)[5] (the flange) with the robot's pose and stop if they are more than ~5 mm apart, because a model mismatch would make every check meaningless.
 3. Move to Q_HOME with plan_home, so the arm is out of the photo.
 4. Calibration: with --recalibrate take a frame → calibrate.get_calibration_points(frame) → calibrate.calibrate(P_pix, P_mm). Otherwise calibrate.load_calibration().
 5. Photo: camera.take_picture("scene") (or --image) → vision.find_cubes("scene.jpg", H).
 6. Plan all 3 blocks up front (each block's plan starts where the previous one ended). Any unsafe point raises before the robot has moved at all. Sort blocks by distance to the stack, farthest first, so the arm doesn't reach over blocks still waiting.
 7. Print the targets and show the detection and simulation plots. Dry run stops here. Otherwise ask "Move now? [y/N]".
 8. run_plan for each block, then plan_home.
 9. finally: vacuum off, DisableRobot(), Disconnect(), even after an error or Ctrl+C.
    """