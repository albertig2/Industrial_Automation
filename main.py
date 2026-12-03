
import argparse
import os
import time
import matplotlib.pyplot as plt
import roboticstoolbox as rtb
from DobotTCP import Dobot

import calibrate
import camera
import config
import pick_and_place
import robot_model
import safety
import suction
import trajectory
import vision


def check(result, label=""):
    """Library calls return (error_code, response, command)."""
    err, rsp, cmd = result
    print(f"[{label or cmd}] err={err} rsp={rsp}")
    return err


def get_H(recalibrate):
    """Use calibration.json unless --recalibrate is given or the file is missing."""
    if not recalibrate and os.path.exists(calibrate.CALIBRATION_FILE):
        print(f"Using {calibrate.CALIBRATION_FILE} (run with --recalibrate for a new one)")
        return calibrate.load_calibration()
    image = camera.take_picture("calibration")
    p_pix, p_mm = calibrate.get_calibration_points(image)
    return calibrate.calibrate(p_pix, p_mm)                 # also saves calibration.json


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--recalibrate", action="store_true",
                        help="take a new calibration photo instead of using calibration.json")
    args = parser.parse_args()

    model = robot_model.model()                          # kinematic model, built once
    robot = Dobot(ip=config.ROBOT_IP, port=config.PORT)
    robot.Connect()
    if robot.connection is None:
        raise SystemExit("Could not connect to the robot")
    try:
        check(robot.ClearError(), "ClearError")
        check(robot.EnableRobot(), "EnableRobot")
        time.sleep(2)
        check(robot.SpeedFactor(config.SPEED), "SpeedFactor")
        home = "joint={" + ",".join(map(str, config.Q_HOME)) + "}"
        check(robot.MovJ(home), "Home")                      # arm out of the photo

        # Calibration
        H = get_H(args.recalibrate)

        # Cube detection
        camera.take_picture("scene")
        cubes_mm = [calibrate.pixel_to_robot(H, u, v) for u, v in vision.find_cubes("scene.jpg")]
        print("Close the image windows to continue")
        plt.show()                                           # check the detection before anything moves
        if len(cubes_mm) != config.N_BLOCKS:
            raise SystemExit(f"Found {len(cubes_mm)} cubes, expected {config.N_BLOCKS}")

        # Pick and place: flange heights, the cup is LG below the flange
        z_pick = config.Z_TABLE + config.BLOCK_H + config.LG - config.PRESS_DEPTH   # cup pressed into the block top
        targets = []
        for i, (x, y) in enumerate(cubes_mm):
            z_place = config.Z_TABLE + (i + 1) * config.BLOCK_H + config.PLACE_GAP + config.LG
            targets.append(((x, y, z_pick), (*config.STACK_XY, z_place)))
            print(f"Block {i}: pick ({x:.0f}, {y:.0f}, {z_pick:.0f}) -> place z = {z_place:.0f}")
        if input("Move now? [y/N] ").strip().lower() != "y":
            return
        # Home is in another arm configuration, so move_j from there can flip the arm. Go to a safe ready
        # pose first with a fixed MovJ; every move_j / move_l after this is checked and starts from ready
        errors = safety.check_pose(model, config.Q_READY)
        if errors:
            raise SystemExit(f"Q_READY is not safe: {errors}")
        ready = "joint={" + ",".join(map(str, config.Q_READY)) + "}"
        check(robot.MovJ(ready), "Ready")
        for pick, place in targets:
            pick_and_place.pick_and_place(robot, model, pick, place)

        # Back the same way: above the stack -> ready (checked) -> home (the fixed MovJ)
        safety.check_path(model, rtb.jtraj(trajectory.get_angles(robot), config.Q_READY, 50).q)
        check(robot.MovJ(ready), "Ready")
        check(robot.MovJ(home), "Home")
    finally:
        suction.set_vacuum(robot, False, config.USE_TOOL, config.VACUUM)   # never leave the vacuum on
        robot.DisableRobot()
        robot.Disconnect()


if __name__ == "__main__":
    main()