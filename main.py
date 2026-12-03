
import time
import matplotlib.pyplot as plt
from DobotTCP import Dobot

import calibrate
import camera
import config
import pick_and_place
import robot_model
import suction
import vision


def check(result, label=""):
    """Library calls return (error_code, response, command)."""
    err, rsp, cmd = result
    print(f"[{label or cmd}] err={err} rsp={rsp}")
    return err


def main():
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
        image = camera.take_picture("calibration")
        p_pix, p_mm = calibrate.get_calibration_points(image)
        H = calibrate.calibrate(p_pix, p_mm)

        # Cube detection
        camera.take_picture("scene")
        cubes_mm = [calibrate.pixel_to_robot(H, u, v) for u, v in vision.find_cubes("scene.jpg")]
        print("Close the image windows to continue")
        plt.show()                                           # check the detection before anything moves
        if len(cubes_mm) != config.N_BLOCKS:
            raise SystemExit(f"Found {len(cubes_mm)} cubes, expected {config.N_BLOCKS}")

        # Pick and place: flange heights, the cup is LG below the flange
        z_pick = config.Z_TABLE + config.BLOCK_H + config.LG                 # cup on top of the block
        targets = []
        for i, (x, y) in enumerate(cubes_mm):
            z_place = config.Z_TABLE + (i + 1) * config.BLOCK_H + config.PLACE_GAP + config.LG
            targets.append(((x, y, z_pick), (*config.STACK_XY, z_place)))
            print(f"Block {i}: pick ({x:.0f}, {y:.0f}, {z_pick:.0f}) -> place z = {z_place:.0f}")
        if input("Move now? [y/N] ").strip().lower() != "y":
            return
        for pick, place in targets:
            pick_and_place.pick_and_place(robot, model, pick, place)

        check(robot.MovJ(home), "Home")
    finally:
        suction.set_vacuum(robot, False, config.USE_TOOL, config.VACUUM)   # never leave the vacuum on
        robot.DisableRobot()
        robot.Disconnect()


if __name__ == "__main__":
    main()