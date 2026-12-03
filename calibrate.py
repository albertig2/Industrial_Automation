import json

import cv2
import numpy as np

CALIBRATION_FILE = "calibration.json"


def ask_robot_points(n=5):
    """Type the robot X, Y of each point, e.g. 55, 350. Points 1-4: corners, point 5: check point."""
    points = []
    for i in range(n):
        x, y = input(f"Point {i + 1} (x, y): ").split(",")
        points.append((float(x), float(y)))
    return np.array(points, dtype=np.float32)


def click_points(image, n):
    """Click n points in order. Right-click undoes, Enter accepts."""
    points = []

    def on_mouse(event, u, v, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and len(points) < n:
            points.append((u, v))
        elif event == cv2.EVENT_RBUTTONDOWN and points:
            points.pop()

    cv2.namedWindow("Click points")
    cv2.setMouseCallback("Click points", on_mouse)
    while True:
        view = image.copy()
        for i, p in enumerate(points):
            cv2.drawMarker(view, p, (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
            cv2.putText(view, str(i + 1), (p[0] + 8, p[1] - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        cv2.imshow("Click points", view)
        if cv2.waitKey(30) == 13 and len(points) == n:     # Enter
            cv2.destroyAllWindows()
            return np.array(points, dtype=np.float32)


def get_calibration_points(image, n=5):
    """Ask for the robot points, then click the same points in the image."""
    P_mm = ask_robot_points(n)
    P_pix = click_points(image, n)
    return P_pix, P_mm


def check_error(P_pix, P_mm):
    """Fit with points 1-4 only and predict point 5: the honest accuracy check."""
    H4, _ = cv2.findHomography(P_pix[:4], P_mm[:4])
    x, y = pixel_to_robot(H4, *P_pix[4])
    error = np.hypot(x - P_mm[4, 0], y - P_mm[4, 1])
    print(f"Check point error: {error:.1f} mm")
    return error


def calibrate(P_pix, P_mm):
    """Pixels -> mm homography from all points, saved to calibration.json."""
    if len(P_pix) > 4:
        check_error(P_pix, P_mm)
    H, _ = cv2.findHomography(P_pix, P_mm)
    save_calibration(H)
    return H


def save_calibration(H):
    with open(CALIBRATION_FILE, "w") as f:
        json.dump({"H": H.tolist()}, f)
    
    
def load_calibration():
    with open(CALIBRATION_FILE) as f:
        return np.array(json.load(f)["H"])


def pixel_to_robot(H, u, v):
    point = np.array([[[u, v]]], dtype=np.float32)
    x, y = cv2.perspectiveTransform(point, H)[0, 0]
    return float(x), float(y)


def robot_to_pixel(H, x, y):
    point = np.array([[[x, y]]], dtype=np.float32)
    u, v = cv2.perspectiveTransform(point, np.linalg.inv(H))[0, 0]
    return float(u), float(v)