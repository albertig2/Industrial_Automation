import cv2
import config

def take_picture(picture_name):
    # 0 = default webcam; try 1, 2... if you have multiple cameras
    cap = cv2.VideoCapture(config.CAM)

    if not cap.isOpened():
        raise RuntimeError("Could not open webcam")

    # Let the camera warm up (auto-exposure needs a few frames)
    for _ in range(config.CAM_WARMUP):
        cap.read()

    ret, frame = cap.read()
    cap.release()

    if not ret:
        raise RuntimeError("Failed to capture image")

    cv2.imwrite(f"{picture_name}.jpg", frame)
    print(f"Saved {picture_name}.jpg")

    # Optional: show the image (press any key to close)
    cv2.imshow("Captured image", frame)
    cv2.waitKey(0)
    cv2.destroyAllWindows()

    return frame