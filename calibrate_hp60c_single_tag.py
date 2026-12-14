"""Calibrate the HP60C RGB stream with AprilTag 36h11 ID 3."""

import argparse
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np


RGB_TOPIC = "/ascamera_hp60c/camera_publisher/rgb0/image"
TAG_ID = 3
MIN_VIEWS = 20
WINDOW = "HP60C single AprilTag calibration"


class TagDetector:
    def __init__(self):
        aruco = cv2.aruco
        self.dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
        if hasattr(aruco, "ArucoDetector"):
            parameters = aruco.DetectorParameters()
        else:
            parameters = aruco.DetectorParameters_create()
        parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        self.parameters = parameters
        self.detector = (
            aruco.ArucoDetector(self.dictionary, parameters)
            if hasattr(aruco, "ArucoDetector")
            else None
        )

    def find(self, gray):
        if self.detector is None:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.dictionary, parameters=self.parameters
            )
        else:
            corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            return None
        for quad, marker_id in zip(corners, ids.ravel()):
            if marker_id == TAG_ID:
                return quad.reshape(4, 2).astype(np.float32)
        return None


def calibrate(corners, image_size, tag_size_mm):
    size = tag_size_mm / 1000.0
    marker = np.array(
        [[0, 0, 0], [size, 0, 0], [size, size, 0], [0, size, 0]],
        dtype=np.float32,
    )
    training = [quad for i, quad in enumerate(corners) if i % 5 != 4]
    validation = corners[4::5]
    rms, k, d, _, _ = cv2.calibrateCamera(
        [marker] * len(training), training, image_size, None, None,
        flags=cv2.CALIB_FIX_K3,
    )
    if not np.isfinite(rms) or not np.isfinite(k).all() or not np.isfinite(d).all():
        raise ValueError("Calibration did not converge. Capture more varied views.")
    errors = []
    for quad in validation:
        ok, rotation, translation = cv2.solvePnP(
            marker, quad, k, d, flags=cv2.SOLVEPNP_IPPE
        )
        if not ok:
            raise ValueError("Validation failed. Capture more varied views.")
        projected, _ = cv2.projectPoints(marker, rotation, translation, k, d)
        delta = projected.reshape(4, 2) - quad
        errors.append(float(np.sqrt(np.mean(np.sum(delta * delta, axis=1)))))
    return k, d, rms, errors


def save_camera_info(path, image_size, k, d):
    import yaml

    def matrix(values):
        return {"rows": values.shape[0], "cols": values.shape[1],
                "data": values.ravel().tolist()}

    rectified_k, _ = cv2.getOptimalNewCameraMatrix(k, d, image_size, 0)
    projection = np.column_stack((rectified_k, np.zeros(3)))
    info = {
        "image_width": image_size[0],
        "image_height": image_size[1],
        "camera_name": "hp60c_rgb",
        "camera_matrix": matrix(k),
        "distortion_model": "plumb_bob",
        "distortion_coefficients": matrix(d.reshape(1, -1)),
        "rectification_matrix": matrix(np.eye(3)),
        "projection_matrix": matrix(projection),
    }
    with path.open("x", encoding="utf-8") as output:
        yaml.safe_dump(info, output, sort_keys=False)


def main():
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag-size-mm", type=float, help="Outer black-square edge in mm")
    parser.add_argument(
        "--output", type=Path,
        default=Path(datetime.now().strftime("hp60c_single_tag_%Y%m%d_%H%M%S.yaml")),
    )
    args = parser.parse_args()
    try:
        tag_size_mm = args.tag_size_mm
        if tag_size_mm is None:
            tag_size_mm = float(input("Measure the outer black edge and enter its length in mm: "))
    except (ValueError, EOFError):
        parser.error("Enter the measured tag edge in millimetres.")
    if not np.isfinite(tag_size_mm) or tag_size_mm <= 0:
        parser.error("The tag edge must be a positive number.")

    detector = TagDetector()
    bridge = CvBridge()
    samples = []
    frame = None
    latest_quad = None
    image_size = None

    def receive_image(message):
        nonlocal frame
        frame = bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")

    rclpy.init(args=[])
    node = rclpy.create_node("hp60c_single_tag_calibration")
    node.create_subscription(Image, RGB_TOPIC, receive_image, qos_profile_sensor_data)
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    waiting = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.putText(waiting, "Waiting for HP60C RGB...", (12, 35),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    cv2.imshow(WINDOW, waiting)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if frame is not None:
                preview, frame = frame, None
                size = (preview.shape[1], preview.shape[0])
                quad = detector.find(cv2.cvtColor(preview, cv2.COLOR_BGR2GRAY))
                latest_quad = quad
                label = "Show AprilTag 36h11 ID 3"
                if quad is not None:
                    polygon = np.rint(quad).astype(np.int32)
                    cv2.polylines(preview, [polygon], True, (0, 255, 0), 2)
                    label = "Tag 3 detected"
                text = f"{label} | {len(samples)} views | Space: capture | C: fit | Q: exit"
                cv2.putText(preview, text, (8, 22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1)
                cv2.imshow(WINDOW, preview)
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q"), ord("Q")):
                break
            if key == ord(" ") and latest_quad is not None:
                if image_size is not None and size != image_size:
                    print("Image size changed. Restart at a fixed resolution.")
                    continue
                if any(np.linalg.norm(latest_quad - quad, axis=1).mean() < 8
                       for quad in samples):
                    print("Move or tilt the marker before the next capture.")
                    continue
                image_size = size
                samples.append(latest_quad.copy())
                print(f"Captured view {len(samples)}")
            if key in (ord("c"), ord("C")):
                if len(samples) < MIN_VIEWS:
                    print(f"Capture at least {MIN_VIEWS} different views.")
                    continue
                try:
                    k, d, rms, errors = calibrate(samples, image_size, tag_size_mm)
                    save_camera_info(args.output, image_size, k, d)
                except (cv2.error, ValueError, FileExistsError) as error:
                    print(error)
                    continue
                print(f"Fit RMS {rms:.3f} px")
                print(f"Held-out RMS range {min(errors):.3f} to {max(errors):.3f} px")
                print(f"K:\n{k}\nD: {d.ravel()}")
                print(f"Saved {args.output.resolve()}")
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
