"""Compare factory and calibrated HP60C intrinsics on the same AprilTag."""

import argparse
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import yaml

from calibrate_hp60c_single_tag import RGB_TOPIC, TagDetector


FACTORY_K = np.array(
    [[595.6586303710938, 0.0, 342.9445495605469],
     [0.0, 596.5967407226562, 239.531982421875],
     [0.0, 0.0, 1.0]],
)
WINDOW = "HP60C intrinsics comparison"


def marker_corners(size_mm):
    half = size_mm / 2000.0
    return np.array(
        [[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]],
        dtype=np.float32,
    )


def estimate_center(marker, quad, camera, distortion):
    ok, _, center = cv2.solvePnP(
        marker, quad, camera, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE,
    )
    if not ok or not np.isfinite(center).all() or center[2, 0] <= 0:
        return None
    return center.reshape(3)


def main():
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("calibration", type=Path)
    parser.add_argument("--tag-size-mm", type=float)
    args = parser.parse_args()
    try:
        size_mm = args.tag_size_mm
        if size_mm is None:
            size_mm = float(input("Enter the measured outer black edge in mm: "))
        if not np.isfinite(size_mm) or size_mm <= 0:
            raise ValueError("The tag edge must be a positive number in mm.")
        info = yaml.safe_load(args.calibration.read_text(encoding="utf-8"))
        if (info["image_width"], info["image_height"]) != (640, 480):
            raise ValueError("This comparison uses the factory model at 640x480.")
        k = np.array(info["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
        d = np.array(info["distortion_coefficients"]["data"], dtype=np.float64)
        if not np.isfinite(k).all() or not np.isfinite(d).all():
            raise ValueError("The candidate intrinsics contain non-finite values.")
    except (OSError, EOFError, ValueError, KeyError, TypeError, yaml.YAMLError) as error:
        parser.error(str(error))

    models = ((FACTORY_K, np.zeros(5)), (k, d))
    marker = marker_corners(size_mm)
    bridge = CvBridge()
    detector = TagDetector()
    recent = deque(maxlen=5)
    frame = None

    def receive_image(message):
        nonlocal frame
        frame = bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")

    rclpy.init(args=[])
    node = rclpy.create_node("hp60c_intrinsics_comparison")
    node.create_subscription(Image, RGB_TOPIC, receive_image, qos_profile_sensor_data)
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    waiting = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.putText(waiting, "Waiting for HP60C RGB...", (12, 35),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    cv2.imshow(WINDOW, waiting)
    print("Hold the tag still for one second. Space logs both models in mm. Q exits.")
    print("Camera coordinates: X right, Y down, Z forward.")

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.06)
            if frame is not None:
                image, frame = frame, None
                if image.shape[:2] != (480, 640):
                    print(f"Expected 640x480, received {image.shape[1]}x{image.shape[0]}.")
                    break
                quad = detector.find(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
                poses = ([estimate_center(marker, quad, *model) for model in models]
                         if quad is not None else [])
                if poses and all(position is not None for position in poses):
                    recent.append(poses)
                    cv2.polylines(image, [np.rint(quad).astype(np.int32)],
                                  True, (0, 255, 0), 2)
                else:
                    recent.clear()
                label = f"Tag 3 | valid frames {len(recent)}/5 | Space: log | Q: exit"
                cv2.putText(image, label, (10, 24),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)
                cv2.imshow(WINDOW, image)
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q"), ord("Q")):
                break
            if key == ord(" "):
                if len(recent) < recent.maxlen:
                    print("Hold Tag 3 still until the window shows 5 valid frames.")
                    continue
                old, new = np.median(np.array(recent), axis=0) * 1000.0
                for label, center in (("Factory", old), ("Candidate", new)):
                    x, y, z = center
                    print(f"{label:9s} X={x:+7.1f} Y={y:+7.1f} Z={z:7.1f} mm")
                print()
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
