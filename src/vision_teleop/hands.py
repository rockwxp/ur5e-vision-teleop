"""Find hands with MediaPipe, classify OPEN or FIST, and measure the palm in 3D.

    python -m vision_teleop.hands      # live preview; press q to stop
"""

import argparse
from pathlib import Path

import cv2
import mediapipe
import numpy
from mediapipe.tasks.python import BaseOptions, vision

from vision_teleop.camera import capture_frames, pixel_to_point

MODEL_PATH = Path(__file__).resolve().parents[2] / "models/hand_landmarker.task"

# MediaPipe landmark indices.
WRIST = 0
FINGERS = ((5, 6, 7, 8), (9, 10, 11, 12), (13, 14, 15, 16), (17, 18, 19, 20))  # Thumb unused.
PALM = (0, 5, 9, 13, 17)
BONES = ((0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9), (9, 10),
         (10, 11), (11, 12), (9, 13), (13, 14), (14, 15), (15, 16), (13, 17), (0, 17),
         (17, 18), (18, 19), (19, 20))

OPEN_MIN_ANGLE = 130.0  # Degrees. Every finger joint at least this straight -> OPEN.
FIST_MAX_ANGLE = 110.0  # Degrees. Each finger has a joint at least this bent -> FIST.
WHITE = (255, 255, 255)


# ----- Hand selection: which hands become robot input -----

def select_control_hand(hand_positions):
    """Return the one right hand with OPEN or FIST and a valid 3D position, else None."""
    right = [hand for hand in hand_positions if hand["hand_label"] == "Right"]
    if len(right) != 1 or right[0]["hand_shape"] not in ("OPEN", "FIST"):
        return None
    if right[0]["camera_position_meters"] is None:
        return None
    position = numpy.asarray(right[0]["camera_position_meters"], dtype=float)
    if position.shape != (3,) or not numpy.isfinite(position).all():
        return None
    return {"hand_label": "Right", "hand_shape": right[0]["hand_shape"],
            "camera_position_meters": position.tolist()}


def select_gripper_closure(hand_positions):
    """Return 0.0 (open) or 1.0 (close) from the one left hand, else None. No depth needed."""
    left = [hand for hand in hand_positions if hand["hand_label"] == "Left"]
    if len(left) != 1:
        return None
    return {"OPEN": 0.0, "FIST": 1.0}.get(left[0]["hand_shape"])


# ----- Hand shape and palm position -----

def calculate_joint_angle(first, joint, last) -> float | None:
    """Return the angle at joint in degrees, or None for a degenerate input."""
    a = numpy.asarray(first, float) - numpy.asarray(joint, float)
    b = numpy.asarray(last, float) - numpy.asarray(joint, float)
    lengths = numpy.linalg.norm(a) * numpy.linalg.norm(b)
    if not numpy.isfinite(lengths) or lengths == 0.0:
        return None
    return float(numpy.degrees(numpy.arccos(numpy.clip(a.dot(b) / lengths, -1.0, 1.0))))


def classify_hand_shape(world_landmarks) -> str:
    """Return OPEN, FIST or UNKNOWN from the four long fingers."""
    if len(world_landmarks) != 21:
        return "UNKNOWN"
    straight = bent = True
    for finger in FINGERS:
        points = [(world_landmarks[i].x, world_landmarks[i].y, world_landmarks[i].z)
                  for i in finger]
        angles = (calculate_joint_angle(*points[0:3]), calculate_joint_angle(*points[1:4]))
        if None in angles:
            return "UNKNOWN"
        straight = straight and min(angles) >= OPEN_MIN_ANGLE
        bent = bent and min(angles) <= FIST_MAX_ANGLE
    return "OPEN" if straight else "FIST" if bent else "UNKNOWN"


def calculate_palm_position(image_landmarks, depth_m, intrinsics) -> dict[str, object]:
    """Average the wrist and finger bases, then read RealSense depth at that pixel."""
    u = sum(image_landmarks[i].x for i in PALM) / len(PALM)
    v = sum(image_landmarks[i].y for i in PALM) / len(PALM)
    if not (numpy.isfinite(u) and numpy.isfinite(v) and 0.0 <= u < 1.0 and 0.0 <= v < 1.0):
        return {"pixel_position": None, "camera_position_meters": None}
    height, width = depth_m.shape
    x, y = int(u * width), int(v * height)
    return {"pixel_position": (x, y),
            "camera_position_meters": pixel_to_point(depth_m, intrinsics, x, y,
                                                     depth_window_radius=2)}


# ----- Preview drawing -----

def draw_hands(color_image, detection_result, hand_positions) -> numpy.ndarray:
    """Draw landmarks, labels, palm positions and the right-hand status on a copy."""
    image = color_image.copy()
    height, width = image.shape[:2]
    cv2.putText(image, f"Hands: {len(detection_result.hand_landmarks)}", (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, WHITE, 2)
    for landmarks in detection_result.hand_landmarks:
        pixels = [(int(point.x * width), int(point.y * height)) for point in landmarks]
        for start, end in BONES:
            cv2.line(image, pixels[start], pixels[end], (0, 255, 0), 2)
        for pixel in pixels:
            cv2.circle(image, pixel, 3, (255, 255, 0), -1)
    for index, categories in enumerate(detection_result.handedness):
        if categories:
            text = f"Hand {index + 1}: {categories[0].category_name} {categories[0].score:.2f}"
            cv2.putText(image, text, (10, 50 + index * 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        WHITE, 2)
    for index, hand in enumerate(hand_positions):
        lines = [f"{hand['hand_label']}: {hand['hand_shape']}"]
        position = hand["camera_position_meters"]
        if position is None:
            lines.append("Depth unavailable")
        else:
            lines += [f"{axis}={value:.3f} m" for axis, value in zip("XYZ", position)]
        x, y = 10, 110 + index * 100
        if hand["pixel_position"] is not None:
            cv2.circle(image, hand["pixel_position"], 7, WHITE, 2)
            x, y = hand["pixel_position"][0] + 10, hand["pixel_position"][1] + 25
        # Keep the text block inside the image.
        x = max(5, min(x, width - 90))
        y = max(15, min(y, height - 10 - 16 * len(lines)))
        for line in lines:
            cv2.putText(image, line, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.35, WHITE, 1)
            y += 16
    control = select_control_hand(hand_positions)
    status = {None: "INACTIVE | No arm update", "OPEN": "OPEN | Position",
              "FIST": "FIST | Orientation"}[control and control["hand_shape"]]
    cv2.putText(image, "Right control: " + status, (10, height - 15),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, WHITE, 1)
    return image


# ----- Tracker -----

class HandTracker:
    """Run the MediaPipe hand model on camera frames."""

    def __init__(self, model_path=MODEL_PATH) -> None:
        if not Path(model_path).is_file():
            raise FileNotFoundError(f"Model file not found: {model_path}")
        options = vision.HandLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=str(model_path),
                                     delegate=BaseOptions.Delegate.CPU),
            running_mode=vision.RunningMode.VIDEO,
            num_hands=2,
        )
        self.hand_detector = vision.HandLandmarker.create_from_options(options)
        self.previous_timestamp_ms = -1
        self.latest_detection_result = None
        self.latest_hand_positions: list[dict[str, object]] = []

    def close(self) -> None:
        self.hand_detector.close()

    def detect_frame(self, frame) -> None:
        """Detect hands. Each result has hand_label, hand_shape, pixel and camera position."""
        timestamp_ms = frame["received_at_ns"] // 1_000_000
        if timestamp_ms <= self.previous_timestamp_ms:
            raise ValueError("Frame timestamps must increase in milliseconds.")
        image = mediapipe.Image(image_format=mediapipe.ImageFormat.SRGB, data=frame["rgb"])
        result = self.hand_detector.detect_for_video(image, timestamp_ms)
        self.previous_timestamp_ms = timestamp_ms
        hands = []
        for index, landmarks in enumerate(result.hand_landmarks):
            hand = calculate_palm_position(landmarks, frame["depth_m"], frame["intrinsics"])
            hand["hand_shape"] = "UNKNOWN"
            if index < len(result.hand_world_landmarks):
                hand["hand_shape"] = classify_hand_shape(result.hand_world_landmarks[index])
            categories = result.handedness[index]
            hand["hand_label"] = categories[0].category_name if categories else "Unknown"
            hand["hand_label_score"] = categories[0].score if categories else None
            hands.append(hand)
        self.latest_detection_result = result
        self.latest_hand_positions = hands

    def draw_frame(self, frame) -> numpy.ndarray:
        return draw_hands(frame["rgb"], self.latest_detection_result, self.latest_hand_positions)

    def process_frame(self, frame) -> numpy.ndarray:
        self.detect_frame(frame)
        return self.draw_frame(frame)


def main() -> int:
    parser = argparse.ArgumentParser(description="Show hand detection on the RealSense image.")
    parser.add_argument("--capture", type=int, help="Stop after this many frames.")
    parser.add_argument("--model", default=str(MODEL_PATH), help="Hand landmarker model.")
    args = parser.parse_args()
    tracker = HandTracker(args.model)
    try:
        report = capture_frames(args.capture, preview=True, frame_processor=tracker.process_frame)
    finally:
        tracker.close()
    print("frames_received:", report["frames_received"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
