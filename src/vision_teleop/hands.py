"""Detect two hands and show their landmarks."""

import argparse
from pathlib import Path

import cv2
import mediapipe
import numpy
from mediapipe.tasks.python import BaseOptions, vision

from vision_teleop.camera import capture_frames, pixel_to_point

HAND_CONNECTIONS = (
    (0, 1),
    (1, 2),
    (2, 3),
    (3, 4),
    (0, 5),
    (5, 6),
    (6, 7),
    (7, 8),
    (5, 9),
    (9, 10),
    (10, 11),
    (11, 12),
    (9, 13),
    (13, 14),
    (14, 15),
    (15, 16),
    (13, 17),
    (0, 17),
    (17, 18),
    (18, 19),
    (19, 20),
)

STRAIGHT_FINGER_MINIMUM_ANGLE_DEGREES = 130.0
BENT_FINGER_MAXIMUM_ANGLE_DEGREES = 110.0


def select_control_hand(hand_positions):
    """Return one valid right hand, or no control input."""
    right_hands = [hand for hand in hand_positions if hand["hand_label"] == "Right"]
    if len(right_hands) != 1:
        return None
    hand = right_hands[0]
    if hand["hand_shape"] not in ("OPEN", "FIST"):
        return None
    position = hand["camera_position_meters"]
    if position is None:
        return None
    position = numpy.asarray(position, dtype=float)
    if position.shape != (3,) or not numpy.isfinite(position).all():
        return None
    return {
        "hand_label": "Right",
        "hand_shape": hand["hand_shape"],
        "camera_position_meters": position.tolist(),
    }


def select_gripper_closure(hand_positions):
    """Return a closure target for one valid left hand."""
    left_hands = [hand for hand in hand_positions if hand["hand_label"] == "Left"]
    if len(left_hands) != 1:
        return None
    shape = left_hands[0]["hand_shape"]
    if shape == "OPEN":
        return 0.0
    if shape == "FIST":
        return 1.0
    return None


def calculate_joint_angle(
    first_point,
    joint_point,
    last_point,
) -> float | None:
    """Calculate the angle at the middle point in degrees."""
    first_position = numpy.asarray(first_point, dtype=float)
    joint_position = numpy.asarray(joint_point, dtype=float)
    last_position = numpy.asarray(last_point, dtype=float)

    first_direction = first_position - joint_position
    last_direction = last_position - joint_position

    if not numpy.isfinite(first_direction).all():
        return None

    if not numpy.isfinite(last_direction).all():
        return None

    first_length = float(numpy.linalg.norm(first_direction))
    last_length = float(numpy.linalg.norm(last_direction))

    if first_length == 0.0 or last_length == 0.0:
        return None

    first_unit_direction = first_direction / first_length
    last_unit_direction = last_direction / last_length

    angle_cosine = float(numpy.dot(first_unit_direction, last_unit_direction))
    angle_cosine = numpy.clip(angle_cosine, -1.0, 1.0)
    angle_degrees = numpy.degrees(numpy.arccos(angle_cosine))

    return float(angle_degrees)


def classify_hand_shape(hand_world_landmarks) -> str:
    """Classify four long fingers without using the thumb."""
    if len(hand_world_landmarks) != 21:
        return "UNKNOWN"

    finger_landmark_groups = (
        (5, 6, 7, 8),
        (9, 10, 11, 12),
        (13, 14, 15, 16),
        (17, 18, 19, 20),
    )

    all_fingers_straight = True
    all_fingers_bent = True

    for finger_landmark_indices in finger_landmark_groups:
        finger_positions = []

        for landmark_index in finger_landmark_indices:
            landmark = hand_world_landmarks[landmark_index]
            finger_positions.append((landmark.x, landmark.y, landmark.z))

        first_joint_angle = calculate_joint_angle(
            finger_positions[0],
            finger_positions[1],
            finger_positions[2],
        )
        second_joint_angle = calculate_joint_angle(
            finger_positions[1],
            finger_positions[2],
            finger_positions[3],
        )

        if first_joint_angle is None or second_joint_angle is None:
            return "UNKNOWN"

        if (
            first_joint_angle < STRAIGHT_FINGER_MINIMUM_ANGLE_DEGREES
            or second_joint_angle < STRAIGHT_FINGER_MINIMUM_ANGLE_DEGREES
        ):
            all_fingers_straight = False

        if (
            first_joint_angle > BENT_FINGER_MAXIMUM_ANGLE_DEGREES
            and second_joint_angle > BENT_FINGER_MAXIMUM_ANGLE_DEGREES
        ):
            all_fingers_bent = False

    if all_fingers_straight:
        return "OPEN"

    if all_fingers_bent:
        return "FIST"

    return "UNKNOWN"


def calculate_palm_position(
    hand_landmarks,
    depth_meters: numpy.ndarray,
    camera_intrinsics,
) -> dict[str, object]:
    """Calculate a palm sample pixel and its camera position."""
    palm_landmark_indices = (0, 5, 9, 13, 17)
    horizontal_position_sum = 0.0
    vertical_position_sum = 0.0

    for landmark_index in palm_landmark_indices:
        landmark = hand_landmarks[landmark_index]
        horizontal_position_sum += landmark.x
        vertical_position_sum += landmark.y

    landmark_count = len(palm_landmark_indices)
    palm_horizontal_position = horizontal_position_sum / landmark_count
    palm_vertical_position = vertical_position_sum / landmark_count

    palm_position = {
        "pixel_position": None,
        "camera_position_meters": None,
    }

    if not numpy.isfinite(palm_horizontal_position):
        return palm_position

    if not numpy.isfinite(palm_vertical_position):
        return palm_position

    if not 0.0 <= palm_horizontal_position < 1.0:
        return palm_position

    if not 0.0 <= palm_vertical_position < 1.0:
        return palm_position

    image_height = depth_meters.shape[0]
    image_width = depth_meters.shape[1]
    pixel_x = int(palm_horizontal_position * image_width)
    pixel_y = int(palm_vertical_position * image_height)

    palm_position["pixel_position"] = (pixel_x, pixel_y)
    palm_position["camera_position_meters"] = pixel_to_point(
        depth_meters,
        camera_intrinsics,
        pixel_x,
        pixel_y,
        depth_window_radius=2,
    )

    return palm_position


def draw_hands(
    color_image: numpy.ndarray,
    detection_result: vision.HandLandmarkerResult,
    hand_positions: list[dict[str, object]],
) -> numpy.ndarray:
    """Draw detected hands on a copy of the color image."""
    display_image = color_image.copy()
    image_height = display_image.shape[0]
    image_width = display_image.shape[1]
    hand_count = len(detection_result.hand_landmarks)

    cv2.putText(
        display_image,
        f"Hands: {hand_count}",
        (10, 25),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (255, 255, 255),
        2,
    )

    for hand_landmarks in detection_result.hand_landmarks:
        pixel_positions = []

        for landmark in hand_landmarks:
            pixel_x = int(landmark.x * image_width)
            pixel_y = int(landmark.y * image_height)
            pixel_positions.append((pixel_x, pixel_y))

        for start_index, end_index in HAND_CONNECTIONS:
            start_position = pixel_positions[start_index]
            end_position = pixel_positions[end_index]

            cv2.line(
                display_image,
                start_position,
                end_position,
                (0, 255, 0),
                2,
            )

        for pixel_position in pixel_positions:
            cv2.circle(
                display_image,
                pixel_position,
                3,
                (255, 255, 0),
                -1,
            )

    for hand_index, hand_categories in enumerate(detection_result.handedness):
        if not hand_categories:
            continue

        hand_category = hand_categories[0]
        hand_number = hand_index + 1
        label_text = f"Hand {hand_number}: {hand_category.category_name} {hand_category.score:.2f}"
        text_position = (10, 50 + hand_index * 25)

        cv2.putText(
            display_image,
            label_text,
            text_position,
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (255, 255, 255),
            2,
        )

    for hand_index, palm_position in enumerate(hand_positions):
        pixel_position = palm_position["pixel_position"]
        camera_position = palm_position["camera_position_meters"]
        hand_label = palm_position["hand_label"]
        hand_shape = palm_position["hand_shape"]

        text_position = (10, 110 + hand_index * 100)

        if pixel_position is not None:
            cv2.circle(
                display_image,
                pixel_position,
                7,
                (255, 255, 255),
                2,
            )

        if camera_position is None:
            position_lines = [
                f"{hand_label}: {hand_shape}",
                "Depth unavailable",
            ]
        else:
            position_x = camera_position[0]
            position_y = camera_position[1]
            position_z = camera_position[2]

            position_lines = [
                f"{hand_label}: {hand_shape}",
                f"X={position_x:.3f} m",
                f"Y={position_y:.3f} m",
                f"Z={position_z:.3f} m",
            ]

        following_font_scale = 0.35
        following_line_spacing = 16
        maximum_text_width = 0
        maximum_text_height = 0
        maximum_baseline = 0

        for text in position_lines:
            text_size, baseline = cv2.getTextSize(
                text,
                cv2.FONT_HERSHEY_SIMPLEX,
                following_font_scale,
                1,
            )
            maximum_text_width = max(maximum_text_width, text_size[0])
            maximum_text_height = max(maximum_text_height, text_size[1])
            maximum_baseline = max(maximum_baseline, baseline)

        text_x, text_y = text_position

        if pixel_position is not None:
            pixel_x, pixel_y = pixel_position
            text_x = pixel_x + 10
            text_y = pixel_y + 25

            if text_x + maximum_text_width > image_width - 5:
                text_x = pixel_x - maximum_text_width - 10

        maximum_text_x = max(5, image_width - maximum_text_width - 5)
        text_x = max(5, min(text_x, maximum_text_x))

        remaining_lines_height = (len(position_lines) - 1) * following_line_spacing
        minimum_text_y = maximum_text_height + 5
        maximum_text_y = image_height - 5 - maximum_baseline - remaining_lines_height
        text_y = max(minimum_text_y, min(text_y, maximum_text_y))
        for text in position_lines:
            cv2.putText(
                display_image,
                text,
                (text_x, text_y),
                cv2.FONT_HERSHEY_SIMPLEX,
                following_font_scale,
                (255, 255, 255),
                1,
            )
            text_y += following_line_spacing
    control_hand = select_control_hand(hand_positions)
    if control_hand is None:
        status = "Right control: INACTIVE | No arm update"
    elif control_hand["hand_shape"] == "OPEN":
        status = "Right control: OPEN | Position"
    else:
        status = "Right control: FIST | Orientation"
    cv2.putText(
        display_image,
        status,
        (10, image_height - 15),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (255, 255, 255),
        1,
    )
    return display_image


class HandTracker:
    """Load and use one hand detector."""

    def __init__(self, model_path: str) -> None:
        """Load the model and create the hand detector."""
        model_file = Path(model_path)

        if not model_file.is_file():
            raise FileNotFoundError(f"Model file not found: {model_path}")

        model_options = BaseOptions(
            model_asset_path=str(model_file),
            delegate=BaseOptions.Delegate.CPU,
        )

        detection_options = vision.HandLandmarkerOptions(
            base_options=model_options,
            running_mode=vision.RunningMode.VIDEO,
            num_hands=2,
        )

        self.hand_detector = vision.HandLandmarker.create_from_options(detection_options)
        self.previous_timestamp_milliseconds = -1
        self.latest_received_at_nanoseconds: int | None = None
        self.latest_detection_result: vision.HandLandmarkerResult | None = None
        self.latest_hand_positions: list[dict[str, object]] = []

    def close(self) -> None:
        """Close the hand detector."""
        self.hand_detector.close()

    def detect_frame(self, frame: dict[str, object]) -> None:
        """Find hands and save their positions before drawing."""
        color_image = frame["rgb"]
        received_at_nanoseconds = frame["received_at_ns"]
        timestamp_milliseconds = received_at_nanoseconds // 1_000_000

        if timestamp_milliseconds <= self.previous_timestamp_milliseconds:
            raise ValueError("Frame timestamps must increase in milliseconds.")

        model_input_image = mediapipe.Image(
            image_format=mediapipe.ImageFormat.SRGB,
            data=color_image,
        )

        detection_result = self.hand_detector.detect_for_video(
            model_input_image,
            timestamp_milliseconds,
        )

        self.previous_timestamp_milliseconds = timestamp_milliseconds
        self.latest_received_at_nanoseconds = received_at_nanoseconds
        self.latest_detection_result = detection_result
        hand_positions = []

        for hand_index, hand_landmarks in enumerate(detection_result.hand_landmarks):
            palm_position = calculate_palm_position(
                hand_landmarks,
                frame["depth_m"],
                frame["intrinsics"],
            )
            palm_position["hand_shape"] = "UNKNOWN"

            if hand_index < len(detection_result.hand_world_landmarks):
                hand_world_landmarks = detection_result.hand_world_landmarks[hand_index]
                palm_position["hand_shape"] = classify_hand_shape(hand_world_landmarks)

            palm_position["hand_label"] = "Unknown"
            palm_position["hand_label_score"] = None

            hand_categories = detection_result.handedness[hand_index]

            if hand_categories:
                hand_category = hand_categories[0]
                palm_position["hand_label"] = hand_category.category_name
                palm_position["hand_label_score"] = hand_category.score

            hand_positions.append(palm_position)

        self.latest_hand_positions = hand_positions

    def draw_frame(self, frame: dict[str, object]) -> numpy.ndarray:
        """Draw the saved hand result on the input image."""
        return draw_hands(frame["rgb"], self.latest_detection_result, self.latest_hand_positions)

    def process_frame(self, frame: dict[str, object]) -> numpy.ndarray:
        """Detect hands, then draw them for standalone preview."""
        self.detect_frame(frame)
        return self.draw_frame(frame)


def main() -> int:
    """Read camera images and report the last hand detection result."""
    argument_parser = argparse.ArgumentParser(description="Find hands in RealSense color images.")
    argument_parser.add_argument(
        "--capture",
        type=int,
        default=None,
        help="Maximum number of RGB-D frame sets to read.",
    )
    argument_parser.add_argument(
        "--model",
        default="models/hand_landmarker.task",
        help="Path to the hand landmarker model.",
    )
    arguments = argument_parser.parse_args()

    if arguments.capture is not None and arguments.capture <= 0:
        argument_parser.error("--capture must be positive.")

    try:
        hand_tracker = HandTracker(arguments.model)

        try:
            camera_report = capture_frames(
                frame_count=arguments.capture,
                preview=True,
                frame_processor=hand_tracker.process_frame,
            )
        finally:
            hand_tracker.close()

    except (OSError, RuntimeError, ValueError, cv2.error) as error:
        print(f"Hand detection failed: {error}")
        return 1

    print("frames_received:", camera_report["frames_received"])
    print("camera_stopped:", camera_report["camera_stopped"])
    print("hand_tracker_closed:", True)

    detection_result = hand_tracker.latest_detection_result

    if detection_result is not None:
        print("hands_detected:", len(detection_result.hand_landmarks))

        for hand_index, hand_landmarks in enumerate(
            detection_result.hand_landmarks,
            start=1,
        ):
            print("hand:", hand_index)
            print("landmark_count:", len(hand_landmarks))

            hand_categories = detection_result.handedness[hand_index - 1]

            if hand_categories:
                hand_category = hand_categories[0]
                print("hand_label:", hand_category.category_name)
                print("hand_label_score:", hand_category.score)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
