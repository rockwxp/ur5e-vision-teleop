"""Map hand movement to robot pose targets without a simulator dependency."""

import numpy


class RightHandPoseControl:
    """Track hand and robot starting positions."""

    def __init__(self, rotation_gain_radians_per_meter: float = 5.0) -> None:
        """Set movement limits and clear starting positions."""
        self.rotation_gain_radians_per_meter = rotation_gain_radians_per_meter
        self.movement_scale = 2
        self.maximum_displacement_meters = 0.5

        self.hand_start_position = None
        self.robot_start_position = None
        self.robot_start_orientation = None
        self.current_mode = None

    def reset(self) -> None:
        """Clear starting positions."""
        self.hand_start_position = None
        self.robot_start_position = None
        self.robot_start_orientation = None
        self.current_mode = None

    def update(
        self,
        hand_positions: list[dict[str, object]],
        current_robot_position: numpy.ndarray,
        current_robot_orientation: numpy.ndarray,
    ) -> dict[str, object] | None:
        """Return a pose target or None when motion must hold."""
        right_hands = []

        for hand_position in hand_positions:
            if hand_position["hand_label"] == "Right":
                right_hands.append(hand_position)

        if len(right_hands) != 1:
            self.reset()
            return None

        right_hand = right_hands[0]

        if (
            right_hand["hand_shape"] not in ("OPEN", "FIST")
            or right_hand["camera_position_meters"] is None
        ):
            self.reset()
            return None

        current_hand_position = numpy.asarray(
            right_hand["camera_position_meters"],
            dtype=float,
        )

        if current_hand_position.shape != (3,) or not numpy.isfinite(current_hand_position).all():
            self.reset()
            return None

        if self.current_mode != right_hand["hand_shape"]:
            self.hand_start_position = current_hand_position.copy()
            self.robot_start_position = current_robot_position.copy()
            self.robot_start_orientation = current_robot_orientation.copy()
            self.current_mode = right_hand["hand_shape"]

        hand_displacement = current_hand_position - self.hand_start_position

        if self.current_mode == "FIST":
            target_orientation, rotation_angles = calculate_orientation_target(
                self.robot_start_orientation,
                hand_displacement,
                self.rotation_gain_radians_per_meter,
            )

            return {
                "mode": "FIST",
                "position_meters": self.robot_start_position.copy(),
                "orientation_matrix": target_orientation,
                "rotation_angles_radians": rotation_angles,
            }

        robot_displacement = (
            numpy.array(
                [
                    -hand_displacement[0],
                    -hand_displacement[2],
                    -hand_displacement[1],
                ]
            )
            * self.movement_scale
        )

        distance = numpy.linalg.norm(robot_displacement)
        if distance > self.maximum_displacement_meters:
            robot_displacement *= self.maximum_displacement_meters / distance

        return {
            "mode": "OPEN",
            "position_meters": self.robot_start_position + robot_displacement,
            "orientation_matrix": self.robot_start_orientation.copy(),
            "rotation_angles_radians": numpy.zeros(3),
        }


def calculate_orientation_target(
    initial_orientation_matrix: numpy.ndarray,
    hand_displacement_meters: numpy.ndarray,
    rotation_gain_radians_per_meter: float = 5.0,
) -> tuple[numpy.ndarray, numpy.ndarray]:
    """Convert hand displacement into an orientation target."""
    maximum_angle_radians = numpy.deg2rad(80.0)

    rotation_angles_radians = (
        numpy.array(
            [
                hand_displacement_meters[2],
                -hand_displacement_meters[1],
                hand_displacement_meters[0],
            ]
        )
        * rotation_gain_radians_per_meter
    )

    rotation_angles_radians = numpy.clip(
        rotation_angles_radians,
        -maximum_angle_radians,
        maximum_angle_radians,
    )

    roll_angle, pitch_angle, yaw_angle = rotation_angles_radians
    roll_rotation = numpy.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, numpy.cos(roll_angle), -numpy.sin(roll_angle)],
            [0.0, numpy.sin(roll_angle), numpy.cos(roll_angle)],
        ]
    )

    pitch_rotation = numpy.array(
        [
            [numpy.cos(pitch_angle), 0.0, numpy.sin(pitch_angle)],
            [0.0, 1.0, 0.0],
            [-numpy.sin(pitch_angle), 0.0, numpy.cos(pitch_angle)],
        ]
    )

    yaw_rotation = numpy.array(
        [
            [numpy.cos(yaw_angle), -numpy.sin(yaw_angle), 0.0],
            [numpy.sin(yaw_angle), numpy.cos(yaw_angle), 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    target_orientation_matrix = (
        yaw_rotation @ pitch_rotation @ roll_rotation @ initial_orientation_matrix
    )

    return target_orientation_matrix, rotation_angles_radians
