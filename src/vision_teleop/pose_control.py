"""Map right-hand movement to a grasp-point target. No ROS or simulator dependency.

The first sample in a shape is the anchor: it stores the palm position and the robot pose.
Later samples move the target by the hand change since the anchor, so the robot never jumps.
    OPEN  position    robot change = MOVEMENT_SCALE * [-dx, -dz, -dy], at most 0.5 m
    FIST  rotation    roll, pitch, yaw = gain * [dz, -dy, dx], each at most 80 degrees
(dx, dy, dz) is the palm change in camera coordinates, in meters.
"""

import numpy

MOVEMENT_SCALE = 1.0  # Robot meters per hand meter (OPEN).
MAXIMUM_DISPLACEMENT_METERS = 0.5  # OPEN: farthest target from the anchor.
MAXIMUM_ANGLE_RADIANS = numpy.deg2rad(80.0)  # FIST: largest angle per axis.
DEFAULT_ROTATION_GAIN = 5.0  # FIST: radians per hand meter. The real robot passes its own.


class RightHandPoseControl:
    """Track the anchor of the current shape and return pose targets."""

    def __init__(self, rotation_gain_radians_per_meter: float = DEFAULT_ROTATION_GAIN) -> None:
        self.rotation_gain_radians_per_meter = rotation_gain_radians_per_meter
        self.movement_scale = MOVEMENT_SCALE
        self.maximum_displacement_meters = MAXIMUM_DISPLACEMENT_METERS
        self.reset()

    def reset(self) -> None:
        """Forget the anchor. The next valid sample becomes a new anchor."""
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
        """Return a pose target, or None (and reset) without exactly one valid right hand."""
        right = [hand for hand in hand_positions if hand["hand_label"] == "Right"]
        hand = right[0] if len(right) == 1 else None
        position = None
        if (hand and hand["hand_shape"] in ("OPEN", "FIST")
                and hand["camera_position_meters"] is not None):
            position = numpy.asarray(hand["camera_position_meters"], dtype=float)
        if position is None or position.shape != (3,) or not numpy.isfinite(position).all():
            self.reset()
            return None

        if self.current_mode != hand["hand_shape"]:
            self.hand_start_position = position.copy()
            self.robot_start_position = current_robot_position.copy()
            self.robot_start_orientation = current_robot_orientation.copy()
            self.current_mode = hand["hand_shape"]
        dx, dy, dz = position - self.hand_start_position

        if self.current_mode == "FIST":
            orientation, angles = calculate_orientation_target(
                self.robot_start_orientation, (dx, dy, dz), self.rotation_gain_radians_per_meter)
            return {"mode": "FIST", "position_meters": self.robot_start_position.copy(),
                    "orientation_matrix": orientation, "rotation_angles_radians": angles}

        displacement = numpy.array([-dx, -dz, -dy]) * self.movement_scale
        distance = numpy.linalg.norm(displacement)
        if distance > self.maximum_displacement_meters:
            displacement *= self.maximum_displacement_meters / distance
        return {"mode": "OPEN", "position_meters": self.robot_start_position + displacement,
                "orientation_matrix": self.robot_start_orientation.copy(),
                "rotation_angles_radians": numpy.zeros(3)}


def calculate_orientation_target(
    initial_orientation_matrix: numpy.ndarray,
    hand_displacement_meters,
    rotation_gain_radians_per_meter: float = DEFAULT_ROTATION_GAIN,
) -> tuple[numpy.ndarray, numpy.ndarray]:
    """Return (target orientation, roll/pitch/yaw) for a fist moved by the given displacement."""
    dx, dy, dz = hand_displacement_meters
    angles = numpy.clip(numpy.array([dz, -dy, dx]) * rotation_gain_radians_per_meter,
                        -MAXIMUM_ANGLE_RADIANS, MAXIMUM_ANGLE_RADIANS)
    roll, pitch, yaw = angles
    cr, sr, cp, sp, cy, sy = (numpy.cos(roll), numpy.sin(roll), numpy.cos(pitch),
                              numpy.sin(pitch), numpy.cos(yaw), numpy.sin(yaw))
    roll_rotation = numpy.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    pitch_rotation = numpy.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    yaw_rotation = numpy.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return yaw_rotation @ pitch_rotation @ roll_rotation @ initial_orientation_matrix, angles
