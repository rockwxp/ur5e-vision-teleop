"""Map right-hand movement to a grasp-point motion. No ROS or simulator dependency.

The first sample in a shape is the anchor. Later samples give the hand change since the
anchor as a robot motion in base coordinates:
    OPEN  translation   MOVEMENT_SCALE * [-dx, -dz, -dy], at most 0.5 m; no rotation
    FIST  rotation      roll, pitch, yaw = gain * [dz, -dy, dx], each at most 80 degrees
(dx, dy, dz) is the palm change in camera coordinates, in meters.
The real robot sends this increment. The simulation applies it to the robot pose at the anchor.
"""

import numpy

MOVEMENT_SCALE = 1.0  # Robot meters per hand meter (OPEN).
MAXIMUM_DISPLACEMENT_METERS = 0.5  # OPEN: farthest target from the anchor.
MAXIMUM_ANGLE_RADIANS = numpy.deg2rad(80.0)  # FIST: largest angle per axis.
DEFAULT_ROTATION_GAIN = 5.0  # FIST: radians per hand meter. The real robot passes its own.


class RightHandPoseControl:
    """Track the anchor of the current shape and return the motion since it."""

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

    def increment(self, hand_positions: list[dict[str, object]]) -> dict[str, object] | None:
        """Return the motion since the anchor, or None (and reset) without one valid right hand.

        The result has mode, translation_meters (3), rotation_matrix (3x3, base axes) and
        rotation_angles_radians (roll, pitch, yaw).
        """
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
            self.reset()
            self.hand_start_position = position.copy()
            self.current_mode = hand["hand_shape"]
        dx, dy, dz = position - self.hand_start_position

        if self.current_mode == "FIST":
            rotation, angles = calculate_rotation(
                (dx, dy, dz), self.rotation_gain_radians_per_meter)
            return {"mode": "FIST", "translation_meters": numpy.zeros(3),
                    "rotation_matrix": rotation, "rotation_angles_radians": angles}

        translation = numpy.array([-dx, -dz, -dy]) * self.movement_scale
        distance = numpy.linalg.norm(translation)
        if distance > self.maximum_displacement_meters:
            translation *= self.maximum_displacement_meters / distance
        return {"mode": "OPEN", "translation_meters": translation,
                "rotation_matrix": numpy.eye(3), "rotation_angles_radians": numpy.zeros(3)}

    def update(
        self,
        hand_positions: list[dict[str, object]],
        current_robot_position: numpy.ndarray,
        current_robot_orientation: numpy.ndarray,
    ) -> dict[str, object] | None:
        """Return an absolute pose target: the increment applied to the robot pose at the anchor.

        Used by the simulation. The result has mode, position_meters, orientation_matrix and
        rotation_angles_radians.
        """
        step = self.increment(hand_positions)
        if step is None:
            return None
        if self.robot_start_position is None:
            self.robot_start_position = numpy.array(current_robot_position, dtype=float)
            self.robot_start_orientation = numpy.array(current_robot_orientation, dtype=float)
        return {"mode": step["mode"],
                "position_meters": self.robot_start_position + step["translation_meters"],
                "orientation_matrix": step["rotation_matrix"] @ self.robot_start_orientation,
                "rotation_angles_radians": step["rotation_angles_radians"]}


def calculate_rotation(
    hand_displacement_meters,
    rotation_gain_radians_per_meter: float = DEFAULT_ROTATION_GAIN,
) -> tuple[numpy.ndarray, numpy.ndarray]:
    """Return (rotation about the base axes, roll/pitch/yaw) for a fist moved this far."""
    dx, dy, dz = hand_displacement_meters
    angles = numpy.clip(numpy.array([dz, -dy, dx]) * rotation_gain_radians_per_meter,
                        -MAXIMUM_ANGLE_RADIANS, MAXIMUM_ANGLE_RADIANS)
    roll, pitch, yaw = angles
    cr, sr, cp, sp, cy, sy = (numpy.cos(roll), numpy.sin(roll), numpy.cos(pitch),
                              numpy.sin(pitch), numpy.cos(yaw), numpy.sin(yaw))
    roll_rotation = numpy.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    pitch_rotation = numpy.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    yaw_rotation = numpy.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return yaw_rotation @ pitch_rotation @ roll_rotation, angles
