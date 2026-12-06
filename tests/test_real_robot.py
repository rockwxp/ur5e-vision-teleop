"""Check the workstation side of the real-robot link without ROS or a camera."""

import sys
from pathlib import Path

import numpy
import pytest

from vision_teleop.pose_control import RightHandPoseControl
from vision_teleop.real_robot import matrix_to_quaternion, right_target

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot"))

import servo_math  # noqa: E402


def hand(shape, position):
    return {"hand_label": "Right", "hand_shape": shape, "camera_position_meters": position}


def test_matrix_to_quaternion_round_trip():
    rng = numpy.random.default_rng(0)
    for _ in range(200):
        q = rng.normal(size=4)
        q /= numpy.linalg.norm(q)
        back = numpy.asarray(matrix_to_quaternion(servo_math.quaternion_matrix(q)))
        assert min(numpy.linalg.norm(back - q), numpy.linalg.norm(back + q)) < 1e-9
        assert abs(numpy.linalg.norm(back) - 1) < 1e-12
    assert matrix_to_quaternion(numpy.eye(3)) == [0.0, 0.0, 0.0, 1.0]


@pytest.mark.parametrize("shape", ["OPEN", "FIST"])
def test_first_target_is_no_motion(shape):
    target = right_target(hand(shape, [0.0, 0.0, 0.5]), RightHandPoseControl(7.5))
    assert target["mode"] == shape
    assert target["translation"] == [0.0, 0.0, 0.0]
    numpy.testing.assert_allclose(target["rotation"], [0, 0, 0, 1], atol=1e-12)


def test_open_sends_the_hand_displacement():
    control = RightHandPoseControl(7.5)
    right_target(hand("OPEN", [0.0, 0.0, 0.5]), control)
    target = right_target(hand("OPEN", [0.01, -0.02, 0.53]), control)
    # Right -> -X, away -> -Y, up (camera -Y) -> +Z, at movement_scale 1.
    numpy.testing.assert_allclose(target["translation"], [-0.01, -0.03, 0.02], atol=1e-12)


def test_segbot_motion_follows_the_hand_wherever_segbot_anchors():
    """segbot anchors on a later target than the workstation; only the hand change counts."""
    rng = numpy.random.default_rng(1)
    gain = 3.5
    anchor = (numpy.array([0.4, -0.1, 0.9]), servo_math.quaternion_matrix([0, 1, 0, 0]))
    for shape in ("OPEN", "FIST"):
        control = RightHandPoseControl(gain)
        palms = [numpy.array([0.0, 0.0, 0.5]) + rng.normal(scale=0.03, size=3) for _ in range(6)]
        targets = [right_target(hand(shape, palm.tolist()), control) for palm in palms]
        field = "translation" if shape == "OPEN" else "rotation"
        # segbot accepted targets[2] first, so it anchors there.
        position, rotation = servo_math.desired_grasp_pose(
            shape, anchor, targets[2][field], targets[5][field])
        dx, dy, dz = palms[5] - palms[2]
        if shape == "OPEN":
            numpy.testing.assert_allclose(position, anchor[0] + [-dx, -dz, -dy], atol=1e-12)
            numpy.testing.assert_allclose(rotation, anchor[1], atol=1e-12)
        else:
            numpy.testing.assert_allclose(position, anchor[0], atol=1e-12)
            later = servo_math.quaternion_matrix(targets[5]["rotation"])
            earlier = servo_math.quaternion_matrix(targets[2]["rotation"])
            numpy.testing.assert_allclose(rotation, later @ earlier.T @ anchor[1], atol=1e-9)
