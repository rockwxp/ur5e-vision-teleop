"""Check the workstation side of the real-robot link without ROS or a camera."""

import time

import numpy
import pytest

from vision_teleop.pose_control import RightHandPoseControl
from vision_teleop.real_robot import (
    matrix_to_quaternion,
    pose_is_fresh,
    quaternion_to_matrix,
    right_target,
)


def unit_quaternion(rng):
    q = rng.normal(size=4)
    return q / numpy.linalg.norm(q)


def test_quaternion_round_trip():
    rng = numpy.random.default_rng(0)
    for q in [numpy.array([0.0, 0.0, 0.0, 1.0])] + [unit_quaternion(rng) for _ in range(200)]:
        back = numpy.asarray(matrix_to_quaternion(quaternion_to_matrix(q)))
        assert min(numpy.linalg.norm(back - q), numpy.linalg.norm(back + q)) < 1e-9
        assert abs(numpy.linalg.norm(back) - 1) < 1e-12


def hand(shape, position):
    return {"hand_label": "Right", "hand_shape": shape, "camera_position_meters": position}


@pytest.mark.parametrize("shape", ["OPEN", "FIST"])
def test_first_target_equals_measured_pose(shape):
    pose = {"position": [0.4, -0.2, 0.9], "orientation": [0.0, 0.7071068, 0.0, 0.7071068]}
    target = right_target(hand(shape, [0.0, 0.0, 0.5]), pose, RightHandPoseControl(7.5))
    assert target["mode"] == shape
    numpy.testing.assert_allclose(target["position"], pose["position"], atol=1e-12)
    numpy.testing.assert_allclose(target["orientation"], pose["orientation"], atol=1e-6)


def test_open_moves_the_hand_displacement():
    pose = {"position": [0.4, -0.2, 0.9], "orientation": [0, 0, 0, 1]}
    control = RightHandPoseControl(7.5)
    right_target(hand("OPEN", [0.0, 0.0, 0.5]), pose, control)
    target = right_target(hand("OPEN", [0.01, -0.02, 0.53]), pose, control)
    # Right -> -X, away -> -Y, up (camera -Y) -> +Z, at movement_scale 1.
    numpy.testing.assert_allclose(target["position"], [0.39, -0.23, 0.92], atol=1e-12)


def test_pose_freshness_uses_the_clock_offset():
    now = time.time()
    assert not pose_is_fresh(None)
    assert not pose_is_fresh({"offset": None, "error": None, "read_at": now})
    assert pose_is_fresh({"offset": 5.0, "error": 0.001, "read_at": now + 5.0 - 0.05})
    assert not pose_is_fresh({"offset": 5.0, "error": 0.001, "read_at": now + 5.0 - 0.25})
