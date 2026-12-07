"""Check the real-arm servo math without ROS or hardware."""

import sys
from pathlib import Path

import numpy
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot"))

from ur5e_model import forward_kinematics, jacobian  # noqa: E402

from servo_math import (  # noqa: E402
    GraspServo,
    desired_grasp_pose,
    quaternion_matrix,
    rotation_vector,
    stop_points,
    stream_points,
)

START = numpy.array([0.0, -numpy.pi / 2, numpy.pi / 2, -numpy.pi / 2, -numpy.pi / 2, 0.0])
# The planning frame differs from the UR base, as base_footprint does on segbot.
FRAME = quaternion_matrix([0.0, 0.0, 1.0, 0.0])
FRAME_OFFSET = numpy.array([0.3, -0.1, 0.8])
OFFSET = numpy.array([0.0, 0.0, 0.15])
DT = 0.02


def measured_tool(q):
    transform = forward_kinematics(q)
    return FRAME.dot(transform[:3, 3]) + FRAME_OFFSET, FRAME.dot(transform[:3, :3])


def rotation_angle(first, second):
    return float(numpy.linalg.norm(rotation_vector(first @ second.T)))


def quaternion_from_rotation_vector(vector):
    angle = numpy.linalg.norm(vector)
    if angle < 1e-12:
        return numpy.array([0.0, 0.0, 0.0, 1.0])
    return numpy.concatenate([vector / angle * numpy.sin(angle / 2), [numpy.cos(angle / 2)]])


def run(servo, q, desired, seconds):
    """Integrate ideal joint tracking. Return final joints and per-step grasp twists."""
    history = []
    for _ in range(int(seconds / DT)):
        grasp = servo.grasp_pose(*measured_tool(q))
        qdot = servo.command(numpy.kron(numpy.eye(2), FRAME) @ jacobian(q, OFFSET), grasp,
                             desired, DT)
        history.append((servo.twist.copy(), qdot))
        q = q + qdot * DT
    return q, history


@pytest.mark.parametrize("vector", [[0.0, 0.0, 0.0], [0.3, -0.2, 0.1], [0.0, numpy.pi, 0.0]])
def test_rotation_vector_round_trip(vector):
    rotation = quaternion_matrix(quaternion_from_rotation_vector(numpy.array(vector)))
    recovered = quaternion_matrix(quaternion_from_rotation_vector(rotation_vector(rotation)))
    assert rotation_angle(rotation, recovered) < 1e-6


def test_open_reaches_target_smoothly_within_limits():
    servo = GraspServo(OFFSET, max_speed=0.10, max_accel=0.5)
    anchor = servo.grasp_pose(*measured_tool(START))
    origin = numpy.array([1.0, 2.0, 3.0])
    desired = desired_grasp_pose("OPEN", anchor, origin, origin + [0.08, -0.05, 0.06])
    q, history = run(servo, START.copy(), desired, 3.0)
    position, rotation = servo.grasp_pose(*measured_tool(q))
    assert numpy.linalg.norm(position - desired[0]) < 0.002
    assert rotation_angle(rotation, desired[1]) < numpy.deg2rad(0.5)
    speeds = [numpy.linalg.norm(twist[:3]) for twist, _ in history]
    assert max(speeds) <= 0.10 + 1e-9
    assert max(numpy.abs(numpy.diff(speeds))) <= 0.5 * DT + 1e-9
    # A continuous stream reaches full speed rather than stopping every segment.
    assert max(speeds) > 0.09


def test_fist_rotates_about_fixed_grasp_point():
    servo = GraspServo(OFFSET, max_angular_speed=numpy.deg2rad(30.0))
    anchor = servo.grasp_pose(*measured_tool(START))
    origin = quaternion_from_rotation_vector(numpy.zeros(3))
    request = quaternion_from_rotation_vector(numpy.deg2rad([20.0, -15.0, 25.0]))
    desired = desired_grasp_pose("FIST", anchor, origin, request)
    q, history = run(servo, START.copy(), desired, 4.0)
    position, rotation = servo.grasp_pose(*measured_tool(q))
    assert rotation_angle(rotation, desired[1]) < numpy.deg2rad(0.5)
    assert numpy.linalg.norm(position - anchor[0]) < 0.002
    angular = [numpy.linalg.norm(twist[3:]) for twist, _ in history]
    assert max(angular) <= numpy.deg2rad(30.0) + 1e-9


def test_joint_speed_limit_scales_whole_twist():
    servo = GraspServo(OFFSET, max_speed=2.0, max_accel=50.0, max_joint_speed=0.2)
    anchor = servo.grasp_pose(*measured_tool(START))
    desired = desired_grasp_pose("OPEN", anchor, numpy.zeros(3), [0.3, 0.0, 0.0])
    _, history = run(servo, START.copy(), desired, 0.5)
    assert max(numpy.max(numpy.abs(qdot)) for _, qdot in history) <= 0.2 + 1e-9


def test_streamed_points_end_at_rest():
    qdot = numpy.full(6, 0.4)
    points = stream_points(START, qdot)
    assert numpy.allclose(points[0][2], qdot)
    assert numpy.allclose(points[-1][2], 0.0)
    assert numpy.allclose(points[-1][1], START + qdot * 0.175)
    stop = stop_points(START, qdot)
    assert numpy.allclose(stop[0][1], START + qdot * 0.075)
    assert numpy.allclose(stop[0][2], 0.0)
