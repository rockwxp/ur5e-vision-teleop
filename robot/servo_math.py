"""Grasp-point servo math for the UR5e. Runs on Python 2 and 3 with numpy only.

arm_servo.py closes the loop on the MoveIt pose of tool0. This module supplies the
nominal UR5e Jacobian, the hand-to-pose mapping, and a speed- and acceleration-limited
twist so each streamed command continues the previous one instead of stopping.
"""
from __future__ import division

import numpy

UR_JOINTS = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
             "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")
# Nominal UR5e Denavit-Hartenberg parameters from Universal Robots, in meters.
DH_D = (0.1625, 0.0, 0.0, 0.1333, 0.0997, 0.0996)
DH_A = (0.0, -0.425, -0.3922, 0.0, 0.0, 0.0)
DH_ALPHA = (numpy.pi / 2, 0.0, 0.0, numpy.pi / 2, -numpy.pi / 2, 0.0)


def dh_frames(q):
    """Return the base frame and the six joint frames, each as a 4 by 4 matrix."""
    frames = [numpy.eye(4)]
    for theta, d, a, alpha in zip(q, DH_D, DH_A, DH_ALPHA):
        ct, st, ca, sa = numpy.cos(theta), numpy.sin(theta), numpy.cos(alpha), numpy.sin(alpha)
        link = numpy.array([[ct, -st * ca, st * sa, a * ct],
                            [st, ct * ca, -ct * sa, a * st],
                            [0.0, sa, ca, d],
                            [0.0, 0.0, 0.0, 1.0]])
        frames.append(frames[-1].dot(link))
    return frames


def forward_kinematics(q):
    """Return tool0 in the UR base frame."""
    return dh_frames(q)[-1]


def jacobian(q):
    """Return the 6 by 6 geometric Jacobian of the tool0 origin in the UR base frame."""
    frames = dh_frames(q)
    tip = frames[-1][:3, 3]
    result = numpy.zeros((6, 6))
    for index in range(6):
        axis = frames[index][:3, 2]
        result[:3, index] = numpy.cross(axis, tip - frames[index][:3, 3])
        result[3:, index] = axis
    return result


def quaternion_matrix(quaternion):
    """Convert an x, y, z, w quaternion to a rotation matrix."""
    x, y, z, w = numpy.asarray(quaternion, dtype=float) / numpy.linalg.norm(quaternion)
    return numpy.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rotation_vector(rotation):
    """Return the axis times angle of a rotation matrix."""
    cosine = numpy.clip((numpy.trace(rotation) - 1.0) / 2.0, -1.0, 1.0)
    angle = numpy.arccos(cosine)
    skew = numpy.array([rotation[2, 1] - rotation[1, 2],
                        rotation[0, 2] - rotation[2, 0],
                        rotation[1, 0] - rotation[0, 1]])
    if angle < 1e-6:
        return 0.5 * skew
    if angle > numpy.pi - 1e-4:
        symmetric = (rotation + numpy.eye(3)) / 2.0
        index = int(numpy.argmax(numpy.diag(symmetric)))
        axis = symmetric[:, index] / numpy.sqrt(symmetric[index, index])
        if axis.dot(skew) < 0:
            axis = -axis
        return axis * angle
    return skew * (angle / (2.0 * numpy.sin(angle)))


def rotation_angle(first, second):
    """Return the angle between two rotation matrices in radians."""
    return float(numpy.linalg.norm(rotation_vector(first.dot(second.T))))


def desired_grasp_pose(mode, anchor, origin, request):
    """Apply the hand change since the anchor to the anchored grasp-point pose.

    anchor is (position, rotation) of the measured grasp point when the mode began.
    origin and request are hand motions from the workstation: a translation for OPEN and an
    x, y, z, w rotation for FIST. Only their difference moves the arm, so it does not matter
    where the workstation's gesture began.
    """
    position, rotation = anchor
    if mode == "OPEN":
        return position + (numpy.asarray(request, float) - numpy.asarray(origin, float)), rotation
    change = quaternion_matrix(request).dot(quaternion_matrix(origin).T)
    return position.copy(), change.dot(rotation)


def _approach(error, gain, max_speed, max_accel, deadband):
    distance = float(numpy.linalg.norm(error))
    if distance <= deadband:
        return numpy.zeros(3)
    # Braking speed lets the twist ramp down without passing the target.
    speed = min(max_speed, gain * distance, numpy.sqrt(2.0 * max_accel * (distance - deadband)))
    return error * (speed / distance)


def _ramp(current, target, step):
    change = target - current
    size = float(numpy.linalg.norm(change))
    if size > step:
        change = change * (step / size)
    return current + change


class GraspServo(object):
    """Turn a grasp-point pose error into joint velocities with smooth limits."""

    def __init__(self, offset, max_speed=0.10, max_angular_speed=numpy.deg2rad(30.0),
                 max_accel=0.5, max_angular_accel=numpy.deg2rad(120.0), gain=4.0,
                 angular_gain=4.0, max_joint_speed=1.0, damping=0.01,
                 deadband=0.0005, angular_deadband=numpy.deg2rad(0.3)):
        self.offset = numpy.asarray(offset, dtype=float)
        self.max_speed = max_speed
        self.max_angular_speed = max_angular_speed
        self.max_accel = max_accel
        self.max_angular_accel = max_angular_accel
        self.gain = gain
        self.angular_gain = angular_gain
        self.max_joint_speed = max_joint_speed
        self.damping = damping
        self.deadband = deadband
        self.angular_deadband = angular_deadband
        self.twist = numpy.zeros(6)

    def reset(self):
        self.twist = numpy.zeros(6)

    def grasp_pose(self, tool_position, tool_rotation):
        return tool_position + tool_rotation.dot(self.offset), tool_rotation

    def tool_twist(self, tool_position, tool_rotation, desired, dt):
        """Return the tool0 twist (linear, angular) that moves the grasp point toward desired.

        The grasp-point velocity is limited in speed and acceleration. tool_position,
        tool_rotation, desired and the result are in the planning frame.
        """
        grasp_position, _ = self.grasp_pose(tool_position, tool_rotation)
        target_position, target_rotation = desired
        linear = _approach(target_position - grasp_position, self.gain, self.max_speed,
                           self.max_accel, self.deadband)
        angular = _approach(rotation_vector(target_rotation.dot(tool_rotation.T)),
                            self.angular_gain, self.max_angular_speed, self.max_angular_accel,
                            self.angular_deadband)
        linear = _ramp(self.twist[:3], linear, self.max_accel * dt)
        angular = _ramp(self.twist[3:], angular, self.max_angular_accel * dt)
        self.twist = numpy.concatenate([linear, angular])
        # The grasp point and tool0 share angular velocity. Shift the linear part to tool0.
        lever = tool_rotation.dot(self.offset)
        return numpy.concatenate([linear - numpy.cross(angular, lever), angular])

    def command(self, q, tool_position, tool_rotation, desired, frame_rotation, dt):
        """Return six joint velocities that move the grasp point toward desired.

        tool_position and tool_rotation describe tool0 in the planning frame.
        frame_rotation maps UR base coordinates to the planning frame.
        """
        tool_twist = self.tool_twist(tool_position, tool_rotation, desired, dt)
        rotation = numpy.zeros((6, 6))
        rotation[:3, :3] = rotation[3:, 3:] = frame_rotation
        matrix = rotation.dot(jacobian(q))
        square = matrix.dot(matrix.T) + (self.damping ** 2) * numpy.eye(6)
        joint_velocity = matrix.T.dot(numpy.linalg.solve(square, tool_twist))
        fastest = float(numpy.max(numpy.abs(joint_velocity)))
        if fastest > self.max_joint_speed:
            scale = self.max_joint_speed / fastest
            joint_velocity = joint_velocity * scale
            self.twist = self.twist * scale
        return joint_velocity


def stream_points(q, joint_velocity, lead=0.10, tail=0.15):
    """Return (time, positions, velocities) for one streamed trajectory.

    The first point continues at the commanded velocity. The second brings the arm to
    rest, so the arm stops smoothly within lead + tail seconds if commands stop.
    """
    q = numpy.asarray(q, dtype=float)
    joint_velocity = numpy.asarray(joint_velocity, dtype=float)
    return [(lead, q + joint_velocity * lead, joint_velocity),
            (lead + tail, q + joint_velocity * (lead + tail / 2.0), numpy.zeros(6))]


def stop_points(q, joint_velocity, tail=0.15):
    """Return one point that ramps the current velocity to zero over tail seconds."""
    q = numpy.asarray(q, dtype=float)
    return [(tail, q + numpy.asarray(joint_velocity, dtype=float) * (tail / 2.0), numpy.zeros(6))]
