"""Nominal UR5e kinematics for the offline tests: a stand-in for MoveIt and the arm."""

import numpy

# Nominal UR5e Denavit-Hartenberg parameters from Universal Robots, in meters.
DH_D = (0.1625, 0.0, 0.0, 0.1333, 0.0997, 0.0996)
DH_A = (0.0, -0.425, -0.3922, 0.0, 0.0, 0.0)
DH_ALPHA = (numpy.pi / 2, 0.0, 0.0, numpy.pi / 2, -numpy.pi / 2, 0.0)


def joint_frames(q):
    """Return the base frame and the six joint frames, each as a 4 by 4 matrix."""
    frames = [numpy.eye(4)]
    for theta, d, a, alpha in zip(q, DH_D, DH_A, DH_ALPHA):
        ct, st, ca, sa = numpy.cos(theta), numpy.sin(theta), numpy.cos(alpha), numpy.sin(alpha)
        link = numpy.array([[ct, -st * ca, st * sa, a * ct],
                            [st, ct * ca, -ct * sa, a * st],
                            [0.0, sa, ca, d],
                            [0.0, 0.0, 0.0, 1.0]])
        frames.append(frames[-1] @ link)
    return frames


def forward_kinematics(q):
    """Return tool0 in the UR base frame."""
    return joint_frames(q)[-1]


def jacobian(q, offset=(0.0, 0.0, 0.0)):
    """Return the Jacobian of the point at offset (tool0 coordinates), in the UR base frame."""
    frames = joint_frames(q)
    point = frames[-1][:3, 3] + frames[-1][:3, :3] @ numpy.asarray(offset, dtype=float)
    result = numpy.zeros((6, 6))
    for index in range(6):
        axis = frames[index][:3, 2]
        result[:3, index] = numpy.cross(axis, point - frames[index][:3, 3])
        result[3:, index] = axis
    return result
