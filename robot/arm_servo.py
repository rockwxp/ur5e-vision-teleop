"""Move the UR5e grasp point toward the right-hand target. Python 2 and 3.

Every cycle (50 Hz by default):
  1. Read the trajectory controller's desired joints and predict them forward to now.
  2. Get the grasp-point pose (MoveIt /compute_fk of tool0 plus the grasp offset) and its
     Jacobian (MoveIt get_jacobian_matrix).
  3. Ask GraspServo for joint velocities toward the target (speed and acceleration limited).
  4. Check the next pose with MoveIt /check_state_validity (collisions, joint limits).
  5. Publish a two-point trajectory: keep this velocity for 0.10 s, then stop by 0.25 s.

Each command replaces the previous one, so motion is continuous while targets arrive.
If commands stop for any reason, the last trajectory brings the arm to rest.
"""
from __future__ import division

import time

import numpy
import rospy
from control_msgs.msg import JointTrajectoryControllerState
from moveit_msgs.msg import Constraints
from moveit_msgs.srv import GetPositionFK, GetStateValidity
from std_msgs.msg import Header
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from servo_math import (
    UR_JOINTS,
    desired_grasp_pose,
    quaternion_matrix,
    rotation_vector,
    stop_points,
    stream_points,
)
from target_inbox import TIMEOUT, monotonic

CONTROLLER = "/scaled_pos_joint_traj_controller"
FRAME = "base_footprint"
# MoveIt 1 expresses a group's Jacobian in the parent link of the group's first joint.
JACOBIAN_FRAME = "ur5e_base_link"


def pose_arrays(pose):
    p, q = pose.position, pose.orientation
    return numpy.array([p.x, p.y, p.z]), quaternion_matrix([q.x, q.y, q.z, q.w])


class ArmServo(object):
    """Run the servo loop for the enabled right-hand modes ("OPEN", "FIST")."""

    def __init__(self, group, modes, servo, rate_hz):
        self.group = group
        self.modes = modes
        self.servo = servo
        self.period = 1.0 / rate_hz
        self.anchor = None      # (grasp pose, hand target, mode) when this mode began
        self.moving = False
        self.generation = 0     # Changes on every reset, so stale results are dropped.
        self.feedback = None    # (receive time, controller state)
        self.joint_names = None
        self.jacobian_checked = False
        self.state = group.get_current_state()
        self.state.joint_state.velocity = []
        self.state.joint_state.effort = []
        self.command_topic = rospy.Publisher(CONTROLLER + "/command", JointTrajectory,
                                             queue_size=1, tcp_nodelay=True)
        rospy.wait_for_service("/compute_fk", 5)
        rospy.wait_for_service("/check_state_validity", 5)
        self.forward = rospy.ServiceProxy("/compute_fk", GetPositionFK, persistent=True)
        self.validity = rospy.ServiceProxy("/check_state_validity", GetStateValidity,
                                           persistent=True)
        rospy.Subscriber(CONTROLLER + "/state", JointTrajectoryControllerState, self.observe,
                         queue_size=1, tcp_nodelay=True)

    # ----- ROS input and output -----

    def observe(self, message):
        self.feedback = (monotonic(), message)

    def desired_joints(self, message):
        """Return the controller's desired positions and velocities in UR joint order."""
        if self.joint_names is None:
            names = []
            for joint in UR_JOINTS:
                matches = [name for name in message.joint_names if name.endswith(joint)]
                if len(matches) != 1:
                    raise RuntimeError("Controller joint %s not found" % joint)
                names.append(matches[0])
            if set(names) != set(self.group.get_active_joints()):
                raise RuntimeError("Controller joints differ from MoveIt group joints")
            self.joint_names = names
        index = [list(message.joint_names).index(name) for name in self.joint_names]
        desired = message.desired
        positions = numpy.array([desired.positions[i] for i in index])
        velocities = numpy.zeros(6)
        if len(desired.velocities) == len(message.joint_names):
            velocities = numpy.array([desired.velocities[i] for i in index])
        return positions, velocities

    def robot_state(self, q):
        joints = self.state.joint_state
        positions = list(joints.position)
        for name, angle in zip(self.joint_names, q):
            positions[list(joints.name).index(name)] = angle
        joints.position = positions
        return self.state

    def grasp_state(self, q):
        """Return the grasp-point (position, rotation) and its Jacobian, both in FRAME."""
        reply = self.forward(Header(frame_id=FRAME), ["tool0", JACOBIAN_FRAME],
                             self.robot_state(q))
        if reply.error_code.val != 1 or len(reply.pose_stamped) != 2:
            raise RuntimeError("Forward kinematics failed")
        grasp = self.servo.grasp_pose(*pose_arrays(reply.pose_stamped[0].pose))
        frame_rotation = numpy.kron(numpy.eye(2), pose_arrays(reply.pose_stamped[1].pose)[1])
        jacobian = numpy.array(self.group.get_jacobian_matrix(
            [float(angle) for angle in q], [float(x) for x in self.servo.offset]))
        return grasp, frame_rotation.dot(jacobian)

    def check_jacobian(self, q, grasp, jacobian):
        """Once: the Jacobian must match small joint steps through MoveIt forward kinematics."""
        step = 1e-4
        for index in range(6):
            moved = numpy.array(q, dtype=float)
            moved[index] += step
            (position, rotation), _ = self.grasp_state(moved)
            change = numpy.concatenate([position - grasp[0],
                                        rotation_vector(rotation.dot(grasp[1].T))]) / step
            if numpy.max(numpy.abs(change - jacobian[:, index])) > 0.01:
                raise RuntimeError("The MoveIt Jacobian does not match its forward kinematics")
        self.jacobian_checked = True

    def is_valid(self, q):
        return self.validity(self.robot_state(q), "manipulator", Constraints()).valid

    def publish(self, points):
        trajectory = JointTrajectory()
        trajectory.header.stamp = rospy.Time(0)  # Start now, from the controller's state.
        trajectory.joint_names = self.joint_names
        for seconds, positions, velocities in points:
            point = JointTrajectoryPoint()
            point.positions = positions.tolist()
            point.velocities = velocities.tolist()
            point.time_from_start = rospy.Duration(seconds)
            trajectory.points.append(point)
        self.command_topic.publish(trajectory)

    # ----- Control -----

    def reset(self):
        """Forget the anchor and ramp the arm to rest. The caller holds the inbox lock."""
        self.anchor = None
        self.generation += 1
        self.servo.reset()
        if self.moving and self.feedback and self.joint_names:
            self.publish(stop_points(*self.desired_joints(self.feedback[1])))
        self.moving = False

    def step(self, inbox):
        # Read shared state under the lock; do the slow service calls outside it.
        with inbox.lock:
            now = monotonic()
            inbox.expire(now)
            entry = inbox.latest.get("right")
            feedback = self.feedback
            if not entry or entry[1]["mode"] not in self.modes:
                if self.moving or self.anchor is not None:
                    self.reset()
                return
            if not feedback or now - feedback[0] >= TIMEOUT:
                self.reset()
                return
            generation, anchor, target = self.generation, self.anchor, entry[1]

        mode = target["mode"]
        request = target["translation"] if mode == "OPEN" else target["rotation"]
        q, qd = self.desired_joints(feedback[1])
        q = q + qd * min(monotonic() - feedback[0], TIMEOUT)  # The state topic can lag.
        grasp, jacobian = self.grasp_state(q)
        if not self.jacobian_checked:
            self.check_jacobian(q, grasp, jacobian)

        if anchor is None or anchor[2] != mode:
            with inbox.lock:
                if generation == self.generation:
                    if anchor is None:
                        self.anchor = (grasp, numpy.asarray(request, dtype=float), mode)
                    else:
                        self.reset()
            return

        desired = desired_grasp_pose(mode, anchor[0], anchor[1], request)
        velocity = self.servo.command(jacobian, grasp, desired, self.period)
        if not self.moving and numpy.max(numpy.abs(velocity)) < 1e-4:
            return
        points = stream_points(q, velocity)
        if not self.is_valid(points[-1][1]):
            with inbox.lock:
                if generation == self.generation:
                    self.reset()
            rospy.logwarn_throttle(1, "Stopped: the next pose collides or exceeds a joint limit")
            return
        with inbox.lock:
            if generation == self.generation and not rospy.is_shutdown():
                self.publish(points)
                self.moving = True

    def run(self, inbox):
        next_cycle = monotonic()
        try:
            while not rospy.is_shutdown():
                try:
                    self.step(inbox)
                except (rospy.ServiceException, RuntimeError) as error:
                    with inbox.lock:
                        self.reset()
                    rospy.logwarn_throttle(2, "Arm servo paused: %s" % error)
                next_cycle += self.period
                delay = next_cycle - monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_cycle = monotonic()
        finally:
            with inbox.lock:
                self.reset()
