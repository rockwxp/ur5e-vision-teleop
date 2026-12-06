"""Move the UR5e grasp point through MoveIt Servo. Python 2 and 3.

Every cycle (50 Hz by default):
  1. Read the tool0 pose from tf and add the grasp offset.
  2. Desired pose = grasp pose at the anchor + hand change since the anchor.
  3. Publish a tool0 twist toward it, limited in speed and acceleration (GraspServo).

MoveIt Servo (moveit_servo.launch) turns the twist into joint commands for the UR driver:
Jacobian, singularity slow-down, joint limits and collision checks. It stops the arm when
twists stop arriving for 0.1 s.

MoveIt Servo adds each step to the joint state it reads. The measured joints lag the UR
controller's plan, so starting from them keeps the arm slow. This module republishes the
controller's desired joints for it instead.
"""
from __future__ import division

import time

import numpy
import rospy
import tf
from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import JointState

from servo_math import desired_grasp_pose, quaternion_matrix
from target_inbox import TIMEOUT, monotonic

TWIST_TOPIC = "/ur5e_teleop/servo_twist"  # Must match moveit_servo.launch.
JOINT_TOPIC = "/ur5e_teleop/servo_joint_states"  # Must match moveit_servo.launch.
CONTROLLER = "/scaled_pos_joint_traj_controller"
FRAME = "base_footprint"


class MoveItServoArm(object):
    """Run the servo loop for the enabled right-hand modes ("OPEN", "FIST")."""

    def __init__(self, modes, servo, rate_hz):
        self.modes = modes
        self.servo = servo
        self.period = 1.0 / rate_hz
        self.anchor = None  # (grasp pose, hand target, mode) when this mode began
        self.transforms = tf.TransformListener()
        self.topic = rospy.Publisher(TWIST_TOPIC, TwistStamped, queue_size=1, tcp_nodelay=True)
        self.joint_topic = rospy.Publisher(JOINT_TOPIC, JointState, queue_size=1,
                                           tcp_nodelay=True)
        rospy.Subscriber(CONTROLLER + "/state", JointTrajectoryControllerState,
                         self.relay_desired_joints, queue_size=1, tcp_nodelay=True)
        try:
            self.transforms.waitForTransform(FRAME, "tool0", rospy.Time(0), rospy.Duration(5))
        except tf.Exception:
            raise RuntimeError("No tool0 pose on tf: start moveit_servo.launch first")

    def relay_desired_joints(self, state):
        joints = JointState()
        joints.header = state.header
        joints.name = state.joint_names
        joints.position = state.desired.positions
        joints.velocity = state.desired.velocities
        self.joint_topic.publish(joints)

    def publish(self, twist):
        message = TwistStamped()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = FRAME
        (message.twist.linear.x, message.twist.linear.y, message.twist.linear.z,
         message.twist.angular.x, message.twist.angular.y, message.twist.angular.z) = twist
        self.topic.publish(message)

    def tool_pose(self):
        stamp = self.transforms.getLatestCommonTime(FRAME, "tool0")
        if (rospy.Time.now() - stamp).to_sec() >= TIMEOUT:
            raise RuntimeError("The tool0 pose is older than 200 ms")
        position, quaternion = self.transforms.lookupTransform(FRAME, "tool0", stamp)
        return numpy.array(position), quaternion_matrix(quaternion)

    def reset(self):
        """Forget the anchor and command zero velocity. The caller holds the inbox lock."""
        if self.anchor is not None:
            self.publish(numpy.zeros(6))
        self.anchor = None
        self.servo.reset()

    def step(self, inbox):
        with inbox.lock:
            inbox.expire(monotonic())
            entry = inbox.latest.get("right")
            if not entry or entry[1]["mode"] not in self.modes:
                self.reset()
                return
            target = entry[1]

        if self.topic.get_num_connections() == 0:
            raise RuntimeError("MoveIt Servo is not running: start moveit_servo.launch")
        mode = target["mode"]
        request = target["translation"] if mode == "OPEN" else target["rotation"]
        position, rotation = self.tool_pose()
        with inbox.lock:
            if self.anchor is None or self.anchor[2] != mode:
                grasp = self.servo.grasp_pose(position, rotation)
                self.anchor = (grasp, numpy.asarray(request, dtype=float), mode)
                return
            anchor = self.anchor

        desired = desired_grasp_pose(mode, anchor[0], anchor[1], request)
        twist = self.servo.tool_twist(position, rotation, desired, self.period)
        with inbox.lock:
            if self.anchor is anchor and not rospy.is_shutdown():  # Not reset meanwhile.
                self.publish(twist)

    def run(self, inbox):
        next_cycle = monotonic()
        try:
            while not rospy.is_shutdown():
                try:
                    self.step(inbox)
                except (tf.Exception, RuntimeError) as error:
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
