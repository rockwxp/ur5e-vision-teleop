"""Run the MoveIt Servo arm backend with stub ROS modules and an ideal servo."""

import importlib
import sys
import types
from pathlib import Path

import numpy
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot"))

import servo_math  # noqa: E402

OFFSET = [0.0, 0.0, 0.15]
DT = 0.02


class Message:
    def __init__(self, **fields):
        self.__dict__.update(fields)


class Seconds(float):
    def __sub__(self, other):
        return Seconds(float(self) - float(other))

    def to_sec(self):
        return float(self)


def rotation_matrix(vector):
    """Rodrigues: rotation by axis times angle."""
    angle = numpy.linalg.norm(vector)
    if angle < 1e-12:
        return numpy.eye(3)
    x, y, z = numpy.asarray(vector) / angle
    skew = numpy.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return numpy.eye(3) + numpy.sin(angle) * skew + (1 - numpy.cos(angle)) * skew.dot(skew)


def to_quaternion(rotation):
    vector = servo_math.rotation_vector(rotation)
    angle = numpy.linalg.norm(vector)
    if angle < 1e-12:
        return [0.0, 0.0, 0.0, 1.0]
    return [*(vector / angle * numpy.sin(angle / 2)), numpy.cos(angle / 2)]


class Robot:
    """tool0 follows the newest twist exactly, like an ideal MoveIt Servo."""

    def __init__(self):
        self.position = numpy.array([0.4, -0.1, 0.9])
        self.rotation = servo_math.quaternion_matrix([0.0, 1.0, 0.0, 0.0])  # tool0 z down
        self.twists = []
        self.now = 100.0
        self.tf_age = 0.0
        self.servo_connections = 1
        self.joint_states = []

    def advance(self):
        self.now += DT
        if self.twists:
            linear, angular = self.twists[-1][:3], self.twists[-1][3:]
            self.position = self.position + linear * DT
            self.rotation = rotation_matrix(angular * DT).dot(self.rotation)

    def grasp_position(self):
        return self.position + self.rotation.dot(OFFSET)


@pytest.fixture
def robot(monkeypatch):
    robot = Robot()

    class Publisher:
        def __init__(self, topic, *args, **kwargs):
            self.topic = topic

        def get_num_connections(self):
            return robot.servo_connections

        def publish(self, message):
            if self.topic.endswith("servo_joint_states"):
                robot.joint_states.append(message)
                return
            linear, angular = message.twist.linear, message.twist.angular
            robot.twists.append(numpy.array([linear.x, linear.y, linear.z,
                                             angular.x, angular.y, angular.z]))

    class Listener:
        def waitForTransform(self, *args):
            if robot.tf_age is None:
                raise TfError("base_footprint does not exist")

        def getLatestCommonTime(self, *frames):
            return Seconds(robot.now - robot.tf_age)

        def lookupTransform(self, *args):
            return list(robot.position), to_quaternion(robot.rotation)

    TfError = type("TfError", (Exception,), {})

    def twist_stamped():
        vector = lambda: Message(x=0.0, y=0.0, z=0.0)  # noqa: E731
        return Message(header=Message(), twist=Message(linear=vector(), angular=vector()))

    time_class = type("Time", (), {"now": staticmethod(lambda: Seconds(robot.now)),
                                   "__init__": lambda self, *a: None})
    stubs = {
        "rospy": dict(Publisher=Publisher, Time=time_class, Duration=lambda seconds: seconds,
                      Subscriber=lambda *a, **k: None, is_shutdown=lambda: False,
                      logwarn_throttle=lambda *a: None),
        "tf": dict(TransformListener=Listener, Exception=TfError),
        "geometry_msgs.msg": dict(TwistStamped=twist_stamped),
        "control_msgs.msg": dict(JointTrajectoryControllerState=Message),
        "sensor_msgs.msg": dict(JointState=Message),
    }
    for name, attributes in stubs.items():
        parent = name.split(".")[0]
        if parent != name:
            monkeypatch.setitem(sys.modules, parent, types.ModuleType(parent))
        module = types.ModuleType(name)
        module.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, module)
    for name in ("moveit_servo_arm", "target_inbox"):
        sys.modules.pop(name, None)
    arm_module = importlib.import_module("moveit_servo_arm")
    target_inbox = importlib.import_module("target_inbox")
    monkeypatch.setattr(target_inbox, "monotonic", lambda: robot.now)
    monkeypatch.setattr(arm_module, "monotonic", lambda: robot.now)
    robot.arm = arm_module.MoveItServoArm({"OPEN", "FIST"},
                                          servo_math.GraspServo(OFFSET, max_speed=0.10), 50.0)
    robot.inbox = target_inbox.TargetInbox(lambda *a: None, robot.arm.reset, lambda: None)
    return robot


def run(robot, target, cycles):
    """Run servo cycles. A target (dict) is refreshed every cycle; None lets it expire."""
    for _ in range(cycles):
        if target is not None:
            robot.inbox.latest["right"] = (robot.now, target)
        robot.arm.step(robot.inbox)
        robot.advance()


def test_open_moves_the_grasp_point_by_the_hand_change(robot):
    start = robot.grasp_position()
    run(robot, dict(mode="OPEN", translation=[0.2, 0.0, 0.0], rotation=[0, 0, 0, 1]), 1)
    run(robot, dict(mode="OPEN", translation=[0.25, 0.03, -0.02], rotation=[0, 0, 0, 1]), 100)
    numpy.testing.assert_allclose(robot.grasp_position(), start + [0.05, 0.03, -0.02], atol=0.002)
    assert max(numpy.linalg.norm(twist[:3]) for twist in robot.twists) <= 0.10 + 1e-9


def test_fist_rotates_about_a_fixed_grasp_point(robot):
    start = robot.grasp_position()
    initial = robot.rotation
    run(robot, dict(mode="FIST", translation=[0, 0, 0], rotation=[0, 0, 0, 1]), 1)
    half = numpy.deg2rad(20.0) / 2
    run(robot, dict(mode="FIST", translation=[0, 0, 0],
                    rotation=[0.0, 0.0, numpy.sin(half), numpy.cos(half)]), 150)
    assert numpy.linalg.norm(robot.grasp_position() - start) < 0.001
    assert abs(servo_math.rotation_angle(robot.rotation, initial) - numpy.deg2rad(20.0)) < 0.01


def test_timeout_sends_one_zero_twist_and_clears_the_anchor(robot):
    run(robot, dict(mode="OPEN", translation=[0, 0, 0], rotation=[0, 0, 0, 1]), 1)
    run(robot, dict(mode="OPEN", translation=[0.1, 0, 0], rotation=[0, 0, 0, 1]), 10)
    count = len(robot.twists)
    run(robot, None, 15)  # No new targets: the 200 ms timeout expires.
    later = robot.twists[count:]
    assert not later[-1].any() and sum(not twist.any() for twist in later) == 1
    assert robot.arm.anchor is None


def test_old_tool_pose_pauses_the_servo(robot):
    robot.tf_age = 0.25
    with pytest.raises(RuntimeError):
        run(robot, dict(mode="OPEN", translation=[0, 0, 0], rotation=[0, 0, 0, 1]), 1)


def test_missing_moveit_servo_pauses_the_servo(robot):
    robot.servo_connections = 0
    with pytest.raises(RuntimeError, match="moveit_servo.launch"):
        run(robot, dict(mode="OPEN", translation=[0, 0, 0], rotation=[0, 0, 0, 1]), 1)


def test_moveit_servo_starts_from_the_controller_plan(robot):
    state = Message(header=Message(stamp=1.0), joint_names=["elbow_joint"],
                    desired=Message(positions=[0.3], velocities=[0.1]),
                    actual=Message(positions=[0.2], velocities=[0.0]))
    robot.arm.relay_desired_joints(state)
    joints = robot.joint_states[-1]
    assert (joints.name, joints.position, joints.velocity) == (["elbow_joint"], [0.3], [0.1])
