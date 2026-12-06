"""Run the segbot receiver with stub ROS modules and a simulated trajectory controller."""

import importlib
import json
import sys
import time
import types
from pathlib import Path

import numpy
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot"))

import servo_math  # noqa: E402

FRAME = servo_math.quaternion_matrix([0.0, 0.0, 1.0, 0.0])  # Planning frame vs UR base.
FRAME_OFFSET = numpy.array([0.3, -0.1, 0.8])
START = numpy.array([0.0, -numpy.pi / 2, numpy.pi / 2, -numpy.pi / 2, -numpy.pi / 2, 0.0])
NAMES = ["ur5e_" + name for name in servo_math.UR_JOINTS]
OFFSET = [0.0, 0.0, 0.15]


class Message:
    def __init__(self, *args, **fields):
        self.__dict__.update(fields)


def to_quaternion(rotation):
    vector = servo_math.rotation_vector(rotation)
    angle = numpy.linalg.norm(vector)
    if angle < 1e-12:
        return [0.0, 0.0, 0.0, 1.0]
    return [*(vector / angle * numpy.sin(angle / 2)), numpy.cos(angle / 2)]


class Robot:
    """Fake MoveIt services and a controller that follows the newest command."""

    def __init__(self):
        self.q = START.copy()
        self.qd = numpy.zeros(6)
        self.commands = []
        self.valid = True
        self.now = 100.0

    def fk(self, header, links, state):
        joints = dict(zip(state.joint_state.name, state.joint_state.position))
        transform = servo_math.forward_kinematics([joints[name] for name in NAMES])
        p = FRAME.dot(transform[:3, 3]) + FRAME_OFFSET
        x, y, z, w = to_quaternion(FRAME.dot(transform[:3, :3]))
        pose = Message(position=Message(x=p[0], y=p[1], z=p[2]),
                       orientation=Message(x=x, y=y, z=z, w=w))
        return Message(error_code=Message(val=1), pose_stamped=[Message(pose=pose)])

    def feedback(self):
        desired = Message(positions=list(self.q), velocities=list(self.qd))
        return (self.now, Message(joint_names=NAMES, desired=desired))

    def advance(self, dt):
        self.now += dt
        if self.commands:
            self.qd = numpy.asarray(self.commands[-1].points[0].velocities)
        self.q = self.q + self.qd * dt

    def grasp_position(self):
        transform = servo_math.forward_kinematics(self.q)
        return (FRAME.dot(transform[:3, 3]) + FRAME_OFFSET
                + FRAME.dot(transform[:3, :3]).dot(OFFSET))


@pytest.fixture
def robot(monkeypatch):
    robot = Robot()

    class Publisher:
        def __init__(self, *args, **kwargs):
            pass

        def publish(self, message):
            robot.commands.append(message)

    class Trajectory:
        def __init__(self):
            self.header = Message()
            self.points = []

    def service(name, *args, **kwargs):
        return robot.fk if name == "/compute_fk" else (lambda *a: Message(valid=robot.valid))

    stubs = {
        "rospy": dict(Publisher=Publisher, Subscriber=lambda *a, **k: None, ServiceProxy=service,
                      wait_for_service=lambda *a: None, Time=lambda *a: 0,
                      ServiceException=type("ServiceException", (Exception,), {}),
                      Duration=lambda seconds: Message(seconds=seconds),
                      is_shutdown=lambda: False, logwarn_throttle=lambda *a: None),
        "control_msgs.msg": dict(JointTrajectoryControllerState=Message),
        "moveit_msgs.msg": dict(Constraints=Message),
        "moveit_msgs.srv": dict(GetPositionFK=Message, GetStateValidity=Message),
        "std_msgs.msg": dict(Header=Message, String=Message),
        "trajectory_msgs.msg": dict(JointTrajectory=Trajectory, JointTrajectoryPoint=Message),
    }
    for name, attributes in stubs.items():
        for parent in (name.split(".")[0],):
            monkeypatch.setitem(sys.modules, parent, types.ModuleType(parent))
        module = types.ModuleType(name)
        module.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, module)
    for name in ("arm_servo", "target_inbox"):
        sys.modules.pop(name, None)
    arm_servo = importlib.import_module("arm_servo")
    target_inbox = importlib.import_module("target_inbox")
    monkeypatch.setattr(arm_servo, "monotonic", lambda: robot.now)
    monkeypatch.setattr(target_inbox, "monotonic", lambda: robot.now)

    group = Message(get_active_joints=lambda: NAMES, get_current_state=lambda: Message(
        joint_state=Message(name=["base_wheel"] + NAMES, position=[0.0] * 7,
                            velocity=[], effort=[])))
    robot.arm = arm_servo.ArmServo(group, {"OPEN", "FIST"},
                                   servo_math.GraspServo(OFFSET, max_speed=0.10), 50.0)
    robot.accepted = []
    robot.left_timeouts = []
    robot.inbox = target_inbox.TargetInbox(
        lambda side, target: robot.accepted.append((side, target)),
        robot.arm.reset, lambda: robot.left_timeouts.append(robot.now))
    return robot


def run(robot, target, cycles):
    """Run servo cycles. A target (dict) is refreshed every cycle; None lets it expire."""
    for _ in range(cycles):
        if target is not None:
            robot.inbox.latest["right"] = (robot.now, target)
        robot.arm.feedback = robot.feedback()
        robot.arm.step(robot.inbox)
        robot.advance(0.02)


def open_target(position):
    return dict(mode="OPEN", translation=position, rotation=[0, 0, 0, 1])


def test_open_moves_continuously_to_the_target(robot):
    start = robot.grasp_position()
    run(robot, open_target([0.5, 0.0, 0.4]), 1)  # Anchor.
    run(robot, open_target([0.56, 0.04, 0.37]), 100)
    assert numpy.linalg.norm(robot.grasp_position() - (start + [0.06, 0.04, -0.03])) < 0.002
    assert len(robot.commands) > 30
    # Every command continues at speed and ends at rest.
    assert all(len(command.points) == 2 for command in robot.commands)
    assert all(not any(command.points[-1].velocities) for command in robot.commands)
    assert robot.commands[0].joint_names == NAMES


def test_fist_rotates_about_a_fixed_grasp_point(robot):
    start = robot.grasp_position()
    run(robot, dict(mode="FIST", translation=[0, 0, 0], rotation=[0, 0, 0, 1]), 1)
    half = numpy.deg2rad(20.0) / 2
    run(robot, dict(mode="FIST", translation=[0, 0, 0],
                    rotation=[0.0, 0.0, numpy.sin(half), numpy.cos(half)]), 150)
    assert numpy.linalg.norm(robot.grasp_position() - start) < 0.003
    assert len(robot.commands) > 30


def test_timeout_sends_one_stop(robot):
    run(robot, open_target([0, 0, 0]), 1)
    run(robot, open_target([0.1, 0, 0]), 10)
    assert robot.arm.moving
    count = len(robot.commands)
    run(robot, None, 15)  # No new targets: the 200 ms timeout expires.
    later = robot.commands[count:]
    stops = [command for command in later if len(command.points) == 1]
    assert len(stops) == 1 and later[-1] is stops[0]
    assert not any(stops[0].points[0].velocities)
    assert not robot.arm.moving and robot.arm.anchor is None


def test_invalid_next_pose_stops(robot):
    run(robot, open_target([0, 0, 0]), 1)
    run(robot, open_target([0.1, 0, 0]), 5)
    robot.valid = False
    count = len(robot.commands)
    run(robot, open_target([0.1, 0, 0]), 5)
    assert not robot.arm.moving
    assert all(len(command.points) == 1 for command in robot.commands[count:])


def message(side, **fields):
    return Message(data=json.dumps(dict(stamp=time.time_ns(), **fields)))


def synchronize(inbox):
    probe = inbox.probe()["probe"]
    inbox.clock_reply(Message(data=json.dumps([probe, time.time()])))


def test_inbox_accepts_fresh_targets_and_rejects_bad_ones(robot):
    inbox = robot.inbox
    inbox.receive(message("left", closure=1), "left")
    assert robot.accepted == []  # No clock estimate yet.
    synchronize(inbox)
    left = message("left", closure=1)
    inbox.receive(left, "left")
    inbox.receive(left, "left")  # Duplicate.
    inbox.receive(message("left", closure=0.5), "left")
    inbox.receive(Message(data=json.dumps(dict(stamp=time.time_ns() - 300_000_000,
                                               closure=0))), "left")  # Too old.
    inbox.receive(message("right", mode="OPEN", translation=[0, 0, float("inf")],
                          rotation=[0, 0, 0, 1]), "right")
    inbox.receive(message("right", mode="OPEN", translation=[0, 0, 0],
                          rotation=[0, 0, 0, 2]), "right")  # Not a unit quaternion.
    inbox.receive(message("right", mode="OPEN", translation=[0, 0, 0],
                          rotation=[0, 0, 0, 1]), "right")
    assert [side for side, _ in robot.accepted] == ["left", "right"]


def test_inbox_expires_each_side_and_resets_on_mode_change(robot):
    inbox = robot.inbox
    run(robot, open_target([0, 0, 0]), 1)
    assert robot.arm.anchor is not None
    synchronize(inbox)  # After the cycles: the fake clock moves without the wall clock.
    inbox.receive(message("right", mode="FIST", translation=[0, 0, 0],
                          rotation=[0, 0, 0, 1]), "right")
    assert robot.arm.anchor is None  # Mode change.
    inbox.receive(message("left", closure=0), "left")
    robot.now += 0.25
    with inbox.lock:
        inbox.expire(robot.now)
    assert inbox.latest == {} and robot.left_timeouts == [robot.now]


class FakeClocks:
    """Monotonic and wall clocks for ClockSync. Workstation wall = segbot wall - offset."""

    def __init__(self, target_inbox, monkeypatch, offset=0.5):
        self.mono, self.wall, self.offset = 1000.0, 1.7e9, offset
        monkeypatch.setattr(target_inbox, "clocks", lambda: (self.mono, self.wall))

    def advance(self, seconds):
        self.mono += seconds
        self.wall += seconds

    def round_trip(self, clock, seconds):
        probe = clock.probe()
        self.advance(seconds / 2)
        remote = self.wall - self.offset
        self.advance(seconds / 2)
        clock.reply(probe, remote)


def test_clock_survives_slow_replies_and_follows_clock_changes(robot, monkeypatch):
    target_inbox = sys.modules["target_inbox"]
    fake = FakeClocks(target_inbox, monkeypatch)
    clock = target_inbox.ClockSync()
    fake.round_trip(clock, 0.002)
    offset, uncertainty = clock.valid()
    assert abs(offset - 0.5) < 1e-6 and abs(uncertainty - 0.002) < 1e-6

    # 10 s of slow replies (40 per second) only widen the uncertainty.
    for _ in range(400):
        fake.round_trip(clock, 0.025)
    offset, uncertainty = clock.valid()
    assert abs(offset - 0.5) < 1e-6 and abs(uncertainty - (0.002 + 10 * 500e-6)) < 1e-6

    # A less precise reply that agrees does not replace the estimate; a more precise one does.
    fake.round_trip(clock, 0.018)
    assert clock.valid()[1] < 0.010
    fake.round_trip(clock, 0.001)
    assert abs(clock.valid()[1] - 0.0015) < 1e-6

    # The workstation clock moved: a disagreeing reply wins.
    fake.offset = 0.52
    fake.round_trip(clock, 0.004)
    assert abs(clock.valid()[0] - 0.52) < 1e-6

    # Without good replies for HOLD seconds the estimate expires.
    fake.advance(target_inbox.HOLD)
    assert clock.valid() is None


def test_clock_lost_on_local_wall_step(robot, monkeypatch):
    target_inbox = sys.modules["target_inbox"]
    fake = FakeClocks(target_inbox, monkeypatch)
    clock = target_inbox.ClockSync()
    fake.round_trip(clock, 0.002)
    fake.wall += 0.010
    assert clock.valid() is None
    fake.round_trip(clock, 0.002)
    assert clock.valid() is not None
