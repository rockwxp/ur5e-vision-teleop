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

import ur5e_model  # noqa: E402

import servo_math  # noqa: E402

FRAME = servo_math.quaternion_matrix([0.0, 0.0, 1.0, 0.0])  # UR base in the planning frame.
FRAME_OFFSET = numpy.array([0.3, -0.1, 0.8])
START = numpy.array([0.0, -numpy.pi / 2, numpy.pi / 2, -numpy.pi / 2, -numpy.pi / 2, 0.0])
NAMES = ["ur5e_" + name for name in servo_math.UR_JOINTS]
OFFSET = [0.0, 0.0, 0.15]


class Message:
    def __init__(self, *args, **fields):
        self.__dict__.update(fields)


def to_quaternion(rotation):
    """Return the x, y, z, w quaternion of a rotation matrix, exact near 180 degrees too."""
    m = rotation
    trace = numpy.trace(m)
    if trace > 0:
        s = 2 * numpy.sqrt(trace + 1)
        return [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, s / 4]
    i = int(numpy.argmax(numpy.diag(m)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2 * numpy.sqrt(1 + m[i, i] - m[j, j] - m[k, k])
    q = numpy.zeros(4)
    q[i], q[j], q[k], q[3] = s / 4, (m[j, i] + m[i, j]) / s, (m[k, i] + m[i, k]) / s, \
        (m[k, j] - m[j, k]) / s
    return q.tolist()


class Robot:
    """Fake MoveIt services and a controller that follows the newest command."""

    def __init__(self):
        self.q = START.copy()
        self.qd = numpy.zeros(6)
        self.commands = []
        self.valid = True
        self.jacobian_frame = FRAME  # Where the fake MoveIt puts the UR base link.
        self.now = 100.0

    def fk(self, header, links, state):
        assert links == ["tool0", "ur5e_base_link"]
        joints = dict(zip(state.joint_state.name, state.joint_state.position))
        transform = ur5e_model.forward_kinematics([joints[name] for name in NAMES])
        poses = []
        for p, rotation in ((FRAME @ transform[:3, 3] + FRAME_OFFSET, FRAME @ transform[:3, :3]),
                            (FRAME_OFFSET, self.jacobian_frame)):
            x, y, z, w = to_quaternion(rotation)
            poses.append(Message(pose=Message(position=Message(x=p[0], y=p[1], z=p[2]),
                                              orientation=Message(x=x, y=y, z=z, w=w))))
        return Message(error_code=Message(val=1), pose_stamped=poses)

    def feedback(self):
        desired = Message(positions=list(self.q), velocities=list(self.qd))
        return (self.now, Message(joint_names=NAMES, desired=desired))

    def advance(self, dt):
        self.now += dt
        if self.commands:
            self.qd = numpy.asarray(self.commands[-1].points[0].velocities)
        self.q = self.q + self.qd * dt

    def grasp_position(self):
        transform = ur5e_model.forward_kinematics(self.q)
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

    group = Message(get_active_joints=lambda: NAMES,
                    get_jacobian_matrix=lambda q, offset: ur5e_model.jacobian(q, offset).tolist(),
                    get_current_state=lambda: Message(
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


def test_wrong_jacobian_frame_never_moves(robot):
    robot.jacobian_frame = numpy.eye(3)  # MoveIt reports a different frame than the model uses.
    with pytest.raises(RuntimeError, match="Jacobian does not match"):
        run(robot, open_target([0, 0, 0]), 1)  # Checked before the first anchor.
    assert robot.commands == [] and robot.arm.anchor is None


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


def test_inbox_accepts_fresh_targets_and_rejects_bad_ones(robot):
    inbox = robot.inbox
    left = message("left", closure=1)
    inbox.receive(left, "left")
    inbox.receive(left, "left")  # Duplicate.
    inbox.receive(message("left", closure=0.5), "left")
    inbox.receive(Message(data=json.dumps(dict(stamp=time.time_ns() - 300_000_000,
                                               closure=0))), "left")  # Too old.
    inbox.receive(Message(data=json.dumps(dict(stamp=time.time_ns() + 50_000_000,
                                               closure=0))), "left")  # Clocks not in sync.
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
    inbox.receive(message("right", mode="FIST", translation=[0, 0, 0],
                          rotation=[0, 0, 0, 1]), "right")
    assert robot.arm.anchor is None  # Mode change.
    inbox.receive(message("left", closure=0), "left")
    robot.now += 0.25
    with inbox.lock:
        inbox.expire(robot.now)
    assert inbox.latest == {} and robot.left_timeouts == [robot.now]


def test_inbox_accepts_a_stamp_within_the_clock_tolerance(robot):
    stamp = time.time_ns() + 3_000_000  # 3 ms ahead: residual NTP error.
    robot.inbox.receive(Message(data=json.dumps(dict(stamp=stamp, closure=1))), "left")
    assert [side for side, _ in robot.accepted] == ["left"]
