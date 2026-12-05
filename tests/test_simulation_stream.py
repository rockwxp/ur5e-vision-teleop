"""Check input rejection and pose continuity without a camera or simulator."""

import json
import time

import numpy

from vision_teleop.hands import select_control_hand
from vision_teleop.pose_control import RightHandPoseControl
from vision_teleop.simulation.hand_stream import HandPublisher, HandReceiver


def observation(shape="OPEN", position=None):
    return {
        "received_at_ns": time.monotonic_ns(),
        "hand_positions": [
            {
                "hand_label": "Right",
                "hand_shape": shape,
                "camera_position_meters": [0.0, 0.0, 0.6] if position is None else position,
            }
        ],
    }


def connected_pair():
    sender = HandPublisher("tcp://127.0.0.1:*")
    receiver = HandReceiver(sender.endpoint)
    # PUB/SUB setup is asynchronous. Prove delivery before checking packet rules.
    deadline = time.perf_counter() + 3
    while time.perf_counter() < deadline:
        sender.send(observation())
        if receiver.connection.poll(20) and receiver.receive() is not None:
            receiver.latest_timestamp = -1
            return sender, receiver
    sender.close()
    receiver.close()
    raise AssertionError("The subscriber did not connect")


def send_packet(sender, receiver, payload):
    sender.connection.send(payload)
    assert receiver.connection.poll(1000), "The packet did not arrive"


def test_receiver_rejects_bad_stale_and_duplicate_packets():
    sender, receiver = connected_pair()
    try:
        for message in (
            {},
            [],
            {"received_at_ns": 0, "hand_positions": []},
            observation(position=[float("nan"), 0, 1]),
            observation("UNKNOWN"),
            {"received_at_ns": time.monotonic_ns(), "hand_positions": []},
        ):
            send_packet(sender, receiver, json.dumps(message).encode())
        assert receiver.receive() is None
        message = observation()
        send_packet(sender, receiver, json.dumps(message).encode())
        assert receiver.receive() == message
        send_packet(sender, receiver, json.dumps(message).encode())
        assert receiver.receive() is None
    finally:
        sender.close()
        receiver.close()


def test_visual_selection_sends_only_valid_right_hand():
    for shape in ("OPEN", "FIST"):
        hand = observation(shape)["hand_positions"][0]
        assert select_control_hand([hand]) == hand
    assert select_control_hand(observation("UNKNOWN")["hand_positions"]) is None
    assert select_control_hand([]) is None
    hand = observation()["hand_positions"][0]
    assert select_control_hand([hand, hand]) is None
    hand["camera_position_meters"] = None
    assert select_control_hand([hand]) is None
    hand = observation()["hand_positions"][0]
    hand["hand_label"] = "Left"
    assert select_control_hand([hand]) is None


def test_mode_switch_and_input_recovery_anchor_actual_pose():
    control = RightHandPoseControl()
    control.movement_scale = 5
    position = numpy.array([0.3, 0.2, 0.5])
    orientation = numpy.eye(3)

    def update(message):
        return control.update(message["hand_positions"], position, orientation)

    first = update(observation())
    numpy.testing.assert_allclose(first["position_meters"], position)
    moved = update(observation(position=[0.01, 0, 0.6]))
    numpy.testing.assert_allclose(moved["position_meters"], position + [-0.05, 0, 0])
    position += [0.02, 0.01, 0.0]
    first = update(observation("FIST"))
    numpy.testing.assert_allclose(first["orientation_matrix"], orientation)
    numpy.testing.assert_allclose(first["position_meters"], position)
    rotated = update(observation("FIST", [0.01, 0, 0.6]))
    numpy.testing.assert_allclose(rotated["position_meters"], position)
    assert rotated["rotation_angles_radians"][2] == 0.05
    assert update({"hand_positions": []}) is None
    assert control.current_mode is None
    position += [0.01, 0, 0]
    resumed = update(observation())
    numpy.testing.assert_allclose(resumed["position_meters"], position)


def test_workspace_limit_does_not_clear_input_anchor():
    control = RightHandPoseControl()
    control.movement_scale = 5
    position = numpy.array([0.3, 0.2, 0.5])
    orientation = numpy.eye(3)
    control.update(observation()["hand_positions"], position, orientation)
    limited = control.update(
        observation(position=[0.2, 0, 0.6])["hand_positions"], position, orientation
    )
    numpy.testing.assert_allclose(limited["position_meters"], position + [-0.5, 0, 0])
    assert control.current_mode == "OPEN"
    returned = control.update(
        observation(position=[0.01, 0, 0.6])["hand_positions"], position, orientation
    )
    numpy.testing.assert_allclose(returned["position_meters"], position + [-0.05, 0, 0])


def test_sender_skips_unknown_frames(monkeypatch):
    from vision_teleop import camera, hands
    from vision_teleop.simulation import hand_stream

    frames = [observation(shape) for shape in ("OPEN", "UNKNOWN", "UNKNOWN", "FIST")]
    packets = []
    left_open = {"hand_label": "Left", "hand_shape": "OPEN", "camera_position_meters": None}
    left_unknown = dict(left_open, hand_shape="UNKNOWN")
    frames.extend([
        {"received_at_ns": time.monotonic_ns(), "hand_positions": [left_open]},
        {"received_at_ns": time.monotonic_ns(), "hand_positions": [left_unknown]},
        {"received_at_ns": time.monotonic_ns(),
         "hand_positions": observation()["hand_positions"] + [dict(left_open, hand_shape="FIST")]},
    ])
    preview = object()
    events = []

    class FakeTracker:
        def __init__(self, model=None):
            self.latest_hand_positions = []

        def detect_frame(self, frame):
            events.append("detect")
            self.latest_hand_positions = frame["hand_positions"]

        def draw_frame(self, frame):
            events.append("draw")
            return preview

        def close(self):
            pass

    class FakePublisher:
        def send(self, message):
            events.append("publish")
            packets.append(message)

        def close(self):
            pass

    def capture_frames(frame_count, preview, frame_processor):
        for frame in frames:
            previous_count = len(packets)
            assert frame_processor(frame) is not None
            if frame["hand_positions"][0]["hand_shape"] == "UNKNOWN":
                assert len(packets) == previous_count

    monkeypatch.setattr(hands, "HandTracker", FakeTracker)
    monkeypatch.setattr(camera, "capture_frames", capture_frames)
    monkeypatch.setattr(hand_stream, "HandPublisher", FakePublisher)
    monkeypatch.setattr(hand_stream.signal, "signal", lambda *arguments: None)
    monkeypatch.setattr("sys.argv", ["hand_stream", "--no-preview"])
    hand_stream.main()
    assert packets[:2] == [frames[0], frames[3]]
    assert packets[2]["hand_positions"] == []
    assert packets[2]["gripper_closure"] == 0.0
    assert packets[3]["hand_positions"] == frames[-1]["hand_positions"][:1]
    assert packets[3]["gripper_closure"] == 1.0
    assert len(packets) == 4
    assert events[:10] == [
        "detect",
        "publish",
        "draw",
        "detect",
        "draw",
        "detect",
        "draw",
        "detect",
        "publish",
        "draw",
    ]


def test_receiver_rejects_expired_duplicate_out_of_order_and_malformed_packets(monkeypatch):
    from vision_teleop.simulation import hand_stream

    now = 1_000_000_000
    monkeypatch.setattr(hand_stream.time, "monotonic_ns", lambda: now)
    sender, receiver = connected_pair()
    try:
        newest = observation()
        newest["received_at_ns"] = now - 10_000_000
        send_packet(sender, receiver, json.dumps(newest).encode())
        assert receiver.receive() == newest
        rejected = [newest]
        for timestamp in (now - 20_000_000, now - 201_000_000, now + 1):
            message = observation()
            message["received_at_ns"] = timestamp
            rejected.append(message)
        rejected.extend(
            [
                {"received_at_ns": now, "hand_positions": [None]},
                {"received_at_ns": now, "hand_positions": [42]},
                observation(position={"x": 0, "y": 0, "z": 1}),
            ]
        )
        for message in rejected:
            send_packet(sender, receiver, json.dumps(message).encode())
            assert receiver.receive() is None
            assert receiver.latest_timestamp == newest["received_at_ns"]
        send_packet(sender, receiver, b"not json")
        assert receiver.receive() is None
        valid = observation("FIST")
        send_packet(sender, receiver, json.dumps(valid).encode())
        assert receiver.receive() == valid
    finally:
        sender.close()
        receiver.close()


def test_publisher_reconnect_and_two_subscribers():
    sender, first_receiver = connected_pair()
    second_receiver = HandReceiver(sender.endpoint)
    try:
        deadline = time.perf_counter() + 3
        while time.perf_counter() < deadline:
            message = observation("FIST")
            sender.send(message)
            first_ready = first_receiver.connection.poll(20)
            second_ready = second_receiver.connection.poll(20)
            if first_ready and second_ready:
                first_message = first_receiver.receive()
                second_message = second_receiver.receive()
                if first_message == message and second_message == message:
                    break
        else:
            raise AssertionError("Both subscribers must receive the published observation")
        endpoint = sender.endpoint
        sender.close()
        sender = HandPublisher(endpoint)
        deadline = time.perf_counter() + 3
        while time.perf_counter() < deadline:
            sender.send(observation())
            if first_receiver.connection.poll(20):
                received = first_receiver.receive()
                if received is not None and received["hand_positions"][0]["hand_shape"] == "OPEN":
                    break
        else:
            raise AssertionError("The subscriber did not reconnect")
    finally:
        sender.close()
        first_receiver.close()
        second_receiver.close()


def test_left_hand_selection_without_depth():
    from vision_teleop.hands import select_gripper_closure

    hand = {"hand_label": "Left", "hand_shape": "OPEN", "camera_position_meters": None}
    assert select_gripper_closure([hand]) == 0.0
    hand["hand_shape"] = "FIST"
    assert select_gripper_closure([hand]) == 1.0
    assert select_gripper_closure([hand, hand]) is None
    hand["hand_shape"] = "UNKNOWN"
    assert select_gripper_closure([hand]) is None
    assert select_gripper_closure([]) is None


def test_gripper_packets_and_independent_targets():
    sender, receiver = connected_pair()
    try:
        for hands in ([], observation()["hand_positions"]):
            message = {"received_at_ns": time.monotonic_ns(), "hand_positions": hands,
                       "gripper_closure": 1.0}
            send_packet(sender, receiver, json.dumps(message).encode())
            assert receiver.receive() == message
            send_packet(sender, receiver, json.dumps(message).encode())
            assert receiver.receive() is None
        for closure in (None, True, -0.1, 1.1, float("nan"), "OPEN"):
            message = {"received_at_ns": time.monotonic_ns(), "hand_positions": [],
                       "gripper_closure": closure}
            send_packet(sender, receiver, json.dumps(message).encode())
            assert receiver.receive() is None
        for timestamp in (time.monotonic_ns() - 300_000_000, 0):
            message = {"received_at_ns": timestamp, "hand_positions": [], "gripper_closure": 0.0}
            send_packet(sender, receiver, json.dumps(message).encode())
            assert receiver.receive() is None
    finally:
        sender.close()
        receiver.close()


def test_independent_timeout_and_recovery(monkeypatch):
    from types import SimpleNamespace

    from vision_teleop.simulation import isaac_simulation

    now = 1_000_000_000
    monkeypatch.setattr(isaac_simulation.time, "monotonic_ns", lambda: now)
    robot = isaac_simulation.IsaacRobot.__new__(isaac_simulation.IsaacRobot)
    robot.indices = list(range(6))
    robot.gripper_indices = [6, 7]
    actual_joints = numpy.array([0.1] * 6 + [-0.010, -0.012])
    robot.robot = SimpleNamespace(
        get_joint_positions=lambda joint_indices: actual_joints[joint_indices].copy()
    )
    actual_position = numpy.array([0.3, 0.2, 0.5])
    robot.read_pose = lambda: (actual_position.copy(), numpy.eye(3))
    robot.pose_control = RightHandPoseControl()
    robot.last_right_input_at_ns = None
    robot.last_left_input_at_ns = None
    robot.following = False
    robot.reset_controller = True
    robot.target = None
    robot.accept_observation(dict(observation(), gripper_closure=1.0))
    now += 100_000_000
    robot.accept_observation({"hand_positions": [], "gripper_closure": 1.0})
    now += 99_999_999
    robot.expire_hand_targets(now)
    assert robot.target is not None
    now += 1
    robot.expire_hand_targets(now)
    assert robot.target is None
    assert robot.gripper_closure == 1.0
    numpy.testing.assert_array_equal(robot.hold_positions, actual_joints[:6])
    now += 100_000_000
    # A new right observation must not renew the left timer.
    robot.accept_observation(observation(position=[0.9, 0.5, 0.8]))
    numpy.testing.assert_array_equal(robot.target["position_meters"], actual_position)
    assert robot.gripper_closure is None
    numpy.testing.assert_array_equal(robot.gripper_joint_targets, actual_joints[6:])
    actual_joints[:] += 0.001
    held = robot.gripper_joint_targets.copy()
    robot.expire_hand_targets(now + 1)
    numpy.testing.assert_array_equal(robot.gripper_joint_targets, held)
    # Recovery must also reset the anchor when no step ran during the gap.
    now += 200_000_000
    actual_position[:] += 0.02
    robot.accept_observation(observation(position=[-0.7, 0.1, 0.4]))
    numpy.testing.assert_array_equal(robot.target["position_meters"], actual_position)
    numpy.testing.assert_array_equal(robot.target["orientation_matrix"], numpy.eye(3))
    robot.accept_observation({"hand_positions": [], "gripper_closure": 0.0})
    numpy.testing.assert_array_equal(robot.gripper_joint_targets, [0, 0])
