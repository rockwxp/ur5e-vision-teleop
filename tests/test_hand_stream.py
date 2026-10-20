"""Check input rejection and pose continuity without a camera or simulator."""

import json
import time

import numpy

from vision_teleop.hand_stream import HandPublisher, HandReceiver
from vision_teleop.hands import select_control_hand
from vision_teleop.pose_control import RightHandPoseControl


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
    position = numpy.array([0.3, 0.2, 0.5])
    orientation = numpy.eye(3)

    def update(message):
        return control.update(message["hand_positions"], position, orientation)

    first = update(observation())
    numpy.testing.assert_allclose(first["position_meters"], position)
    moved = update(observation(position=[0.01, 0, 0.6]))
    numpy.testing.assert_allclose(moved["position_meters"], position + [0.05, 0, 0])
    position += [0.02, 0.01, 0.0]
    first = update(observation("FIST"))
    numpy.testing.assert_allclose(first["orientation_matrix"], orientation)
    numpy.testing.assert_allclose(first["position_meters"], position)
    rotated = update(observation("FIST", [0.01, 0, 0.6]))
    numpy.testing.assert_allclose(rotated["position_meters"], position)
    assert rotated["rotation_angles_radians"][2] == 0.2
    assert update({"hand_positions": []}) is None
    assert control.current_mode is None
    position += [0.01, 0, 0]
    resumed = update(observation())
    numpy.testing.assert_allclose(resumed["position_meters"], position)


def test_workspace_limit_does_not_clear_input_anchor():
    control = RightHandPoseControl()
    position = numpy.array([0.3, 0.2, 0.5])
    orientation = numpy.eye(3)
    control.update(observation()["hand_positions"], position, orientation)
    limited = control.update(
        observation(position=[0.1, 0, 0.6])["hand_positions"], position, orientation
    )
    numpy.testing.assert_allclose(limited["position_meters"], position + [0.3, 0, 0])
    assert control.current_mode == "OPEN"
    returned = control.update(
        observation(position=[0.01, 0, 0.6])["hand_positions"], position, orientation
    )
    numpy.testing.assert_allclose(returned["position_meters"], position + [0.05, 0, 0])


def test_sender_skips_unknown_frames(monkeypatch):
    from vision_teleop import camera, hand_stream, hands

    frames = [observation(shape) for shape in ("OPEN", "UNKNOWN", "UNKNOWN", "FIST")]
    packets = []
    preview = object()
    events = []

    class FakeTracker:
        def __init__(self, model):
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
    assert packets == [frames[0], frames[3]]
    assert events == [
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
    from vision_teleop import hand_stream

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
                assert first_receiver.receive() == message
                assert second_receiver.receive() == message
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
