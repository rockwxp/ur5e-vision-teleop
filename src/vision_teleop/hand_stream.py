"""Send the latest hand observation to Isaac Sim on this computer."""

import argparse
import json
import math
import signal
import time

import zmq

ENDPOINT = "tcp://127.0.0.1:8765"
MAXIMUM_PACKET_BYTES = 16384
MAXIMUM_DATA_AGE_NANOSECONDS = 200_000_000


class HandPublisher:
    """Publish hand observations without waiting for the simulator."""

    def __init__(self, endpoint=ENDPOINT):
        self.context = zmq.Context()
        self.connection = self.context.socket(zmq.PUB)
        self.connection.setsockopt(zmq.LINGER, 0)
        self.connection.setsockopt(zmq.CONFLATE, 1)
        try:
            self.connection.bind(endpoint)
        except Exception:
            self.close()
            raise
        self.endpoint = self.connection.getsockopt_string(zmq.LAST_ENDPOINT)

    def send(self, message):
        if "detection_completed_at_ns" in message:
            message["published_at_ns"] = time.monotonic_ns()
        self.connection.send_json(message, allow_nan=False)

    def close(self):
        self.connection.close()
        self.context.term()


class HandReceiver:
    """Read recent observations without waiting for the camera."""

    def __init__(self, endpoint=ENDPOINT, measure_latency=False):
        self.measure_latency = measure_latency
        self.context = zmq.Context()
        self.connection = self.context.socket(zmq.SUB)
        self.connection.setsockopt(zmq.LINGER, 0)
        self.connection.setsockopt(zmq.CONFLATE, 1)
        self.connection.setsockopt(zmq.MAXMSGSIZE, MAXIMUM_PACKET_BYTES)
        self.connection.setsockopt(zmq.SUBSCRIBE, b"")
        try:
            self.connection.connect(endpoint)
        except Exception:
            self.close()
            raise
        self.latest_timestamp = -1

    def receive(self):
        latest = None
        # Bound work per physics step, even if a sender fails.
        for _ in range(128):
            try:
                payload = self.connection.recv(flags=zmq.NOBLOCK)
            except zmq.Again:
                break
            if len(payload) > MAXIMUM_PACKET_BYTES:
                continue
            try:
                message = json.loads(payload)
                if not isinstance(message, dict):
                    continue
                timestamp = message["received_at_ns"]
                hands = message["hand_positions"]
                if type(timestamp) is not int or not isinstance(hands, list):
                    continue
                if not 0 <= time.monotonic_ns() - timestamp <= MAXIMUM_DATA_AGE_NANOSECONDS:
                    continue
                if timestamp <= self.latest_timestamp or len(hands) > 1:
                    continue
                for hand in hands:
                    if not isinstance(hand, dict):
                        raise ValueError("Invalid hand record")
                    if hand["hand_label"] != "Right":
                        raise ValueError("Invalid hand label")
                    if hand["hand_shape"] not in ("OPEN", "FIST"):
                        raise ValueError("Invalid hand shape")
                    position = hand["camera_position_meters"]
                    if not isinstance(position, list):
                        raise ValueError("Invalid hand position")
                    if len(position) != 3 or not all(
                        type(value) in (int, float) and math.isfinite(value) for value in position
                    ):
                        raise ValueError("Invalid hand position")
                closure = message.get("gripper_closure")
                if "gripper_closure" in message:
                    if type(closure) not in (int, float) or not math.isfinite(closure):
                        raise ValueError("Invalid gripper closure")
                    if not 0.0 <= closure <= 1.0:
                        raise ValueError("Invalid gripper closure")
                if not hands and closure is None:
                    continue
                self.latest_timestamp = timestamp
                if self.measure_latency:
                    message["accepted_at_ns"] = time.monotonic_ns()
                latest = message
            except (ValueError, KeyError, TypeError, OverflowError, UnicodeDecodeError):
                continue
        return latest

    def close(self):
        self.connection.close()
        self.context.term()


def print_latency_summary(name, samples):
    """Print one timing summary when a measurement run ends."""
    print(f"latency_summary: {name}", flush=True)
    for stage, durations in samples.items():
        if not durations:
            print(f"  {stage}: count=0", flush=True)
            continue
        ordered = sorted(durations)
        median = ordered[len(ordered) // 2] / 1_000_000
        percentile_95 = ordered[math.ceil(len(ordered) * 0.95) - 1] / 1_000_000
        print(
            f"  {stage}: count={len(ordered)} median_ms={median:.3f} "
            f"p95_ms={percentile_95:.3f} max_ms={ordered[-1] / 1_000_000:.3f}",
            flush=True,
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture", type=int, default=None)
    parser.add_argument("--no-preview", action="store_true")
    parser.add_argument("--measure-latency", action="store_true")
    arguments = parser.parse_args()

    def stop_requested(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop_requested)
    # Load camera dependencies only in the Python 3.11 sender process.
    from pathlib import Path

    from vision_teleop.camera import capture_frames
    from vision_teleop.hands import HandTracker, select_control_hand, select_gripper_closure

    model = Path(__file__).resolve().parents[2] / "models/hand_landmarker.task"
    publisher = HandPublisher()
    tracker = None
    samples = {"frame_to_detection": [], "detection_to_publish": [], "draw": []}

    def process_frame(frame):
        tracker.detect_frame(frame)
        detection_completed_at = time.monotonic_ns() if arguments.measure_latency else None
        control_hand = select_control_hand(tracker.latest_hand_positions)
        closure = select_gripper_closure(tracker.latest_hand_positions)
        if control_hand is not None or closure is not None:
            message = {
                "received_at_ns": frame["received_at_ns"],
                "hand_positions": [control_hand] if control_hand is not None else [],
            }
            if closure is not None:
                message["gripper_closure"] = closure
            if arguments.measure_latency:
                message["detection_completed_at_ns"] = detection_completed_at
            publisher.send(message)
            if arguments.measure_latency:
                samples["detection_to_publish"].append(
                    message["published_at_ns"] - detection_completed_at
                )
        draw_started_at = time.monotonic_ns() if arguments.measure_latency else None
        image = tracker.draw_frame(frame)
        if arguments.measure_latency:
            samples["frame_to_detection"].append(detection_completed_at - frame["received_at_ns"])
            samples["draw"].append(time.monotonic_ns() - draw_started_at)
        return image

    try:
        tracker = HandTracker(str(model))
        capture_frames(
            arguments.capture, preview=not arguments.no_preview, frame_processor=process_frame
        )
    except KeyboardInterrupt:
        pass
    finally:
        publisher.close()
        if tracker is not None:
            tracker.close()
        if arguments.measure_latency:
            print_latency_summary("vision", samples)


if __name__ == "__main__":
    main()
