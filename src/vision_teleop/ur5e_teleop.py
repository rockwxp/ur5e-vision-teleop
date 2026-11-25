"""Publish hand targets to the read-only ROS 1 preview on segbot."""

import json
import os
import socket
import time
from pathlib import Path
from urllib.parse import urlsplit

import cv2
import numpy
from std_msgs.msg import String

from vision_teleop.camera import capture_frames
from vision_teleop.hands import HandTracker, select_control_hand, select_gripper_closure
from vision_teleop.pose_control import RightHandPoseControl

PREFIX = "/ur5e_preview/"
TIMEOUT_NS = 200_000_000


def right_target(hand, pose, control):
    quaternion = numpy.asarray(pose["orientation"])
    axis = quaternion[:3]
    length = numpy.linalg.norm(axis)
    rotation = numpy.zeros(3)
    if length > 1e-12:
        rotation = axis * (2 * numpy.arctan2(length, quaternion[3]) / length)
    orientation, _ = cv2.Rodrigues(rotation)
    result = control.update([hand], numpy.asarray(pose["position"]), orientation)
    vector, _ = cv2.Rodrigues(result["orientation_matrix"])
    angle = numpy.linalg.norm(vector)
    output_axis = vector.ravel() * (0.5 * numpy.sinc(angle / (2 * numpy.pi)))
    return dict(mode=result["mode"], position=result["position_meters"].tolist(),
                orientation=[*output_axis.tolist(), float(numpy.cos(angle / 2))])


def configure_ros_network():
    master_uri = os.environ.setdefault("ROS_MASTER_URI", "http://10.66.171.191:11311")
    if not os.environ.get("ROS_IP") and not os.environ.get("ROS_HOSTNAME"):
        master = urlsplit(master_uri)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
            route.connect((master.hostname, master.port or 11311))
            os.environ["ROS_IP"] = route.getsockname()[0]


def main():
    configure_ros_network()
    import rospy

    rospy.init_node("ur5e_hand_targets")
    publishers = {name: rospy.Publisher(PREFIX + name, String, queue_size=1, tcp_nodelay=True)
                  for name in ("clock_reply", "right_target", "left_target")}
    control = RightHandPoseControl(rotation_gain_radians_per_meter=7.5)
    latest_pose = None
    last_right = None

    def receive_pose(message):
        nonlocal latest_pose
        pose = json.loads(message.data)
        received = time.time()
        publishers["clock_reply"].publish(json.dumps([pose["probe"], received]))
        latest_pose = pose

    rospy.Subscriber(PREFIX + "current_pose", String, receive_pose, queue_size=1, tcp_nodelay=True)
    tracker = HandTracker(str(Path(__file__).resolve().parents[2] / "models/hand_landmarker.task"))

    def process(frame):
        nonlocal last_right
        if rospy.is_shutdown():
            raise KeyboardInterrupt
        tracker.detect_frame(frame)
        now = time.monotonic_ns()
        age = now - frame["received_at_ns"]
        stamp = time.time_ns() - age
        if last_right is not None and now - last_right >= TIMEOUT_NS:
            control.reset()
            last_right = None
        if 0 <= age < TIMEOUT_NS:
            hands = tracker.latest_hand_positions
            closure = select_gripper_closure(hands)
            if closure is not None:
                publishers["left_target"].publish(json.dumps(dict(stamp=stamp, closure=closure)))
            hand = select_control_hand(hands)
            pose = latest_pose
            if pose and pose["offset"] is not None:
                # Offset converts workstation wall time to segbot wall time.
                pose_age = time.time() + pose["offset"] - pose["read_at"]
                if hand and -pose["error"] <= pose_age < 0.2 - pose["error"]:
                    target = right_target(hand, pose, control)
                    target["stamp"] = stamp
                    publishers["right_target"].publish(json.dumps(target, allow_nan=False))
                    last_right = frame["received_at_ns"]
        return tracker.draw_frame(frame)

    try:
        capture_frames(None, preview=True, frame_processor=process)
    except KeyboardInterrupt:
        pass
    finally:
        tracker.close()


if __name__ == "__main__":
    main()
