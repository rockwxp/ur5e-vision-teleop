"""Send hand targets from the camera to the real UR5e and Hand-E on segbot (ROS 1).

    python -m vision_teleop.real_robot

Right hand: OPEN moves the grasp point, FIST rotates it. Left hand: OPEN/FIST opens/closes.
segbot runs robot/segbot_receiver.py, which checks every target and moves the robot.

Topics (std_msgs/String with JSON), under /ur5e_teleop/:
    current_pose   segbot -> here   measured grasp-point pose and a clock probe
    clock_reply    here -> segbot   probe number and this computer's wall time
    right_target   here -> segbot   stamp, mode, position (m), orientation (x, y, z, w)
    left_target    here -> segbot   stamp, closure (0 open, 1 closed)
"""

import json
import os
import socket
import time
from urllib.parse import urlsplit

import cv2
import numpy

from vision_teleop.camera import capture_frames
from vision_teleop.hands import HandTracker, select_control_hand, select_gripper_closure
from vision_teleop.pose_control import RightHandPoseControl
from vision_teleop.smoothing import PalmFilter

TOPICS = "/ur5e_teleop/"
DEFAULT_MASTER = "http://10.66.171.191:11311"  # segbot
TIMEOUT_NS = 200_000_000  # Inputs older than this are dropped; a gap this long resets.
FIST_GAIN = 3.5  # rad of rotation per m of hand movement.


def configure_ros_network():
    """Use segbot as ROS master and advertise the local address that routes to it."""
    master = os.environ.setdefault("ROS_MASTER_URI", DEFAULT_MASTER)
    if not os.environ.get("ROS_IP") and not os.environ.get("ROS_HOSTNAME"):
        address = urlsplit(master)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
            route.connect((address.hostname, address.port or 11311))
            os.environ["ROS_IP"] = route.getsockname()[0]


def quaternion_to_matrix(quaternion):
    axis, w = numpy.asarray(quaternion[:3], float), float(quaternion[3])
    length = numpy.linalg.norm(axis)
    vector = axis * (2 * numpy.arctan2(length, w) / length) if length > 1e-12 else numpy.zeros(3)
    return cv2.Rodrigues(vector)[0]


def matrix_to_quaternion(matrix):
    vector = cv2.Rodrigues(matrix)[0].ravel()
    angle = numpy.linalg.norm(vector)
    # 0.5 * sinc(angle / 2pi) * vector == sin(angle / 2) * unit axis, stable at angle 0.
    axis = vector * 0.5 * numpy.sinc(angle / (2 * numpy.pi))
    return [*axis.tolist(), float(numpy.cos(angle / 2))]


def right_target(hand, pose, control):
    """Map the right hand onto the measured grasp-point pose."""
    target = control.update([hand], numpy.asarray(pose["position"]),
                            quaternion_to_matrix(pose["orientation"]))
    return {"mode": target["mode"], "position": target["position_meters"].tolist(),
            "orientation": matrix_to_quaternion(target["orientation_matrix"])}


def pose_is_fresh(pose):
    """True when segbot's pose is less than 200 ms old on segbot's clock."""
    if not pose or pose["offset"] is None:
        return False  # The clocks are not synchronized yet.
    age = time.time() + pose["offset"] - pose["read_at"]
    return -pose["error"] <= age < 0.2 - pose["error"]


class HandSender:
    """Turn each camera frame into right and left targets."""

    def __init__(self, publishers):
        self.publishers = publishers
        self.tracker = HandTracker()
        self.control = RightHandPoseControl(rotation_gain_radians_per_meter=FIST_GAIN)
        self.palm = PalmFilter()
        self.latest_pose = None
        self.last_right_ns = None
        self.last_shape = None

    def receive_pose(self, message):
        pose = json.loads(message.data)
        self.publishers["clock_reply"].publish(json.dumps([pose["probe"], time.time()]))
        self.latest_pose = pose

    def send(self, name, message):
        self.publishers[name].publish(json.dumps(message, allow_nan=False))

    def process(self, frame):
        self.tracker.detect_frame(frame)
        now = time.monotonic_ns()
        age = now - frame["received_at_ns"]
        stamp = time.time_ns() - age  # Frame time on this computer's wall clock.
        if self.last_right_ns is not None and now - self.last_right_ns >= TIMEOUT_NS:
            self.control.reset()
            self.palm.reset()
            self.last_right_ns = None
        if 0 <= age < TIMEOUT_NS:
            hands = self.tracker.latest_hand_positions
            closure = select_gripper_closure(hands)
            if closure is not None:
                self.send("left_target", {"stamp": stamp, "closure": closure})
            hand = self.smoothed(select_control_hand(hands), frame["received_at_ns"])
            if hand and pose_is_fresh(self.latest_pose):
                self.send("right_target", {"stamp": stamp,
                                           **right_target(hand, self.latest_pose, self.control)})
                self.last_right_ns = frame["received_at_ns"]
        return self.tracker.draw_frame(frame)

    def smoothed(self, hand, time_ns):
        """Filter the palm position. Return None while a depth jump is being rejected."""
        if hand is None:
            return None
        if hand["hand_shape"] != self.last_shape:
            # A fist and an open palm put the palm sample at different points.
            self.palm.reset()
            self.last_shape = hand["hand_shape"]
        position = self.palm.update(hand["camera_position_meters"], time_ns)
        return None if position is None else dict(hand, camera_position_meters=position.tolist())


def main():
    configure_ros_network()
    import rospy
    from std_msgs.msg import String

    rospy.init_node("ur5e_hand_targets")
    publishers = {name: rospy.Publisher(TOPICS + name, String, queue_size=1, tcp_nodelay=True)
                  for name in ("clock_reply", "right_target", "left_target")}
    sender = HandSender(publishers)
    rospy.Subscriber(TOPICS + "current_pose", String, sender.receive_pose, queue_size=1,
                     tcp_nodelay=True)

    def process(frame):
        if rospy.is_shutdown():
            raise KeyboardInterrupt
        return sender.process(frame)

    try:
        capture_frames(None, preview=True, frame_processor=process)
    except KeyboardInterrupt:
        pass
    finally:
        sender.tracker.close()


if __name__ == "__main__":
    main()
