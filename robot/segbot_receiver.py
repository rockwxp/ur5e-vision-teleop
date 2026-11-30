#!/usr/bin/env python
"""Receive hand targets on segbot and move the UR5e and Hand-E. Python 2 (ROS Melodic).

Without --enable-* flags nothing moves: accepted targets are only printed.

    python -Bu segbot_receiver.py                                            # preview
    python -Bu segbot_receiver.py --enable-open --max-speed 0.05             # first motion test
    python -Bu segbot_receiver.py --enable-open --enable-fist --enable-gripper

Copy all .py files in this folder to segbot. The workstation runs vision_teleop.real_robot.
"""
from __future__ import print_function

import argparse
import json
import sys
import threading
import time

import moveit_commander
import numpy
import rospy
from robotiq_2f_gripper_control.msg import Robotiq2FGripper_robot_output
from std_msgs.msg import String

from arm_servo import FRAME, ArmServo
from servo_math import GraspServo, quaternion_matrix
from target_inbox import TargetInbox, describe

TOPICS = "/ur5e_teleop/"  # Must match src/vision_teleop/real_robot.py.
POSE_PERIOD = 0.025  # seconds


class HandEGripper(object):
    """Send open or close to the Robotiq driver once per change of request."""

    def __init__(self, speed, force):
        self.speed = speed
        self.force = force
        self.sent = None
        self.output = rospy.Publisher("/Robotiq2FGripperRobotOutput",
                                      Robotiq2FGripper_robot_output, queue_size=1,
                                      tcp_nodelay=True)

    def command(self, closure):
        if not self.output.get_num_connections():
            self.sent = None
            rospy.logwarn_throttle(2, "Waiting for the gripper driver")
        elif closure != self.sent:
            self.output.publish(Robotiq2FGripper_robot_output(
                rACT=1, rGTO=1, rATR=0, rPR=255 if closure else 0, rSP=self.speed,
                rFR=self.force))
            self.sent = closure
            print("Sent:", "close gripper" if closure else "open gripper")

    def forget(self):
        """On timeout, resend the next request even if it repeats the last one."""
        self.sent = None


def parse_arguments():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    add = parser.add_argument
    add("--enable-open", action="store_true", help="Right OPEN moves the grasp point")
    add("--enable-fist", action="store_true", help="Right FIST rotates about the grasp point")
    add("--enable-gripper", action="store_true", help="Left hand opens and closes the Hand-E")
    add("--grasp-offset", nargs=3, type=float, default=[0, 0, 0.15], metavar=("X", "Y", "Z"),
        help="Grasp point in tool0 coordinates, m (default: 0 0 0.15)")
    add("--max-speed", type=float, default=0.10, help="Grasp-point speed, m/s (default: 0.10)")
    add("--max-angular-speed", type=float, default=30.0, help="Rotation speed, deg/s (default: 30)")
    add("--max-accel", type=float, default=0.5, help="Acceleration, m/s^2 (default: 0.5)")
    add("--max-angular-accel", type=float, default=120.0,
        help="Rotation acceleration, deg/s^2 (default: 120)")
    add("--max-joint-speed", type=float, default=1.0, help="Joint speed, rad/s (default: 1.0)")
    add("--rate", type=float, default=50.0, help="Arm command rate, Hz (default: 50)")
    add("--gripper-speed", type=int, default=128, help="Hand-E speed, 0-255 (default: 128)")
    add("--gripper-force", type=int, default=20, help="Hand-E force, 0-255 (default: 20)")
    add("--debug-clock", action="store_true", help="Print clock round-trip statistics every 5 s")
    args = parser.parse_args(rospy.myargv()[1:])
    limits = (args.max_speed, args.max_angular_speed, args.max_accel, args.max_angular_accel,
              args.max_joint_speed)
    if not numpy.isfinite(limits).all() or min(limits) <= 0:
        parser.error("Speed and acceleration limits must be finite and greater than zero")
    if args.max_speed > 0.25 or args.max_angular_speed > 90 or args.max_joint_speed > 2.0:
        parser.error("Limits above 0.25 m/s, 90 deg/s or 2 rad/s are not allowed")
    if not 10 <= args.rate <= 125:
        parser.error("--rate must be from 10 to 125 Hz")
    if not (0 <= args.gripper_speed <= 255 and 0 <= args.gripper_force <= 255):
        parser.error("Gripper speed and force must be from 0 to 255")
    if not numpy.isfinite(args.grasp_offset).all():
        parser.error("Invalid grasp offset")
    return args


def start_thread(target, *args):
    thread = threading.Thread(target=target, args=args)
    thread.daemon = True
    thread.start()


def main():
    args = parse_arguments()
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("ur5e_teleop_receiver")
    group = moveit_commander.MoveGroupCommander("manipulator")
    if group.get_end_effector_link() != "tool0":
        raise RuntimeError("Expected the MoveIt end effector tool0")
    group.set_pose_reference_frame(FRAME)

    modes = set(mode for mode, enabled in (("OPEN", args.enable_open),
                                           ("FIST", args.enable_fist)) if enabled)
    arm = None
    if modes:
        servo = GraspServo(args.grasp_offset, max_speed=args.max_speed,
                           max_angular_speed=numpy.deg2rad(args.max_angular_speed),
                           max_accel=args.max_accel,
                           max_angular_accel=numpy.deg2rad(args.max_angular_accel),
                           max_joint_speed=args.max_joint_speed)
        arm = ArmServo(group, modes, servo, args.rate)
    gripper = HandEGripper(args.gripper_speed, args.gripper_force) if args.enable_gripper else None

    def on_accept(side, target):
        if side == "left" and gripper:
            gripper.command(target["closure"])
        elif not (side == "right" and arm and target["mode"] in modes):
            print("PREVIEW %s %d %s" % (side, target["stamp"], describe(side, target)))

    inbox = TargetInbox(on_accept,
                        on_right_stop=arm.reset if arm else lambda: None,
                        on_left_timeout=gripper.forget if gripper else lambda: None)
    if arm:
        def stop_arm():
            with inbox.lock:
                arm.reset()
        rospy.on_shutdown(stop_arm)
        start_thread(arm.run, inbox)
    start_thread(inbox.watchdog, rospy.is_shutdown)

    pose_topic = rospy.Publisher(TOPICS + "current_pose", String, queue_size=1, tcp_nodelay=True)
    rospy.Subscriber(TOPICS + "clock_reply", String, inbox.clock_reply, queue_size=1,
                     tcp_nodelay=True)
    for side in ("right", "left"):
        rospy.Subscriber(TOPICS + side + "_target", String, inbox.receive, callback_args=side,
                         queue_size=1, tcp_nodelay=True)
    print("Arm modes:", sorted(modes) or "preview only", "| gripper:",
          "on" if gripper else "preview only", "| grasp offset:", args.grasp_offset)

    # Publish the measured grasp-point pose. The workstation maps hand motion onto it.
    next_report = time.time() + 5
    slowest_read = 0.0
    while not rospy.is_shutdown():
        if args.debug_clock and time.time() >= next_report:
            print("Clock round trips (5 s): %s | slowest pose read %.1f ms"
                  % (inbox.clock_report(), 1000 * slowest_read))
            next_report += 5
            slowest_read = 0.0
        read_at = time.time()
        measured = group.get_current_pose()
        slowest_read = max(slowest_read, time.time() - read_at)
        if measured.header.frame_id != FRAME:
            raise RuntimeError("Expected poses in " + FRAME)
        p, q = measured.pose.position, measured.pose.orientation
        orientation = [q.x, q.y, q.z, q.w]
        position = numpy.array([p.x, p.y, p.z]) + quaternion_matrix(orientation).dot(
            args.grasp_offset)
        message = inbox.probe()
        message.update(read_at=read_at, position=position.tolist(), orientation=orientation)
        pose_topic.publish(json.dumps(message, allow_nan=False))
        time.sleep(POSE_PERIOD)


if __name__ == "__main__":
    main()
