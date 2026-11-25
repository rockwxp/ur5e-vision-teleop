#!/usr/bin/env python
"""Preview hand targets or enable UR5e and Hand-E motion. Run on segbot."""
from __future__ import print_function

import argparse
import copy
import json
import sys
import threading
import time

import actionlib
import moveit_commander
from actionlib_msgs.msg import GoalStatus
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal, JointTrajectoryControllerState
from control_msgs.srv import QueryTrajectoryState
from moveit_msgs.srv import GetPositionFK
import numpy
import rospy
from robotiq_2f_gripper_control.msg import Robotiq2FGripper_robot_output
from monotonic import monotonic
from std_msgs.msg import Header, String
from tf.transformations import quaternion_matrix, quaternion_multiply, quaternion_inverse, quaternion_slerp

PREFIX = "/ur5e_preview/"
TIMEOUT = 0.200
MAX_JOINT_CHANGE_RAD = 0.30


def orientation_of(pose):
    q = pose.orientation
    return numpy.array([q.x, q.y, q.z, q.w])


def position_of(pose):
    p = pose.position
    return numpy.array([p.x, p.y, p.z])


def rotation_angle(first, second):
    return 2.0 * numpy.arccos(numpy.clip(abs(numpy.dot(first, second)) / (numpy.linalg.norm(first) * numpy.linalg.norm(second)), 0.0, 1.0))


class RightHandMotion(object):
    """Plan Cartesian paths with MoveIt. Let the trajectory controller splice them."""
    def __init__(self, group, execution, max_step_mm, controller, modes, grasp_offset):
        self.modes = modes
        self.offset = numpy.asarray(grasp_offset)
        self.group = group
        self.execution = execution
        self.max_step_meters = max_step_mm / 1000.0
        self.anchor = None
        self.active = False
        self.endpoint = None
        self.measured = None
        self.feedback = None
        self.last_sent = 0.0
        self.query = rospy.ServiceProxy(controller + "/query_state", QueryTrajectoryState)
        self.forward = rospy.ServiceProxy("/compute_fk", GetPositionFK)
        self.sub = rospy.Subscriber(controller + "/state", JointTrajectoryControllerState,
                                    self.observe, queue_size=1, tcp_nodelay=True)

    def observe(self, message):
        self.feedback = (monotonic(), message)

    def reset(self):
        self.anchor = None
        self.endpoint = None
        if self.active:
            self.execution.cancel_goal()

    def step(self, preview):
        with preview.lock:
            now = monotonic()
            preview.expire(now)
            entry = preview.latest.get("right")
            sample = self.measured
            feedback = self.feedback
            if not entry or entry[1]["mode"] not in self.modes:
                return
            if not feedback or now - feedback[0] >= TIMEOUT or not sample or now - sample[0] >= TIMEOUT:
                self.reset()
                return
            if self.active:
                state = self.execution.get_state()
                self.active = state in (GoalStatus.PENDING, GoalStatus.ACTIVE,
                                        GoalStatus.PREEMPTING, GoalStatus.RECALLING)
                if self.active and (self.anchor is None or state != GoalStatus.ACTIVE):
                    return
            mode = entry[1]["mode"]
            field = "position" if mode == "OPEN" else "orientation"
            requested = numpy.asarray(entry[1][field])
            measured = sample[1]
            if self.anchor is None:
                velocities = feedback[1].actual.velocities
                if len(velocities) == 6 and max(map(abs, velocities)) < 0.001:
                    self.anchor = (requested.copy(), copy.deepcopy(measured))
                return
            if now - self.last_sent < 0.08:
                return
            anchor = self.anchor
        origin, tool = anchor
        if mode == "FIST":
            # Apply the hand rotation since anchoring in the base frame.
            desired = quaternion_multiply(quaternion_multiply(requested, quaternion_inverse(origin)),
                                          orientation_of(tool))
            if not self.active and rotation_angle(desired, orientation_of(measured)) < numpy.deg2rad(0.5):
                return
        else:
            destination = requested - origin + position_of(tool)
            if not self.active and numpy.linalg.norm(destination - position_of(measured)) < 0.001:
                return
        # Sample the controller's desired path ahead of time. Plan from the predicted
        # configuration, not from the earlier encoder measurement.
        handoff = rospy.Time.now() + rospy.Duration(0.08)
        predicted = self.query(handoff)
        start = self.group.get_current_state()
        joints = start.joint_state
        index = dict((name, i) for i, name in enumerate(joints.name))
        positions = list(joints.position)
        if set(predicted.name) != set(self.group.get_active_joints()):
            return
        for name, angle in zip(predicted.name, predicted.position):
            positions[index[name]] = angle
        joints.position = positions
        joints.velocity = []
        joints.effort = []
        fk = self.forward(Header(frame_id="base_footprint"), ["tool0"], start)
        if fk.error_code.val != 1 or not fk.pose_stamped:
            return
        predicted_pose = fk.pose_stamped[0].pose
        waypoint = copy.deepcopy(tool)
        if mode == "OPEN":
            here = position_of(predicted_pose)
            delta = destination - here
            distance = numpy.linalg.norm(delta)
            if distance < 0.001 and not self.active:
                return
            endpoint = here + delta * min(1.0, self.max_step_meters / max(distance, 1e-12))
            if self.active and self.endpoint is not None and numpy.linalg.norm(endpoint-self.endpoint) < 0.001:
                return
            waypoint.position.x, waypoint.position.y, waypoint.position.z = endpoint
            waypoints = [waypoint]
        else:
            initial = orientation_of(predicted_pose)
            angle = rotation_angle(initial, desired)
            if angle < numpy.deg2rad(0.5):
                with preview.lock:
                    if (self.anchor is anchor and self.active and self.endpoint is not None
                            and rotation_angle(self.endpoint, desired) >= numpy.deg2rad(0.5)):
                        self.execution.cancel_goal()
                        self.endpoint = None
                return
            travel = min(angle, numpy.deg2rad(5.0))
            endpoint = quaternion_slerp(initial, desired, travel / angle)
            if self.active and self.endpoint is not None and rotation_angle(endpoint, self.endpoint) < numpy.deg2rad(0.5):
                return
            center = position_of(tool) + quaternion_matrix(orientation_of(tool))[:3, :3].dot(self.offset)
            waypoints = []
            count = int(numpy.ceil(travel / numpy.deg2rad(1.0)))
            for step_index in range(1, count + 1):
                q = quaternion_slerp(initial, endpoint, float(step_index) / count)
                xyz = center - quaternion_matrix(q)[:3, :3].dot(self.offset)
                waypoint = copy.deepcopy(tool)
                waypoint.orientation.x, waypoint.orientation.y, waypoint.orientation.z, waypoint.orientation.w = q
                waypoint.position.x, waypoint.position.y, waypoint.position.z = xyz
                waypoints.append(waypoint)
        self.group.set_start_state(start)
        path, fraction = self.group.compute_cartesian_path(waypoints, 0.001, 0.0, True)
        if fraction < 1 or not path.joint_trajectory.points:
            return
        trajectory = self.group.retime_trajectory(start, path, 1, 1).joint_trajectory
        points = trajectory.points
        if len(points) < 2:
            return
        positions = numpy.asarray([point.positions for point in points])
        if positions.shape != (len(points), 6):
            return
        joint_changes = numpy.abs(positions - positions[0])
        if not numpy.all(joint_changes <= MAX_JOINT_CHANGE_RAD):
            return
        # A zero-time first point overwrites the outgoing velocity. A positive-time
        # first waypoint makes the controller bridge from its own live spline.
        trajectory.points = [p for p in points if p.time_from_start.to_sec() >= 0.04]
        if not trajectory.points:
            return
        trajectory.header.stamp = handoff
        with preview.lock:
            now = monotonic()
            preview.expire(now)
            if self.anchor is not anchor or rospy.is_shutdown():
                return
            if handoff - rospy.Time.now() < rospy.Duration(0.01):
                return
            latest = numpy.asarray(preview.latest["right"][1][field])
            if mode == "FIST" and rotation_angle(latest, requested) > numpy.deg2rad(5.0):
                return
            if mode == "OPEN" and numpy.linalg.norm(latest - requested) > 0.005:
                return
            self.execution.send_goal(FollowJointTrajectoryGoal(trajectory=trajectory))
            self.endpoint = endpoint
            self.active = True
            self.last_sent = now

    def run(self, preview):
        try:
            while not rospy.is_shutdown():
                try:
                    self.step(preview)
                except rospy.ServiceException as error:
                    with preview.lock:
                        self.reset()
                    rospy.logwarn_throttle(2, "Waiting for trajectory state: %s" % error)
                time.sleep(0.015)
        finally:
            with preview.lock:
                self.reset()


class Preview(object):
    def __init__(self, gripper=None, translation=None):
        self.translation = translation
        self.gripper = gripper
        self.sent_closure = None
        self.lock = threading.Lock()
        self.probes = {}
        self.clock = None
        self.latest = {}
        self.last_stamp = {}
        self.last_probe = 0

    def probe(self):
        with self.lock:
            self.last_probe += 1
            now = monotonic()
            self.probes = {key: value for key, value in self.probes.items() if now - value[1] < 0.02}
            self.probes[self.last_probe] = (time.time(), now)
            clock = self.valid_clock(now)
            return dict(probe=self.last_probe, offset=clock[0] if clock else None,
                        error=clock[1] if clock else None)

    def clock_reply(self, message):
        with self.lock:
            key, remote = json.loads(message.data)
            sample = self.probes.pop(key, None)
            if sample is None or not numpy.isfinite(remote):
                return
            wall, start = sample
            now = monotonic()
            elapsed = now - start
            if elapsed >= 0.02 or abs(time.time() - wall - elapsed) > 0.002:
                return
            offset = wall + elapsed / 2 - remote
            if self.valid_clock(now) is None:
                print("Clock: segbot minus workstation %.6f s, uncertainty %.3f ms" %
                      (offset, (elapsed / 2 + 0.001) * 1000))
            self.clock = (offset, elapsed / 2 + 0.001, now, time.time())

    def valid_clock(self, now):
        if self.clock:
            _, _, sampled, wall = self.clock
            if now - sampled < 1 and abs(time.time() - wall - (now - sampled)) < 0.002:
                return self.clock
        return None

    def expire(self, now):
        for side, (accepted, _) in list(self.latest.items()):
            if now - accepted >= TIMEOUT:
                del self.latest[side]
                if side == "right" and self.translation:
                    self.translation.reset()
                if side == "left":
                    self.sent_closure = None
                print("%s timeout %.3f ms" % (side, (now - accepted) * 1000))

    def watchdog(self):
        while not rospy.is_shutdown():
            with self.lock:
                self.expire(monotonic())
            time.sleep(0.002)

    def receive(self, message, side):
        try:
            target = json.loads(message.data)
            stamp = target["stamp"]
            if type(stamp) not in (int, long) or stamp <= 0:
                raise ValueError("invalid timestamp")
            if side == "left":
                if type(target["closure"]) not in (float, int) or target["closure"] not in (0, 1):
                    raise ValueError("invalid closure")
                description = "close gripper" if target["closure"] else "open gripper"
            else:
                position = numpy.asarray(target["position"], dtype=float)
                rotation = numpy.asarray(target["orientation"], dtype=float)
                if (target["mode"] not in ("OPEN", "FIST") or position.shape != (3,) or
                        rotation.shape != (4,) or not numpy.isfinite(position).all() or
                        not numpy.isfinite(rotation).all() or abs(numpy.linalg.norm(rotation)-1) > 1e-4):
                    raise ValueError("invalid pose")
                description = "%s grasp position %s orientation %s" % (
                    target["mode"], position.tolist(), rotation.tolist())
            with self.lock:
                now = monotonic()
                self.expire(now)
                previous = self.last_stamp.get(side, 0)
                if stamp <= previous:
                    raise ValueError("duplicate" if stamp == previous else "out of order")
                clock = self.valid_clock(now)
                if clock is None:
                    raise ValueError("clock unavailable")
                age = time.time() - (stamp / 1e9 + clock[0])
                if age < -clock[1] or age + clock[1] >= TIMEOUT:
                    raise ValueError("expired or future timestamp")
                previous_target = self.latest.get(side)
                if (side == "right" and self.translation and previous_target
                        and previous_target[1]["mode"] != target["mode"]):
                    self.translation.reset()
                self.last_stamp[side] = stamp
                self.latest[side] = (now, target)
                if side == "left" and self.gripper is not None:
                    closure = target["closure"]
                    if not self.gripper.get_num_connections():
                        self.sent_closure = None
                        rospy.logwarn_throttle(2, "Waiting for the gripper driver")
                    elif closure != self.sent_closure:
                        command = Robotiq2FGripper_robot_output(
                            rACT=1, rGTO=1, rATR=0, rPR=255 if closure else 0, rSP=20, rFR=20)
                        self.gripper.publish(command)
                        self.sent_closure = closure
                        print("Sent:", description)
                    return
                if side == "right" and self.translation and target["mode"] in self.translation.modes:
                    return
                print("PREVIEW %s %d %s" % (side, stamp, description))
        except (KeyError, TypeError, ValueError, OverflowError) as error:
            print("Discard %s: %s" % (side, error))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--grasp-offset", nargs=3, type=float, default=[0, 0, 0.15],
                        help="Grasp point in tool0 coordinates, in meters")
    parser.add_argument("--enable-gripper", action="store_true", help="Send left-hand targets to Hand-E")
    parser.add_argument("--enable-fist", action="store_true", help="Rotate about the grasp point")
    parser.add_argument("--enable-open", action="store_true", help="Execute right-hand OPEN translation")
    parser.add_argument("--open-step-mm", type=float, default=5.0,
                        help="Maximum distance per OPEN segment in millimeters (default: 5)")
    args = parser.parse_args(rospy.myargv()[1:])
    if not numpy.isfinite(args.open_step_mm) or args.open_step_mm <= 0:
        parser.error("--open-step-mm must be finite and greater than zero")
    if not numpy.isfinite(args.grasp_offset).all():
        parser.error("Invalid grasp offset")
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("ur5e_target_preview")
    group = moveit_commander.MoveGroupCommander("manipulator")
    if group.get_end_effector_link() != "tool0":
        raise RuntimeError("Expected tool0")
    gripper = None
    if args.enable_gripper:
        gripper = rospy.Publisher("/Robotiq2FGripperRobotOutput", Robotiq2FGripper_robot_output,
                                  queue_size=1, tcp_nodelay=True)
    translation = None
    modes = set()
    if args.enable_open:
        modes.add("OPEN")
    if args.enable_fist:
        modes.add("FIST")
    if modes:
        group.set_pose_reference_frame("base_footprint")
        controller = "/scaled_pos_joint_traj_controller"
        execution = actionlib.SimpleActionClient(controller + "/follow_joint_trajectory", FollowJointTrajectoryAction)
        if not execution.wait_for_server(rospy.Duration(3)):
            raise RuntimeError("MoveIt trajectory execution is unavailable")
        translation = RightHandMotion(moveit_commander.MoveGroupCommander("manipulator"), execution,
                                      args.open_step_mm, controller, modes, args.grasp_offset)
        translation.group.set_pose_reference_frame("base_footprint")
    preview = Preview(gripper, translation)
    if translation:
        def stop_translation():
            with preview.lock:
                translation.reset()
        rospy.on_shutdown(stop_translation)
        planner = threading.Thread(target=translation.run, args=(preview,))
        planner.daemon = True
        planner.start()
    publisher = rospy.Publisher(PREFIX + "current_pose", String, queue_size=1, tcp_nodelay=True)
    rospy.Subscriber(PREFIX + "clock_reply", String, preview.clock_reply, queue_size=1, tcp_nodelay=True)
    for side in ("right", "left"):
        rospy.Subscriber(PREFIX + side + "_target", String, preview.receive, callback_args=side,
                         queue_size=1, tcp_nodelay=True)
    worker = threading.Thread(target=preview.watchdog)
    worker.daemon = True
    worker.start()
    print("Enabled right-hand modes:", sorted(modes), "grasp offset:", args.grasp_offset)
    while not rospy.is_shutdown():
        read_at = time.time()
        measured = group.get_current_pose()
        if measured.header.frame_id != "base_footprint":
            raise RuntimeError("Expected base_footprint")
        q = measured.pose.orientation
        orientation = [q.x, q.y, q.z, q.w]
        p = measured.pose.position
        position = [p.x, p.y, p.z] + quaternion_matrix(orientation)[:3, :3].dot(args.grasp_offset)
        feedback = preview.probe()
        feedback.update(read_at=read_at, position=position.tolist(), orientation=orientation)
        publisher.publish(json.dumps(feedback, allow_nan=False))
        if translation:
            translation.measured = (monotonic(), measured.pose)
        time.sleep(0.025)


if __name__ == "__main__":
    main()
