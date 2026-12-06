"""Accept hand targets from the workstation. Python 2 and 3.

A target is accepted only if it is well formed, newer than the last one for that side,
and less than 200 ms old by segbot's wall clock. Each side expires 200 ms after its
last target.
"""
from __future__ import division, print_function

import json
import numbers
import threading
import time

import numpy

try:
    from time import monotonic
except ImportError:  # Python 2
    from monotonic import monotonic

TIMEOUT = 0.200  # seconds
# Both computers keep wall time with NTP (docs/real_robot.md). A stamp at most this far in the
# future is residual sync error; anything later means the clocks are not synchronized.
CLOCK_TOLERANCE = 0.005  # seconds


def parse_target(side, data):
    """Return a checked target dictionary or raise ValueError."""
    target = json.loads(data)
    stamp = target["stamp"]
    if not isinstance(stamp, numbers.Integral) or isinstance(stamp, bool) or stamp <= 0:
        raise ValueError("invalid timestamp")
    if side == "left":
        if type(target["closure"]) not in (float, int) or target["closure"] not in (0, 1):
            raise ValueError("invalid closure")
        return target
    translation = numpy.asarray(target["translation"], dtype=float)
    rotation = numpy.asarray(target["rotation"], dtype=float)
    if (target["mode"] not in ("OPEN", "FIST") or translation.shape != (3,)
            or rotation.shape != (4,) or not numpy.isfinite(translation).all()
            or not numpy.isfinite(rotation).all()
            or abs(numpy.linalg.norm(rotation) - 1) > 1e-4):
        raise ValueError("invalid motion")
    return target


def describe(side, target):
    if side == "left":
        return "close gripper" if target["closure"] else "open gripper"
    return "%s translation %s rotation %s" % (
        target["mode"], target["translation"], target["rotation"])


class TargetInbox(object):
    """Hold the latest accepted target per side ("right", "left").

    Callbacks run while holding self.lock:
        on_accept(side, target)   a new target was accepted
        on_right_stop()           the right target expired or changed mode
        on_left_timeout()         the left target expired
    """

    def __init__(self, on_accept, on_right_stop, on_left_timeout):
        self.on_accept = on_accept
        self.on_right_stop = on_right_stop
        self.on_left_timeout = on_left_timeout
        self.lock = threading.Lock()
        self.latest = {}  # side -> (accepted at, target)
        self.last_stamp = {}

    def expire(self, now):
        """Drop targets older than TIMEOUT. The caller holds self.lock."""
        for side, (accepted, _) in list(self.latest.items()):
            if now - accepted >= TIMEOUT:
                del self.latest[side]
                if side == "right":
                    self.on_right_stop()
                else:
                    self.on_left_timeout()
                print("%s timeout %.3f ms" % (side, (now - accepted) * 1000))

    def watchdog(self, is_shutdown):
        while not is_shutdown():
            with self.lock:
                self.expire(monotonic())
            time.sleep(0.002)

    def receive(self, message, side):
        """ROS callback for right_target and left_target."""
        try:
            target = parse_target(side, message.data)
            with self.lock:
                now = monotonic()
                self.expire(now)
                previous = self.last_stamp.get(side, 0)
                if target["stamp"] <= previous:
                    raise ValueError("duplicate" if target["stamp"] == previous
                                     else "out of order")
                age = time.time() - target["stamp"] / 1e9
                if not -CLOCK_TOLERANCE <= age < TIMEOUT:
                    raise ValueError("timestamp %.0f ms old: network delay, or clocks not "
                                     "synchronized" % (age * 1000))
                last = self.latest.get(side)
                if side == "right" and last and last[1]["mode"] != target["mode"]:
                    self.on_right_stop()
                self.last_stamp[side] = target["stamp"]
                self.latest[side] = (now, target)
                self.on_accept(side, target)
        except (KeyError, TypeError, ValueError, OverflowError) as error:
            print("Discard %s: %s" % (side, error))
