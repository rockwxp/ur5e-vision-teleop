"""Accept hand targets from the workstation. Python 2 and 3.

A target is accepted only if it is well formed, newer than the last one for that side,
and less than 200 ms old. Clocks differ between computers, so segbot measures the
offset with a round trip (ClockSync). Each side expires 200 ms after its last target.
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
MAX_ROUND_TRIP = 0.020  # s; slower clock replies are not used
DRIFT = 500e-6  # s/s; the offset uncertainty grows this fast without a new round trip
HOLD = 20.0  # s; an offset stays usable this long without a new round trip
STEP = 0.002  # s; a larger change of wall minus monotonic time is a wall clock step


def clocks():
    """Return (monotonic time, wall time), read back to back."""
    return monotonic(), time.time()


class Stats(object):
    """Count clock replies: ok, slow (over 20 ms), missing (unknown probe), jump (wall clock)."""

    def __init__(self):
        self.counts = dict(ok=0, slow=0, missing=0, jump=0)
        self.round_trips = []

    def add(self, kind, elapsed):
        self.counts[kind] += 1
        if elapsed is not None and len(self.round_trips) < 10000:
            self.round_trips.append(elapsed)

    def __str__(self):
        trips = sorted(self.round_trips) or [float("nan")]
        return ("ok %(ok)d, slow %(slow)d, missing %(missing)d, jump %(jump)d" % self.counts
                + ", round trip median %.1f ms, max %.1f ms"
                % (1000 * trips[len(trips) // 2], 1000 * trips[-1]))


class ClockSync(object):
    """Estimate segbot wall time minus workstation wall time from round trips.

    segbot sends a probe number with its pose. The workstation replies with its wall time.
    Only round trips under 20 ms are used. The two clocks drift apart slowly, so an
    estimate stays usable for HOLD seconds and its uncertainty grows by DRIFT per second.
    A new round trip replaces it when the new one is more precise, or when the two
    disagree (the workstation clock was adjusted). A step of segbot's own wall clock
    invalidates it at once.
    """

    def __init__(self):
        self.probes = {}
        self.last_probe = 0
        # (offset, uncertainty, monotonic time, wall minus monotonic time)
        self.estimate = None
        self.lost = False
        # Reply counts since the last good round trip, and for the --debug-clock window.
        self.since_good = Stats()
        self.window = Stats()

    def count(self, kind, elapsed=None):
        for stats in (self.since_good, self.window):
            stats.add(kind, elapsed)

    def probe(self):
        self.last_probe += 1
        now, wall = clocks()
        self.probes = dict((key, value) for key, value in self.probes.items()
                           if now - value[1] < 1.0)
        self.probes[self.last_probe] = (wall, now)
        return self.last_probe

    def reply(self, probe, remote_wall):
        sample = self.probes.pop(probe, None)
        if sample is None or not numpy.isfinite(remote_wall):
            self.count("missing")
            return
        wall, start = sample
        now, wall_now = clocks()
        elapsed = now - start
        if elapsed >= MAX_ROUND_TRIP:
            self.count("slow", elapsed)
            return
        if abs((wall_now - now) - (wall - start)) > STEP:
            self.count("jump", elapsed)
            return
        self.count("ok", elapsed)
        self.since_good = Stats()
        offset = wall + elapsed / 2 - remote_wall
        uncertainty = elapsed / 2 + 0.001
        current = self.valid()
        if current is None:
            print("Clock: segbot minus workstation %.6f s, uncertainty %.3f ms"
                  % (offset, uncertainty * 1000))
        elif abs(offset - current[0]) > uncertainty + current[1]:
            print("Clock moved by %.3f ms" % ((offset - current[0]) * 1000))
        elif uncertainty >= current[1]:
            return  # The current estimate is still the more precise one.
        self.estimate = (offset, uncertainty, now, wall_now - now)
        self.lost = False

    def valid(self):
        """Return (offset, uncertainty) or None."""
        if self.estimate:
            offset, uncertainty, sampled, wall_minus_monotonic = self.estimate
            now, wall = clocks()
            age = now - sampled
            step = wall - now - wall_minus_monotonic
            if age < HOLD and abs(step) <= STEP:
                return offset, uncertainty + DRIFT * age
            if not self.lost:
                self.lost = True
                if abs(step) > STEP:
                    print("Clock lost: segbot wall clock stepped by %.1f ms" % (step * 1000))
                else:
                    print("Clock lost: no round trip under %d ms for %.1f s. Replies since: %s"
                          % (MAX_ROUND_TRIP * 1000, age, self.since_good))
        return None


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
    position = numpy.asarray(target["position"], dtype=float)
    rotation = numpy.asarray(target["orientation"], dtype=float)
    if (target["mode"] not in ("OPEN", "FIST") or position.shape != (3,)
            or rotation.shape != (4,) or not numpy.isfinite(position).all()
            or not numpy.isfinite(rotation).all()
            or abs(numpy.linalg.norm(rotation) - 1) > 1e-4):
        raise ValueError("invalid pose")
    return target


def describe(side, target):
    if side == "left":
        return "close gripper" if target["closure"] else "open gripper"
    return "%s grasp position %s orientation %s" % (
        target["mode"], target["position"], target["orientation"])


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
        self.clock = ClockSync()
        self.latest = {}  # side -> (accepted at, target)
        self.last_stamp = {}

    def probe(self):
        """Return clock fields for the next pose message."""
        with self.lock:
            probe = self.clock.probe()
            estimate = self.clock.valid()
            return dict(probe=probe, offset=estimate[0] if estimate else None,
                        error=estimate[1] if estimate else None)

    def clock_report(self):
        """Return and restart the clock statistics window."""
        with self.lock:
            report, self.clock.window = str(self.clock.window), Stats()
            return report

    def clock_reply(self, message):
        with self.lock:
            probe, remote_wall = json.loads(message.data)
            self.clock.reply(probe, remote_wall)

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
                estimate = self.clock.valid()
                if estimate is None:
                    raise ValueError("clock unavailable")
                offset, uncertainty = estimate
                age = time.time() - (target["stamp"] / 1e9 + offset)
                if age < -uncertainty or age + uncertainty >= TIMEOUT:
                    raise ValueError("expired or future timestamp")
                last = self.latest.get(side)
                if side == "right" and last and last[1]["mode"] != target["mode"]:
                    self.on_right_stop()
                self.last_stamp[side] = target["stamp"]
                self.latest[side] = (now, target)
                self.on_accept(side, target)
        except (KeyError, TypeError, ValueError, OverflowError) as error:
            print("Discard %s: %s" % (side, error))
