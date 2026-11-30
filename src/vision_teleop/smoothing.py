"""Smooth the palm position before it becomes a robot target."""

import math

import numpy


def _alpha(cutoff_hz, dt):
    tau = 1.0 / (2.0 * math.pi * cutoff_hz)
    return 1.0 / (1.0 + tau / dt)


class PalmFilter:
    """One Euro filter with a jump guard for a 3D camera position in meters.

    A still hand gets a low cutoff, which removes depth and landmark jitter. A moving
    hand raises the cutoff, which keeps lag small. A single-frame jump larger than
    max_jump_meters is usually a depth sample from the background, so it is dropped.
    """

    def __init__(self, min_cutoff_hz=1.5, beta=10.0, derivative_cutoff_hz=1.0,
                 max_jump_meters=0.08, max_rejected=3):
        self.min_cutoff_hz = min_cutoff_hz
        self.beta = beta
        self.derivative_cutoff_hz = derivative_cutoff_hz
        self.max_jump_meters = max_jump_meters
        self.max_rejected = max_rejected
        self.reset()

    def reset(self):
        self.value = None
        self.velocity = numpy.zeros(3)
        self.time_ns = None
        self.rejected = 0

    def update(self, position, time_ns):
        """Return the filtered position, or None for a rejected sample."""
        position = numpy.asarray(position, dtype=float)
        if self.value is None or self.time_ns is None or time_ns <= self.time_ns:
            if self.value is not None and time_ns <= self.time_ns:
                return None
            self.value = position.copy()
            self.velocity = numpy.zeros(3)
            self.time_ns = time_ns
            return self.value.copy()
        if numpy.linalg.norm(position - self.value) > self.max_jump_meters:
            self.rejected += 1
            if self.rejected > self.max_rejected:
                # The hand really moved. Restart from the new position.
                self.reset()
                return self.update(position, time_ns)
            return None
        self.rejected = 0
        dt = (time_ns - self.time_ns) / 1e9
        raw_velocity = (position - self.value) / dt
        self.velocity += _alpha(self.derivative_cutoff_hz, dt) * (raw_velocity - self.velocity)
        cutoff = self.min_cutoff_hz + self.beta * float(numpy.linalg.norm(self.velocity))
        self.value = self.value + _alpha(cutoff, dt) * (position - self.value)
        self.time_ns = time_ns
        return self.value.copy()
