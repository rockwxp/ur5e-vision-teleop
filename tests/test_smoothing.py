"""Check palm smoothing without a camera."""

import numpy

from vision_teleop.smoothing import PalmFilter

FRAME_NS = 33_000_000


def test_still_hand_jitter_is_reduced():
    random = numpy.random.default_rng(0)
    palm = PalmFilter()
    raw = [numpy.array([0.0, 0.0, 0.5]) + random.normal(0, 0.003, 3) for _ in range(90)]
    smoothed = [palm.update(sample, index * FRAME_NS) for index, sample in enumerate(raw)]
    assert numpy.std(numpy.array(smoothed[30:]), axis=0).max() < 0.4 * 0.003


def test_moving_hand_follows_with_small_lag():
    palm = PalmFilter()
    speed = 0.3  # m/s
    for index in range(60):
        position = palm.update([speed * index * FRAME_NS / 1e9, 0.0, 0.5], index * FRAME_NS)
    assert speed * 59 * FRAME_NS / 1e9 - position[0] < 0.02


def test_depth_jump_is_dropped_then_accepted_if_it_persists():
    palm = PalmFilter(max_rejected=2)
    palm.update([0.0, 0.0, 0.5], 0)
    assert palm.update([0.0, 0.0, 1.4], FRAME_NS) is None
    assert palm.update([0.0, 0.0, 0.5], 2 * FRAME_NS) is not None
    for index in range(3, 5):
        assert palm.update([0.0, 0.0, 1.4], index * FRAME_NS) is None
    assert numpy.allclose(palm.update([0.0, 0.0, 1.4], 5 * FRAME_NS), [0.0, 0.0, 1.4])


def test_old_timestamp_is_ignored():
    palm = PalmFilter()
    palm.update([0.0, 0.0, 0.5], FRAME_NS)
    assert palm.update([0.0, 0.0, 0.5], FRAME_NS) is None
