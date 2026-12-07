"""Unit tests for utils/stream_tracker.py (no cflib needed): python3 -m unittest tests/test_stream_tracker.py"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from utils.stream_tracker import (StreamTracker, TRACK, HOLD_NO_CMD, HOLD_NO_POSE, LAND_NO_POSE)  # noqa: E402

DT = 1.0 / 30.0


def dist(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


class TestStreamTracker(unittest.TestCase):
    def test_starts_from_real_pose(self):
        tr = StreamTracker()
        tr.start((0.88, 0.40, 0.65))
        self.assertEqual(tuple(tr.ref), (0.88, 0.40, 0.65))

    def test_no_dash_toward_far_target(self):
        """20/11 case: the twin is 2.8 m away. The reference must move at <= vmax and stay on the leash."""
        tr = StreamTracker(vmax_xy=0.40, leash=0.30)
        real = [0.88, 0.40, 0.70]
        tr.start(real)
        prev = list(tr.ref)
        for k in range(90):  # 3 s, command pointing far away at 5 m/s
            sp, st = tr.step(k * DT, DT, real, True, 0.1, (-5.0, -0.2, 0.0), True)
            self.assertEqual(st, TRACK)
            self.assertLessEqual(math.hypot(sp[0] - prev[0], sp[1] - prev[1]), 0.40 * DT + 1e-9)
            self.assertLessEqual(dist(sp, real), 0.30 + 1e-9)
            prev = list(sp)

    def test_leash_follows_real_drone(self):
        tr = StreamTracker(leash=0.30)
        tr.start((0.0, 0.0, 1.0))
        real = (1.0, 0.0, 1.0)  # drone pushed 1 m away (e.g. wind): reference must come back to <= 0.3 m
        sp, _ = tr.step(0.0, DT, real, True, 0.1, (0.0, 0.0, 0.0), True)
        self.assertAlmostEqual(dist(sp, real), 0.30, places=6)

    def test_hold_when_no_command(self):
        tr = StreamTracker()
        tr.start((0.5, 0.5, 1.0))
        for k in range(30):
            sp, st = tr.step(k * DT, DT, (0.5, 0.5, 1.0), True, 0.1, (0.4, 0.0, 0.0), False)
            self.assertEqual(st, HOLD_NO_CMD)
            self.assertEqual(sp, (0.5, 0.5, 1.0))

    def test_lost_pose_holds_then_lands(self):
        tr = StreamTracker(lost_land_after_s=1.5)
        tr.start((0.5, 0.5, 1.0))
        sp, st = tr.step(0.0, DT, (0.5, 0.5, 1.0), False, 0.0, (0.4, 0.0, 0.0), True)
        self.assertEqual(st, HOLD_NO_POSE)
        self.assertEqual(sp, (0.5, 0.5, 1.0))
        _, st = tr.step(1.0, DT, (0.5, 0.5, 1.0), False, 0.0, (0.4, 0.0, 0.0), True)
        self.assertEqual(st, HOLD_NO_POSE)
        _, st = tr.step(1.6, DT, (0.5, 0.5, 1.0), False, 0.0, (0.4, 0.0, 0.0), True)
        self.assertEqual(st, LAND_NO_POSE)
        _, st = tr.step(1.7, DT, (0.5, 0.5, 1.0), True, 0.05, (0.0, 0.0, 0.0), True)
        self.assertEqual(st, TRACK)  # pose back: tracking resumes, lost timer resets

    def test_stale_pose_counts_as_lost(self):
        tr = StreamTracker(pose_timeout_s=0.35)
        tr.start((0.0, 0.0, 1.0))
        _, st = tr.step(0.0, DT, (0.0, 0.0, 1.0), True, 0.5, (0.3, 0.0, 0.0), True)
        self.assertEqual(st, HOLD_NO_POSE)

    def test_big_dt_is_clamped(self):
        tr = StreamTracker(vmax_xy=0.40, leash=5.0)
        tr.start((0.0, 0.0, 1.0))
        tr.v_filt = (0.40, 0.0, 0.0)
        sp, _ = tr.step(0.0, 3.0, (0.0, 0.0, 1.0), True, 0.1, (0.40, 0.0, 0.0), True)
        self.assertLessEqual(sp[0], 0.40 * 0.2 + 1e-9)

    def test_cage_box(self):
        tr = StreamTracker(leash=10.0)
        tr.start((1.70, 0.0, 1.30))
        for k in range(120):
            sp, _ = tr.step(k * DT, DT, (1.70, 0.0, 1.30), True, 0.1, (0.4, 0.0, 0.3), True)
        self.assertLessEqual(sp[0], 1.75)
        self.assertLessEqual(sp[2], 1.35)

    def test_keep_out_blocks_straight_line_through_heavy_quad(self):
        """Command straight through the tripod: the reference must never enter the cylinder."""
        tr = StreamTracker(vmax_xy=0.40, leash=0.30)
        tr.set_keep_out((0.0, 0.0), 0.60)
        real = [1.2, 0.05, 1.0]
        tr.start(real)
        for k in range(300):
            sp, _ = tr.step(k * DT, DT, real, True, 0.1, (-0.40, 0.0, 0.0), True)
            self.assertGreaterEqual(math.hypot(sp[0], sp[1]), 0.60 - 1e-9)
            real = list(sp)  # ideal tracking
        self.assertLess(real[1], 0.0 + 0.7)  # it slid around the wall instead of crossing

    def test_keep_out_pushes_out_when_inside(self):
        tr = StreamTracker(leash=0.30)
        tr.set_keep_out((0.0, 0.0), 0.60)
        tr.start((0.20, 0.0, 1.0))  # drone already inside (blown in)
        sp, _ = tr.step(0.0, DT, (0.20, 0.0, 1.0), True, 0.1, (0.0, 0.0, 0.0), True)
        self.assertAlmostEqual(math.hypot(sp[0], sp[1]), 0.60, places=6)
        self.assertGreater(sp[0], 0.0)  # pushed out on its own side

    def test_keep_out_disabled_with_zero_radius(self):
        tr = StreamTracker(leash=0.30)
        tr.set_keep_out((0.0, 0.0), 0.0)
        tr.start((0.20, 0.0, 1.0))
        sp, _ = tr.step(0.0, DT, (0.20, 0.0, 1.0), True, 0.1, (0.0, 0.0, 0.0), True)
        self.assertAlmostEqual(sp[0], 0.20, places=6)

    def test_land_in_place_descends_slowly(self):
        tr = StreamTracker()
        tr.start((0.5, -0.5, 1.0))
        real = [0.5, -0.5, 1.0]
        z_prev = 1.0
        for k in range(300):
            sp, phase = tr.land_step(DT, real, True, pad_xy=None)
            self.assertEqual(phase, "DESCEND")
            self.assertLessEqual(z_prev - sp[2], 0.15 * DT + 1e-9)
            self.assertAlmostEqual(sp[0], 0.5)
            z_prev = sp[2]
            real = list(sp)
        self.assertLessEqual(sp[2], 0.0 + 1e-9)


if __name__ == '__main__':
    unittest.main()
