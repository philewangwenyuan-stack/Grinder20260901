"""Analytic and protocol regressions for the board's raster union."""
import math
from pathlib import Path
import sys
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "src"))
sys.path.insert(0, str(PACKAGE.parents[2] / "third_party/sl_linka/sdk/python"))
from grinder_scheduler.disc_coverage import DiscCoverage
from sl_link.message_gen import sl_link_pb2 as pb


class CoverageTest(unittest.TestCase):
    def setUp(self):
        self.clock = 10.
        self.cover = self.make()

    def make(self, front=.45, limit=8192):
        return DiscCoverage(dict(started_at_ms=1234), [(front, .4), (front, -.4), (-.6, 0)], limit)

    def point(self, x, y, heading=0., age=0.):
        self.clock += .5
        self.cover.sample(dict(x=x, y=y, heading_deg=heading, odom_available=True,
                               odom_timestamp_ns=int(self.clock*1e9),
                               odom_received_monotonic=self.clock-age), self.clock)
        return self.cover.snapshot()[0]

    def test_round_caps_negative_coordinates_tile_crossings_and_retraces(self):
        for i in range(-8, 9):
            area = self.point(i/2, -.02)
        self.assertAlmostEqual(area, math.pi*.45**2 + 8*.9, delta=.003)
        for i in range(8, -9, -1):
            self.assertEqual(area, self.point(i/2, -.02))
        self.cover.interrupt()
        self.assertEqual(area, self.point(-4, -.02))
        self.assertEqual(2, self.cover.snapshot()[1])
        self.assertEqual(area, self.cover.finish())
        self.assertEqual(area, self.point(0, 3))
        self.assertEqual(0., self.make().snapshot()[0])

    def test_partial_overlap_and_diagonal(self):
        for i in range(9):
            a = self.point(i*.3, i*.4)
        self.assertAlmostEqual(math.pi*.45**2 + .9*4, a, delta=.01)
        self.cover.interrupt()
        for i in range(9):
            b = self.point(i*.3+.24, i*.4-.18)
        self.assertGreater(b, a+1.1)
        self.assertLess(b, a+1.6)

    def test_heading_rotates_offset_and_stationary_pose_is_idempotent(self):
        self.cover = self.make(.75)
        initial = self.point(0, 0)
        self.assertEqual(initial, self.point(0, 0))
        self.assertGreater(self.point(0, 0, 90), initial+.18)

    def test_pause_stale_pose_and_jump_never_connect(self):
        a = self.point(0, 0)
        self.cover.interrupt()
        self.assertAlmostEqual(2*a, self.point(3, 0))
        self.assertFalse(self.cover.snapshot()[3])
        self.assertAlmostEqual(2*a, self.point(6, 0, age=2.))
        self.assertEqual(0, self.cover.snapshot()[1])
        self.assertAlmostEqual(3*a, self.point(9, 0))
        self.assertAlmostEqual(4*a, self.point(25, 0))
        self.assertAlmostEqual(4*a, self.point(float("nan"), 0))
        self.assertTrue(self.cover.snapshot()[3])

    def test_tile_budget_and_optional_zero(self):
        self.cover = self.make(limit=1)
        a = self.point(1, 1)
        self.cover.interrupt()
        self.assertEqual(a, self.point(4, 1))
        self.assertTrue(self.cover.snapshot()[3])
        old = pb.TaskStatusReport()
        self.assertFalse(old.HasField("covered_area_m2"))
        (old.covered_area_m2, old.coverage_segment, old.coverage_started_at_ms,
         old.coverage_partial) = self.make().snapshot()
        report = pb.TaskStatusReport.FromString(old.SerializeToString())
        self.assertTrue(report.HasField("covered_area_m2"))
        self.assertEqual(0, report.covered_area_m2)
        self.assertEqual(1234, report.coverage_started_at_ms)
