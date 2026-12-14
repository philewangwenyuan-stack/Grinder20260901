import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as Record
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from grinder_scheduler.navigation_watch import NavigationWatch, map_identity, matches_grid


class NavigationWatchTest(unittest.TestCase):
    def test_old_terminal_results_and_cancel(self):
        watch = NavigationWatch(8, {})
        first = watch.sent()
        current = watch.sent()
        status = Record(status=4, goal_id=Record(id=first), text="no valid control")
        watch.result(Record(status=status))
        self.assertEqual("", watch.decision(False))
        status.goal_id.id = current
        watch.result(Record(status=status))
        self.assertIn(status.text, watch.decision(True))
        self.assertEqual(current, watch.cancel())
        watch.result(Record(status=status))
        self.assertEqual("", watch.decision(False))

    @patch("grinder_scheduler.navigation_watch.time.monotonic")
    def test_stall_budget_turn_and_progress(self, clock):
        clock.return_value = 0
        watch = NavigationWatch(8, {})
        watch.sent()
        for second in (8, 16):
            clock.return_value = second
            self.assertEqual("", watch.decision(True))
            self.assertEqual("retry", watch.decision(False))
            watch.sent(retry=True)
        clock.return_value = 24
        self.assertEqual("navigation_retries_exhausted", watch.decision(False))
        watch.progress()
        self.assertEqual("", watch.decision(False))
        clock.return_value = 50
        self.assertEqual("navigation_stalled", watch.decision(True))

    @patch("grinder_scheduler.navigation_watch.time.monotonic")
    def test_slow_turn_and_oscillation(self, clock):
        clock.return_value = 0
        watch = NavigationWatch(8, {})
        watch.sent()
        for second, angle in ((1, 178), (12, -170), (26, -160), (42, -170)):
            clock.return_value = second
            self.assertEqual("", watch.decision(True, angle))
        clock.return_value = 52
        self.assertEqual("navigation_stalled", watch.decision(True, -160))

    def test_map_identity_and_loaded_occupancy(self):
        info = dict(width=3, height=1, resolution=.05, origin_x=-1., origin_y=0.)
        grid = [-1, 0, 100]
        key = map_identity("map", "rev", info, grid)
        for other in (("map", "changed", info, grid), ("map", "rev", info, [-1, 0, 0])):
            self.assertNotEqual(key, map_identity(*other))
        origin = Record(position=Record(x=-1., y=0.), orientation=Record(w=1.))
        message = Record(info=Record(**info, origin=origin), data=tuple(grid))
        self.assertTrue(matches_grid(message, info, grid))
        self.assertFalse(matches_grid(message, info, [0, 0, 100]))
        origin.position.x = 0.
        self.assertFalse(matches_grid(message, info, grid))
