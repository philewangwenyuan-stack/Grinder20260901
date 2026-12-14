"""Offline coverage and feedback tests for the production action table."""

import copy
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from grinder_scheduler.pillar_grinding import (
    DiscFeedback, GrindingExecution, GrindingSettings, ProgressSample, plan_grinding,
)
from grinder_scheduler.models import TaskConfigModel


SETTINGS = GrindingSettings(mode="active", offset_x=0.0, offset_y=0.0, ramp_s=0.8)
SPEED_LIMIT = 0.20
PROCESS = (1200, 0.20, 0, "map-revision")
SCOPE = ("floor", 1)


def pillar_fixture(near_edge=0.0, angle=0.0):
    """Adapt the 5 cm occupancy and isolated-column geometry of MST27's spacing test."""
    grid = np.zeros((220, 220), dtype=np.uint8)
    grid[0, :] = 1
    grid[94:107, 94:107] = 1
    info = dict(resolution=0.05, origin_x=-5.0, origin_y=-5.0)
    xy = [
        (-3.0, -1.08), (3.0, -1.08), (3.0, -1.78), (1.8, -1.78),
        (.9, -1.18 - near_edge), (-.9, -1.18 - near_edge), (-1.8, -1.78), (-3.0, -1.78),
        (-3.0, 1.08), (3.0, 1.08), (3.0, 1.78), (1.8, 1.78),
        (.9, 1.18 + near_edge), (-.9, 1.18 + near_edge), (-1.8, 1.78), (-3.0, 1.78),
    ]
    theta = math.radians(angle)
    c, s = math.cos(theta), math.sin(theta)
    points = [dict(x=x * c - y * s, y=x * s + y * c, path_type="floor__lap_1") for x, y in xy]
    return points, grid, info


def make_plan(points=None, settings=SETTINGS, **kwargs):
    fixture_points, grid, info = pillar_fixture()
    kwargs.setdefault("work_axis_deg_by_region", {"floor": 0.0})
    return plan_grinding(points if points is not None else fixture_points, grid, info,
                         settings, 0.70, 1.5, SPEED_LIMIT, **kwargs)


def pillar_array_fixture():
    """Six rows of seven columns, with full serpentine lanes around them."""
    resolution = .05
    grid = np.zeros((480, 580), dtype=np.uint8)
    info = dict(resolution=resolution, width=grid.shape[1], height=grid.shape[0],
                origin_x=0.0, origin_y=0.0, frame_id="map")

    def point(col, row):
        return dict(x=col * resolution, y=row * resolution)

    for i, row in enumerate(range(68, 419, 70)):
        for j, col in enumerate(range(79, 500, 70)):
            half = (5, 7, 5, 8, 5, 8, 5)[j]
            if i % 3 == 1:
                half = 7
            elif i % 3 == 2:
                half += 1
            grid[row-half:row+half+1, col-half:col+half+1] = 1
    region = dict(region_id="floor", enabled=True,
                  points=[point(12, 12), point(568, 12), point(568, 453), point(12, 453)])
    config = TaskConfigModel(
        task_id="pillar-array", work_regions=[region], global_direction="x", planning_angle_deg=0.0,
        start_pose=point(54, 20), end_pose=point(525, 440), current_pose=point(54, 20),
        vehicle_width=0.5, vehicle_length=0.5, default_path_spacing=0.7, overlap_ratio=0.0,
        turn_radius=0.1, inflation_radius=0.6, aligned_obstacle_inflation=0.7,
        aligned_obstacle_max_extent=3.0, endpoint_margin=2.0)
    return grid, info, config


def sample_path(points, s):
    for a, b in zip(points, points[1:]):
        dx, dy = b["x"] - a["x"], b["y"] - a["y"]
        length = math.hypot(dx, dy)
        if s <= length + 1e-8 and length > 0:
            return (a["x"] + dx * s / length, a["y"] + dy * s / length, math.degrees(math.atan2(dy, dx)))
        s -= length
    raise ValueError("Out of path")


class PillarPlanTest(unittest.TestCase):
    def test_drawing_foundation_uses_unpadded_size_limit_and_produces_repeats(self):
        from grinder_scheduler.drawing_obstacles import planning_foundations

        grid = np.zeros((240, 240), dtype=np.uint8)
        info = {"resolution": .05, "origin_x": -6.0, "origin_y": -6.0}
        points = [
            dict(x=x, y=y, path_type="floor__lap_1")
            for x, y in [(-5.0, -2.95), (5.0, -2.95), (5.0, -3.05), (-5.0, -3.05)]
        ]
        foundation = dict(source="drawing", enabled=True, inflation_m=.30,
                          points=[dict(x=x, y=y) for x, y in
                                  [(-1.905, -1.905), (1.905, -1.905),
                                   (1.905, 1.905), (-1.905, 1.905)]])

        def plan(limit, region):
            return plan_grinding(points, grid, info, SETTINGS, .70, limit, SPEED_LIMIT,
                                 work_axis_deg_by_region={"floor": 0.0},
                                 drawing_foundations=planning_foundations([region]))

        table = plan(4.0, foundation)
        self.assertEqual(1, len(table.pillars))
        self.assertAlmostEqual(4.41, table.pillars[0][2] - table.pillars[0][0])
        self.assertGreater(table.low_m, 0)
        self.assertEqual("ready", table.reason)
        self.assertEqual("no_isolated_pillar", plan(3.0, foundation).reason)
        self.assertEqual(0, plan(3.0, foundation).candidate_m)
        self.assertEqual(0, plan(4.0, dict(foundation, drawing_action=1)).candidate_m)
        self.assertFalse(np.any(grid))

    def test_ab_boundaries_on_the_slopes_and_path_unchanged(self):
        points, _, _ = pillar_fixture()
        original = copy.deepcopy(points)
        table = make_plan(points)
        self.assertEqual(points, original)
        self.assertEqual(len(table.pillars), 1)  # The map-edge wall is excluded.
        self.assertEqual(len(table.repeats), 2)
        self.assertAlmostEqual(table.candidate_m, 2 * (1.80 + 2 * math.hypot(.30, .20)))
        self.assertAlmostEqual(table.low_m, table.candidate_m)
        for row in table.repeats:
            self.assertEqual((row.region, row.lap), SCOPE)
            normal = table.normal[row.requires[0]]
            self.assertLess(normal.end_s, row.start_s)
            self.assertEqual((row.low_start_s, row.restore_s), (row.start_s, row.end_s))
            x_a, y_a, heading_a = sample_path(points, row.start_s)
            x_b, y_b, heading_b = sample_path(points, row.end_s)
            self.assertAlmostEqual(x_a, 1.20)
            self.assertAlmostEqual(x_b, -1.20)
            self.assertAlmostEqual(abs(y_a), 1.38)
            self.assertAlmostEqual(abs(y_b), 1.38)
            self.assertGreater(abs(math.remainder(heading_a, 180.0)), 10.0)
            self.assertGreater(abs(math.remainder(heading_b, 180.0)), 10.0)

    def test_30_cm_threshold_in_rotated_work_regions(self):
        for angle in (0.0, 37.0, 129.0):
            with self.subTest(angle=angle):
                outside, _, _ = pillar_fixture(near_edge=.2001, angle=angle)
                boundary, _, _ = pillar_fixture(near_edge=.20, angle=angle)
                axes = {"floor": angle}
                self.assertEqual(make_plan(outside, work_axis_deg_by_region=axes).low_m, 0)
                self.assertAlmostEqual(make_plan(boundary, work_axis_deg_by_region=axes).low_m, 3.6)

    def test_diagonal_crossing_without_a_parallel_run_never_reduces(self):
        xy = [(-2, -1.08), (2, -1.08), (2, -1.78), (-2, -.83)]
        points = [dict(x=x, y=y, path_type="floor") for x, y in xy]
        self.assertEqual(make_plan(points).low_m, 0)

    def test_native_snake_around_pillar_rows(self):
        from test_planner_preprocessing import adapter, mst

        if mst._mst27_cpp is None:
            self.skipTest("native MST27 extension unavailable")
        grid, info, config = pillar_array_fixture()
        planner = adapter()
        path = planner.plan(config.task_id, grid, info, config)
        self.assertEqual(planner._last_runtime_backend, "cpp")
        self.assertEqual(path.work_axis_deg_by_region, {"floor": 0.0})
        before = copy.deepcopy(path.points)
        plan = plan_grinding(path.points, grid, info, SETTINGS, .70, 3., SPEED_LIMIT,
                             work_axis_deg_by_region=path.work_axis_deg_by_region)
        self.assertEqual(path.points, before)
        self.assertEqual(len(plan.pillars), 42)
        self.assertGreater(plan.low_m, 50)
        self.assertAlmostEqual(plan.low_m, plan.candidate_m)
        for row in plan.repeats:
            self.assertEqual((row.low_start_s, row.restore_s), (row.start_s, row.end_s))
            self.assertTrue(all(plan.normal[i].end_s < row.start_s for i in row.requires))

    def test_body_frame_offsets_and_scope(self):
        offsets = GrindingSettings(mode="active", offset_x=0.0, offset_y=.12, ramp_s=.8)
        one_side, _, _ = pillar_fixture()
        self.assertEqual(make_plan(one_side[:8], settings=offsets).low_m, 0)
        points, _, _ = pillar_fixture()
        for i in list(range(2, 8)) + list(range(10, 16)):
            points[i]["path_type"] = "floor__lap_2"
        self.assertFalse(make_plan(points).repeats)

    def test_matching_is_limited_to_the_predecessors_along_track_extent(self):
        xy = [(-1, -1.08), (1, -1.08), (2, -1.58), (2, -1.18), (-2, -1.18)]
        points = [dict(x=x, y=y, path_type="floor") for x, y in xy]
        plan = make_plan(points)
        self.assertEqual(len(plan.repeats), 1)
        row = plan.repeats[0]
        self.assertEqual(len(row.requires), 1)
        self.assertAlmostEqual(sample_path(points, row.start_s)[0], .92)
        self.assertAlmostEqual(sample_path(points, row.end_s)[0], -.92)

    def test_each_lap_requires_its_own_normal_intervals(self):
        route, _, _ = pillar_fixture()
        points = [dict(p, path_type="floor__lap_{}".format(lap)) for lap in range(1, 5) for p in route]
        table = make_plan(points)
        self.assertEqual([row.lap for row in table.repeats], [1, 1, 2, 2, 3, 3, 4, 4])
        for row in table.repeats:
            self.assertTrue(all(table.normal[index].lap == row.lap for index in row.requires))

    def test_synthetic_entry_and_recovery_timeout_do_not_shift_ab(self):
        def point(x, y):
            return dict(x=x, y=y, path_type="floor")
        points = [point(-1.10, -1.08), point(1.10, -1.08), point(-1.10, -1.08)]
        self.assertGreater(make_plan(points).candidate_m, 0)
        self.assertEqual(make_plan(points, skip_first_edge=True).candidate_m, 0)
        slow = GrindingSettings(mode="active", offset_x=0.0, offset_y=0.0, ramp_s=20.0)
        self.assertEqual(make_plan(points, slow).repeats, make_plan(points).repeats)
        defaults = GrindingSettings.from_params({})
        self.assertEqual((defaults.mode, defaults.width, defaults.max_track_gap_m, defaults.low_rpm),
                         ("off", .90, .30, 100))


class RuntimeHarness:
    def __init__(self, table=None):
        self.points = pillar_fixture()[0]
        self.plan = table if table is not None else make_plan(self.points)
        self.engine = GrindingExecution(SETTINGS)
        self.engine.begin(self.plan)
        self.t = 100.0
        self.rpm = self.target = PROCESS[0]
        self.actions = []

    def tick(self, s, feedback=True, pose=True, profile=PROCESS, scope=SCOPE, rpms=None, low_rpm=None):
        self.t += .20
        heading = sample_path(self.points, s)[2]
        sample = ProgressSample(s, self.t - .02, heading, .002) if pose else None
        speed = DiscFeedback(self.t - .04, self.rpm if rpms is None else rpms, self.target) if feedback else None
        action = self.engine.step(self.t, self.t, sample, speed, profile, scope, low_rpm=low_rpm)
        if action.rpm is not None:
            self.target = self.rpm = action.rpm
        if action.rpm is not None or action.pause:
            self.actions.append((s, action))
        return action

    def drive(self, start, end, **kwargs):
        for s in np.linspace(start, end, int(math.ceil((end - start) / .035)) + 1):
            if self.tick(s, **kwargs).pause:
                break

    def first_pass(self):
        self.row = self.plan.repeats[0]
        source = self.plan.normal[self.row.requires[0]]
        self.drive(source.start_s - .07, source.end_s + .06)

    def request_restore(self):
        intermediate = self.row.low_start_s + .05
        self.drive(self.row.start_s - .06, intermediate)
        self.drive(intermediate, self.row.restore_s + .025, rpms=100)


class PillarRuntimeTest(unittest.TestCase):
    def test_runtime_low_rpm_is_latched_until_the_current_pass_restores(self):
        run = RuntimeHarness()
        run.first_pass()
        run.drive(run.row.start_s - .07, run.row.start_s - .015)
        self.assertEqual(run.tick(run.row.start_s, low_rpm=145).rpm, 145)
        run.drive(run.row.start_s, run.row.end_s - .015, low_rpm=170)
        self.assertEqual([145], [action.rpm for _, action in run.actions])
        self.assertEqual(run.tick(run.row.end_s, low_rpm=170).rpm, PROCESS[0])

    def test_direct_change_on_ab_and_measured_confirmation_after_b(self):
        run = RuntimeHarness()
        run.first_pass()
        self.assertTrue(set(run.row.requires).issubset(run.engine.completed))
        run.drive(run.row.start_s - .07, run.row.start_s - .015)
        self.assertFalse(run.actions)
        self.assertEqual(run.tick(run.row.start_s).rpm, 100)
        # Slow measured deceleration must not cause a premature return at A+1 s.
        run.drive(run.row.start_s, run.row.end_s - .015, rpms=300)
        self.assertEqual(len(run.actions), 1)
        self.assertEqual(run.tick(run.row.end_s, rpms=100).rpm, PROCESS[0])
        self.assertTrue(run.engine.recovery_needed)
        run.tick(run.row.end_s + .02)
        self.assertEqual([(s, act.rpm) for s, act in run.actions],
                         [(run.row.start_s, 100), (run.row.end_s, PROCESS[0])])
        self.assertFalse(run.engine.recovery_needed)

    def test_mid_task_jump_or_invalid_pose_never_credit(self):
        for case in ("midpoint", "jump", "pose", "feedback", "stopped"):
            with self.subTest(case=case):
                run = RuntimeHarness()
                row = run.plan.repeats[0]
                source = run.plan.normal[row.requires[0]]
                if case == "midpoint":
                    run.drive(source.start_s + .10, source.end_s + .06)
                elif case == "jump":
                    run.tick(source.start_s - .03)
                    run.tick(source.end_s + .03)
                else:
                    run.drive(source.start_s - .07, source.end_s + .06, pose=case != "pose",
                              feedback=case != "feedback", rpms=0 if case == "stopped" else None)
                run.drive(row.start_s - .06, row.end_s)
                self.assertFalse(run.engine.completed)
                self.assertFalse(run.actions)

    def test_timeout_and_restart_confirmation(self):
        run = RuntimeHarness()
        run.first_pass()
        run.request_restore()
        self.assertEqual([a.rpm for _, a in run.actions], [100, 1200])
        self.assertFalse(run.tick(run.row.end_s + .03, rpms=100).pause)
        for _ in range(12):
            if run.tick(run.row.end_s + .03, rpms=100).pause:
                break
        self.assertTrue(run.actions[-1][1].pause)
        self.assertGreater(run.actions[-1][0], run.row.end_s)
        run.engine.suspend()
        run.engine.hold(run.t, run.t)
        self.assertFalse(run.engine.check_hold(run.t + .1, DiscFeedback(run.t - .02, 1200, 1200),
                                               1200).release_motion)
        self.assertTrue(run.engine.check_hold(run.t + .2, DiscFeedback(run.t + .12, 1200, 1200),
                                              1200).release_motion)

    def test_stale_feedback_restores_and_tracking_jump_still_pauses_while_low(self):
        run = RuntimeHarness()
        run.first_pass()
        run.drive(run.row.start_s - .06, run.row.low_start_s + .05)
        self.assertEqual(run.actions[-1][1].rpm, 100)
        self.assertEqual(run.tick(run.row.low_start_s + .055, feedback=False).rpm, 1200)
        self.assertFalse(run.tick(run.row.low_start_s + .06).pause)
        another = RuntimeHarness()
        another.first_pass()
        another.drive(another.row.start_s - .06, another.row.start_s + .05)
        self.assertTrue(another.tick(another.row.end_s + .12).pause)

    def test_pause_checkpoint_new_plan_lap_and_process(self):
        run = RuntimeHarness()
        run.first_pass()
        saved = run.engine.checkpoint()
        run.engine.suspend()
        run.engine.begin(run.plan, saved)
        self.assertTrue(run.engine.completed)
        run.drive(run.row.start_s - .06, run.row.end_s)
        self.assertEqual([a.rpm for _, a in run.actions], [100, 1200])
        for case in ("plan", "profile", "lap"):
            with self.subTest(case=case):
                run.engine.begin(make_plan() if case == "plan" else run.plan, saved)
                run.actions.clear()
                run.drive(run.row.start_s - .06, run.row.end_s,
                          profile=(1200, .20, 1, "map-revision") if case == "profile" else PROCESS,
                          scope=("floor", 2) if case == "lap" else SCOPE)
                self.assertFalse(run.engine.completed)
                self.assertFalse(run.actions)

    def test_never_infers_post_feedback_from_the_command(self):
        run = RuntimeHarness()
        run.first_pass()
        run.request_restore()
        self.assertEqual(run.actions[-1][1].rpm, PROCESS[0])
        for _ in range(12):
            if run.tick(run.row.end_s + .04, feedback=False).pause:
                break
        self.assertTrue(run.actions[-1][1].pause)

    def test_fresh_rotation_confirms_pass_despite_odom_lag_and_rpm_difference(self):
        run = RuntimeHarness()
        row = run.plan.normal[run.plan.repeats[0].requires[0]]
        for s in np.linspace(row.start_s - .07, row.end_s + .02, 63):
            run.t += .2
            sample = ProgressSample(s, run.t - .12, row.heading_deg, .001)
            feedback = DiscFeedback(run.t - .02, 1100, 1200)
            run.engine.step(run.t, run.t, sample, feedback, PROCESS, SCOPE)
        self.assertTrue(run.engine.completed)
        run.drive(run.plan.repeats[0].start_s - .06, run.plan.repeats[0].end_s)
        self.assertEqual([action.rpm for _, action in run.actions], [100, 1200])


if __name__ == "__main__":
    unittest.main()
