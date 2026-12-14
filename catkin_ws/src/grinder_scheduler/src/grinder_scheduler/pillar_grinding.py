"""Conservative, plan-scoped disc RPM scheduling around isolated obstacles."""

from bisect import bisect_right
from dataclasses import asdict, dataclass
from functools import cached_property
import math
from typing import Optional, Tuple


_EPS = 1e-8  # Coordinate round-off only, never a geometric matching tolerance.
_WORK_AXIS_TOLERANCE = math.sin(math.radians(1e-3))
_TICK_S = 0.2
FEEDBACK_AGE_S = 1.0
POSE_AGE_S = 0.5


@dataclass(frozen=True)
class GrindingSettings:
    mode: str = "off"
    width: float = 0.90
    offset_x: Optional[float] = None
    offset_y: Optional[float] = None
    low_rpm: int = 100
    ramp_s: float = 0.0
    tracking_m: float = 0.025
    heading_deg: float = 5.0
    rpm_tolerance: int = 40
    max_track_gap_m: float = 0.30

    @classmethod
    def from_params(cls, params):
        mode = params.get("mode", "off")
        values = cls(
            mode="off" if mode is False else str(mode).strip().lower(),
            width=float(params.get("effective_width_m", 0.90)),
            offset_x=params.get("disc_center_x_m"),
            offset_y=params.get("disc_center_y_m"),
            low_rpm=int(params.get("low_rpm", 100)),
            ramp_s=float(params.get("restore_seconds", 0.0)),
            tracking_m=float(params.get("tracking_tolerance_m", 0.025)),
            heading_deg=float(params.get("heading_tolerance_deg", 5.0)),
            rpm_tolerance=int(params.get("rpm_tolerance", 40)),
            max_track_gap_m=float(params.get("max_track_gap_m", 0.30)),
        )
        for value in (values.width, values.ramp_s, values.tracking_m, values.heading_deg,
                      values.offset_x, values.offset_y, values.max_track_gap_m):
            if value is not None and (isinstance(value, bool) or not isinstance(value, (int, float))
                                      or not math.isfinite(value)):
                raise ValueError("Invalid pillar grinding calibration")
        if (values.mode not in ("off", "observe", "active") or values.width < 0
                or values.ramp_s < 0 or not 0 < values.tracking_m <= 0.05
                or not 0 < values.heading_deg <= 15 or not 0 <= values.low_rpm <= 32767
                or not 0 <= values.rpm_tolerance <= 100 or not 0 <= values.max_track_gap_m <= 0.30):
            raise ValueError("Invalid pillar grinding settings")
        return values

    @property
    def geometry_ready(self):
        return self.width > self.max_track_gap_m and self.offset_x is not None and self.offset_y is not None

    @property
    def control_ready(self):
        return self.geometry_ready and self.low_rpm > self.rpm_tolerance and self.ramp_s > 0


@dataclass(frozen=True)
class WorkInterval:
    start_s: float
    end_s: float
    region: str
    lap: int
    heading_deg: float


@dataclass(frozen=True)
class RepeatInterval:
    start_s: float
    end_s: float
    region: str
    lap: int
    requires: Tuple[int, ...]
    low_start_s: Optional[float]
    restore_s: Optional[float]


@dataclass(frozen=True)
class GrindingPlan:
    normal: Tuple[WorkInterval, ...]
    repeats: Tuple[RepeatInterval, ...]
    pillars: Tuple[tuple, ...]
    speed_limit: float
    reason: str = "ready"

    @cached_property
    def candidate_m(self):
        return sum(row.end_s - row.start_s for row in self.repeats)

    @cached_property
    def low_m(self):
        return sum(row.restore_s - row.low_start_s for row in self.repeats
                   if row.low_start_s is not None)

    def to_dict(self):
        result = asdict(self)
        result.update(candidate_m=self.candidate_m, low_m=self.low_m)
        return result


def isolated_pillars(grid, info, max_extent):
    """Use MST27's 8-connected obstacle and map-edge classification."""
    import numpy as np
    from scipy import ndimage

    resolution = float(info["resolution"])
    ox, oy = float(info["origin_x"]), float(info["origin_y"])
    limit = max(1, round(max_extent / resolution))
    labels, _ = ndimage.label(np.asarray(grid) != 0, structure=np.ones((3, 3), dtype=bool))
    height, width = labels.shape
    return tuple(
        (ox + cols.start * resolution, oy + rows.start * resolution,
         ox + cols.stop * resolution, oy + rows.stop * resolution)
        for rows, cols in ndimage.find_objects(labels)
        if rows.start > 0 and rows.stop < height and cols.start > 0 and cols.stop < width
        and max(rows.stop - rows.start, cols.stop - cols.start) <= limit
    )


def _clip(origin, unit, length, box):
    lo, hi = 0.0, length
    for value, direction, near, far in zip(origin, unit, box[:2], box[2:]):
        if abs(direction) <= _EPS:
            if not near - _EPS <= value <= far + _EPS:
                return None
            continue
        bounds = sorted(((near - value) / direction, (far - value) / direction))
        lo, hi = max(lo, bounds[0]), min(hi, bounds[1])
    return (lo, hi) if hi - lo > _EPS else None


def _pillar_frame(pillars, angle, pad):
    ax, ay = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    boxes = []
    for x0, y0, x1, y1 in pillars:
        x, y = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        hw, hh = (x1 - x0) / 2.0, (y1 - y0) / 2.0
        t, n = x * ax + y * ay, -x * ay + y * ax
        dt = abs(ax) * hw + abs(ay) * hh + pad
        dn = abs(ay) * hw + abs(ax) * hh + pad
        boxes.append((t - dt, n - dn, t + dt, n + dn))
    return ax, ay, boxes


def _coverage(origin, unit, lo, hi, sources, max_gap):
    """Clip a later path edge to the strip beside an earlier straight work interval."""
    witnessed = []
    for index, _, near, far, cross, slope in sources:
        t, n = origin
        along, across = unit
        relative_origin = (t, n - cross - (t - near) * slope)
        relative_unit = (along, across - along * slope)
        clipped = _clip(relative_origin, relative_unit, hi, (near, -max_gap, far, max_gap))
        if clipped and clipped[1] - max(lo, clipped[0]) > _EPS:
            witnessed.append((max(lo, clipped[0]), clipped[1], (index,)))
    merged = []
    for start, stop, prerequisites in sorted(witnessed, key=lambda interval: (interval[0], -interval[1])):
        if not merged or start > merged[-1][1] + _EPS:
            merged.append((start, stop, prerequisites))
        elif stop > merged[-1][1] + _EPS:
            first, _, dependencies = merged[-1]
            merged[-1] = first, stop, tuple(sorted(set(dependencies + prerequisites)))
    return merged


def work_scope(point):
    tag = str(point.get("path_type", ""))
    region, marker, lap = tag.rpartition("__lap_")
    if marker and region and lap.isdecimal():
        return region, int(lap)
    if tag and tag.lower() not in ("connection", "start_pose", "end_pose"):
        return tag, 1
    return None


def _drawing_pillar_bounds(foundations, max_extent):
    for foundation in foundations:
        points = [(float(point["x"]), float(point["y"])) for point in foundation["points"]]
        if len(points) < 3 or not all(math.isfinite(v) for point in points for v in point):
            continue
        xs, ys = zip(*points)
        x0, y0, x1, y1 = min(xs), min(ys), max(xs), max(ys)
        # Size is measured on the drawing itself; allowance only widens the search area.
        if not 0 < max(x1 - x0, y1 - y0) <= max_extent:
            continue
        margin = (max(0.0, float(foundation.get("inflation_m", 0.0)))
                  + max(0.0, float(foundation.get("geometry_error_m", 0.0))))
        yield x0 - margin, y0 - margin, x1 + margin, y1 + margin


def plan_grinding(points, grid, map_info, settings, inflation_m, max_extent, speed_limit,
                  skip_first_edge=False, *, work_axis_deg_by_region, drawing_foundations=()):
    """Find where a later pass approaches and follows an earlier work line around a pillar."""
    pillars = isolated_pillars(grid, map_info, max_extent)
    pillars += tuple(_drawing_pillar_bounds(drawing_foundations, max_extent))
    if not pillars or not settings.geometry_ready:
        return GrindingPlan((), (), pillars, speed_limit,
                            "no_isolated_pillar" if not pillars else "missing_disc_geometry")
    has_window = has_prior = has_match = False
    pad = inflation_m + settings.width / 2.0 + float(map_info["resolution"])
    frames = {}
    normal, portions = [], []
    sources = {}
    arc = 0.0
    comparisons = 0
    pass_id, previous_pass = 0, None
    # Favor normal grinding if the planning workload reaches this bound.
    for edge, (a, b) in enumerate(zip(points, points[1:])):
        start_s = arc
        dx, dy = float(b["x"]) - float(a["x"]), float(b["y"]) - float(a["y"])
        length = math.hypot(dx, dy)
        arc += length
        scope = work_scope(a)
        if length <= _EPS:
            continue
        if not scope or scope != work_scope(b) or (edge == 0 and skip_first_edge):
            previous_pass = None
            continue
        ux, uy = dx / length, dy / length
        center = (float(a["x"]) + ux * settings.offset_x - uy * settings.offset_y,
                  float(a["y"]) + uy * settings.offset_x + ux * settings.offset_y)
        region, lap = scope
        heading = math.degrees(math.atan2(uy, ux))
        work_axis = work_axis_deg_by_region.get(region)
        if work_axis is None:
            previous_pass = None
            continue
        if work_axis not in frames:
            frames[work_axis] = _pillar_frame(pillars, work_axis, pad)
        ax, ay, boxes = frames[work_axis]
        along, across = ux * ax + uy * ay, -ux * ay + uy * ax
        if abs(along) <= _EPS:
            previous_pass = None
            continue
        pass_key = (scope, along > 0)
        if pass_key != previous_pass:
            pass_id += 1
            previous_pass = pass_key
        work_straight = abs(across) < _WORK_AXIS_TOLERANCE
        frame_center = (center[0] * ax + center[1] * ay, -center[0] * ay + center[1] * ax)
        windows = []
        comparisons += len(boxes)
        if comparisons > 500000:
            return GrindingPlan((), (), pillars, speed_limit, "comparison_limit")
        for pillar, box in enumerate(boxes):
            clipped = _clip(frame_center, (along, across), length, box)
            if clipped:
                windows.append((*clipped, {pillar}))
        merged_windows = []
        for lo, hi, hits in sorted(windows, key=lambda window: window[:2]):
            if merged_windows and lo <= merged_windows[-1][1] + _EPS:
                first, last, prior = merged_windows[-1]
                merged_windows[-1] = first, max(last, hi), prior | hits
            else:
                merged_windows.append((lo, hi, hits))
        for lo, hi, hits in merged_windows:
            has_window = True
            keys = [(region, lap, pillar) for pillar in sorted(hits)]
            comparisons += sum(len(sources.get(key, ())) for key in keys)
            if comparisons > 500000:
                return GrindingPlan((), (), pillars, speed_limit, "comparison_limit")
            prior_work = {source[0]: source for key in keys for source in sources.get(key, ())
                          if source[1] != pass_id}
            matched = _coverage(frame_center, (along, across), lo, hi, prior_work.values(),
                                settings.max_track_gap_m)
            has_prior = has_prior or bool(prior_work)
            has_match = has_match or bool(matched)
            cursor = lo
            for first, last, dependencies in matched + [(hi, hi, ())]:
                if work_straight and first - cursor > _EPS:
                    # Prove the donor pass away from its corner braking/turning margins.
                    reserve = max(0.08, 2.0 * settings.tracking_m)
                    source_start, source_end = max(cursor, reserve), min(first, length - reserve)
                    if source_end - source_start > _EPS:
                        t, n = frame_center
                        start_t, end_t = t + along * source_start, t + along * source_end
                        near, far = sorted((start_t, end_t))
                        slope = across / along
                        source = (len(normal), pass_id, near, far, n + (near - t) * slope, slope)
                        normal.append(WorkInterval(start_s + source_start, start_s + source_end, region, lap, heading))
                        for key in keys:
                            sources.setdefault(key, []).append(source)
                cursor = last
                if not dependencies:
                    break
                first_s, last_s = start_s + first, start_s + last
                if portions and portions[-1][0] == pass_id and first_s <= portions[-1][2] + _EPS:
                    _, first_s, _, _, prior_ids, prior_straight = portions.pop()
                    dependencies = tuple(sorted(set(prior_ids + dependencies)))
                    work_portion_straight = prior_straight or work_straight
                else:
                    work_portion_straight = work_straight
                portions.append((pass_id, first_s, last_s, scope, dependencies, work_portion_straight))
    # A diagonal crossing can extend a matched work line at A/B, but cannot
    # create a reduction on its own.
    repeats = [
        RepeatInterval(first, last, region, lap, dependencies,
                       first if settings.control_ready else None, last if settings.control_ready else None)
        for _, first, last, (region, lap), dependencies, straight in portions if straight
    ]
    reason = "ready"
    if not has_window:
        reason = "no_work_edge_in_pillar_window"
    elif not has_prior:
        reason = "no_prior_straight_in_scope"
    elif not has_match:
        reason = "no_overlap_within_gap"
    elif not repeats:
        reason = "crossing_without_work_line"
    elif settings.ramp_s <= 0:
        reason = "missing_restore_seconds"
    elif settings.low_rpm <= settings.rpm_tolerance:
        reason = "low_rpm_within_tolerance"
    return GrindingPlan(tuple(normal), tuple(repeats), pillars, speed_limit, reason)


@dataclass(frozen=True)
class ProgressSample:
    s: float
    stamp: float
    heading_deg: float
    distance: float


@dataclass(frozen=True)
class DiscFeedback:
    stamp: float
    rpm: float
    target: int
    status_stamp: Optional[float] = None


@dataclass(frozen=True)
class GrindingAction:
    rpm: Optional[int] = None
    pause: bool = False
    release_motion: bool = False


class GrindingExecution:
    """Look up planned actions and prove normal traversal using timestamped feedback."""

    def __init__(self, settings):
        self.settings = settings
        self.plan = None
        self.profile = None
        self.scope = None
        self.recovery_needed = False
        self.hold_started = None
        self.reason = "waiting_for_plan"
        self.begin(None)

    def begin(self, plan, checkpoint=None):
        self.suspend()
        self.plan = plan
        self.profile = self.scope = None
        self.completed = set()
        if checkpoint and checkpoint[0] is plan:
            _, self.profile, self.scope, completed = checkpoint
            self.completed.update(completed)
        self.normal_ends = tuple(row.end_s for row in plan.normal) if plan else ()
        self.repeat_starts = tuple(row.start_s for row in plan.repeats) if plan else ()
        self.required = {index for row in plan.repeats for index in row.requires} if plan else set()
        self.attempted = set()
        self.reason = "normal" if plan else "waiting_for_plan"

    def checkpoint(self):
        return self.plan, self.profile, self.scope, frozenset(self.completed)

    def suspend(self):
        self.hold_started = None
        self.row = None
        self.restore_started = None
        self.restore_clock = None
        self.low_started = None
        self.commanded_low_rpm = None
        self._break_trace()

    def _break_trace(self):
        self.previous = None
        self.partial = None

    def hold(self, now, clock):
        self.hold_started = (now, clock)
        self.reason = "restart_waiting_for_rpm"

    def _speed_matches(self, feedback, rpm):
        return (feedback is not None and rpm > self.settings.rpm_tolerance
                and feedback.target == rpm and abs(feedback.rpm - rpm) <= self.settings.rpm_tolerance)

    def _confirmed_after(self, feedback, rpm, command_stamp):
        return (self._speed_matches(feedback, rpm) and feedback.stamp > command_stamp
                and (feedback.status_stamp is None or feedback.status_stamp > command_stamp))

    def check_hold(self, now, feedback, rpm):
        stamp, clock = self.hold_started
        if self._confirmed_after(feedback, rpm, stamp):
            self.hold_started = None
            self.recovery_needed = False
            self.reason = "normal"
            return GrindingAction(release_motion=True)
        if clock + self.settings.ramp_s + FEEDBACK_AGE_S + _TICK_S < now:
            self.reason = "restart_rpm_timeout"
            return GrindingAction(pause=True)
        return GrindingAction()

    def _on_course(self, sample, row):
        return abs(math.remainder(sample.heading_deg - row.heading_deg, 360)) <= self.settings.heading_deg

    def _record_passage(self, previous, sample):
        index = bisect_right(self.normal_ends, previous.s)
        for i in range(index, len(self.plan.normal)):
            row = self.plan.normal[i]
            if row.start_s > sample.s:
                break
            if i not in self.required or i in self.completed:
                continue
            if not self._on_course(previous, row) or not self._on_course(sample, row):
                self.partial = None
                continue
            if previous.s <= row.start_s:
                self.partial = i
            if self.partial == i and sample.s >= row.end_s:
                self.completed.add(i)
                self.partial = None

    def _credit(self, now, previous, sample, feedback):
        # Odometry and RPM are sampled independently. Fresh measured rotation
        # is sufficient while the robot traverses the planned work interval.
        if (feedback is None or not math.isfinite(feedback.rpm) or feedback.rpm <= 0
                or not 0 <= now - feedback.stamp <= FEEDBACK_AGE_S):
            self._break_trace()
            return False
        if previous is not None:
            self._record_passage(previous, sample)
        self.previous = sample
        return True

    def _continue_repeat(self, now, clock, previous, sample, feedback, rpm):
        if self.restore_started is not None:
            # Feedback must be independent of the command and sampled after B.
            if self._confirmed_after(feedback, rpm, self.restore_started):
                self.row = None
                self.recovery_needed = False
                self._break_trace()
                self.reason = "normal_rpm_confirmed"
            elif clock - self.restore_clock > self.settings.ramp_s + FEEDBACK_AGE_S + _TICK_S:
                self.reason = "restore_rpm_timeout"
                return GrindingAction(pause=True)
            return GrindingAction()
        if sample is None or previous is None or sample.s < self.row.start_s - _EPS:
            self.reason = "tracking_lost_at_reduced_rpm"
            return GrindingAction(pause=True)
        # A slow physical response to a valid low command does not move B.
        target_unconfirmed = (self.settings.mode == "active" and feedback is not None
                              and feedback.target != self.commanded_low_rpm
                              and clock - self.low_started > FEEDBACK_AGE_S)
        if sample.s >= self.row.restore_s - _EPS or feedback is None or target_unconfirmed:
            self.restore_started, self.restore_clock = now, clock
            self.reason = "restoring_normal_rpm"
            return GrindingAction(rpm=rpm)
        return GrindingAction()

    def step(self, now, clock, sample, feedback, profile, scope, *, low_rpm=None):
        rpm = profile[0]
        if self.profile != profile or (scope and self.scope != scope):
            if self.row is not None:
                self.reason = "process_changed_at_reduced_rpm"
                return GrindingAction(pause=True)
            self.completed.clear()
            self._break_trace()
            self.profile = profile
            self.scope = scope or self.scope
        if not self.plan or not self.plan.repeats:
            return GrindingAction()

        previous = self.previous
        if sample is not None and sample.distance > self.settings.tracking_m:
            sample = None
        if sample is not None and previous is not None:
            dt = sample.stamp - previous.stamp
            ds = sample.s - previous.s
            # Small odometry jitter in an active repeat can only advance the
            # recovery trigger. It must never extend time at reduced speed.
            if self.row is not None and -0.005 <= ds < 0 and 0 < dt <= POSE_AGE_S:
                sample = ProgressSample(previous.s, sample.stamp, sample.heading_deg, sample.distance)
                ds = 0.0
            if dt < 0 or dt > POSE_AGE_S or ds < -_EPS or ds > self.plan.speed_limit * dt + self.settings.tracking_m:
                self._break_trace()
                previous = None
            if dt == 0:
                sample = previous
        if self.row is not None:
            self.previous = sample
            return self._continue_repeat(now, clock, previous, sample, feedback, rpm)
        if sample is None:
            self._break_trace()
            self.reason = "position_unavailable"
            return GrindingAction()

        disc_rotating = self._credit(now, previous, sample, feedback)
        self.reason = "normal" if disc_rotating else "rpm_feedback_unavailable"
        i = bisect_right(self.repeat_starts, sample.s) - 1
        if i < 0:
            return GrindingAction()
        row = self.plan.repeats[i]
        if sample.s >= row.end_s - _EPS or (row.region, row.lap) != scope:
            return GrindingAction()
        if low_rpm is None:
            low_rpm = self.settings.low_rpm
        if row.low_start_s is None or rpm - low_rpm <= 2 * self.settings.rpm_tolerance:
            self.reason = "repeat_not_eligible_for_rpm"
        elif not all(index in self.completed for index in row.requires):
            self.reason = "prior_work_unconfirmed"
        elif (disc_rotating and i not in self.attempted and previous is not None
              and previous.s < row.low_start_s <= sample.s):
            self.attempted.add(i)
            self._break_trace()
            self.previous = sample
            self.row = row
            self.recovery_needed = True
            self.restore_started = self.restore_clock = None
            self.low_started = clock
            self.commanded_low_rpm = low_rpm
            self.reason = "reduced_rpm"
            return GrindingAction(rpm=low_rpm)
        return GrindingAction()
