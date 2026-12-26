"""Bounded segment retries and map checks, independent of ROS timers."""
import hashlib
import threading
import time
import uuid

import numpy as np


def execution_grid(planner, grid, info, config, extra=(), *, snapshot=False):
    """Task-local occupancy. Never modify the persistent map or export to its bundle."""
    source = np.asarray(grid)
    mask = (source != 0).astype(np.uint8)
    if not snapshot and getattr(config, "erase_regions", None):
        planner._apply_erase_regions_to_grid_map(mask, info, config.erase_regions)
    obstacles = list(getattr(config, "obstacle_regions", ()) or ()) + list(extra)
    if obstacles:
        planner._apply_obstacle_regions_to_grid_map(mask, info, obstacles)
    mask[source < 0] = 1
    crop = getattr(config, "crop_region", None)
    if crop:
        planner._apply_crop_region_to_grid_map(mask, info, crop)
    if snapshot:
        mask[[0, -1], :] = 1
        mask[:, [0, -1]] = 1
    return mask.astype(np.int16)*100


def map_identity(map_id, revision, info, grid):
    geometry = [info[key] for key in ("width", "height", "resolution", "origin_x", "origin_y")]
    return dict(map_id=map_id, revision=revision, geometry=geometry,
                grid_sha256=hashlib.sha256(np.asarray(grid, dtype=np.int16).tobytes()).hexdigest())


def matches_grid(message, info, grid):
    meta = message.info
    origin = meta.origin.position
    if (meta.width != info["width"] or meta.height != info["height"]
            or abs(meta.resolution - info["resolution"]) > 1e-6
            or abs(origin.x - info["origin_x"]) > 1e-5 or abs(origin.y - info["origin_y"]) > 1e-5
            or abs(meta.origin.orientation.w) < 0.999999):
        return False
    data = np.asarray(grid).reshape(-1)
    expected = np.where(data >= 100, 100, np.where(data == 0, 0, -1))
    actual = (np.frombuffer(message.data, dtype=np.int8) if isinstance(message.data, bytes)
              else np.asarray(message.data))
    return np.array_equal(actual, expected)


class NavigationWatch:
    def __init__(self, refresh, params):
        self.refresh = refresh
        self.enabled = bool(params.get("enabled", True))
        self.limit = max(0, int(params.get("max_retries", 2)))
        self.deadline = max(1., float(params.get("max_stall_duration_sec", 25.)))
        self.interval = max(0.1, float(params.get("retry_interval_sec", 2.)))
        self.lock = threading.Lock()
        self.goal = ""
        self.failure = ""
        self.progress()

    def progress(self):
        self.started = self.last_send = time.monotonic()
        self.retries = 0
        self.turn_start = None
        self.turn_progress = 0.0

    def sent(self, retry=False):
        with self.lock:
            if not retry:
                self.progress()
            else:
                self.retries += 1
            self.last_send = time.monotonic()
            self.goal = uuid.uuid4().hex
            self.failure = ""
            return self.goal

    def cancel(self):
        with self.lock:
            previous = self.goal
            self.goal = self.failure = ""
            return previous

    def result(self, message):
        status = message.status
        with self.lock:
            if self.goal and status.goal_id.id == self.goal and status.status in (2, 4, 5, 8, 9):
                self.failure = "move_base status={} {}".format(status.status, status.text[:200])

    def decision(self, turning, heading=None):
        with self.lock:
            if not self.goal or not self.enabled:
                return ""
            now = time.monotonic()
            if self.failure:
                return self.failure
            # Measure net rotation so oscillation cannot keep a stalled goal alive.
            if turning and heading is not None:
                if self.turn_start is None:
                    self.turn_start = heading
                angle = abs((heading - self.turn_start + 180.0) % 360.0 - 180.0)
                if angle >= self.turn_progress + 5.0:
                    self.turn_progress = angle
                    self.started = self.last_send = now
            if now - self.started >= self.deadline:
                return "navigation_stalled"
            if turning or self.refresh <= 0 or now - self.last_send < max(self.refresh, self.interval):
                return ""
            return "retry" if self.retries < self.limit else "navigation_retries_exhausted"
