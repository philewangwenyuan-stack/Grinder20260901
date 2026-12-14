"""One execution's swept disc union in map metres, independent of the tablet."""
import math
import threading

import numpy as np


# Match grindingDiscLocalCenter and the round stroke in TaskTrajectoryDrawing.
_RADIUS = 0.45
_SCALE = 100
_TILE = 256
_POPCOUNT = np.array([bin(i).count("1") for i in range(256)], dtype=np.uint8)


class DiscCoverage:
    def __init__(self, record, footprint, max_tiles=8192):
        self.record = record
        self.offset = (max(x for x, _ in footprint) - _RADIUS,
                       (min(y for _, y in footprint) + max(y for _, y in footprint)) / 2)
        self._lock = threading.Lock()
        self._tiles = {}
        self._max_tiles = max_tiles  # 8 KiB per packed tile, 64 MiB in total.
        self._cells = self._segment = 0
        self._last = None
        self._closed = False
        self.record.update(coverage_partial=False, executed_area_m2=0.0)

    def snapshot(self):
        with self._lock:
            return (self.record["executed_area_m2"], self._segment if self._last else 0,
                    self.record["started_at_ms"], self.record["coverage_partial"])

    def interrupt(self, partial=False):
        with self._lock:
            self._last = None
            if partial and not self._closed:
                self.record["coverage_partial"] = True

    def finish(self):
        with self._lock:
            self._closed = True
            self._last = None
            self._tiles.clear()
            return self.record["executed_area_m2"]

    def sample(self, pose, now):
        with self._lock:
            if self._closed:
                return
            stamp = pose.get("odom_timestamp_ns", 0)
            received = pose.get("odom_received_monotonic", 0.)
            x, y, heading = (pose.get(key) for key in ("x", "y", "heading_deg"))
            if (not pose.get("odom_available") or not stamp or not 0 <= now - received <= 1.
                    or not all(v is not None and math.isfinite(v) for v in (x, y, heading, stamp))
                    or max(abs(x), abs(y)) > 1e6):
                self._last = None
                self.record["coverage_partial"] = True
                return
            a = math.radians(heading)
            dx, dy = self.offset
            center = (x + dx * math.cos(a) - dy * math.sin(a),
                      y + dx * math.sin(a) + dy * math.cos(a))
            start = center
            if self._last:
                old, old_stamp, old_time = self._last
                dt = (stamp - old_stamp) * 1e-9
                if dt == 0 and center == old and now - old_time <= 1.:
                    return
                # Never paint a bridge across a pose reset or telemetry outage.
                if (0 < dt <= 1. and 0 <= now - old_time <= 1.
                        and math.dist(center, old) <= min(1., .1 + 1.5 * dt)):
                    start = old
                    if start == center:
                        self._last = center, stamp, now
                        return
                else:
                    self._last = None
                    self.record["coverage_partial"] = True
            if self._last is None:
                self._segment += 1
            self._paint(start, center)
            self._last = center, stamp, now
            self.record["executed_area_m2"] = self._cells / (_SCALE * _SCALE)

    def _paint(self, start, end):
        # A cell belongs to the capsule iff its centre lies within one radius
        # of the closest point on the finite segment (round joins and caps).
        ax, ay = start
        bx, by = end
        dx, dy = bx - ax, by - ay
        x0 = math.floor((min(ax, bx) - _RADIUS) * _SCALE) // 8 * 8
        x1 = math.ceil((max(ax, bx) + _RADIUS) * _SCALE / 8) * 8
        y0 = math.floor((min(ay, by) - _RADIUS) * _SCALE)
        y1 = math.ceil((max(ay, by) + _RADIUS) * _SCALE)
        x = (np.arange(x0, x1) + .5) / _SCALE - ax
        y = (np.arange(y0, y1)[:, None] + .5) / _SCALE - ay
        length2 = dx * dx + dy * dy
        t = np.clip((x * dx + y * dy) / length2, 0., 1.) if length2 else 0.
        bits = np.packbits((x - t * dx)**2 + (y - t * dy)**2 <= _RADIUS**2, axis=1)
        for ty in range(y0 // _TILE, (y1 - 1) // _TILE + 1):
            for tx in range(x0 // _TILE, (x1 - 1) // _TILE + 1):
                u, v = tx * _TILE, ty * _TILE
                left, top = max(x0, u), max(y0, v)
                right, bottom = min(x1, u + _TILE), min(y1, v + _TILE)
                src = bits[top-y0:bottom-y0, (left-x0)//8:(right-x0)//8]
                tile = self._tiles.get((tx, ty))
                if tile is None:
                    if not src.any():
                        continue
                    if len(self._tiles) >= self._max_tiles:
                        self.record["coverage_partial"] = True
                        continue
                    tile = np.zeros((_TILE, _TILE // 8), dtype=np.uint8)
                    self._tiles[tx, ty] = tile
                dest = tile[top-v:bottom-v, (left-u)//8:(right-u)//8]
                self._cells += int(_POPCOUNT[src & ~dest].sum())
                dest |= src
