"""Offline fixed-Base validation. All optimization variables belong to this recording."""
import argparse
import hashlib
import io
import json
import resource
from pathlib import Path
import time

import numpy as np
from scipy.spatial import cKDTree
from scipy.linalg import solve_banded

from . import expansion_backend as backend
from .expansion_assets import Cloud, extend_grid
from .expansion_record import LIMIT, check_frame, load_sealed, require, transform
from .contract import ASSET_FILES, compute_map_asset_revision, _atomic_json


def scan(root, index, frame):
    file = root / ("%06d.npy" % index)
    require(file.stat().st_size <= 200000, "frame_size")
    raw = file.read_bytes()
    require(hashlib.sha256(raw).hexdigest() == frame["sha256"], "frame_checksum")
    pts = np.load(io.BytesIO(raw), allow_pickle=False)
    require(pts.dtype == np.float32 and 30 <= len(pts) <= 8192 and
            pts.shape == (len(pts), 3) and np.isfinite(pts).all(), "invalid_cloud")
    return pts


def _index(points):
    return backend.native.Index(points) if backend.native else cKDTree(points)


def _known(tree, points, inclusive=False):
    if backend.native is not None and isinstance(tree, backend.native.Index):
        return tree.known(points, .2, inclusive)
    if inclusive:
        return tree.query(points)[0] <= .2
    return tree.query(points, distance_upper_bound=.2)[0] <= .2


def apply(points, center, correction):
    # Also used by the independent acceptance pass, even during a C++ replay.
    dx, dy, angle = correction
    c, s = np.cos(angle), np.sin(angle)
    result = points.copy()
    result[:, :2] = (points[:, :2]-center) @ [[c, s], [-s, c]] + center + [dx, dy]
    return result


def match(tree, points, center, stats):
    if backend.native is not None and isinstance(tree, backend.native.Index):
        return tree.match(points, center, stats)
    distances, idx = tree.query(points, distance_upper_bound=.15)
    mask = distances < .15
    source = points[mask, :2]-center
    stats.update(matches=len(source), overlap=len(source)/max(1, len(points)))
    require(len(source) >= 30 and stats["overlap"] >= .25, "weak_overlap")
    target = tree.data[idx[mask], :2]-center
    # Trim the largest residuals before fitting a rigid XY correction.
    keep = distances[mask] <= np.percentile(distances[mask], 85)
    a, b = source[keep], target[keep]
    p, q = a.mean(0), b.mean(0)
    cov = (a-p).T @ (b-q)
    spread = np.linalg.eigvalsh(np.cov(a.T))
    stats.update(spread=spread.tolist(), rms=float(np.sqrt(np.mean(distances[mask]**2))))
    require(spread[0] > .02 and spread[0] > .01*spread[1], "degenerate")
    angle = np.arctan2(cov[0, 1]-cov[1, 0], np.trace(cov))
    c, s = np.cos(angle), np.sin(angle)
    step = np.r_[q - p @ [[c, s], [-s, c]], angle]
    require(np.linalg.norm(step[:2]) < .12 and abs(angle) < .04, "large_correction")
    return step, mask


def check_alias(tree, points):
    if backend.native is not None and isinstance(tree, backend.native.Index):
        return tree.check_alias(points)
    # Look for competing translations across the parent, including diagonal pillar rows.
    sample = points[::max(1, len(points)//256)][:256]
    reference = np.mean(tree.query(sample)[0] < .1)
    for point in sample[:4]:
        _, ids = tree.query(point, k=min(1024, tree.n))
        offsets = tree.data[ids]-point
        offsets = offsets[(abs(offsets[:, 2]) < .08) &
                          (np.linalg.norm(offsets[:, :2], axis=1) > .5)]
        for offset in np.unique(np.round(offsets[:, :2], 1), axis=0)[:128]:
            hits = tree.query(sample + np.r_[offset, 0], distance_upper_bound=.1)[0]
            require(np.mean(hits < .1) < reference*.9, "ambiguous_revisit")


def solve(absolute, relative):
    # Small-angle pose corrections expressed about one common local pivot.
    # Base points are immutable constants. Only consecutive new frames have edges.
    size = len(absolute)
    anchored = [i for i, step in enumerate(absolute) if step is not None]
    require(anchored and anchored[0] == 0 and anchored[-1] == size-1, "unanchored_track")
    require(len(relative) == size-1, "broken_relative_edge")
    # Normal matrix of 3*I anchors and [-1,+1] differences is tridiagonal.
    if backend.native:
        rhs = np.zeros((size, 3))
        rhs[anchored] = np.asarray([absolute[i] for i in anchored])
        return backend.native.solve(rhs, [a is not None for a in absolute],
                                    np.asarray(relative, dtype=float).reshape(size-1, 3))
    bands = np.zeros((3, size))
    bands[1, anchored] = 9.
    rhs = np.zeros((size, 3))
    rhs[anchored] = 9.*np.asarray([absolute[i] for i in anchored])
    if size == 1:
        return rhs/9.
    bands[1, :-1] += 1.
    bands[1, 1:] += 1.
    bands[0, 1:] = bands[2, :-1] = -1.
    rhs[:-1] -= relative
    rhs[1:] += relative
    return solve_banded((1,1), bands, rhs)


def measure_controls(frames, estimates, controls):
    """Survey targets are withheld from matching and optimization."""
    errors = []
    for target in controls:
        i = target["frame"]
        require(type(i) is int and 0 <= i < len(frames), "control_frame")
        xyz = np.asarray(target["imu_xyz"], dtype=float)
        truth = np.asarray(target["map_xyz"], dtype=float)
        require(xyz.shape == truth.shape == (3,) and np.isfinite([xyz, truth]).all(),
                "control_point")
        before = transform(frames[i]["meta"]["map_from_imu"])
        after = np.array(estimates[i]["map_from_imu"])
        errors.append([float(np.linalg.norm(p @ np.r_[xyz, 1.] - truth)) for p in (before, after)])
    if not errors:
        return {"count": 0}
    return dict(count=len(errors), before_after_m=errors,
                p95_m=np.percentile(errors, 95, axis=0).tolist(),
                max_m=np.max(errors, axis=0).tolist())


class ReplayBase:
    """Immutable parent clouds and search indexes scoped to one candidate worker."""

    def __init__(self, bundle, revision):
        self.path = bundle.resolve()
        self.revision = revision
        self.signature = self._signature()
        require(compute_map_asset_revision(self.path) == revision, "parent_changed")
        self.check(bundle)
        self.clouds = {key: Cloud(bundle/(key+"_map.pcd")) for key in ("loc", "plan")}
        self.indexes = {}

    def _signature(self):
        stats = [(self.path / name).stat() for name in ASSET_FILES]
        return tuple((s.st_dev, s.st_ino, s.st_size, s.st_mtime_ns, s.st_ctime_ns) for s in stats)

    def check(self, bundle):
        require(bundle.resolve() == self.path and self._signature() == self.signature, "parent_changed")
        return self.revision

    def index(self, key):
        if key not in self.indexes:
            self.indexes[key] = _index(self.clouds[key].points)
        return self.indexes[key]


def replay(bundle, root, output, report, controls, additions=None, parent=None):
    session = load_sealed(root)
    revision = parent.check(bundle) if parent else compute_map_asset_revision(bundle)
    require(revision == session["map_revision"], "parent_changed")
    frames = session["frames"]
    require(7 <= len(frames) <= LIMIT, "frame_count")
    report.update(parent=revision, map_id=session["map_id"], publication=session["publication"],
                  session=session["checksum"], frames=[])
    if parent is not None:
        require(parent.path == bundle.resolve() and parent.revision == revision, "parent_changed")
    loc = parent.clouds["loc"] if parent else Cloud(bundle/"loc_map.pcd")
    base = parent.index("loc") if parent else _index(loc.points)
    absolute, relative, poses = [], [], []
    previous = None
    local = None
    segment = session.get("segment", "")
    require(not segment or segment == root.name, "wrong_segment")
    last_anchor = frames[0]["stamp_ns"]
    correct = backend.native.apply if backend.native else apply
    report["local_frames"] = 0
    for i, frame in enumerate(frames):
        pose = check_frame(previous, frame["stamp_ns"], frame["meta"], segment)
        if i == 0:
            center = pose[:2, 3].copy()
        poses.append(pose)
        world = backend.world(scan(root, i, frame), pose)
        stats = dict(base={}, delta={}, stamp_ns=frame["stamp_ns"])
        report["frames"].append(stats)
        boundary = i < 3 or i >= len(frames)-3
        if frame["meta"]["base_only"] == "true":
            step, known = match(base, world, center, stats["base"])
            last_anchor = frame["stamp_ns"]
            if boundary or (i and absolute[-1] is None):
                check_alias(base, correct(world[known], center, step))
        else:
            require(not boundary and frame["stamp_ns"]-last_anchor <= 12000000000,
                    "local_tracking_limit")
            step = None
            known = _known(base, world)
            report["local_frames"] += 1
        absolute.append(step)
        # Disjoint correspondences. Only the previous accepted scan can supply a
        # relative edge. Unobserved space and a scan's own points cannot anchor it.
        novel = world[~known]
        if local is not None and len(novel) >= 30:
            delta, accepted = match(local, novel, center, stats["delta"])
            if step is not None and absolute[-2] is not None:
                require(np.linalg.norm(delta[:2] - (step-absolute[-2])[:2]) < .06 and
                        abs(delta[2] - (step-absolute[-2])[2]) < .02, "layer_conflict")
            relative.append(delta)
            stable = novel if segment else novel[accepted]
        else:
            if i:
                require(step is not None and absolute[-2] is not None, "broken_relative_edge")
                relative.append(np.zeros(3))
            stable = novel
        local = _index(stable) if len(stable) >= 30 else None
        previous = frame

    solve_start = time.monotonic()
    corrections = solve(absolute, relative)
    report["solve_ms"] = 1000*(time.monotonic()-solve_start)
    support = backend.native.Support() if backend.native else {}
    trajectory = []
    for i, (frame, pose, step) in enumerate(zip(frames, poses, corrections)):
        raw = backend.world(scan(root, i, frame), pose)
        world = correct(raw, center, step)
        stats = report["frames"][i]
        stats["correction"] = step.tolist()
        stats["verified"] = {}
        require(np.linalg.norm(step[:2]) < .12 and abs(step[2]) < .04, "trajectory_drift")
        if absolute[i] is not None:
            residual, _ = match(base, world, center, stats["verified"])
            require(np.linalg.norm(residual[:2]) < .04 and abs(residual[2]) < .015
                    and stats["verified"]["rms"] <= stats["base"]["rms"]+.005, "seam")
        if i and (absolute[i] is None or absolute[i-1] is None):
            edge = step-corrections[i-1]-relative[i-1]
            require(np.linalg.norm(edge[:2]) <= .035 and abs(edge[2]) <= .01, "return_drift")
        if backend.native:
            updated = backend.native.update_pose(pose, center, step)
        else:
            updated = pose.copy()
            updated[:, 3] = apply(pose[:, 3][None, :], center, step)[0]
            c, s = np.cos(step[2]), np.sin(step[2])
            updated[:2, :3] = [[c, -s], [s, c]] @ pose[:2, :3]
        stats["map_from_imu"] = updated.tolist()
        xy = updated[:2, 3]
        trajectory.append(xy)
        new = world[~_known(base, world)]
        if backend.native:
            support.add(new, xy)
            continue
        keys, ids = np.unique(np.floor(new/.08).astype(np.int64), axis=0, return_index=True)
        for key, point in zip(map(tuple, keys), new[ids]):
            if key not in support:
                require(len(support) < 200000, "voxel_budget")
                support[key] = [0, xy, 0., np.zeros(3)]
            item = support[key]
            item[0] += 1
            item[2] = max(item[2], float(np.linalg.norm(xy-item[1])))
            item[3] += point

    distances = np.linalg.norm(np.array(trajectory)-trajectory[0], axis=1)
    report["controls"] = measure_controls(frames, report["frames"], controls)
    report["path_length_m"] = float(np.linalg.norm(np.diff(trajectory, axis=0), axis=1).sum())
    report["peak_queue"] = session.get("peak_queue")
    report.update(return_distance=float(distances[-1]), excursion=float(distances.max()),
                  duration=(frames[-1]["stamp_ns"]-frames[0]["stamp_ns"])/1e9)
    require(distances.max() >= .6 and max(distances[:3]) < .5 and
            max(distances[-3:]) < .5, "missing_revisit")
    delta = (support.stable() if backend.native else
             np.array([total/n for n, _, span, total in support.values() if n >= 3 and span >= .2]))
    require(len(delta) >= 30, "insufficient_stable_points")
    delta = delta[~_known(base, delta, inclusive=True)]
    plan = parent.clouds["plan"] if parent else Cloud(bundle/"plan_map.pcd")
    plan_index = parent.index("plan") if parent else _index(plan.points)
    obstacles = delta[(delta[:, 2] >= -.08) & (delta[:, 2] <= .6)]
    obstacles = obstacles[~_known(plan_index, obstacles, inclusive=True)]
    require(len(obstacles) > 0, "no_obstacles")
    report.update(loc_added=len(delta), plan_added=len(obstacles))
    if additions is None:
        report["grid"] = extend_grid(bundle, output, obstacles)
        loc.extend(output/"preview_loc.pcd", delta)
        plan.extend(output/"preview_plan.pcd", obstacles)
    else:
        # Match binary PCD xyz precision before voxel selection. No Base copy per segment.
        additions["loc"].append(delta.astype("<f4"))
        additions["plan"].append(obstacles.astype("<f4"))
    if parent:
        parent.check(bundle)
    else:
        require(compute_map_asset_revision(bundle) == revision, "parent_changed")
    report["state"] = "review_only"


def run(bundle, root, output, controls=(), *, additions=None, parent=None):
    require(all(path.resolve() not in output.resolve().parents for path in (bundle, root)),
            "nested_output")
    output.mkdir(parents=True, exist_ok=False)
    start = time.monotonic()
    report = dict(publishable=False, state="incomplete", compute_backend=backend.name)
    _atomic_json(output/"report.json", report)
    try:
        replay(bundle, root, output, report, controls, additions, parent)
    except Exception as exc:
        report.update(state="failed", reason=str(exc))
        raise
    finally:
        report["peak_rss_kib"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        report["elapsed_s"] = time.monotonic()-start
        _atomic_json(output/"report.json", report)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for key in ("bundle", "recording", "output"):
        parser.add_argument(key, type=Path)
    parser.add_argument("--controls", type=Path)
    args = parser.parse_args()
    run(args.bundle, args.recording, args.output,
        json.loads(args.controls.read_bytes()) if args.controls else ())
