"""Bounded, opt-in Super-LIO validation recorder. No motion or map services."""
import hashlib
import json
import os
import queue
import time
import shutil

import numpy as np

from .contract import _atomic_json, _digest

LIMIT = 600


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def transform(value):
    pose = np.array([float(x) for x in value.split()]).reshape(3, 4)
    r = pose[:, :3]
    require(np.isfinite(pose).all() and np.allclose(r.T @ r, np.eye(3), atol=1e-4)
            and np.linalg.det(r) > 0, "invalid_transform")
    return pose


def check_frame(previous, stamp, meta, segment=""):
    require(stamp > 0 and int(meta["sample_sequence"]) > 0 and (
            meta["base_only"] == "true" or (segment and meta["base_only"] == "false"
            and meta.get("tracking_segment") == segment)) and meta["kf_updates_finite"] ==
            meta["converged"] == "true" and int(meta["valid_correspondences"]) >= 30
            and 0 < float(meta["inlier_ratio"]) <= 1
            and 0 <= float(meta["fitness_m2"]) < float("inf"), "base_quality")
    pose = transform(meta["map_from_imu"])
    for key in ("imu_from_lidar", "imu_from_base"):
        transform(meta[key])
        require(not previous or previous["meta"][key] == meta[key], "calibration_changed")
    if previous:
        require(int(meta["sample_sequence"]) == int(previous["meta"]["sample_sequence"])+1,
                "sample_gap")
        dt = (stamp - previous["stamp_ns"]) / 1e9
        require(0 < dt <= .8, "time_gap")
        old = transform(previous["meta"]["map_from_imu"])
        require(np.linalg.norm(pose[:, 3] - old[:, 3]) <= .08 + dt * 1.2 and
                np.trace(pose[:, :3].T @ old[:, :3]) >= 1 + 2*np.cos(.1 + dt*1.6),
                "pose_jump")
    return pose


def ready(status, session, age):
    return (0 <= age <= .5 and status.get("state") == "READY"
            and status.get("ready") == status.get("quality_valid") == "true"
            and all(status.get(k) == session[k] for k in ("map_id", "map_revision")))


def enqueue(pending, info, cloud, fail):
    try:
        pending.put_nowait((info, cloud, time.monotonic()))
    except queue.Full:
        fail("overload")


def checkpoint(root, session):
    _atomic_json(root / "session.json", dict(session, checksum=_digest(session)))


def load_sealed(root, expected=None):
    """Recompute the checksum on each read and bind it to the replayed segment."""
    session = json.loads((root/"session.json").read_bytes())
    checksum = session.pop("checksum")
    require(checksum == _digest(session) and session["schema"] == 1
            and session["state"] == "sealed" and not session["reason"], "unsealed")
    require(expected is None or checksum == expected, "stale_segment")
    session["checksum"] = checksum
    return session


def append(root, session, stamp, meta, points):
    frames = session["frames"]
    check_frame(frames[-1] if frames else None, stamp, meta, session.get("segment", ""))
    require(len(frames) < LIMIT and 30 <= len(points) <= 8192 and
            points.shape == (len(points), 3) and np.isfinite(points).all(), "invalid_cloud")
    require(shutil.disk_usage(root).free > 512 * 1024**2, "disk_low")
    path = root / ("%06d.npy" % len(frames))
    with path.open("xb") as out:
        np.save(out, points, allow_pickle=False)
        out.flush()
        os.fsync(out.fileno())
    frames.append(dict(stamp_ns=stamp, meta=meta, sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    checkpoint(root, session)
