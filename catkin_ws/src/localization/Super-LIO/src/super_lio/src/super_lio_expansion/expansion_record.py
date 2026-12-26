"""Bounded, opt-in Super-LIO validation recorder. No motion or map services."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import queue
import shutil
import threading
import time

import numpy as np

from .contract import compute_map_asset_revision, _atomic_json, _digest

TOPIC = "/super_lio/validation/"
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


def main():
    import message_filters
    import rospy
    from diagnostic_msgs.msg import DiagnosticArray
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs.point_cloud2 import read_points
    from std_msgs.msg import String, Header

    parser = argparse.ArgumentParser()
    parser.add_argument("bundle", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--map-id", required=True)
    parser.add_argument("--publication-id", default="")
    parser.add_argument("--controlled", action="store_true")
    parser.add_argument("--local", action="store_true")
    parser.add_argument("--duration", type=float, default=60)
    owner = os.getppid()
    args = parser.parse_args(rospy.myargv()[1:])
    root = args.output.resolve()
    require(args.bundle.resolve() not in root.parents and args.map_id.strip()
            and 2 <= args.duration <= 100, "invalid_session")
    session = dict(schema=1, map_id=args.map_id, publication=args.publication_id,
                   map_revision=compute_map_asset_revision(args.bundle), frames=[],
                   state="recording", peak_queue=0, reason="")
    if args.local:
        require(args.controlled and len(root.name) == 32, "invalid_segment")
        session["segment"] = root.name
    root.mkdir(parents=True, exist_ok=False)
    checkpoint(root, session)
    rospy.init_node("expansion_record")
    pub = rospy.Publisher(TOPIC + "status", String, queue_size=1)
    lease = rospy.Publisher(TOPIC+"lease", Header, queue_size=1) if args.local else None
    pending = queue.Queue(maxsize=8)
    fault = threading.Event()
    heartbeat = ({}, 0.)
    started = False
    completed = False

    def report():
        data = {k: session[k] for k in ("map_id", "map_revision", "state", "reason")}
        pub.publish(json.dumps(dict(data, frames=len(session["frames"])), ensure_ascii=False))

    def fail(reason):
        if not fault.is_set():
            session["reason"] = reason
            fault.set()

    def health(msg):
        nonlocal heartbeat
        status = next(({v.key: v.value for v in item.values} for item in msg.status
                       if item.name == "super_lio_localization"), {})
        now = time.monotonic()
        if started and (not ready(status, session, 0) or now - heartbeat[1] > .5):
            fail("base_lost")
        heartbeat = status, now

    def pair(info, cloud):
        if not started or fault.is_set():
            return
        enqueue(pending, info, cloud, fail)

    sub = rospy.Subscriber("/super_lio/localization_status", DiagnosticArray, health, queue_size=4)
    sync = message_filters.TimeSynchronizer([
        message_filters.Subscriber(TOPIC+"frame", DiagnosticArray, queue_size=4),
        message_filters.Subscriber(TOPIC+"cloud", PointCloud2, queue_size=4, buff_size=1024*1024)], 4)
    sync.registerCallback(pair)
    begin = last = time.monotonic()
    try:
        while not rospy.is_shutdown() and not fault.is_set():
            now = time.monotonic()
            status, receipt = heartbeat
            if not started:
                require(now - begin < 10, "base_timeout")
                if not ready(status, session, now - receipt):
                    time.sleep(.05)
                    continue
                begin = last = now
                started = True
            require(ready(status, session, now - receipt), "base_lost")
            require(now-last < 1.0, "frame_timeout")
            if args.controlled:
                require(os.getppid() == owner and not (root/"abort").exists(), "interrupted")
            if now - begin >= args.duration or (args.controlled and (root/"seal").exists()):
                require(not args.controlled or (root/"seal").exists(), "missing_stop_confirmation")
                require(len(session["frames"]) >= 7, "too_short")
                started = False
                require(all(f["meta"]["base_only"] == "true" for f in session["frames"][-3:]),
                        "missing_return_anchor")
                require(compute_map_asset_revision(args.bundle) == session["map_revision"],
                        "parent_changed")
                completed = True
                break
            try:
                if lease is not None:
                    lease.publish(Header(stamp=rospy.Time.now(), frame_id=root.name))
                info, cloud, last = pending.get(timeout=.1)
            except queue.Empty:
                continue
            require(time.monotonic()-last < .5, "overload")
            require(info.header.frame_id == cloud.header.frame_id == "lio_imu"
                    and 0 < cloud.width * cloud.height <= 8192, "invalid_cloud")
            session["peak_queue"] = max(session["peak_queue"], pending.qsize()+1)
            meta = {v.key: v.value for v in info.status[0].values}
            points = np.array(list(read_points(cloud, ("x", "y", "z"), skip_nans=True)), dtype=np.float32)
            current, received = heartbeat
            require(not fault.is_set() and ready(current, session, time.monotonic()-received),
                    "base_lost")
            meta["base_good_frames"] = current.get("good_frames", "")
            meta["base_age_s"] = time.monotonic()-received
            append(root, session, info.header.stamp.to_nsec(), meta, points)
            if args.controlled:
                _atomic_json(root/"progress.json", dict(frames=len(session["frames"]), local=meta["base_only"] == "false"))
            report()
        if rospy.is_shutdown():
            fail("interrupted")
    except Exception as error:
        fail(str(error) if isinstance(error, ValueError) else "record_error")
        raise
    finally:
        started = False
        sub.unregister()
        session["state"] = "failed" if not completed or fault.is_set() or rospy.is_shutdown() else "sealed"
        checkpoint(root, session)
        if not rospy.is_shutdown():
            report()
            time.sleep(.2)
    require(not fault.is_set(), session["reason"])


if __name__ == "__main__":
    main()
