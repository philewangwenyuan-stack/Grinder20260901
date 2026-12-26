"""Independent fixed-frame acceptance. No observation here updates the candidate."""
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from .expansion_assets import Cloud
from .expansion_record import check_frame, load_sealed, require, LIMIT
from .expansion_replay import scan, match, check_alias, measure_controls
from .contract import _digest

POLICY = "fixed-base-r3.1"


def seam_checks(parts, anchored=False):
    scores = []
    indexes = [cKDTree(points) for points in parts]
    for i, points in enumerate(parts):
        for j, prior in enumerate(parts[:i]):
            # Only skip a physically separated pair with independent fixed-base ties.
            if anchored and np.any(np.maximum(points[:,:2].min(0)-prior[:,:2].max(0),
                                               prior[:,:2].min(0)-points[:,:2].max(0)) > .35):
                scores.append(dict(bounds=[[p[:, :2].min(0).tolist(), p[:, :2].max(0).tolist()]
                                           for p in (points, prior)]))
                continue
            errors = []
            for left, index in ((points, indexes[j]), (prior, indexes[i])):
                distances = index.query(left)[0]
                near = distances[distances <= .35]
                require(len(near) >= max(30, .3*len(left)), "段间共同观测不足")
                errors.append(float(np.percentile(near, 95)))
            require(max(errors) <= .08, "段间接缝偏差过大")
            scores.append(errors)
    return scores


def recheck(root, proof, spec, calibration, original, candidate, used, novel=None):
    session = load_sealed(root, proof["recheck"])
    digest = session["checksum"]
    frames = session["frames"]
    require(session["map_id"] == spec["map"] and session["publication"] == spec["parent"]
            and session["map_revision"] == spec["revision"] and 7 <= len(frames) <= LIMIT,
            "复测记录与原图不一致")
    require(digest not in used, "多段复测记录重复")
    used.add(digest)
    previous = None
    poses, errors = [], []
    if novel is not None:
        votes = np.zeros(len(novel), np.int32)
        worst = []
    for i, frame in enumerate(frames):
        meta = frame["meta"]
        require(frame["sha256"] not in used and
                [meta["imu_from_lidar"], meta["imu_from_base"]] == calibration, "复测重复使用建图帧或标定变化")
        pose = check_frame(previous, frame["stamp_ns"], meta)
        previous = frame
        poses.append(pose[:2, 3])
        world = scan(root, i, frame) @ pose[:, :3].T + pose[:, 3]
        a, b = {}, {}
        old, _ = match(original, world, poses[-1], a)
        new, _ = match(candidate, world, poses[-1], b)
        if i in (0, len(frames)-1):
            check_alias(candidate, world)
        delta = new-old
        require(np.linalg.norm(delta[:2]) <= .02 and abs(delta[2]) <= .01
                and b["rms"] <= min(.06, a["rms"]+.01), "候选定位偏离原图")
        errors.append(b["rms"])
        if novel is not None:
            # Only use the transform fit to the original map. Never align the
            # verification data to the added surface it is intended to test.
            from .expansion_replay import apply
            aligned = apply(world, poses[-1], old)
            distances = cKDTree(aligned).query(novel)[0]
            votes += distances <= .05
            if np.sum(distances <= .10) >= 30:
                worst.append(float(np.percentile(distances[distances <= .10], 95)))
    require(np.linalg.norm(np.ptp(poses, axis=0)) >= .5, "复测轨迹范围不足")
    result = dict(session=digest, worst_rms=max(errors))
    if novel is not None:
        support = float(np.mean(votes >= 3))
        require(len(worst) >= 5 and support >= .90 and max(worst) <= .05
                and np.linalg.eigvalsh(np.cov(novel[:,:2].T))[0] >= .04,
                "自动验收缺少覆盖新增结构的独立复测，请扩大复测范围或使用实测控制点")
        result.update(support=support, max_error=max(worst))
    return result


def qualify(job, spec, result, reports, parts, calibration):
    try:
        anchors = [len(report["frames"]) >= 6 and all(
            frame.get("verified", {}).get("rms") is not None
            for frame in report["frames"][:3]+report["frames"][-3:]) for report in reports]
        seams = seam_checks(parts, anchored=all(anchors))
        roots = [Path(x) for x in spec["segments"]]
        sessions = [load_sealed(p, report["session"]) for p, report in zip(roots, reports)]
        used = {f["sha256"] for session in sessions for f in session["frames"]}
        require(len(set(result["segments"])) == len(roots), "重复采集段")
        tests = [root.parent/spec.get("tests", {}).get(root.name, root.name+"/recheck") for root in roots]
        automatic = spec.get("automatic") is True and not any((r/"survey.json").exists() for r in roots)
        require(all((automatic or (root/"survey.json").is_file()) and (test/"session.json").is_file()
                    for root, test in zip(roots, tests)), "缺少独立控制点或原图复测记录")
        original = cKDTree(Cloud(Path(spec["assets"])/"loc_map.pcd").points)
        candidate = cKDTree(Cloud(job/"bundle/loc_map.pcd").points)
        checks = []
        for root, session, report, test_root in zip(roots, sessions, reports, tests):
            result["failed_part"] = root.name
            if automatic:
                record = load_sealed(test_root)
                require(record["frames"][0]["stamp_ns"] > session["frames"][-1]["stamp_ns"],
                        "复测时间与采集段重叠")
                proof = dict(recheck=record["checksum"], policy="independent-r6.1", source=report["session"])
                test = recheck(test_root, proof, spec, calibration, original, candidate, used, parts[len(checks)])
                checks.append(dict(source=report["session"], survey=_digest(proof), **test))
                continue
            proof = json.loads((root/"survey.json").read_bytes())
            require(proof["policy"] == POLICY and proof["session"] == report["session"]
                    and proof["site_approved"] is True and proof["calibration"] == _digest(calibration),
                    "现场验收、算法或标定版本不匹配")
            controls = proof["controls"]
            require(3 <= len(controls) <= 100 and len({p["frame"] for p in controls}) >= 3,
                    "至少需要三个不同帧的控制点")
            metrics = measure_controls(session["frames"], report["frames"], controls)
            xy = np.array([p["map_xyz"][:2] for p in controls], dtype=float)
            require(np.linalg.eigvalsh(np.cov(xy.T))[0] >= .01 and metrics["max_m"][1] <= .05
                    and metrics["p95_m"][1] <= metrics["p95_m"][0]+.01, "控制点分布或偏差不合格")
            test = recheck(test_root, proof, spec, calibration, original, candidate, used)
            checks.append(dict(source=report["session"], survey=_digest(proof),
                               max_error=metrics["max_m"][1], **test))
        result.pop("failed_part", None)
        result.update(geometry_verified=True, controls_verified=not automatic, automatic=automatic,
                      localization_verified=True, cross_segment_verified=True,
                      evidence=dict(policy="independent-r6.1" if automatic else POLICY, calibration=_digest(calibration), checks=checks, seams=seams, baseAnchors=anchors))
    except (OSError, KeyError, ValueError, TypeError, IndexError, RuntimeError, np.linalg.LinAlgError) as exc:
        result["review_reason"] = str(exc)[:120]
