"""Offline Super-LIO geometry. Only the new frames enter the solver."""
import base64
import json
import os
from pathlib import Path
import shutil
import sys
import time
import resource

import cv2
import numpy as np
import yaml

from .contract import _atomic_json, _digest, _sync, compute_map_asset_revision
from .expansion_assets import extend_grid
from . import expansion_backend as backend
from .expansion_replay import ReplayBase, run
from .expansion_record import load_sealed, require


def verify_frame(original, old, image, metadata, offset):
    """Check world coordinates and the full parent rectangle, including unknown cells."""
    x, y = offset
    resolution = float(metadata["resolution"])
    ox, oy, yaw = metadata["origin"]
    require(image is not None and original is not None and x >= 0 and y >= 0 and
            resolution == float(old["resolution"]) and yaw == old["origin"][2] == 0 and
            np.allclose([ox + x*resolution, oy + y*resolution], old["origin"][:2],
                        rtol=0, atol=1e-9) and
            np.array_equal(image[::-1][y:y+len(original), x:x+original.shape[1]], original[::-1]),
            "reload_frame_changed")


def build(job, spec):
    require(spec["schema"] == 1 and spec["job"] == job.name, "invalid_geometry_request")
    started = time.monotonic()
    base = Path(spec["assets"])
    require(0 < len(spec["segments"]) <= 8, "segment_limit")
    require(all(p.name in ("input.json", "geometry-request.json") and not p.is_symlink()
                for p in job.iterdir()), "invalid_geometry_directory")
    # Keep a conservative disk budget for replay. Reserve room for staging,
    # installation and a second copy in the publication archive.
    roots = [Path(path) for path in spec["segments"]]
    source = sum(p.stat().st_size for p in base.iterdir() if p.is_file())
    frames = sum(p.stat().st_size for root in roots for p in root.rglob("*") if p.is_file())
    budget = (len(roots)+3)*source + 4*frames + 1024**3
    require(shutil.disk_usage(job).free > budget, "insufficient_storage")
    parent = ReplayBase(base, spec["revision"])
    indexed = time.monotonic()
    clouds = parent.clouds
    extras = {key: [] for key in clouds}
    calibration = None
    sources, reports = [], []
    for i, directory in enumerate(spec["segments"]):
        root = Path(directory)
        data = load_sealed(root)
        require(data["publication"] == spec["parent"] and data["map_id"] == spec["map"], "stale_segment")
        meta = data["frames"][0]["meta"]
        pair = [meta[k] for k in ("imu_from_lidar", "imu_from_base")]
        require(calibration is None or pair == calibration, "calibration_changed")
        calibration = pair
        out = job/str(i)
        result = run(base, root, out, additions=extras, parent=parent)
        require(result["session"] == data["checksum"], "stale_segment")
        reports.append(result)
        sources.append(result["session"])
    replayed = time.monotonic()
    del parent  # Release both search trees before deduplication and independent validation.
    segment_points = extras["loc"]
    # Do not adjust any previously published row, even at the seam.
    bundle = job/"bundle"
    bundle.mkdir()
    for key, cloud in clouds.items():
        extras[key] = backend.merge(extras[key])
        cloud.extend(bundle/(key+"_map.pcd"), extras[key])
    del clouds, cloud
    grid = extend_grid(base, job, extras["plan"])
    original = cv2.imread(str(base/"map.pgm"), 0)
    image = cv2.imread(str(job/"preview.pgm"), 0)
    metadata = yaml.safe_load((job/"preview.yaml").read_bytes())
    metadata["image"] = "map.pgm"
    if spec.get("free_space"):
        from .expansion_space import reconstruct, observations
        grid["free_added"] = reconstruct(job/"preview.pgm", original.shape, metadata, grid,
            observations([Path(p) for p in spec["segments"]], reports))
        image = cv2.imread(str(job/"preview.pgm"), 0)
    (bundle/"map.yaml").write_text(yaml.safe_dump(metadata, default_flow_style=None))
    require(cv2.imwrite(str(bundle/"map.pgm"), image), "grid_write")
    metadata = yaml.safe_load((bundle/"map.yaml").read_bytes())
    image = cv2.imread(str(bundle/"map.pgm"), 0)
    verify_frame(original, yaml.safe_load((base/"map.yaml").read_bytes()),
                 image, metadata, grid["offset"])
    revision = compute_map_asset_revision(bundle)
    # One bounded, separate comparison image. No partial frames enter MapService.
    x, y = grid["offset"]
    top = image.shape[0]-original.shape[0]-y
    compare = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    compare[image == 0] = (225, 150, 0)
    compare[image == 254] = (148, 217, 129)
    compare[top:top+len(original), x:x+original.shape[1]] = cv2.cvtColor(original, cv2.COLOR_GRAY2BGR)
    size = 384
    while True:
        scale = min(1., size/max(image.shape))
        preview = cv2.resize(compare, (max(1, int(image.shape[1]*scale)), max(1, int(image.shape[0]*scale))),
                             interpolation=cv2.INTER_AREA)
        ok, png = cv2.imencode(".png", preview)
        require(ok and size >= 48, "preview_budget")
        if png.size < 40000:
            break
        size //= 2
    (job/"compare.png").write_bytes(png.tobytes())
    result = dict(map=spec["map"], parent=spec["parent"], base=spec["revision"],
                  geometry_verified=False, fixed_frame_verified=True,
                  asset=revision, segments=sources, grid=grid,
                  points=len(extras["loc"]), yaw=metadata["origin"][2],
                  preview=_digest(base64.b64encode(png.tobytes()).decode()))
    rendered = time.monotonic()
    from .expansion_acceptance import qualify
    qualify(job, spec, result, reports, segment_points, calibration)
    for path in [*bundle.iterdir(), job/"compare.png"]:
        with path.open("rb") as handle:
            os.fsync(handle.fileno())
    _sync(bundle)
    require(compute_map_asset_revision(base) == spec["revision"], "parent_changed")
    metrics = dict(load_s=indexed-started, replay_s=replayed-indexed, merge_grid_s=rendered-replayed,
                   verify_s=time.monotonic()-rendered, parent_bytes=source, input_bytes=frames,
                   peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    receipt = dict(schema=1, request=_digest(spec), result=result, metrics=metrics)
    _atomic_json(job/"geometry.json", receipt)
    return _digest(receipt)


if __name__ == "__main__":
    root = Path(sys.argv[1])
    build(root, json.loads((root/"geometry-request.json").read_bytes()))
