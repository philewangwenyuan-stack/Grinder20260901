"""Rebuild independent, re-anchored segments into a private fixed-frame candidate."""
import base64
import io
import os
import json
from pathlib import Path
import sys
import shutil

import cv2
import numpy as np
import yaml

from .expansion_assets import Cloud, extend_grid
from .expansion_replay import run
from .expansion_record import require
from .map_asset_revision import compute_map_asset_revision
from .map_publications import _atomic_json, _digest, _sync


def inherit(layers, before, after, offset, revision, parent, old_spec, metadata):
    layers = dict(layers)
    if layers["overlay"]:
        raw = np.load(io.BytesIO(base64.b64decode(layers["overlay"], validate=True)),
                      allow_pickle=False)
        require(raw.shape == before.shape and raw.dtype == np.int16, "overlay_geometry")
        # MapService stores occupancy rows from bottom to top.
        x, y = offset
        padded = np.full(after.shape, 32767, dtype=np.int16)
        padded[y:y+raw.shape[0], x:x+raw.shape[1]] = raw
        output = io.BytesIO()
        np.save(output, padded, allow_pickle=False)
        layers["overlay"] = base64.b64encode(output.getvalue()).decode()
    if layers["drawing"].get("info"):
        from .drawing_obstacles import expansion_candidate
        def binding(spec, image, asset):
            return dict(width=image.shape[1], height=image.shape[0], resolution=spec["resolution"],
                        frame_id="map", origin_x=spec["origin"][0], origin_y=spec["origin"][1],
                        heading_deg=0., map_revision=asset)
        layers["drawing"] = expansion_candidate(layers["drawing"], binding(old_spec,before,parent),
            binding(metadata,after,revision), dict(fixed_world=True, parent=parent, child=revision))
    return layers


def build(job):
    spec = json.loads((job/"input.json").read_bytes())
    base = Path(spec["assets"])
    require(compute_map_asset_revision(base) == spec["revision"], "parent_changed")
    require(0 < len(spec["segments"]) <= 8, "segment_limit")
    # Each segment retains a full preview. Reserve room for staging,
    # installation and a second copy in the publication archive.
    roots = [Path(path) for path in spec["segments"]]
    source = sum(p.stat().st_size for p in base.iterdir() if p.is_file())
    frames = sum(p.stat().st_size for root in roots for p in root.rglob("*") if p.is_file())
    budget = (len(roots)+3)*source + 4*frames + 1024**3
    require(shutil.disk_usage(job).free > budget, "insufficient_storage")
    clouds = {key: Cloud(base/(key+"_map.pcd")) for key in ("loc", "plan")}
    extras = {key: [] for key in clouds}
    calibration = None
    sources, reports = [], []
    for i, directory in enumerate(spec["segments"]):
        root = Path(directory)
        data = json.loads((root/"session.json").read_bytes())
        require(data["publication"] == spec["parent"] and data["map_id"] == spec["map"], "stale_segment")
        meta = data["frames"][0]["meta"]
        pair = [meta[k] for k in ("imu_from_lidar", "imu_from_base")]
        require(calibration is None or pair == calibration, "calibration_changed")
        calibration = pair
        out = job/str(i)
        result = run(base, root, out)
        reports.append(result)
        sources.append(result["session"])
        for key, cloud in clouds.items():
            added = Cloud(out/("preview_"+key+".pcd")).points[len(cloud.rows):]
            extras[key].append(added)
    segment_points = extras["loc"]
    # Do not adjust any previously published row, even at the seam.
    bundle = job/"bundle"
    bundle.mkdir()
    for key, cloud in clouds.items():
        points = np.concatenate(extras[key])
        _, idx = np.unique(np.floor(points/.08), axis=0, return_index=True)
        extras[key] = points[np.sort(idx)]
        cloud.extend(bundle/(key+"_map.pcd"), extras[key])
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
    # Actual offline loader, not just an image comparison in the writer.
    from .map_grid_utils import SavedMapCache, read_grid_yaml
    loaded = SavedMapCache().load(spec["map"], str(bundle/"map.yaml"),
                                  str(bundle/"map.pgm"), read_grid_yaml)
    x, y = grid["offset"]
    old = read_grid_yaml(base/"map.yaml")
    require(loaded.resolution == old["resolution"] and
            np.allclose([loaded.origin_x+x*loaded.resolution, loaded.origin_y+y*loaded.resolution],
                        old["origin"][:2], rtol=0, atol=1e-9) and
            np.array_equal(loaded.image[::-1][y:y+len(original), x:x+original.shape[1]], original[::-1]),
            "reload_frame_changed")
    revision = compute_map_asset_revision(bundle)
    old_spec = yaml.safe_load((base/"map.yaml").read_bytes())
    require(not any(abs(float(v)) > 1e-8 for k,v in spec["layers"]["alignment"].items()
                    if ("yaw" in k or k.endswith("_deg")) and v is not None), "aligned_grid_requires_review")
    layers = inherit(spec["layers"], original, image, grid["offset"], revision, spec["revision"],
                     old_spec, metadata)
    _atomic_json(job/"layers.json", layers)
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
                  state="review_only", publishable=False, fixed_frame_verified=True,
                  asset=revision, layers=_digest(layers), segments=sources, grid=grid,
                  points=len(extras["loc"]), yaw=metadata["origin"][2],
                  preview=_digest(base64.b64encode(png.tobytes()).decode()))
    require(compute_map_asset_revision(base) == spec["revision"], "parent_changed")
    from .expansion_acceptance import qualify
    from .map_restore import check_installation
    check_installation(bundle, layers)
    qualify(job, spec, result, reports, segment_points, calibration)
    for path in [*bundle.iterdir(), job/"compare.png"]:
        with path.open("rb") as handle:
            os.fsync(handle.fileno())
    _sync(bundle)
    _atomic_json(job/"result.json", result)


if __name__ == "__main__":
    build(Path(sys.argv[1]))
