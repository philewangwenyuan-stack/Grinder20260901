"""Bind a private Super-LIO candidate to the parent application layers."""
import base64
import hashlib
import subprocess
import io
import json
from pathlib import Path
import sys

import cv2
import numpy as np
import yaml

from .map_asset_revision import compute_map_asset_revision
from .map_publications import _atomic_json, _digest, expansion_block
from .map_grid_utils import SavedMapCache, read_grid_yaml
from .map_restore import check_installation, qualified
from .expansion_worker import executable


def require(value, reason):
    if not value:
        raise ValueError(reason)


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


def verify_frame(original, old, image, metadata, offset):
    """Check world coordinates and all confirmed cells in the parent rectangle."""
    x, y = offset
    resolution = float(metadata["resolution"])
    ox, oy, yaw = metadata["origin"]
    require(image is not None and original is not None and x >= 0 and y >= 0 and
            resolution == float(old["resolution"]) and yaw == old["origin"][2] == 0 and
            np.allclose([ox + x*resolution, oy + y*resolution], old["origin"][:2],
                        rtol=0, atol=1e-9) and
            x+original.shape[1] <= image.shape[1] and y+len(original) <= image.shape[0],
            "reload_frame_changed")
    crop = image[::-1][y:y+len(original), x:x+original.shape[1]]
    before = original[::-1]
    require(np.all((crop == before) | ((before == 205) & ((crop == 0) | (crop == 254)))),
            "reload_frame_changed")

def run_native(job, request):
    proc = subprocess.run([executable("candidate"), str(job)], stdin=subprocess.DEVNULL,
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if proc.returncode:
        reason = proc.stderr.strip().splitlines()
        raise ValueError(reason[-1] if reason else "candidate_failed")
    return proc.stdout.strip()


def build(job, worker=run_native):
    spec = json.loads((job/"input.json").read_bytes())
    request = {key: spec[key] for key in
               ("map", "parent", "revision", "assets", "segments", "tests", "automatic", "free_space")
               if key in spec}
    request.update(schema=1, job=job.name)
    _atomic_json(job/"geometry-request.json", request)
    receipt_id = worker(job, request)
    finalize(job, spec, request, receipt_id)


def finalize(job, spec, request, receipt_id):
    raw = (job/"geometry.json").read_bytes()
    receipt = json.loads(raw)
    require(receipt["schema"] == 1 and receipt["request"] == _digest(request)
            and hashlib.sha256(raw).hexdigest() == receipt_id, "geometry_receipt_changed")
    result = receipt["result"]
    base = Path(spec["assets"])
    bundle = job/"bundle"
    require(result["map"] == spec["map"] and result["parent"] == spec["parent"]
            and result["base"] == spec["revision"] and result["fixed_frame_verified"] is True
            and result["preview"] == _digest(base64.b64encode((job/"compare.png").read_bytes()).decode()),
            "geometry_identity_changed")
    require(compute_map_asset_revision(base) == spec["revision"], "parent_changed")
    revision = compute_map_asset_revision(bundle)
    require(revision == result["asset"], "candidate_changed")
    grid = result["grid"]
    original = cv2.imread(str(base/"map.pgm"), 0)
    metadata = read_grid_yaml(bundle/"map.yaml")
    loaded = SavedMapCache().load(spec["map"], str(bundle/"map.yaml"),
                                  str(bundle/"map.pgm"), read_grid_yaml)
    image = loaded.image
    verify_frame(original, read_grid_yaml(base/"map.yaml"), image,
                           dict(origin=[loaded.origin_x, loaded.origin_y, metadata["origin"][2]],
                                resolution=loaded.resolution), grid["offset"])
    old_spec = yaml.safe_load((base/"map.yaml").read_bytes())
    require(not expansion_block(spec["layers"]["alignment"]), "aligned_grid_requires_review")
    require(old_spec["origin"][2] == metadata["origin"][2] == 0, "aligned_grid_requires_review")
    layers = inherit(spec["layers"], original, image, grid["offset"], revision, spec["revision"],
                     old_spec, metadata)
    check_installation(bundle, layers)
    result["metrics"] = receipt.get("metrics", {})
    if not result.get("geometry_verified") and result.get("review_reason"):
        code = result["review_reason"]
        result["review_reason"] = {
            "missing_recheck": "缺少独立复测，请在原图可靠区域开始复测",
            "recheck_needs_base": "复测中脱离原图，请重新采集",
            "recheck_time": "复测时间与采集时间重叠",
            "recheck_drift": "新旧图定位偏差过大，请复查接缝",
            "recheck_trajectory": "复测轨迹范围不足",
            "recheck_coverage": "复测覆盖不足，请扩大复测范围或使用实测控制点",
            "survey_identity": "控制点记录与本次采集、复测或标定不符",
            "control_error": "控制点分布或精度不合格",
            "seam_overlap": "段间共同观测不足",
            "seam_error": "段间接缝偏差过大",
            "duplicate_session": "采集段或复测段重复",
            "duplicate_scan": "发现重复帧，请独立复测",
            "grid_conflict": "新增障碍与原图已确认的空闲区域冲突",
            "empty_grid_delta": "没有新增有效栅格",
            "calibration_changed": "复测标定变化，请重新采集",
        }.get(code, "验收证据不完整，请检查复测段、回访和实测控制点")
    verified = result.pop("geometry_verified") is True
    result.update(layers=_digest(layers), publishable=verified,
                  state="qualified" if verified else "review_only")
    require(not verified or qualified(result), "invalid_geometry_evidence")
    _atomic_json(job/"layers.json", layers)
    _atomic_json(job/"result.json", result)


if __name__ == "__main__":
    directory = Path(sys.argv[1])
    try:
        build(directory)
    except Exception as error:
        # Only a bounded reason code crosses the process boundary, never raw paths.
        code = str(error)
        if len(code) <= 64 and code.isascii() and code.isidentifier():
            _atomic_json(directory/"failure.json", {"reason": code})
        raise
