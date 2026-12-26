"""Bind a private Super-LIO candidate to the parent application layers."""
import base64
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
from super_lio_expansion import candidate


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


def build(job):
    spec = json.loads((job/"input.json").read_bytes())
    request = {key: spec[key] for key in
               ("map", "parent", "revision", "assets", "segments", "tests", "automatic", "free_space")
               if key in spec}
    request.update(schema=1, job=job.name)
    _atomic_json(job/"geometry-request.json", request)
    receipt_id = candidate.build(job, request)
    finalize(job, spec, request, receipt_id)


def finalize(job, spec, request, receipt_id):
    receipt = json.loads((job/"geometry.json").read_bytes())
    require(receipt["schema"] == 1 and receipt["request"] == _digest(request)
            and _digest(receipt) == receipt_id, "geometry_receipt_changed")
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
    candidate.verify_frame(original, read_grid_yaml(base/"map.yaml"), image,
                           dict(origin=[loaded.origin_x, loaded.origin_y, metadata["origin"][2]],
                                resolution=loaded.resolution), grid["offset"])
    old_spec = yaml.safe_load((base/"map.yaml").read_bytes())
    require(not expansion_block(spec["layers"]["alignment"]), "aligned_grid_requires_review")
    require(old_spec["origin"][2] == metadata["origin"][2] == 0, "aligned_grid_requires_review")
    layers = inherit(spec["layers"], original, image, grid["offset"], revision, spec["revision"],
                     old_spec, metadata)
    check_installation(bundle, layers)
    result["metrics"] = receipt.get("metrics", {})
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
