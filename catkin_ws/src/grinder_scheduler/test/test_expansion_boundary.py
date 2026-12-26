"""Super-LIO owns geometry. Only the scheduler may install layers and publish."""
import json
import os
from pathlib import Path
import subprocess
import sys
import unittest

import cv2
import numpy as np
import yaml

import test_expansion_validation as fixtures
from grinder_scheduler.expansion_candidate import finalize, verify_frame
from grinder_scheduler.map_publications import _atomic_json, _digest
from expansion_reference import candidate, contract


class Boundary(unittest.TestCase):
    setUp = fixtures.Validation.setUp
    record = fixtures.Validation.record

    def test_independent_worker_and_tamper_rejection(self):
        self.record()
        self.out.mkdir()
        request = dict(schema=1, job=self.out.name, map="m", parent="v1", assets=str(self.base),
                       revision=self.session["map_revision"], segments=[str(self.capture)])
        _atomic_json(self.out/"geometry-request.json", request)
        src = Path(candidate.__file__).resolve().parents[1]
        env = dict(os.environ, PYTHONPATH=os.pathsep.join([str(src), str(src.parent/"src")]),
                   OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
        subprocess.run([sys.executable, "-B", "-m", "expansion_reference.candidate", str(self.out)],
                       cwd=self.out, env=env, check=True, timeout=60)
        path = self.out/"geometry.json"
        receipt = json.loads(path.read_bytes())
        self.assertEqual(receipt["request"], _digest(request))
        result = receipt["result"]
        self.assertNotIn("layers", result)
        self.assertNotIn("publishable", result)
        self.assertFalse(result["geometry_verified"])
        self.assertEqual(contract.compute_map_asset_revision(self.base), request["revision"])
        self.assertEqual(contract.compute_map_asset_revision(self.out/"bundle"), result["asset"])
        self.assertTrue(all(v > 0 for v in result["grid"]["offset"]))
        digest = _digest(receipt)
        for field, value in (("schema", 2), ("request", "stale")):
            _atomic_json(path, dict(receipt, **{field: value}))
            with self.assertRaisesRegex(ValueError, "geometry_receipt_changed"):
                finalize(self.out, request, request, digest)
        _atomic_json(path, receipt)
        with self.assertRaisesRegex(ValueError, "geometry_identity_changed"):
            finalize(self.out, dict(request, parent="v2"), request, digest)
        with (self.out/"bundle"/"loc_map.pcd").open("ab") as handle:
            handle.write(b"x")
        with self.assertRaisesRegex(ValueError, "candidate_changed"):
            finalize(self.out, request, request, digest)
        for name in ("layers.json", "result.json"):
            self.assertFalse((self.out/name).exists())

    def test_old_rectangle_and_world_frame_are_immutable(self):
        old = yaml.safe_load((self.base/"map.yaml").read_bytes())
        original = cv2.imread(str(self.base/"map.pgm"), 0)
        image = np.pad(original, ((0, 2), (3, 0)), constant_values=205)
        new = dict(old, origin=[-.3, -.2, 0])
        def check(metadata):
            verify_frame(original, old, image, metadata, (3, 2))
        check(new)
        for bad in (dict(new, resolution=.11), dict(new, origin=[-.29, -.2, 0]),
                    dict(new, origin=[-.3, -.2, .01])):
            with self.assertRaisesRegex(ValueError, "reload_frame_changed"):
                check(bad)
        image[0, 3] ^= 1
        with self.assertRaisesRegex(ValueError, "reload_frame_changed"):
            check(new)

    def test_reconstruction_rechecks_sealed_content(self):
        from expansion_reference.expansion_space import observations
        from expansion_reference.expansion_record import checkpoint
        self.record()
        path = self.capture/"session.json"
        session = json.loads(path.read_bytes())
        report = dict(session=session.pop("checksum"))
        session["frames"][0]["stamp_ns"] += 1
        _atomic_json(path, dict(session, checksum=report["session"]))
        with self.assertRaisesRegex(ValueError, "unsealed"):
            next(observations([self.capture], [report]))
        checkpoint(self.capture, session)
        with self.assertRaisesRegex(ValueError, "stale_segment"):
            next(observations([self.capture], [report]))

def test_only_unknown_cells_can_be_filled_in_parent():
    original = np.array([[0,205,254],[205,1,255]],np.uint8)
    child = np.array([[0,254,254],[0,1,255]],np.uint8)
    spec = dict(origin=[1.,-2.,0],resolution=.1)
    verify_frame(original,spec,child,spec,(0,0))
    for xy, value in [((0,0),254),((0,2),0),((1,1),254),((0,1),7)]:
        changed = child.copy()
        changed[xy] = value
        with np.testing.assert_raises(ValueError):
            verify_frame(original,spec,changed,spec,(0,0))
