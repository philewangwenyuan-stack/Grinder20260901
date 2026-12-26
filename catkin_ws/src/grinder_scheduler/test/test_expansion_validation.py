import json
import queue
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np
import yaml
from scipy.spatial import cKDTree

from expansion_reference.expansion_assets import Cloud, extend_grid
from expansion_reference.expansion_record import append, check_frame, checkpoint, enqueue, ready
from expansion_reference.expansion_replay import check_alias, match, run
from grinder_scheduler.map_asset_revision import compute_map_asset_revision


def meta(x, seq=2):
    identity = "1 0 0 0 0 1 0 0 0 0 1 0"
    return dict(sample_sequence=str(seq), base_only="true", kf_updates_finite="true", converged="true",
                inlier_ratio=".8", valid_correspondences="90", fitness_m2=".002",
                imu_from_lidar=identity, imu_from_base=identity,
                map_from_imu="1 0 0 %s 0 1 0 0 0 0 1 0" % x)


class Validation(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.base, self.capture, self.out = [Path(tmp.name)/n for n in ("base", "capture", "out")]
        self.base.mkdir()
        self.capture.mkdir()
        rng = np.random.RandomState(20)
        self.points = rng.uniform([0, 0, .1], [6, 6, .5], (150, 3)).astype("f4")
        self.novel = rng.uniform([-4, -4, .1], [-1, -1, .5], (100, 3)).astype("f4")
        for name in ("loc", "plan"):
            pts = self.points if name == "loc" else self.points[::-1]
            (self.base/(name+"_map.pcd")).write_bytes(
                b"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 150\nHEIGHT 1\n"
                b"POINTS 150\nDATA binary\n" + pts.tobytes())
        (self.base/"map.yaml").write_text("image: map.pgm\nresolution: 0.1\norigin: [0,0,0]\n")
        cv2.imwrite(str(self.base/"map.pgm"), np.arange(100, dtype="uint8").reshape(10, 10))
        self.session = dict(map_id="m", map_revision=compute_map_asset_revision(self.base),
                            frames=[], state="recording", schema=1, reason="", publication="v1")

    def record(self, end=0):
        for i, x in enumerate([0, .15, .3, .5, .7, .5, .3, .15, end]):
            cloud = np.vstack((self.points, self.novel, [[-8-i, 0, .1]]))-[x, 0, 0]
            append(self.capture, self.session, (i+1)*200000000, meta(x+.015, i+1), cloud.astype("f4"))
        self.session["state"] = "sealed"
        checkpoint(self.capture, self.session)

    def test_banded_matches_dense_with_unanchored_middle(self):
        from expansion_reference.expansion_replay import solve
        rng = np.random.RandomState(42)
        for n in (1, 2, 19, 96):
            steps = rng.randn(n-1,3)*.01
            anchors = [rng.randn(3)*.03 if i in (0,n-1) or i%13==0 else None for i in range(n)]
            mask = [i for i,v in enumerate(anchors) if v is not None]
            rows = np.vstack([3*np.eye(n)[mask],np.diff(np.eye(n),axis=0)])
            rhs = np.vstack([3*np.array([anchors[i] for i in mask]),steps])
            np.testing.assert_allclose(solve(anchors,steps),np.linalg.lstsq(rows,rhs,rcond=None)[0],
                                       rtol=1e-10,atol=1e-12)

    def test_in_memory_additions_equal_pcd_roundtrip(self):
        self.record()
        run(self.base,self.capture,self.out)
        extras = {"loc":[], "plan":[]}
        staging = self.out.parent/"compact"
        run(self.base,self.capture,staging,additions=extras)
        for name in extras:
            preview = "preview_"+name+".pcd"
            assert not (staging/preview).exists()
            count = len(Cloud(self.base/(name+"_map.pcd")).rows)
            np.testing.assert_array_equal(extras[name][0], Cloud(self.out/preview).points[count:])

    def test_same_parent_indexes_preserve_each_segment(self):
        from expansion_reference.expansion_replay import ReplayBase
        from grinder_scheduler.map_asset_revision import compute_map_asset_revision
        self.record()
        expected = {"loc": [], "plan": []}
        run(self.base, self.capture, self.out, additions=expected)
        parent = ReplayBase(self.base, compute_map_asset_revision(self.base))
        actual = {"loc": [], "plan": []}
        trees = [parent.index(k) for k in expected]
        for i in range(2):
            run(self.base, self.capture, self.out.parent/("shared%d" % i), additions=actual, parent=parent)
            for k, tree in zip(expected, trees):
                self.assertIs(tree, parent.index(k))
                np.testing.assert_array_equal(expected[k][0], actual[k][i])
        self.assertFalse((self.out.parent/"shared0"/"preview.pgm").exists())
        with patch("expansion_reference.expansion_replay.compute_map_asset_revision",
                   side_effect=AssertionError("rehashed shared parent")):
            run(self.base, self.capture, self.out.parent/"shared2", additions=actual, parent=parent)
        parent.revision = "stale"
        with self.assertRaisesRegex(ValueError, "parent_changed"):
            run(self.base, self.capture, self.out.parent/"stale", additions=actual, parent=parent)
        parent.revision = self.session["map_revision"]
        yaml_path = self.base/"map.yaml"
        yaml_path.write_bytes(yaml_path.read_bytes().replace(b"0.1", b"0.2"))
        with self.assertRaisesRegex(ValueError,"parent_changed"):
            parent.check(self.base)

    def test_fixed_parent_and_revisit(self):
        self.record()
        report = run(self.base, self.capture, self.out,
                     [dict(frame=0, imu_xyz=[2, 1, .3], map_xyz=[2, 1, .3])])
        before, after = report["controls"]["max_m"]
        self.assertAlmostEqual(.015, before)
        self.assertLess(after, .005)
        self.assertEqual("review_only", report["state"])
        self.assertFalse(report["publishable"])
        self.assertEqual({}, report["frames"][0]["delta"])
        self.assertGreater(report["frames"][1]["delta"]["matches"], 60)
        self.assertLess(report["frames"][0]["verified"]["rms"], .005)
        self.assertEqual(compute_map_asset_revision(self.base), self.session["map_revision"])
        for name in ("loc", "plan"):
            original = Cloud(self.base/(name+"_map.pcd"))
            preview = Cloud(self.out/("preview_"+name+".pcd"))
            self.assertEqual(original.rows.tobytes(), preview.rows[:150].tobytes())
            self.assertGreater(preview.points[:, 0].min(), -5)
        self.assertFalse((self.out/"map.yaml").exists())

    def test_local_only_middle_is_constrained_by_return(self):
        self.session["segment"] = self.capture.name
        for i, x in enumerate([0,.15,.3,.5,.7,.5,.3,.15,0]):
            info = meta(x+.015, i+1)
            pts = np.vstack((self.points, self.novel))
            if 3 <= i <= 5:
                pts = self.novel
                info.update(base_only="false", tracking_segment=self.capture.name)
            append(self.capture, self.session, (i+1)*200000000, info,
                   (pts-[x,0,0]).astype("f4"))
        self.session["state"] = "sealed"
        checkpoint(self.capture,self.session)
        report = run(self.base,self.capture,self.out)
        self.assertEqual(3,report["local_frames"])
        self.assertEqual({},report["frames"][4]["base"])
        self.assertLess(abs(report["frames"][4]["map_from_imu"][0][3]-.7),.01)
        self.assertEqual(compute_map_asset_revision(self.base), self.session["map_revision"])

    def test_rotated_negative_and_unknown(self):
        (self.base/"map.yaml").write_text("resolution: 0.1\norigin: [1,2,1.5707963267948966]\n")
        self.out.mkdir()
        grid = extend_grid(self.base, self.out, np.array([[1.25, 1.85, .1]]))
        self.assertEqual(grid["offset"], [2, 3])
        spec = yaml.safe_load((self.out/"preview.yaml").read_bytes())
        np.testing.assert_allclose(spec["origin"], [1.3, 1.8, np.pi/2])
        image = cv2.imread(str(self.out/"preview.pgm"), 0)
        np.testing.assert_array_equal(image[:10, 2:], np.arange(100).reshape(10, 10))
        self.assertEqual(205, image[-1, 1])
        self.assertEqual(0, image[-1, 0])

    def test_time_quality_and_overload(self):
        pending = queue.Queue(1)
        faults = []
        enqueue(pending, None, None, faults.append)
        enqueue(pending, None, None, faults.append)
        self.assertEqual(["overload"], faults)
        old = dict(stamp_ns=100, meta=meta(0, 1))
        with self.assertRaisesRegex(ValueError, "sample_gap"):
            check_frame(old, 101, meta(0, 3))
        for stamp, data in [(99, meta(0)), (1000000000, meta(0)), (101, meta(3)),
                            (101, dict(meta(0), base_only="false")),
                            (101, dict(meta(0), imu_from_base=meta(1)["map_from_imu"]))]:
            with self.assertRaises(ValueError):
                check_frame(old, stamp, data)
        status = dict(self.session, state="READY", ready="true", quality_valid="true")
        self.assertTrue(ready(status, self.session, .1))
        self.assertFalse(ready(status, self.session, .6))
        self.assertFalse(ready(dict(status, map_revision="other"), self.session, .1))
        with patch("expansion_reference.expansion_record.shutil.disk_usage") as disk:
            disk.return_value.free = 0
            with self.assertRaisesRegex(ValueError, "disk_low"):
                append(self.capture, self.session, 100, meta(0), self.points)
        self.assertEqual([], self.session["frames"])

    def test_no_self_or_ambiguous_match(self):
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            check_alias(cKDTree(np.vstack((self.points, self.points+[7, 0, 0]))), self.points)
        line = np.column_stack([np.arange(50), np.zeros((50, 2))])
        with self.assertRaisesRegex(ValueError, "degenerate"):
            match(cKDTree(line), line, np.zeros(2), {})

    def test_parent_change_or_unsealed_session_never_creates_preview(self):
        self.record()
        (self.base/"map.yaml").write_text("resolution: 0.2")
        with self.assertRaisesRegex(ValueError, "parent_changed"):
            run(self.base, self.capture, self.out)
        self.assertEqual(["report.json"], [item.name for item in self.out.iterdir()])

    def test_conflicting_free_cell_is_preserved(self):
        cv2.imwrite(str(self.base/"map.pgm"), np.full((10, 10), 254, dtype=np.uint8))
        self.out.mkdir()
        result = extend_grid(self.base, self.out, np.array([[.2, .2, .2]]))
        self.assertEqual(1, result["conflicts"])
        self.assertTrue(np.all(cv2.imread(str(self.out/"preview.pgm"), 0) == 254))

    def test_incomplete_and_corrupt(self):
        checkpoint(self.capture, self.session)
        with self.assertRaisesRegex(ValueError, "unsealed"):
            run(self.base, self.capture, self.out)
        self.record()
        (self.capture/"000000.npy").write_bytes(b"broken")
        with self.assertRaisesRegex(ValueError, "frame_checksum"):
            run(self.base, self.capture, self.out.parent/"out2")
        self.assertEqual("failed", json.loads((self.out/"report.json").read_bytes())["state"])

    def test_no_return(self):
        self.record(.35)
        self.session["frames"] = self.session["frames"][:7]
        checkpoint(self.capture, self.session)
        with self.assertRaisesRegex(ValueError, "missing_revisit"):
            run(self.base, self.capture, self.out)
