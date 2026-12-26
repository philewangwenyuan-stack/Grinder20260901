"""Run after a target build with GRINDER_EXPANSION_BACKEND=cpp; no ROS or motors."""
from unittest.mock import patch

import cv2
import numpy as np
import pytest
from scipy.spatial import cKDTree

from grinder_scheduler import expansion_backend as backend
from grinder_scheduler import expansion_replay as replay
from grinder_scheduler.expansion_assets import extend_grid, Cloud
from grinder_scheduler.map_asset_revision import compute_map_asset_revision
import test_expansion_validation as validation
import test_expansion_space as space

cpp = backend.native
pytestmark = pytest.mark.skipif(cpp is None, reason="requires the built _grinder_expansion extension")


def reference(fn, *args, **kwargs):
    with patch.object(backend, "native", None), patch.object(backend, "name", "python"):
        return fn(*args, **kwargs)


def test_registration_and_local_pose_solver():
    rng = np.random.RandomState(123)
    base = rng.uniform(-3, 3, (400, 3))
    frame = base + [.018, -.012, .002]
    pivot = np.array([1.5, -2.])
    old, new = {}, {}
    a, mask = replay.match(cKDTree(base), frame, pivot, old)
    b, selected = cpp.Index(base).match(frame, pivot, new)
    np.testing.assert_array_equal(mask, selected)
    np.testing.assert_allclose(a, b, atol=1e-10)
    np.testing.assert_allclose(old["spread"], new["spread"], atol=1e-10)
    assert old["rms"] == pytest.approx(new["rms"])
    anchors = [rng.normal(0, .01, 3) if i%7==0 else None for i in range(22)]
    edges = rng.normal(0, .01, (21, 3))
    np.testing.assert_allclose(replay.solve(anchors, edges), reference(replay.solve, anchors, edges), atol=1e-12)
    with pytest.raises(ValueError, match="unanchored"):
        replay.solve([None]+anchors[1:], edges)


def test_ambiguous_and_degenerate_geometry():
    points = np.random.RandomState(12).uniform(-2, 2, (120, 3))
    with pytest.raises(ValueError, match="ambiguous"):
        cpp.Index(np.vstack((points, points+[7, 0, 0]))).check_alias(points)
    line = np.zeros((120, 3))
    line[:, 0] = np.arange(120)*.1
    with pytest.raises(ValueError, match="degenerate"):
        cpp.Index(line).match(line, np.zeros(2), {})


def test_new_voxels_use_floor_and_first_point():
    parts = [np.array([[x, .01, .02] for x in (-.16, -.08, -.001, 0., .079, .08, .16)], "f4")]
    parts.append(parts[0][::-1].copy())
    np.testing.assert_array_equal(backend.merge(parts), reference(backend.merge, parts))
    votes = cpp.Support()
    for i in range(3):
        votes.add(np.repeat([[.01, .02, .03]], 20, axis=0), np.array([i*.2, 0.]))
        if i<2:
            assert not len(votes.stable())
    np.testing.assert_allclose(votes.stable(), [[.01, .02, .03]])


def test_replay_both_backends_and_immutable_parent():
    case = validation.Validation()
    case.setUp()
    try:
        case.record()
        revision = compute_map_asset_revision(case.base)
        out = case.out.parent/"reference"
        expected = reference(replay.run, case.base, case.capture, out)
        actual = replay.run(case.base, case.capture, case.out)
        assert actual["compute_backend"] == "cpp"
        assert actual["grid"] == expected["grid"]
        for a,b in zip(actual["frames"], expected["frames"]):
            np.testing.assert_allclose(a["map_from_imu"], b["map_from_imu"], atol=1e-9)
        for key in ("loc", "plan"):
            original = Cloud(case.base/(key+"_map.pcd"))
            name = "preview_"+key+".pcd"
            result = Cloud(case.out/name)
            assert result.rows[:len(original.rows)].tobytes() == original.rows.tobytes()
            np.testing.assert_allclose(result.points, Cloud(out/name).points, atol=1e-6)
        assert compute_map_asset_revision(case.base) == revision
    finally:
        case.doCleanups()


@pytest.mark.parametrize("yaw", [0., .32, -1.1])
def test_negative_growth_preserves_world_and_pixels(tmp_path, yaw):
    base = tmp_path/"map"
    base.mkdir()
    original = np.arange(200, dtype=np.uint8).reshape(10,20)
    assert cv2.imwrite(str(base/"map.pgm"),original)
    (base/"map.yaml").write_text("resolution: 0.1\norigin: [1.1, 2.2, %s]\n"%yaw)
    points = np.array([[-1.13,-2.12,.1], [4.61,3.72,.13], [1.14,2.27,.14]])
    out, other = tmp_path/"cpp", tmp_path/"ref"
    out.mkdir()
    other.mkdir()
    assert extend_grid(base,out,points) == reference(extend_grid,base,other,points)
    np.testing.assert_array_equal(cv2.imread(str(out/"preview.pgm"),0),cv2.imread(str(other/"preview.pgm"),0))


@pytest.mark.parametrize("options", [{}, {"ground": False}, {"stop": True}])
def test_clearance_and_occlusion(tmp_path, options):
    count, result = space.run(tmp_path, space.sweep(**options))
    expected, image = reference(space.run, tmp_path, space.sweep(**options))
    assert count == expected
    np.testing.assert_array_equal(result, image)

