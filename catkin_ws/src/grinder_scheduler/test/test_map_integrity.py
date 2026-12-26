"""Offline regressions for fixed-frame expansion and motion gates."""
import json
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from expansion_reference.expansion_assets import extend_grid
from grinder_scheduler.map_asset_revision import ASSET_FILES, get_or_compute_map_asset_revision
from grinder_scheduler.map_expansion import WheelEvidence, speed_limit
from grinder_scheduler.map_grid_utils import SavedMapCache, read_grid_yaml


@pytest.mark.parametrize("origin", ["[]", "[1, 2]", "[1, .nan, 0]", "[0, 0, 0.2]"])
def test_invalid_geometry_never_defaults_to_zero(tmp_path, origin):
    path = tmp_path/"map.yaml"
    path.write_text("resolution: 0.1\norigin: "+origin)
    with pytest.raises(ValueError):
        read_grid_yaml(path)


def test_two_extensions_preserve_legacy_block_coordinates(tmp_path):
    root = tmp_path
    pixels = np.array([[0, 205], [254, 0]], np.uint8)
    assert cv2.imwrite(str(root/"map.pgm"), pixels)
    (root/"map.yaml").write_text("image: map.pgm\nresolution: 0.5\norigin:\n- -3\n- 2\n- 0\n")
    cache = SavedMapCache()
    for i in range(3):
        raster = cache.load("B", str(root/"map.yaml"), "", read_grid_yaml)
        x = round((-3-raster.origin_x)/.5)
        y = round((2-raster.origin_y)/.5)
        assert (raster.origin_x+x*.5, raster.origin_y+y*.5) == (-3, 2)
        assert np.array_equal(raster.image[::-1][y:y+2,x:x+2], pixels[::-1])
        if i == 2:
            break
        out = tmp_path/str(i)
        out.mkdir()
        extend_grid(root, out, np.array([[-5-i, -2-i], [5+i, 5+i]]))
        (out/"preview.pgm").rename(out/"map.pgm")
        (out/"map.yaml").write_text((out/"preview.yaml").read_text().replace("preview.pgm", "map.pgm"))
        root = out


def test_manifest_cannot_hide_same_size_replacement(tmp_path):
    for name in ASSET_FILES:
        (tmp_path/name).write_bytes(b"one")
    digest = get_or_compute_map_asset_revision(tmp_path)
    (tmp_path/"map_info.json").write_text(json.dumps(dict(assetRevision=digest)))
    assert get_or_compute_map_asset_revision(tmp_path) == digest
    (tmp_path/"new").write_bytes(b"two")
    (tmp_path/"new").replace(tmp_path/"loc_map.pcd")
    with pytest.raises(ValueError):
        get_or_compute_map_asset_revision(tmp_path)


def test_distinct_stopped_feedback_and_speed_cap():
    wheels = WheelEvidence()
    msg = SimpleNamespace(target_left_wheel_speed=0, target_right_wheel_speed=0,
                          feedback_left_wheel_speed=0, feedback_right_wheel_speed=0,
                          feedback_valid=True)
    def sample(t, stamp):
        msg.header = SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda: stamp))
        wheels.observe(msg, t, t)
    sample(1, 1)
    sample(1.2, 1)
    sample(1.4, 1)
    assert not wheels.stopped(1.4)
    sample(1.4, 1.4)
    sample(1.6, 1.6)
    assert wheels.stopped(1.6)
    assert not wheels.fresh(2.2)
    msg.target_right_wheel_speed = 1
    sample(2.2, 2.2)
    assert not wheels.stopped(2.2)
    assert speed_limit(0) == speed_limit(9) == .15
    assert speed_limit(.08) == .08
    assert np.isnan(speed_limit(float("inf")))
