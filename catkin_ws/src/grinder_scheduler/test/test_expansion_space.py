import cv2
import numpy as np
import pytest
from expansion_reference.expansion_space import reconstruct


def sweep(ground=True, stop=False):
    angle = np.linspace(-1.4, 1.4, 1600)
    x, y = np.meshgrid(np.arange(.05,7,.1),np.arange(.05,6,.1))
    floor = np.column_stack([x.ravel(),y.ravel(),np.full(x.size,-.45)])
    for offset in np.linspace(1,5,18):
        sensor = np.array([2.,offset,0.])
        r = 1.2 if stop else 4.5
        hits = sensor+np.column_stack([r*np.cos(angle),r*np.sin(angle),np.full(len(angle),.15)])
        yield sensor, np.vstack([hits,floor]) if ground else hits


def run(tmp_path, samples):
    image = np.full((60,80),205,np.uint8)
    image[:,:30] = 254
    image[10,10] = 0
    image[20,20] = 205
    path = tmp_path/"preview.pgm"
    assert cv2.imwrite(str(path),image[::-1])
    count = reconstruct(path,(60,30),dict(resolution=.1,origin=[0,0,0]),dict(offset=[0,0]),samples)
    result = cv2.imread(str(path),0)[::-1]
    assert np.array_equal(result[:,:30], image[:,:30])
    return count, result


def test_free_space_needs_ground_parallax_and_continuity(tmp_path):
    assert run(tmp_path,sweep(ground=False))[0] == 0
    assert run(tmp_path,[next(sweep())]*8)[0] == 0
    count, image = run(tmp_path,sweep())
    assert count > 40 and image[30,35] == 254
    assert np.all(image[:,70:] == 205)


def test_occlusion_is_never_cleared(tmp_path):
    _, image = run(tmp_path,sweep(stop=True))
    assert np.all(image[:,33:] == 205)


@pytest.mark.parametrize("legacy", [True,False])
def test_extended_grid_loads_and_plans_in_new_region(tmp_path, legacy):
    from grinder_scheduler.map_grid_utils import SavedMapCache, read_grid_yaml
    from test_planner_preprocessing import fixture, adapter
    # Vehicle and turn margins need a full bay, not a 1.5 m strip.
    image = np.full((120,140),205,np.uint8)
    image[:,:40] = 254
    path = tmp_path/"preview.pgm"
    assert cv2.imwrite(str(path),image[::-1])
    def bay():
        x,y = np.meshgrid(np.arange(.05,13,.1),np.arange(.05,12,.1))
        wall_y = np.linspace(.05,11.95,2400)
        for offset in np.linspace(1,11,50):
            sensor = np.array([3.,offset,0.])
            hits = np.column_stack([np.full_like(wall_y,11.),wall_y,np.full_like(wall_y,.15)])
            yield sensor, np.vstack([hits,np.column_stack([x.ravel(),y.ravel(),np.full(x.size,-.45)])])
    assert reconstruct(path,(120,40),dict(resolution=.1,origin=[0,0,0]),dict(offset=[0,0]),bay()) > 1000
    yaml_path = tmp_path/"map.yaml"
    yaml_path.write_text("image: preview.pgm\nresolution: 0.1\norigin: [0, 0, 0]\n")
    cache = SavedMapCache()
    raster = cache.load("B",str(yaml_path),"",read_grid_yaml)
    grid = cache.grid(raster)
    assert grid[60,65] == 0 and grid[60,135] == -1
    _, info, cfg = fixture()
    info.update(height=120,width=140)
    cfg.work_regions = [dict(region_id="new", enabled=True, start_pose_explicit=False, end_pose_explicit=False,
        points=[dict(x=x,y=y) for x,y in [(4.1,2.),(8.5,2.),(8.5,10.),(4.1,10.)]])]
    if legacy:
        del cfg.work_regions[0]["end_pose_explicit"]
        del cfg.work_regions[0]["start_pose_explicit"]
    cfg.selected_work_region_ids=["new"]
    cfg.current_pose=dict(x=3.,y=6.)
    path = adapter().plan("new", grid, info, cfg)
    assert any(p["x"] > 5. for p in path.points)
    assert all(grid[int(p["y"]/.1),int(p["x"]/.1)] == 0 for p in path.points)


def test_unknown_inside_existing_extent_uses_same_free_space_evidence(tmp_path):
    image = np.full((60,80),205,np.uint8)
    image[:,:30] = 254
    image[10,10] = 0
    path = tmp_path/"preview.pgm"
    assert cv2.imwrite(str(path),image[::-1])
    count = reconstruct(path,image.shape,dict(resolution=.1,origin=[0,0,0]),dict(offset=[0,0]),sweep())
    result = cv2.imread(str(path),0)[::-1]
    assert count > 40 and result[30,35] == 254
    assert np.array_equal(result[:,:30],image[:,:30])
    assert np.all(result[:,70:] == 205)
