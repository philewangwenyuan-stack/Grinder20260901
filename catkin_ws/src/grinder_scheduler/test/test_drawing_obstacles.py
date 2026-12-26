"""Offline drawing contracts. No hardware, ROS node or map-server changes."""
import hashlib
import struct
import sys
import tempfile
from copy import deepcopy
from pathlib import Path

import numpy as np
import pytest
from google.protobuf.json_format import ParseDict

ROOT=Path(__file__).resolve().parents[4]
sys.path.insert(0,str(ROOT/'catkin_ws/src/grinder_scheduler/src'))
sys.path.insert(0,str(ROOT/'third_party/sl_linka/sdk/python'))
from sl_link.message_gen import sl_link_pb2 as pb
from grinder_scheduler.drawing_obstacles import DrawingStore, validate_payload, foundation_mask, path_avoids_foundations, same_geometry


def binding():
    return dict(width=100,height=100,resolution=.1,origin_x=0.,origin_y=0.,frame_id='map',map_revision='raw-one')


def test_map_chunk_float_origin_round_trip_does_not_invalidate_fixed_drawing():
    canonical=dict(binding(),origin_x=-11.15,origin_y=-43.6)
    wire=dict(canonical)
    for key in ('resolution','origin_x','origin_y','heading_deg'):
        wire[key]=struct.unpack('<f',struct.pack('<f',canonical.get(key,0)))[0]
    assert abs(wire['origin_y']-canonical['origin_y'])>1e-6
    assert same_geometry(wire,canonical)
    assert same_geometry(canonical,wire)
    store=DrawingStore();value=payload()
    value['info']['binding']=wire
    transform=value['info']['transform']
    transform.update(tx_m=canonical['origin_x'],ty_m=canonical['origin_y'])
    for p in transform['control_points']:
        p['map_x_m']+=canonical['origin_x'];p['map_y_m']+=canonical['origin_y']
    for p in value['foundations'][0]['points']:
        p['x']+=canonical['origin_x'];p['y']+=canonical['origin_y']
    response=upload(store,value,map_binding=canonical)
    assert response.complete and response.result==pb.RESULT_SUCCESS
    assert not any(c['code']=='MAP_CHANGED' for c in validate_payload(value,canonical))
    store.prepare_save('map-one','map-one','draft-one',1,canonical,'save-wire')
    store.finish_save('map-one',canonical,pb.MapSaveResponse(result=pb.RESULT_SUCCESS,map_id='map-one'))
    assert store.layer('map-one',canonical)['info']['status']==pb.DRAWING_PUBLISHED


@pytest.mark.parametrize('change',[
    dict(width=101),dict(height=99),dict(resolution=.051),dict(origin_x=-11.10),
    dict(origin_y=-43.60002),dict(heading_deg=.01),dict(frame_id='odom'),dict(map_revision='replaced')])
def test_real_geometry_or_asset_change_still_invalidates_drawing(change):
    base=dict(binding(),origin_x=-11.15,origin_y=-43.6)
    assert not same_geometry(base,dict(base,**change))


@pytest.mark.parametrize('value',[float('nan'),float('inf'),float('-inf')])
def test_non_finite_geometry_never_compares_equal(value):
    assert not same_geometry(dict(binding(),origin_y=value),dict(binding(),origin_y=value))


def test_large_coordinate_float_alias_does_not_hide_physical_map_shift():
    left=1000000.01;right=1000000.02
    assert struct.pack('<f',left)==struct.pack('<f',right)
    assert not same_geometry(dict(binding(),origin_y=left),dict(binding(),origin_y=right))


def payload():
    return dict(info=dict(layer_id='drawing-one',source_file='基础.dxf',source_sha256='a'*64,binding=binding(),
        transform=dict(scale=1.,measured_scale=1.,rms_m=.03,scale_locked=True,
        control_points=[dict(drawing_x_mm=x*1000,drawing_y_mm=y*1000,map_x_m=x,map_y_m=y) for x,y in [(0,0),(9,0),(0,9)]])),
        foundations=[dict(region_id='drawing:one',name='J-1',source='drawing',subtype='foundation',enabled=True,closed=True,
            inflation_m=.3,points=[dict(x=x,y=y) for x,y in [(4,4),(5,4),(5,5),(4,5)]])])


def upload(store, value=None, draft_id='draft-one', expected=0, split=300, map_binding=None):
    message=pb.DrawingLayerPayload();ParseDict(value or payload(),message)
    data=message.SerializeToString();chunks=[data[i:i+split] for i in range(0,len(data),split)]
    result=None
    for i in reversed(range(len(chunks))):
        r=pb.DrawingDraftRequest(request_id='upload',map_id='map-one',operation=pb.DRAWING_UPLOAD,draft_id=draft_id,
            data=chunks[i],chunk_index=i,total_chunks=len(chunks),payload_sha256=hashlib.sha256(data).hexdigest(),expected_layer_version=expected)
        result=store.request(r,pb,map_binding or binding())
    return result


def commit(store, request_id='save-one'):
    assert store.prepare_save('map-one','map-one','draft-one',1,binding(),request_id) is None
    response=pb.MapSaveResponse(result=pb.RESULT_SUCCESS,map_id='map-one')
    store.finish_save('map-one',binding(),response)
    return response


def test_vectors_survive_restart_without_creating_rasters():
    with tempfile.TemporaryDirectory() as root:
        store=DrawingStore(root);r=upload(store)
        assert r.complete and r.result==pb.RESULT_SUCCESS
        response=commit(store)
        assert response.drawing_layer_version==1
        restored=DrawingStore(root).layer('map-one',binding())
        region=restored['foundations'][0]
        assert region['source']=='drawing' and region['inflation_m']==pytest.approx(.3)
        assert restored['info']['source_file']=='基础.dxf'
        assert all(p.suffix=='.json' for p in Path(root).rglob('*') if p.is_file())


def test_cancel_draft_preserves_published_layer():
    store=DrawingStore();upload(store);commit(store)
    original=store.layer('map-one')
    value=payload();value['foundations'][0]['inflation_m']=1.0
    assert upload(store,value,draft_id='edit',expected=1).complete
    store.request(pb.DrawingDraftRequest(map_id='map-one',draft_id='edit',operation=pb.DRAWING_DISCARD),pb,binding())
    assert store.layer('map-one')==original


def test_stale_requires_version_bound_explicit_task_bypass():
    store=DrawingStore();upload(store);commit(store)
    changed=dict(binding(),map_revision='raw-two')
    assert store.layer('map-one',changed)['info']['status']==pb.DRAWING_STALE
    with pytest.raises(ValueError):store.effective('map-one','task-one',changed)
    store.authorize('map-one','task-one',True,1,changed)
    assert store.effective('map-one','task-one',changed)[0]==[]
    with pytest.raises(ValueError):store.effective('map-one','task-two',changed)
    with pytest.raises(ValueError):store.authorize('map-one','task-one',True,2,changed)


def test_matching_saved_asset_recovers_transient_geometry_invalidation():
    store=DrawingStore();upload(store);commit(store)
    before=store.layer('map-one')
    assert store.layer('map-one',dict(binding(),width=0))['info']['status']==pb.DRAWING_STALE
    recovered=store.layer('map-one',binding())
    assert recovered['info']['status']==pb.DRAWING_PUBLISHED
    assert recovered['info']['stale_reason']==''
    assert recovered['foundations']==before['foundations']
    assert recovered['info']['transform']==before['info']['transform']
    assert recovered['info']['version']==before['info']['version']


def test_geometry_recovery_survives_store_restart_without_changing_drawing():
    with tempfile.TemporaryDirectory() as root:
        store=DrawingStore(root);upload(store);commit(store)
        before=store.layer('map-one')
        store.layer('map-one',dict(binding(),width=0))
        restarted=DrawingStore(root)
        assert restarted.layer('map-one')['info']['status']==pb.DRAWING_STALE
        recovered=restarted.layer('map-one',binding())
        assert recovered['info']['status']==pb.DRAWING_PUBLISHED
        assert recovered['foundations']==before['foundations']
        assert recovered['info']['version']==before['info']['version']
        assert DrawingStore(root).layer('map-one')['info']['status']==pb.DRAWING_PUBLISHED


def test_changed_or_unknown_asset_revision_does_not_recover_geometry_invalidation():
    store=DrawingStore();upload(store);commit(store)
    store.layer('map-one',dict(binding(),width=0))
    for revision in ('', 'new-raw'):
        assert store.layer('map-one',dict(binding(),map_revision=revision))['info']['status']==pb.DRAWING_STALE
    store.invalidate('map-one','原始地图已替换，请重新对齐')
    assert store.layer('map-one',binding())['info']['status']==pb.DRAWING_STALE


def test_display_angle_does_not_stale_world_coordinates():
    store=DrawingStore();upload(store);commit(store)
    assert store.layer('map-one',dict(binding(),app_rotation_deg=90,map_version=55))['info']['status']==pb.DRAWING_PUBLISHED


def test_pending_commit_blocks_start_and_commit_retries_are_idempotent():
    store=DrawingStore();upload(store)
    store.prepare_save('map-one','map-one','draft-one',1,binding(),'save-one')
    with pytest.raises(ValueError):store.authorize('map-one','task',False,0,binding())
    result=pb.MapSaveResponse(result=pb.RESULT_SUCCESS,map_id='map-one')
    store.finish_save('map-one',binding(),result)
    cached=store.prepare_save('map-one','map-one','draft-one',1,binding(),'save-one')
    assert pb.MapSaveResponse.FromString(cached).drawing_layer_version==1


def test_draft_is_rejected_on_wrong_map_or_changed_geometry():
    store=DrawingStore();r=upload(store);assert r.complete
    with pytest.raises(ValueError):store.draft('another-map','draft-one',1,binding())
    with pytest.raises(ValueError):store.draft('map-one','draft-one',1,dict(binding(),resolution=.2))


@pytest.mark.parametrize('mutate,code',[
    (lambda p:p['foundations'][0].update(points=[dict(x=1,y=1)]),'INVALID_POLYGON'),
    (lambda p:p['foundations'][0]['points'][0].update(x=float('nan')),'INVALID_POLYGON'),
    (lambda p:p['foundations'][0].update(points=[dict(x=x,y=y) for x,y in [(1,1),(3,3),(1,3),(3,1)]]),'SELF_INTERSECTION'),
    (lambda p:p['info']['transform'].update(rms_m=.21),'REGISTRATION'),
    (lambda p:p['info']['transform'].update(measured_scale=1.02),'REGISTRATION'),
    (lambda p:p['info']['transform'].update(control_points=[]),'CONTROL_POINTS'),
    (lambda p:p['foundations'][0].update(inflation_m=-.1),'INVALID_POLYGON'),
    (lambda p:p['foundations'][0].update(points=[dict(x=x,y=y) for x,y in [(20,20),(21,20),(21,21),(20,21)]]),'OUTSIDE_MAP')])
def test_invalid_drawing_is_blocked(mutate,code):
    value=payload();mutate(value)
    assert code in [c['code'] for c in validate_payload(value,binding())]


def test_empty_selection_does_not_delete_but_explicit_removal_can():
    value=payload();value['foundations']=[]
    assert any(c['code']=='EMPTY_LAYER' for c in validate_payload(value,binding()))
    value['remove_layer']=True
    assert validate_payload(value,binding())==[]


def test_inflated_mask_is_transient_and_ignore_is_skipped():
    value=payload();base=np.zeros((100,100),dtype=np.int16);copy=base.copy()
    mask=foundation_mask(base.shape,binding(),value['foundations'])
    assert np.array_equal(base,copy) and mask[45,45] and mask[38,45]
    value['foundations'][0]['drawing_action']=1
    assert not np.any(foundation_mask(base.shape,binding(),value['foundations']))


def test_collision_checks_entire_segments_and_rotated_footprint():
    mask=foundation_mask((100,100),binding(),payload()['foundations'])
    assert not path_avoids_foundations([dict(x=2,y=4.5),dict(x=7,y=4.5)],mask,binding())
    assert path_avoids_foundations([dict(x=2,y=2),dict(x=7,y=2)],mask,binding())
    assert not path_avoids_foundations([dict(x=3,y=3.5),dict(x=6,y=3.5)],mask,binding(),footprint=[(-.2,-.2),(1.2,-.2),(1.2,.6),(-.2,.6)])


def test_partial_outside_polygon_is_not_vertex_clamped_to_map_edge():
    value=payload();value['foundations'][0]['points']=[dict(x=x,y=y) for x,y in [(-5,4),(2,4),(2,5),(-5,5)]]
    assert any(c['code']=='PARTIAL_OUTSIDE' for c in validate_payload(value,binding()))
    mask=foundation_mask((100,100),binding(),value['foundations'])
    assert mask[45,0] and not mask[0,0]


def test_corrupt_persistent_layer_blocks_instead_of_disappearing(tmp_path):
    store=DrawingStore(str(tmp_path))
    Path(store.root).mkdir(parents=True)
    Path(store._path('map-one')).write_text('{broken',encoding='utf-8')
    assert store.layer('map-one')['info']['status']==pb.DRAWING_STALE
    with pytest.raises(ValueError):store.effective('map-one','task',binding())


def test_stop_epoch_revokes_even_an_in_flight_authorization():
    store=DrawingStore();upload(store);commit(store)
    changed=dict(binding(),map_revision='replacement')
    store.authorize('map-one','task',True,1,changed)
    old=store.tasks[('map-one','task')]
    store.forget_tasks()
    # Simulate a concurrent write completing after lock-free cancellation.
    store.tasks[('map-one','task')]=old
    with pytest.raises(ValueError):store.effective('map-one','task',changed)


def test_pending_commit_can_retry_after_process_restart(tmp_path):
    store=DrawingStore(str(tmp_path));upload(store)
    store.prepare_save('map-one','map-one','draft-one',1,binding(),'restart-save')
    recovered=DrawingStore(str(tmp_path))
    with pytest.raises(ValueError):recovered.effective('map-one','task',binding())
    assert recovered.prepare_save('map-one','map-one','draft-one',1,binding(),'restart-save') is None
    recovered.finish_save('map-one',binding(),pb.MapSaveResponse(result=pb.RESULT_SUCCESS,map_id='map-one'))
    assert len(recovered.effective('map-one','task',binding())[0])==1


def test_exact_registration_default_zero_rms_is_valid_on_wire():
    value=payload();value['info']['transform']['rms_m']=0
    store=DrawingStore()
    assert upload(store,value).complete


def test_board_recomputes_control_residuals_instead_of_trusting_metadata():
    value=payload();value['info']['transform']['tx_m']=1
    assert any(c['code']=='REGISTRATION' and c['level']=='error' for c in validate_payload(value,binding()))


def test_selecting_another_task_revokes_previous_task_bypass():
    store=DrawingStore();upload(store);commit(store)
    changed=dict(binding(),map_revision='replacement')
    store.authorize('map-one','task-a',True,1,changed)
    store.authorize('map-one','task-b',True,1,changed)
    with pytest.raises(ValueError):store.effective('map-one','task-a',changed)
    assert store.effective('map-one','task-b',changed)[0]==[]


def adjusted_payload(dx=.05):
    data = payload()
    data["registration_version"] = 2
    fit = data["info"]["transform"]
    fit.update(tx_m=dx, rms_m=dx, adjustment=dict(units="MILLIMETRES", pivot_control=1,
               delta_x_m=dx, max_residual_m=dx))
    for p in fit["control_points"]:
        p["residual_m"] = dx
    region = data["foundations"][0]
    region["drawing_ref"] = "manual:1"
    data["source_contours"] = [dict(drawing_ref="manual:1", xy_mm=[
        p[k]*1000 for p in region["points"] for k in ("x","y")])]
    for p in region["points"]:
        p["x"] += dx
    return data


@pytest.mark.parametrize("dx,level", [(.10,None),(.10001,"warning"),(.20,"warning"),(.20001,"error")])
def test_final_registration_limits(dx,level):
    checks = validate_payload(adjusted_payload(dx),binding())
    assert [c["level"] for c in checks if c["code"]=="REGISTRATION"][:1] == ([level] if level else [])
    assert (dx > .2) == any(c["level"]=="error" for c in checks)


@pytest.mark.parametrize("field", ["auto_tx_m","delta_x_m","pivot_x_mm","max_residual_m","residual_m","vertex","units"])
def test_final_registration_rejects_inconsistent_fields(field):
    data = adjusted_payload()
    fit = data["info"]["transform"]
    if field == "vertex":
        data["foundations"][0]["points"][1]["x"] += .01
    elif field == "residual_m":
        fit["control_points"][1][field] = 0
    else:
        fit["adjustment"][field] = "" if field=="units" else .5
    assert any(c["level"]=="error" for c in validate_payload(data,binding()))


def test_adjusted_round_trip_old_writer_and_expansion(tmp_path):
    from grinder_scheduler.drawing_obstacles import expansion_candidate
    store = DrawingStore(str(tmp_path))
    assert upload(store,adjusted_payload()).draft_version == 1
    commit(store)
    restored = DrawingStore(str(tmp_path))
    layer = restored.layer("map-one",binding())
    assert layer["info"]["transform"]["tx_m"] == .05
    assert list(tmp_path.glob("drawing_layers/revisions/*/1-*.json"))
    assert upload(restored,payload(),expected=1).result == pb.RESULT_INVALID_PARAM
    child = dict(binding(),origin_x=-2.,width=120,map_revision="raw-two")
    proof = dict(fixed_world=True,parent="raw-one",child="raw-two")
    for cells in (20, 82, 83):
        grown = dict(child, origin_x=-cells*.1, origin_y=-cells*.1, width=100+cells, height=100+cells)
        assert expansion_candidate(layer,binding(),grown,proof)["info"]["binding"] == grown
        with pytest.raises(ValueError):
            expansion_candidate(layer,binding(),dict(grown,origin_x=grown["origin_x"]+.001),proof)
    draft = expansion_candidate(layer,binding(),child,proof)
    assert draft["info"]["binding"]==child and draft["info"]["status"]==2
    assert draft["info"]["transform"]==layer["info"]["transform"]
    assert layer["info"]["binding"]["map_revision"]=="raw-one"
    assert "last_request_id" not in draft
    for invalid in (dict(proof,fixed_world=False),dict(proof,child="other")):
        with pytest.raises(ValueError):
            expansion_candidate(layer,binding(),child,invalid)
    with pytest.raises(ValueError):
        expansion_candidate(layer,binding(),dict(child,width=99),proof)


def test_final_rotation_about_nonzero_anchor():
    data = adjusted_payload(.01)
    fit = data["info"]["transform"]
    adj = fit["adjustment"]
    # Rotate about P2, then translate along map X. Keep measured map points unchanged.
    theta = np.radians(.1)
    rotation = np.array([[np.cos(theta),-np.sin(theta)],[np.sin(theta),np.cos(theta)]])
    pivot = np.array([9.,0.])
    shift = pivot-rotation.dot(pivot)+[.01,0.]
    fit.update(theta_deg=.1,tx_m=shift[0],ty_m=shift[1])
    errors = []
    for p in fit["control_points"]:
        position = np.array([p["map_x_m"],p["map_y_m"]])
        p["residual_m"] = np.linalg.norm(rotation.dot(position)+shift-position)
        errors.append(p["residual_m"])
    fit["rms_m"] = np.sqrt(np.mean(np.square(errors)))
    adj.update(delta_theta_deg=.1,pivot_control=2,pivot_x_mm=9000.,max_residual_m=max(errors))
    for p in data["foundations"][0]["points"]:
        p["x"],p["y"] = rotation.dot([p["x"]-.01,p["y"]])+shift
    assert upload(DrawingStore(),data).draft_version==1
    adj["delta_theta_deg"]=-.1
    assert upload(DrawingStore(),data).result==pb.RESULT_INVALID_PARAM


def test_geometry_parity():
    from grinder_scheduler.drawing_obstacles import _intersects, _crossing
    rng = np.random.default_rng(5)
    for points in [[(-1,0),(1,0),(1,1),(0,0)], [(0,0),(2,0),(3,0),(1,0)]] + [
            rng.normal(size=(n,2)).tolist() for n in range(3,64)]:
        n = len(points)
        assert _crossing(points)==any(_intersects(points[i],points[(i+1)%n],points[j],points[(j+1)%n])
            for i in range(n) for j in range(i+2,n) if (i,j)!=(0,n-1))
    regions = []
    for x,radius in [(-4,.2),(5,.3),(5.5,.3),(5.1,.1),(0,.0)]:
        region = payload()["foundations"][0]
        region["inflation_m"]=radius
        for p in region["points"]:
            p["x"]+=x
        regions.append(region)
    separate = np.maximum.reduce([foundation_mask((100,100),binding(),[r]) for r in regions])
    np.testing.assert_array_equal(separate,foundation_mask((100,100),binding(),regions))
