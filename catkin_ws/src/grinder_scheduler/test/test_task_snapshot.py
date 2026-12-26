"""Task previews and start receipts without hardware, navigation or ROS services."""
import threading
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from test_drawing_integration import Node, pb
from grinder_chassis_driver.motion_safety import MotionInterlock
from grinder_scheduler.channel_sessions import ChannelSessions
from grinder_scheduler import task_snapshot as tasks


def make_request():
    request = pb.PathPointPlanRequest(map_id="map-one",task_id="job1",request_id="preview1")
    snapshot = request.snapshot
    snapshot.schema_version=1
    snapshot.name="test"
    snapshot.asset_revision="raw-one"
    snapshot.map_session=7
    for rid in ("area1","area2"):
        item=snapshot.areas.add(laps=2,template_id="source")
        area=item.area
        area.region_id=rid
        area.enabled=area.closed=True
        area.global_direction="-x"
        area.process.run_speed=.12
        area.process.disc_speed_rpm=800 if rid=="area1" else 900
        for x,y in [(1,1),(8,1),(8,8),(1,8)]:
            area.points.add(x=x,y=y)
    return request


def fake_node(tmp_path):
    node=Node()
    node._map_session=7
    node._map_switching=node._exec_active=False
    node._task_snapshots_enabled=True
    node._max_chassis_run_speed=.5
    node._task_runtime_max_disc_speed_rpm=1500
    node._motion=MotionInterlock(str(tmp_path/"stop.json"))
    node._map_mode_delete_lock=threading.RLock()
    node._start_journal=tasks.StartJournal(tmp_path)
    node._localization_motion_status=lambda:(True,"",dict(map_revision=node.revision,map_id=node.map_id))
    node.map_service._grinder_map_id=node.map_id
    node._is_editing_draft=lambda _:False
    node._alignment_yaw_deg_for_sl_link_report=lambda _:0.
    node._rotation_alignment_delta_deg_for_map_id=lambda _:0.
    node._continuation_map_stamp=lambda info:info["map_version"]
    node._navigation_map_identity=lambda *_: {}
    sessions=node.sl_link_server.sessions=ChannelSessions(timeout=30)
    _,token,_=sessions.attach("data",object())
    sessions.attach("control",object(),token)
    node.position=3.
    node.ros_data_bridge=NS(get_pose=lambda:dict(x=node.position,y=4.,heading_deg=0.,
        odom_available=True,odom_received_monotonic=time.monotonic()))
    points=[dict(x=3.+i*.1,y=4.,path_type=rid+"__lap_"+str(lap))
            for i,(rid,lap) in enumerate([("area1",1),("area1",2),("area2",1),("area2",2)])]
    node.planner=NS(plan=lambda *args:NS(points=points,path_version=5),
        _apply_obstacle_regions_to_grid_map=lambda *_:None,_apply_crop_region_to_grid_map=lambda *_:None)
    node.calls=[]
    node._publish_task_path_to_mqtt=lambda:None
    def start():
        assert node._start_journal.lookup("op1","job1","preview1")["state"]=="pending"
        node.calls.append("enable")
        return True,"started"
    node._start_execution=start
    return node


def command():
    return pb.TaskCommand(task_id="job1",confirmed_plan_id="preview1",start_operation_id="op1")


def test_task_only_snapshot_and_idempotent_start(tmp_path):
    node=fake_node(tmp_path)
    old=node.task_config
    source=node.map_service.get_overlay_regions()
    req=make_request()
    plan=node._candidate_task=tasks.preview(node,req)
    assert node.task_config is old and not old.work_regions
    assert plan.recipes["area2"]["disc_speed_rpm"]==900
    assert plan.config.work_regions[0]["start_pose_explicit"] is False
    req.snapshot.areas[1].area.process.disc_speed_rpm=400
    assert tasks.start(node,command(),False,0)[0]
    assert tasks.start(node,command(),False,None)[0]
    assert tasks.start(node,command(),True,None)[0]
    assert node._snapshot_execution["recipes"]["area2"]["disc_speed_rpm"]==900
    assert node.calls==["enable"]
    assert node.map_service.get_overlay_regions()==source
    node._start_journal=tasks.StartJournal(tmp_path)
    assert not tasks.start(node,command(),False,None)[0]
    assert node.calls==["enable"]


@pytest.mark.parametrize("case",["empty","cross","repeat","rpm","duplicate","nan","outside","missing","stale_pose"])
def test_no_partial_plans(tmp_path,case):
    node=fake_node(tmp_path)
    req=make_request()
    item=req.snapshot.areas[1]
    if case=="empty":req.snapshot.ClearField("areas")
    if case=="cross":item.area.points[0].x=9
    if case=="repeat":item.laps=0
    if case=="rpm":item.area.process.disc_speed_rpm=0
    if case=="duplicate":item.area.region_id="area1"
    if case=="nan":item.area.points[0].x=float("nan")
    if case=="outside":item.entry.x=30
    if case=="missing":node.planner.plan().points.pop()
    if case=="stale_pose":node.ros_data_bridge.get_pose=lambda:dict(x=2.,y=2.,heading_deg=0.)
    with pytest.raises(ValueError): tasks.preview(node,req)
    assert not node.calls


@pytest.mark.parametrize("case",["moved","map","session","peer","cancel","disk","during_write","unknown"])
def test_stale_or_failed_start_never_enables(tmp_path,case):
    node=fake_node(tmp_path)
    node._candidate_task=tasks.preview(node,make_request())
    if case=="moved":node.position+=.5
    if case=="map":node.map_service.bump_edit_version()
    if case=="session":node._map_session+=1
    if case=="peer":node.sl_link_server.sessions.channels["data"]=object()
    if case=="cancel":node._motion.invalidate()
    if case=="disk":
        def fail(*_):raise OSError("full")
        node._start_journal.begin=fail
    if case=="during_write":
        begin=node._start_journal.begin
        def cancel(*args):
            record=begin(*args)
            node._motion.invalidate()
            return record
        node._start_journal.begin=cancel
    if case=="unknown":
        raw=node.map_service._raw_grid.copy()
        raw[40,30]=-1
        node.map_service._raw_grid=raw
    try:
        assert not tasks.start(node,command(),False,0)[0]
    except (ValueError,OSError):
        pass
    assert not node.calls


def test_erase_cannot_reopen_unknown_or_modify_source(tmp_path):
    node=fake_node(tmp_path)
    service=node.map_service
    raw=service._raw_grid.copy()
    raw[40,30]=-1
    service._raw_grid=raw
    service._overlay[40,30]=0
    assert service.compose_map()[40,30]==-1
    with pytest.raises(ValueError,match="足迹"):tasks.preview(node,make_request())
    assert service.compose_map()[40,30]==-1 and raw[40,30]==-1


@pytest.mark.parametrize("returning,outside", [(False, False), (True, False), (True, True)])
def test_real_planner_preserves_laps_and_recipes(tmp_path, returning, outside):
    from test_planner_preprocessing import adapter
    node=fake_node(tmp_path)
    node.planner=adapter()
    node.task_config.vehicle_width=.4
    node.task_config.vehicle_length=.6
    node.task_config.turn_radius=.2
    node.task_config.default_path_spacing=.8
    node.task_config.inflation_radius=.3
    node.task_config.endpoint_margin=.7
    node._robot_footprint=[[-.3,-.2],[.3,-.2],[.3,.2],[-.3,.2]]
    req = make_request()
    if returning:
        req.snapshot.schema_version = 2
        req.snapshot.areas[1].return_to_entry = True
        req.snapshot.areas[1].laps = 1
        if outside:
            for p in req.snapshot.areas[1].area.points:
                if p.x == 1:
                    p.x = 4
    plan=tasks.preview(node,req)
    if returning:
        lap = [p for p in plan.path.points if p["path_type"] == "area2__lap_1"]
        end = plan.path.points[-1]
        if outside:
            assert end["x"] >= 4
        assert len(lap) > 3 and end["path_type"] == "connection"
        assert (lap[0]["x"],lap[0]["y"]) == (end["x"],end["y"])
    assert plan.path.points and plan.recipes["area2"]["disc_speed_rpm"]==900
    assert plan.config.selected_work_region_ids==["area1","area2"]


def test_receipt_failure_after_enable_is_not_a_failed_start(tmp_path,monkeypatch):
    import json
    node=fake_node(tmp_path)
    node._candidate_task=tasks.preview(node,make_request())
    atomic=tasks._atomic_json
    def write(path,data):
        if data["state"]=="running":
            raise OSError("disk full")
        atomic(path,data)
    monkeypatch.setattr(tasks,"_atomic_json",write)
    assert tasks.start(node,command(),False,0)[0]
    record=node._snapshot_execution
    assert "points" not in record and node.calls==["enable"]
    assert node._start_journal.lookup("op1","job1","preview1")["state"]=="running"
    assert tasks.start(node,command(),True,None)[0] and node.calls==["enable"]
    assert "op1" in node._start_journal.dirty
    frozen=node._start_journal.root/"snapshots"/(record["execution"]+".json")
    assert json.loads(frozen.read_text())["points"]==node.current_path.points
    node._start_journal.update(record,"finished")
    node._start_journal.update(record,"running")
    assert node._start_journal.lookup("op1","job1","preview1")["state"]=="finished"


def test_resume_rejects_changed_context_and_invalidated_plan(tmp_path):
    node=fake_node(tmp_path)
    record=dict(binding=tasks.preview(node,make_request()).binding)
    tasks.check_resume(node,record)
    with pytest.raises(ValueError):
        tasks.check_resume(node,dict(record,invalid=True))
    node.map_service.bump_edit_version()
    with pytest.raises(ValueError):
        tasks.check_resume(node,record)


def test_stopped_execution_requires_explicit_matching_parent(tmp_path,monkeypatch):
    from test_live_map_save import SchedulerNode
    node=fake_node(tmp_path)
    for key in ("_planning_continuation","_continuation_identity"):
        monkeypatch.setattr(Node,key,getattr(SchedulerNode,key),raising=False)
    node._continuation_map_stamp=SchedulerNode._continuation_map_stamp
    node.task_config.default_path_spacing=.8
    plan=node._candidate_task=tasks.preview(node,make_request())
    assert tasks.start(node,command(),False,0)[0]
    checkpoint=dict(task_id="job1",identity=node._continuation_identity(),pose=plan.pose,
        map_stamp=node._continuation_map_stamp(node.map_service.get_map_info()),
        continuation=dict(region_id="area2",lap=1,start_pose=plan.pose,heading_deg=0.))
    node._snapshot_breakpoint=node._snapshot_execution,checkpoint
    node._snapshot_execution=None
    req=make_request()
    req.task_id="job2"
    req.request_id="preview2"
    assert not tasks.preview(node,req).config.continuation
    req.snapshot.parent_execution_id=node._snapshot_breakpoint[0]["execution"]
    node.planner.plan=lambda *_:NS(points=plan.path.points[2:],path_version=6)
    remaining=tasks.preview(node,req)
    assert remaining.checkpoint is checkpoint and remaining.path.points==plan.path.points[2:]
    node.position+=.25
    with pytest.raises(ValueError):tasks.preview(node,req)
    node.position=3.
    req.snapshot.areas[1].area.process.run_speed=.2
    with pytest.raises(ValueError):tasks.preview(node,req)
    node._snapshot_breakpoint=None
    with pytest.raises(ValueError):tasks.recheck(node,remaining,node._motion.generation)


def test_failed_start_restores_previous_configuration(tmp_path):
    node=fake_node(tmp_path)
    original=node.task_config
    node._candidate_task=tasks.preview(node,make_request())
    node._chassis_settings=dict(run_speed=.3,disc_speed_rpm=500)
    def reject():
        node._chassis_settings.update(run_speed=.1,disc_speed_rpm=900)
        return False,"not ready"
    node._start_execution=reject
    assert not tasks.start(node,command(),False,0)[0]
    assert node.task_config is original and not node._snapshot_execution and node.current_path is None
    assert node._needs_task_configuration and not node.calls
    assert node._chassis_settings==dict(run_speed=.3,disc_speed_rpm=500)


def test_wire_preview_start_and_query_use_same_plan(tmp_path):
    import json
    from test_live_map_save import SchedulerNode

    class OfflineScheduler(Node, SchedulerNode):
        pass

    node=OfflineScheduler()
    node.__dict__.update(vars(fake_node(tmp_path)))
    node._load_saved_raw_grid=None  # Use the in-memory raster instead of reading the device registry.
    node._live_map_source_frame="map"
    node._chassis_settings={"run_speed":.2}
    path=node.planner.plan()
    node.planner.plan=lambda *_:path
    path.length_m=3.5
    path.task_id="job1"
    req=make_request()
    req.max_chunk_size=256
    chunks=node.build_path_point_plan_chunks(req.SerializeToString())
    parts=[pb.PathPointPlanResponse.FromString(chunk[0]) for chunk in chunks]
    assert len(parts)>1 and all(p.planned and p.request_id=="preview1" and p.path_point_count==4 for p in parts)
    assert json.loads(b"".join(p.data for p in parts))["result"]=="success"
    for action in (pb.TASK_CMD_START,pb.TASK_CMD_QUERY_START,pb.TASK_CMD_START):
        cmd=command()
        cmd.command=action
        response,_,_=node.handle_task_command(cmd.SerializeToString())
        reply=pb.TaskCommandResponse.FromString(response)
        assert reply.result==pb.RESULT_SUCCESS, reply.message
        assert reply.start_operation_id == cmd.start_operation_id
        assert reply.execution_id == node._snapshot_execution["execution"]
        assert reply.start_state == pb.START_RECEIPT_RUNNING
    cmd.command = pb.TASK_CMD_QUERY_START
    cmd.start_operation_id = "unknown"
    reply = pb.TaskCommandResponse.FromString(node.handle_task_command(cmd.SerializeToString())[0])
    assert reply.start_state == pb.START_RECEIPT_UNKNOWN and reply.result != pb.RESULT_SUCCESS
    assert node.current_path is path and node.calls==["enable"]


def test_new_path_drops_old_segments_and_credits_only_completed_laps(tmp_path):
    node=fake_node(tmp_path)
    node._active_segments=[object()]
    node._path_arc_lengths=[9]*4
    node._candidate_task=tasks.preview(node,make_request())
    assert tasks.start(node,command(),False,0)[0]
    assert not node._active_segments and not node._path_arc_lengths
    node._exec_region_repeat_done={}
    tasks.advance_laps(node)
    assert not node._exec_region_repeat_done
    node.current_path_index=2
    tasks.advance_laps(node)
    assert node.task_config.active_work_region_id=="area2__lap_1"
    assert node._exec_region_repeat_done==dict(area1=2)
    tasks.advance_laps(node,finished=True)
    assert node._exec_region_repeat_done==dict(area1=2,area2=2)


def test_template_exit_distinguishes_automatic_from_chosen_corner(tmp_path):
    from grinder_scheduler.models import explicit_region_end
    service=fake_node(tmp_path).map_service
    source=dict(region_id="A",points=[dict(x=x,y=y) for x,y in [(1,1),(4,1),(4,3),(1,3)]])
    region,_=service._upsert_region({},source,"A","work",1)
    assert region["end_pose"]["x"]==4 and not explicit_region_end(region)
    source["end_pose"]=dict(x=4.,y=1.)
    region,_=service._upsert_region({},source,"A","work",1)
    assert explicit_region_end(region)==region["end_pose"]
    region.pop("end_pose_configured")
    assert not explicit_region_end(region)


def test_preflight_loads_isolated_execution_grid(tmp_path, monkeypatch):
    from pathlib import Path
    import cv2
    from test_live_map_save import SchedulerNode
    from grinder_scheduler.navigation_watch import execution_grid, map_identity
    from test_planner_preprocessing import adapter_module
    node = fake_node(tmp_path)
    planner = adapter_module.PlannerAdapter
    node.planner = planner.__new__(planner)
    node._snapshot_execution = {"execution": "job1"}
    node._map_publications = node._action_goal_pub = None
    node._record_field_event = lambda *args, **kwargs: None
    node._reload_navigation_map_on_plan = True
    node._nav_map_yaml_path = str(tmp_path / "map.yaml")
    node._export_runtime_map = SchedulerNode._export_runtime_map.__get__(node)
    node._navigation_map_identity = lambda meta, grid: map_identity("m", "v", meta, grid)
    info = dict(width=30, height=30, resolution=1., origin_x=0., origin_y=0.)
    source = np.zeros((30, 30), dtype=np.int16)
    source[10, 10] = -1
    node.map_service = NS(compose_map=lambda: source, get_map_info=lambda: info)
    node.task_config = NS(obstacle_regions=[dict(enabled=True, points=[
        dict(x=x, y=y) for x,y in ((3,3),(7,3),(7,7),(3,7))])])
    expected = execution_grid(node.planner, source, info, node.task_config, snapshot=True)
    node.current_path = NS(navigation_identity=node._navigation_map_identity(info, expected))
    for filename in ("map.yaml", "map1.pgm"):
        (tmp_path / filename).write_bytes(b"original")
    loaded = []

    def reload(path):
        path = Path(path)
        loaded.append(path)
        assert path.parent.parent == tmp_path and path.exists()
        image = cv2.imread(str(path.with_name("map1.pgm")), cv2.IMREAD_GRAYSCALE)
        grid = np.where(np.flipud(image) == 0, 100, 0)
        assert grid[5,5] == grid[10,10] == 100 and grid[15,15] == 0
        origin = NS(position=NS(x=0., y=0.), orientation=NS(w=1.))
        return NS(info=NS(**info, origin=origin), data=grid.ravel())

    node._reload_navigation_map = reload
    assert SchedulerNode._navigation_preflight(node) == ""
    assert len(loaded) == 1 and not loaded[0].parent.exists()
    for filename in ("map.yaml", "map1.pgm"):
        assert (tmp_path / filename).read_bytes() == b"original"
    node.task_config.obstacle_regions.clear()
    monkeypatch.setattr(SchedulerNode._navigation_preflight.__globals__["rospy"], "logerr", lambda *_: None, raising=False)
    assert "重新规划" in SchedulerNode._navigation_preflight(node)
    assert len(loaded) == 1


def test_retire_requires_parking_and_blocks_late_start(tmp_path, monkeypatch):
    from grinder_scheduler import map_expansion
    node = fake_node(tmp_path)
    plan = node._candidate_task = tasks.preview(node, make_request())
    cmd = command()
    cmd.command = pb.TASK_CMD_RESOLVE_START
    monkeypatch.setattr(map_expansion, "stopped", lambda *a, **k: False)
    with pytest.raises(ValueError):
        tasks.resolve_unknown(node, cmd)
    monkeypatch.setattr(map_expansion, "stopped", lambda *a, **k: True)
    tasks.resolve_unknown(node, cmd)
    assert node._candidate_task is None
    with pytest.raises(ValueError):
        node._start_journal.begin(cmd.start_operation_id, plan)
    node._start_journal = tasks.StartJournal(tmp_path)
    assert not tasks.start(node, command(), False, None)[0]
    reply = pb.TaskCommandResponse()
    tasks.fill_start_receipt(node, cmd, reply, pb)
    assert reply.execution_outcome == "retired" and not node.calls


def test_endpoint_policy_schema_and_outcomes(tmp_path):
    node = fake_node(tmp_path)
    req = make_request()
    item = req.snapshot.areas[0]
    item.return_to_entry = True
    with pytest.raises(ValueError):
        tasks.preview(node, req)
    req.snapshot.schema_version = 2
    assert tasks.preview(node, req).config.work_regions[0]["return_to_entry"]
    item.exit.x = 3
    with pytest.raises(ValueError):
        tasks.preview(node, req)
    for reason, expected in (("completed_progress","completed"), ("stopped_by_command","manual_stop"),
                             ("emergency_stop","emergency_stop"), ("localization lost","localization_failure")):
        assert tasks.execution_outcome(dict(state="finished",reason=reason)) == expected
