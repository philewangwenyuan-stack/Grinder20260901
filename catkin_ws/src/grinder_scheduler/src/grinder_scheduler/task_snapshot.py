"""Request-local task geometry, plan binding and durable start receipts."""
from copy import copy, deepcopy
from dataclasses import asdict, dataclass
import logging
import hashlib
import math
from pathlib import Path
import json
import re
import threading
import time
import uuid

import cv2
import numpy as np

from grinder_scheduler.drawing_obstacles import _crossing, path_avoids_foundations
from grinder_scheduler.map_publications import _atomic_json, _digest, _sync
from grinder_scheduler.models import PLANNING_DIRECTIONS, SchedulerState
from grinder_scheduler.map_activation import busy


def require(ok, message):
    if not ok:
        raise ValueError(message)


def valid_id(value):
    return bool(re.fullmatch(r"[a-zA-Z0-9_-]{1,96}", value))


def validate_areas(snapshot, info, max_speed, max_rpm):
    require(snapshot.schema_version in (1, 2) and 0 < len(snapshot.name.strip()) <= 100, "任务名称或版本无效")
    require(0 < len(snapshot.areas) <= 64 and len(snapshot.obstacles) <= 128, "请选择 1 至 64 个作业区，临时障碍最多 128 个")
    require(snapshot.ByteSize() <= 60000, "任务边界过大，请精简")
    ids = set()
    def polygon(area):
        rid = area.region_id
        require(valid_id(rid) and rid not in ids and rid != "connection" and "__lap_" not in rid,
                "任务区域编号无效或重复 " + rid)
        ids.add(rid)
        require(area.closed and area.enabled and 3 <= len(area.points) <= 512, rid+" 边界未闭合或点数无效")
        xy = [(p.x,p.y) for p in area.points]
        for x,y in xy:
            require(0 <= (x-info["origin_x"])/info["resolution"] < info["width"] and
                    0 <= (y-info["origin_y"])/info["resolution"] < info["height"], rid+" 坐标越界")
        contour = np.asarray(xy,dtype=np.float32)
        require(len(set(xy)) == len(xy) and not _crossing(xy) and cv2.contourArea(contour) >= .01,
                rid+" 边界退化或相交")
        return dict(region_id=rid,name=area.name or rid,enabled=True,
                    points=[dict(x=x,y=y) for x,y in xy]), contour

    regions, recipes, repeats = [], {}, {}
    for index,item in enumerate(snapshot.areas):
        area = item.area
        rid = area.region_id
        region, contour = polygon(area)
        require(1 <= item.laps <= 20 and area.global_direction in PLANNING_DIRECTIONS, rid+" 遍数或扫描方向无效")
        recipe = area.process
        require(0 < recipe.run_speed <= max_speed+1e-7 and 0 < recipe.disc_speed_rpm <= max_rpm,
                rid+" 请确认速度与磨盘转速")
        recipes[rid] = dict(run_speed=min(max_speed,recipe.run_speed),disc_speed_rpm=recipe.disc_speed_rpm)
        repeats[rid] = item.laps
        region.update(order_index=index,region_type=1,global_direction=area.global_direction,
                      template_id=item.template_id,start_pose_explicit=item.HasField("entry"),
                      end_pose_explicit=item.HasField("exit"))
        for field,key in (("entry","start_pose"),("exit","end_pose")):
            if item.HasField(field):
                p = getattr(item,field)
                require(math.isfinite(p.x) and math.isfinite(p.y) and
                        cv2.pointPolygonTest(contour,(p.x,p.y),False)>=0, rid+" 起终点必须在作业区内")
                region[key] = dict(x=p.x,y=p.y)
        if getattr(item, "return_to_entry", False):
            require(snapshot.schema_version == 2 and not item.HasField("exit"), rid+" 终点策略冲突")
            region["return_to_entry"] = True
        regions.append(region)
    obstacles = [polygon(r)[0] for r in snapshot.obstacles]
    return regions, recipes, repeats, obstacles


class StartJournal:
    def __init__(self, root):
        self.root = Path(root)/"task_executions"
        self.lock = threading.Lock()
        self.boot = uuid.uuid4().hex
        self.dirty = {}  # Only failed writes. Keep the latest execution state until durable.

    def path(self, operation):
        require(valid_id(operation),"启动操作编号无效")
        return self.root/(operation+".json")

    def lookup(self, operation, task, plan):
        path = self.path(operation)
        with self.lock:
            if operation in self.dirty:
                record = self.dirty[operation].copy()
                self._save(record)
            elif path.is_file():
                record = json.loads(path.read_text(encoding="utf8"))
            else:
                return None
        require(record["operation"] == operation, "启动记录编号不一致")
        require((record["task"],record["plan"]) == (task,plan),"操作编号已被其他计划占用")
        if record["boot"] != self.boot and record["state"] in ("pending","running"):
            record["state"] = "interrupted"
        return record

    def retire(self, operation, task, plan):
        with self.lock:
            path = self.path(operation)
            require(operation not in self.dirty and not path.exists(), "启动记录已变化，请重新查询")
            self.root.mkdir(parents=True, exist_ok=True)
            _sync(self.root.parent)
            _atomic_json(path, dict(operation=operation, task=task, plan=plan, boot=self.boot,
                                    execution="", state="interrupted", reason="retired",
                                    created_ms=int(time.time()*1000)))

    def begin(self, operation, plan):
        with self.lock:
            return self._begin(operation, plan)

    def _begin(self, operation, plan):
        path = self.path(operation)
        self.root.mkdir(parents=True, exist_ok=True)
        _sync(self.root.parent)
        require(not path.exists(),"该操作已受理，请查询结果")
        record = dict(task=plan.config.task_id,plan=plan.id,execution=uuid.uuid4().hex,
                      boot=self.boot,state="pending",operation=operation,created_ms=int(time.time()*1000),
                      binding=plan.binding,config=asdict(plan.config),recipes=plan.recipes,
                      config_revision=plan.revision,name=plan.name,path_version=plan.path.path_version,
                      parent_execution_id=plan.parent,points=plan.path.points)
        snapshots = self.root/"snapshots"
        snapshots.mkdir(exist_ok=True)
        _sync(self.root)
        _atomic_json(snapshots/(record["execution"]+".json"),record)
        receipt = {k:v for k,v in record.items() if k not in ("points","config")}
        _atomic_json(path,receipt)
        return receipt

    def update(self, record, state, reason=""):
        with self.lock:
            if record["state"] not in ("pending","running"):
                return
            record.update(state=state,reason=reason)
            self._save(record)

    def _save(self, record):
        op = record["operation"]
        try:
            _atomic_json(self.path(op), record)
            self.dirty.pop(op, None)
        except OSError:
            if op not in self.dirty:
                logging.exception("Cannot update start receipt %s", op)
            self.dirty[op] = record.copy()


def resolve_unknown(node, request):
    from grinder_scheduler.map_expansion import stopped
    require(node._task_snapshots_enabled and valid_id(request.task_id) and valid_id(request.confirmed_plan_id),
            "任务编号无效或设备不支持核对")
    require(not busy(node) and not any(getattr(node, attr, None) for attr in (
        "_starting_snapshot", "_snapshot_execution", "_map_trial", "_hot_pending", "_map_switching"))
        and stopped(node, latched=node._motion.latched), "请确认任务已结束、车轮和磨盘已停稳")
    node._start_journal.retire(request.start_operation_id, request.task_id, request.confirmed_plan_id)
    if getattr(getattr(node, "_candidate_task", None), "id", None) == request.confirmed_plan_id:
        node._candidate_task = None
    return False, "已封存未查到的启动编号，请重新规划"


def execution_outcome(record):
    state = record["state"]
    reason = str(record.get("reason", "")).lower()
    if state in ("pending", "running"):
        return ""
    if reason == "emergency_stop":
        return "emergency_stop"
    if state == "interrupted":
        return "retired" if reason == "retired" else "interrupted"
    if state == "failed":
        return "start_failed"
    if reason in ("completed", "completed_progress"):
        return "completed"
    if reason == "stopped_by_command":
        return "manual_stop"
    if "localiz" in reason or "定位" in reason:
        return "localization_failure"
    return "failed"


def fill_start_receipt(node, request, response, pb):
    """An indeterminate query never grants permission to send another START."""
    response.start_operation_id = request.start_operation_id
    response.start_state = pb.START_RECEIPT_UNKNOWN
    try:
        record = node._start_journal.lookup(request.start_operation_id, request.task_id,
                                            request.confirmed_plan_id)
        if record is None:
            if request.command == pb.TASK_CMD_START and response.result != pb.RESULT_SUCCESS:
                response.start_state = pb.START_RECEIPT_FAILED
            return
        response.execution_id = record["execution"]
        response.execution_outcome = execution_outcome(record)
        response.start_state = getattr(pb, "START_RECEIPT_"+record["state"].upper(), pb.START_RECEIPT_UNKNOWN)
        response.result = (pb.RESULT_SUCCESS if record["state"] in ("running", "finished")
                           else pb.RESULT_FAILED)
    except (AttributeError, KeyError, OSError, TypeError, ValueError):
        logging.warning("Start receipt unavailable for operation %s", request.start_operation_id)



@dataclass
class ConfirmedPlan:
    id: str
    name: str
    config: object
    path: object
    recipes: dict
    binding: dict
    revision: str
    generation: int
    pose: dict
    peer: object
    parent: str = ""
    checkpoint: object = None


def context(node, map_id, revision, session):
    ready, reason, status = node._localization_motion_status()
    require(ready and not node._map_switching and session and session == node._map_session and
            revision and revision == status.get("map_revision") and
            map_id == node._current_map_id() == status.get("map_id") and not node._is_live_map_id(map_id),
            reason or "定位或地图版本已变化，请重新预览")
    require(not node._is_editing_draft(map_id),"地图尚未发布")
    service = node.map_service
    require(getattr(service,"_grinder_map_id","") == map_id,"当前底图尚未就绪")
    info = service.get_map_info()
    require(info and info["resolution"]>0,"底图无效")
    overlay = service.get_overlay_regions()
    grid, unknown = service.task_planning_grid()
    drawing = node._drawings().inspect_layer(map_id,node._drawing_binding(map_id))
    meta = drawing.get("info",{})
    require(not drawing.get("pending") and meta.get("status",0) in (0,1),"图纸待复核或正在提交")
    angle = node._alignment_yaw_deg_for_sl_link_report(map_id)+node._rotation_alignment_delta_deg_for_map_id(map_id)
    settings = asdict(node.task_config)
    for key in ("task_id","map_id","work_regions","obstacle_regions","erase_regions","crop_region",
                "active_work_region_id","selected_work_region_ids","region_repeat_config","planning_angle_deg",
                "current_pose","start_pose","end_pose","continuation"):
        settings.pop(key,None)
    environment = dict(geometry=node._continuation_map_stamp(info),angle=angle,settings=settings,
                       footprint=node._robot_footprint,grid=hashlib.sha256(grid.tobytes()).hexdigest(),
                       unknown=hashlib.sha256(unknown.tobytes()).hexdigest(),
                       obstacles=overlay.get("obstacle_regions",[]),crop=overlay.get("crop_region"),
                       drawing=meta.get("version",0))
    require(service is node.map_service and info["map_version"]==service.get_map_version(),"地图编辑中，请重试")
    pose = dict(node.ros_data_bridge.get_pose() or {})
    age = time.monotonic()-pose.get("odom_received_monotonic",0)
    require(pose.get("odom_available") and 0 <= age <= .5,"实时位姿已过期")
    require(all(math.isfinite(pose.get(k,float("nan"))) for k in ("x","y","heading_deg")),"实时位姿不可用")
    binding = dict(map_id=map_id,asset_revision=revision,session=session,planning_revision=_digest(environment))
    store = getattr(node,"_map_publications",None)
    if store:
        from .map_publications import verify_working_copy
        head = verify_working_copy(node, map_id, revision, service=service)
        if head:
            binding["publication_id"] = head["publicationId"]
    return binding,pose,info,grid,overlay,drawing,angle


def data_peer(node):
    sessions = node.sl_link_server.sessions
    with sessions.lock:
        peer = sessions.channels.get("data")
        require(peer is not None and sessions.valid("data",peer) and sessions.control_ready(),"连接已断开，请重新预览")
        return peer


def same_environment(left, right):
    # A rename or a template-only edit does not change the copied task geometry.
    return {k:v for k,v in left.items() if k!="publication_id"} == {
        k:v for k,v in right.items() if k!="publication_id"}


def check_resume(node, record):
    b = record["binding"]
    current = context(node,b["map_id"],b["asset_revision"],b["session"])[0]
    require(not record.get("invalid") and same_environment(current,b), "计划已失效，请停止并重新预览")


def continuation(node, plan_parent, config, revision, binding, pose):
    saved = getattr(node,"_snapshot_breakpoint",None)
    require(saved and plan_parent == saved[0]["execution"], "停止记录已失效，请从头规划")
    record, checkpoint = saved
    require(same_environment(binding,record["binding"]) and revision == record["config_revision"] and
            config.task_id != record["task"], "作业内容或地图已变化，请从头规划")
    view = copy(node)
    view.task_config = config
    view._continuation_checkpoint = checkpoint
    remaining = view._planning_continuation(pose)
    require(remaining, "当前位姿或未完成作业线已变化，请从头规划")
    return remaining, checkpoint


def recheck(node, plan, generation):
    b = plan.binding
    binding,pose,*_ = context(node,b["map_id"],b["asset_revision"],b["session"])
    require(plan.peer is data_peer(node) and same_environment(binding,b) and generation == node._motion.generation,"计划环境已变化，请重新预览")
    if plan.parent:
        remaining, _ = continuation(node,plan.parent,plan.config,plan.revision,binding,pose)
        require(remaining == plan.config.continuation,"续作位置已变化")
    delta = abs((pose["heading_deg"]-plan.pose["heading_deg"]+180)%360-180)
    require(math.hypot(pose["x"]-plan.pose["x"],pose["y"]-plan.pose["y"])<=.03 and delta<=3,
            "设备已移动，请重新预览")


def preview(node, request):
    snap = request.snapshot
    generation = node._motion.generation
    peer = data_peer(node)
    require(valid_id(request.request_id) and valid_id(request.task_id),"任务或预览编号无效")
    require(not snap.skip_stale_drawing,"请先复核图纸")
    canonical = type(snap)()
    canonical.CopyFrom(snap)
    canonical.ClearField("parent_execution_id")
    revision = hashlib.sha256(canonical.SerializeToString()).hexdigest()
    binding,pose,info,grid,overlay,layer,angle = context(node,request.map_id,snap.asset_revision,snap.map_session)
    require(snap.drawing_version == layer.get("info",{}).get("version",0),"图纸版本已变化")
    areas,recipes,repeats,obstacles = validate_areas(snap,info,node._max_chassis_run_speed,
                                                   node._task_runtime_max_disc_speed_rpm)
    config = deepcopy(node.task_config)
    config.task_id,config.map_id = request.task_id,request.map_id
    config.current_pose = pose
    config.work_regions,config.region_repeat_config = areas,repeats
    config.selected_work_region_ids = list(repeats)
    config.active_work_region_id = next(iter(repeats))
    config.start_pose,config.end_pose,config.continuation = {},{},{}
    config.planning_angle_deg = angle
    config.erase_regions = []  # Already applied once, before restoring raw unknown cells.
    config.crop_region = overlay.get("crop_region") or {}
    config.obstacle_regions = overlay.get("obstacle_regions",[])+obstacles+layer.get("foundations",[])
    checkpoint = None
    if snap.parent_execution_id:
        config.continuation, checkpoint = continuation(node,snap.parent_execution_id,config,revision,binding,pose)
    from .navigation_watch import execution_grid
    grid = execution_grid(node.planner, grid, info, config, snapshot=True)
    path = node.planner.plan(request.task_id,grid,info,config)
    require(path and path.points,"没有可执行路径")
    expected = [f"{rid}__lap_{lap}" for rid,count in repeats.items() for lap in range(1,count+1)]
    if checkpoint:
        resume = config.continuation
        first = "{}__lap_{}".format(resume["region_id"],resume["lap"])
        require(first in expected,"未完成作业区或遍数无效")
        expected = expected[expected.index(first):]
    actual = []
    for p in path.points:
        key = p.get("path_type","")
        if key and key!="connection" and (not actual or key!=actual[-1]):
            actual.append(key)
    require(actual==expected,"规划缺区或遍次不完整")
    mask = (grid!=0).astype(np.uint8)
    require(node._robot_footprint and path_avoids_foundations([pose]+path.points,mask,info,
            footprint=node._robot_footprint),"路径足迹超出有效范围或与障碍冲突")
    path.navigation_identity = node._navigation_map_identity(info,grid)
    if getattr(node,"_pillar_grinding",None) is not None:
        view = copy(node)
        view.current_path = path
        view._build_pillar_grinding(grid,info,config,skip_first_edge=False)
    plan = ConfirmedPlan(request.request_id,snap.name,config,path,recipes,binding,
                         revision,generation,pose,peer,snap.parent_execution_id,checkpoint)
    recheck(node,plan,generation)
    return plan


def preview_chunks(node, request):
    args = dict(task_id=request.task_id, request_id=request.request_id, map_id=request.map_id,
                max_chunk_size=request.max_chunk_size)
    view = copy(node)
    view.current_path = None
    acquired = node._map_mode_delete_lock.acquire(False)
    try:
        require(acquired and not busy(node),"设备忙，请稍后再试")
        node._candidate_task = None
        require(node._task_snapshots_enabled,"设备未开放任务快照")
        plan = preview(node,request)
        view.task_config, view.current_path = plan.config, plan.path
        chunks = view._serialize_path_point_plan_chunks(**args,planned=True,result="success",message="任务快照预览")
        require(plan.generation==node._motion.generation and not busy(node),"预览已取消")
        node._candidate_task = plan
        return chunks
    except Exception as exc:
        return view._serialize_path_point_plan_chunks(**args,planned=False,result="failed",message=str(exc))
    finally:
        if acquired:
            node._map_mode_delete_lock.release()


def advance_laps(node, finished=False):
    """Credit a lap only after passing its last work point, or final arrival."""
    points = node.current_path.points
    stop = len(points) if finished else min(node.current_path_index,len(points))
    cursor = node._snapshot_progress_index
    while cursor < stop:
        tag = points[cursor].get("path_type","")
        cursor += 1
        if not tag or tag == "connection":
            continue
        if cursor < len(points) and points[cursor].get("path_type") == tag:
            continue
        rid, _, lap = tag.rpartition("__lap_")
        node._exec_region_repeat_done[rid] = max(int(lap),node._exec_region_repeat_done.get(rid,0))
    node._snapshot_progress_index = cursor
    if stop < len(points):
        tag = points[stop].get("path_type","")
        if tag and tag != "connection":
            node.task_config.active_work_region_id = tag


def restore_process(node, record):
    if "previous_process" in record:
        node._chassis_settings.update(record["previous_process"])
        node._execution_region_processes = {}
        node._applied_process_region_id = ""


def start(node, request, query, generation):
    journal = node._start_journal
    require(journal is not None,"未开启执行记录，无法启动")
    op = request.start_operation_id
    plan_id = request.confirmed_plan_id
    previous = journal.lookup(op,request.task_id,plan_id)
    if previous:
        state = previous["state"]
        return state in ("running","finished"), state+" "+previous["execution"]+" "+previous.get("reason","")
    require(not query,"未找到启动记录，请核对设备状态")
    plan = node._candidate_task
    require(node._task_snapshots_enabled and plan and plan.id==plan_id and request.task_id==plan.config.task_id,
            "预览已失效，请重新规划")
    require(not busy(node) and not node._exec_active,"设备忙")
    require(generation is None or generation==plan.generation,"控制会话已变化")
    recheck(node,plan,plan.generation)
    node._candidate_task = None
    with node._motion.action(replace=True,generation=plan.generation):
        original = node.task_config
        store = getattr(node,"_map_publications",None)
        if store and store.enabled:
            head = store._index(plan.binding["map_id"])["head"]
            if head:
                plan.binding["publication_id"] = head["publicationId"]
        record = journal.begin(op,plan)
        try:
            node._motion.check()
            require(not busy(node),"设备忙")
            with node._motion.commit():
                if hasattr(node,"_chassis_settings"):
                    record["previous_process"] = {key:node._chassis_settings[key]
                        for key in ("run_speed","disc_speed_rpm") if key in node._chassis_settings}
                node._snapshot_execution = record
                node.task_config = deepcopy(plan.config)
                node._configured_session = (plan.binding["session"],plan.binding["asset_revision"])
                node._snapshot_task_config = node.task_config
                node._continuation_checkpoint = plan.checkpoint
                node.current_path = plan.path
                node._current_plan_scope = "all"
                node.current_path_index = 0
                node._snapshot_progress_index = 0
                node._active_segments = []
                node._path_arc_lengths = []
                node._active_segment_plan_cache = None
                node._path_preview_payload_cache = None
                node._needs_task_configuration = True
                node._path_plan_request_cache_key = None
                node.replan_requested = False
                node.state = SchedulerState.READY
                node._starting_snapshot = plan
            ok, message = node._start_execution()
        except Exception as exc:
            ok, message = False, str(exc)
            if getattr(node,"_snapshot_execution",None) is record:
                node._stop_execution()
        finally:
            node._starting_snapshot = None
        if not ok:
            restore_process(node,record)
            node._snapshot_execution = None
            if node.task_config is getattr(node,"_snapshot_task_config",None) and node.task_config is not original:
                node.task_config = original
                node._continuation_checkpoint = None
                node.current_path = None
                if node.state == SchedulerState.READY:
                    node.state = SchedulerState.STOPPED
            node._needs_task_configuration = True
        if record["state"]=="pending":
            journal.update(record,"running" if ok else "failed",message)
        if ok:
            if getattr(node,"_snapshot_execution",None) is record:
                node._snapshot_breakpoint = None
            try:
                node._publish_task_path_to_mqtt()
            except Exception:
                logging.exception("Could not enqueue task path")
        return ok, message
