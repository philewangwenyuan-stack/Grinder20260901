"""Exclusive map mutations. STOP, pause and emergency commands never wait here."""
from functools import wraps
import os
import re
import secrets

from grinder_scheduler.map_asset_revision import get_or_compute_map_asset_revision, validate_grid, validate_pcd


def busy(node):
    state = getattr(node, "state", None)
    return (getattr(node, "_exec_active", False) or
            getattr(state, "value", state) in ("RUNNING", "PAUSED", "PLANNING") or
            getattr(node, "_manual_command_active", False))


def exclusive(name, request_type=None):
    """Reject competing writes at entry, before edit locks, ROS calls or side effects."""
    def decorate(method):
        @wraps(method)
        def guarded(self, payload, *args, **kwargs):
            lock = getattr(self, "_map_mode_delete_lock", None)
            if lock is None:  # Isolated mixins without a scheduler.
                return method(self, payload, *args, **kwargs)
            pb = self.sl_link_server.pb
            request = getattr(pb, request_type or name + "Request").FromString(payload)
            if ((name == "SettingsWrite" and not request.HasField("process"))
                    or (name == "TaskCommand" and request.command not in (pb.TASK_CMD_START, pb.TASK_CMD_RESUME))
                    or (name == "MapDraft" and request.operation == pb.MAP_DRAFT_QUERY)
                    or (name == "DrawingDraft" and request.operation == pb.DRAWING_CAPABILITIES)):
                return method(self, payload, *args, **kwargs)
            acquired = lock.acquire(False)
            try:
                if acquired and (name == "TaskCommand" or not busy(self)):
                    return method(self, payload, *args, **kwargs)
                response = getattr(pb, name + "Response")(result=pb.RESULT_BUSY, message="设备忙，请稍后重试")
                for field in ("request_id", "task_id", "map_id", "mode", "enabled", "map_kind", "operation"):
                    if hasattr(request, field) and hasattr(response, field):
                        setattr(response, field, getattr(request, field))
                code = re.sub(r"(?<!^)(?=[A-Z])", "_", name).upper()
                component = pb.COMP_SYSTEM if name == "RadarRelocalization" else pb.COMP_SCHEDULER
                if name == "SettingsWrite":
                    component = pb.COMP_SETTINGS
                return response.SerializeToString(), getattr(pb, "MSG_ID_" + code + "_RESPONSE"), component
            finally:
                if acquired:
                    lock.release()
        return guarded
    return decorate


def new_session(node):
    # A path response (including a delayed legacy plan) must not re-arm START.
    node._needs_task_configuration = hasattr(node, "_map_session")
    node._snapshot_breakpoint = node._candidate_task = None
    node._map_session = secrets.randbits(62) + 1
    node._last_activation_id = ""
    node._configured_session = None
    node.current_path = None
    node._path_plan_request_cache_key = None
    node._path_plan_request_cache_path_version = 0
    node.task_config.task_id = ""


def activate(node, map_id, reason, expected="", operation="", session=0):
    if busy(node):
        raise RuntimeError("设备忙，无法切换地图")
    if not map_id or node._is_live_map_id(map_id) or node._is_editing_draft(map_id):
        raise ValueError("需要已保存的地图")
    record = node._find_recorded_map_by_id(map_id) or {}
    bundle = record.get("bundle_dir")
    if not bundle:
        raise ValueError("地图资产不完整")
    for filename in ("loc_map.pcd", "plan_map.pcd"):
        validate_pcd(os.path.join(bundle, filename))
    validate_grid(os.path.join(bundle, "map.yaml"), os.path.join(bundle, "map.pgm"))
    revision = get_or_compute_map_asset_revision(bundle)
    if ((record.get("map_revision") and record["map_revision"] != revision) or
            (expected and expected != revision)):
        raise ValueError("地图版本已变化，请刷新地图目录")
    node._ensure_super_lio_proxies()
    status = node._super_lio_status_proxy()
    if status.state in ("MAPPING", "SAVING", "STARTING", "STOPPING"):
        raise RuntimeError("建图或模式切换尚未结束")
    same = (status.active_map_id == map_id and status.active_map_revision == revision
            and status.state in ("READY", "LOCALIZING", "RELOCALIZING"))
    selected = same and node._current_map_id() == map_id
    duplicate = operation and operation == getattr(node, "_last_activation_id", "")
    if duplicate and not selected:
        raise ValueError("上次切换未完成，请核对设备状态")
    if operation and not duplicate and session != node._map_session:
        raise ValueError("设备地图会话已变化，请刷新")
    result = dict(map_id=map_id, map_name=record.get("name", ""), map_revision=revision,
                  bundle_dir=bundle, relocalization_accepted=True, import_skipped=selected)
    if selected and not getattr(node, "_navigation_refresh_pending", False):
        if operation:
            node._last_activation_id = operation
        return result
    if busy(node):
        raise RuntimeError("设备忙，无法切换地图")
    with node._manual_drive_lock:
        if busy(node):
            raise RuntimeError("手控未结束")
        node._map_switching = True
    try:
        if not selected:
            new_session(node)
            node._last_activation_id = operation
            node._navigation_refresh_pending = True
            with node._localization_status_lock:
                node._localization_status = {}
                node._localization_status_at = 0.0
            if not same:
                node._prepare_for_map_mode_switch(reason)
                started = node._super_lio_start_localization_proxy(map_id=map_id)
                if not started.success:
                    raise RuntimeError(started.message or "定位启动失败")
            actual = node._super_lio_status_proxy()
            if (actual.active_map_id != map_id or actual.active_map_revision != revision
                    or actual.state not in ("READY", "LOCALIZING", "RELOCALIZING")):
                raise RuntimeError("设备实际地图或定位状态不匹配")
            record["map_revision"] = revision
            node._set_active_map_id(map_id, reason=reason, migrate_bindings=False)
        if not node._clear_navigation_costmaps():
            raise RuntimeError("导航环境刷新失败，请重新使用此地图")
        node._navigation_refresh_pending = False
        node._last_activation_id = operation
        return result
    finally:
        node._map_switching = False
