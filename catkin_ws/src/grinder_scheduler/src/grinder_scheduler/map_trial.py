"""Serialized first localization of installed expansion maps. Never restart motion."""
import json
import time

from .map_publications import _atomic_json, verify_working_copy, accepted_trial
from .map_activation import new_session
from .map_restore import schedule, recover


def blocked(node):
    return getattr(node, "_map_trial", None) is not None


def arm(node, mid, revision):
    store = getattr(node, "_map_publications", None)
    if not store or not store.enabled:
        return
    path = store._directory(mid)/"installed.json"
    if not path.exists():
        return
    state = json.loads(path.read_bytes())
    if not state.get("trial") or state.get("accepted"):
        return
    if (blocked(node) and node._map_trial.mid == mid and node._map_trial.state == state
            and not node._map_trial.reason):
        return
    if blocked(node) or state["asset"] != revision or state["map"] != mid:
        raise ValueError("续建核验会话冲突")
    state["armed"] = True
    _atomic_json(path, state)
    node._map_trial = Trial(mid, path, state)
    node._stop_expansion_drive()


def resume_interrupted(node):
    store = node._map_publications
    for path in store.root.glob("*/installed.json"):
        state = json.loads(path.read_bytes())
        if not state.get("trial") or state.get("accepted"):
            continue
        mid = state["map"]
        if path.parent != store._directory(mid):
            continue
        if not store.enabled:
            raise RuntimeError("未完成的续建核验需要地图发布功能")
        if state.get("armed"):
            head = store._index(mid)["head"]
            if head.get("trialOperation") and accepted_trial(store, mid, head):
                _atomic_json(path, dict(state, accepted=True))
                continue
            trial = Trial(mid, path, state)
            trial.reject("定位核验期间服务重启")
            trial.restore(store, node._super_lio_map_root)
            if (store._index(mid)["head"] or {}).get("restoredFrom") != state["previous"]:
                raise RuntimeError("未能恢复原地图")


class Trial:
    def __init__(self, mid, path, state):
        self.mid, self.path, self.state = mid, path, state
        self.started = time.monotonic()
        self.last = self.since = None
        self.samples = 0
        self.reason = state.get("failure", "")

    def reject(self, reason):
        self.reason = reason
        self.state.update(failure=reason)
        _atomic_json(self.path, self.state)

    def observe(self, now, stamp, status):
        if self.reason:
            return "rollback"
        same = status.get("map_id") == self.mid and status.get("map_revision") == self.state["asset"]
        fresh = self.started <= stamp <= now and now-stamp <= .5
        if (now-self.started >= 120 or (now-self.started > 5 and now-stamp > 3)
                or (fresh and (status.get("state") in ("ERROR","FAILED","LOST") or
                               (status.get("ready") and not same)))):
            self.reject("新图定位失败、失联或超时")
            return "rollback"
        if not (same and fresh and status.get("base_only", True) and status.get("ready") and status.get("quality_valid")
                and status.get("state") == "READY"):
            self.last = self.since = None
            self.samples = 0
            return "waiting"
        if self.last is None or stamp-self.last > .5 or stamp < self.last:
            self.since, self.samples = stamp, 0
        if self.last != stamp:
            self.samples += 1
            self.last = stamp
        return "accept" if self.samples >= 10 and stamp-self.since >= 2 else "waiting"

    def restore(self, store, root):
        head = store._index(self.mid)["head"]
        op = "auto-rollback-" + self.state["operation"]
        if not store.lookup(self.mid, op):
            if (head["assetRevision"] != self.state["asset"] or
                    head["parentId"] != self.state["previous"] or
                    store.lookup(self.mid, self.state["operation"])["publicationId"] != head["publicationId"]):
                raise ValueError("回退目标已变化")
            _atomic_json(self.path.parent/(head["publicationId"]+".rejected.json"), self.state)
            if not (self.path.parent/"restore.json").exists():
                schedule(store, self.mid, self.state["previous"], head["publishSeq"], op)
        recover(store, root, only=self.mid, operation=op)
        head = store._index(self.mid)["head"]
        if head.get("restoredFrom") != self.state["previous"] or not store.lookup(self.mid, op):
            raise RuntimeError("原图恢复未完成")

    def tick(self, node):
        if self.state.get("accepted"):
            _atomic_json(self.path, self.state)
            node._map_trial = None
            return
        with node._localization_status_lock:
            stamp, status = node._localization_status_at, dict(node._localization_status or {})
        action = self.observe(time.monotonic(), stamp, status)
        if action == "waiting":
            return
        store = node._map_publications
        if action == "accept":
            try:
                head = verify_working_copy(node, self.mid, self.state["asset"])
                if not node._localization_motion_status()[0]:
                    return
            except Exception:
                self.reject("新图工作副本核验失败")
            else:
                # The receipt is the commit point. A crash before updating the
                # mutable marker must not roll back an already released version.
                accepted = dict(self.state, accepted=True)
                if head.get("trialOperation"):
                    _atomic_json(self.path.parent/(head["publicationId"]+".accepted.json"), accepted)
                self.state = accepted
                _atomic_json(self.path, accepted)
                node._map_trial = None
                return
        node._map_switching = True
        node._stop_expansion_drive()
        node._prepare_for_map_mode_switch("expansion_rollback")
        status = node.last_chassis_status
        if (not node._chassis_connection_for_report() or status.disc_enabled or status.disc_speed_feedback
                or not node._expansion_wheels.stopped(time.monotonic())):
            return
        node._ensure_super_lio_proxies()
        if not node._super_lio_stop_proxy().success:
            raise RuntimeError("等待停止新图定位")
        new_session(node)
        node._navigation_refresh_pending = True
        self.restore(store, node._super_lio_map_root)
        node._load_map_registry_state()
        node._drawing_obstacle_store = None
        if node._current_map_id() == self.mid:
            node.map_service = node._build_offline_map_service_for_map(self.mid)
            node._preview_snapshot_cache_key = node._preview_snapshot_cache = None
            node._last_seen_map_id = ""
        node._clear_navigation_costmaps()
        node._map_switching = False
        node._map_trial = None


def stationary_seed(node, mid, revision, now):
    import math
    ok, _, status = node._localization_motion_status()
    pose = node.ros_data_bridge.get_pose()
    if not (ok and status.get("base_only", True) and status.get("quality_valid")
            and status.get("map_id") == mid and status.get("map_revision") == revision
            and pose.get("odom_available") and 0 <= now-pose["odom_received_monotonic"] <= .3
            and pose["linear_speed_mps"] <= .015 and pose["angular_speed_radps"] <= .02
            and all(math.isfinite(pose[k]) for k in ("x","y","heading_deg"))):
        return None
    return dict(pose, captured=now)


def hot_install(node, manager):
    """Called under map serialization, never from a control callback."""
    from .map_activation import activate
    store = node._map_publications
    d = manager.data
    mid, op = d["map"], d["operation"]
    if node._exec_active or node._motion.latched or node._manual_command_active:
        return
    status = node.last_chassis_status
    if (not node._chassis_connection_for_report() or status.disc_enabled or status.disc_speed_feedback
            or not node._expansion_wheels.stopped(time.monotonic())):
        return
    if not node._map_switching:
        manager.seed = stationary_seed(node, mid, d["base"], time.monotonic())
    node._map_switching = True
    node._navigation_refresh_pending = True
    node._stop_expansion_drive()
    node._prepare_for_map_mode_switch("expansion_install")
    node._ensure_super_lio_proxies()
    if not node._super_lio_stop_proxy().success:
        raise RuntimeError("等待原图定位退出")
    recover(store, node._super_lio_map_root, only=mid, operation=op)
    receipt = store.lookup(mid, op)
    if not receipt:
        manager.persist("stored", "装载检查未通过，保留原图，请重新定位")
        node._map_switching = False
        return
    head = store._index(mid)["head"]
    if head["publicationId"] != receipt["publicationId"] or head["parentId"] != d["parent"]:
        raise ValueError("装载版本已变化")
    revision = head["assetRevision"]
    node._load_map_registry_state()
    node._drawing_obstacle_store = None
    arm(node, mid, revision)
    if not node._map_trial:
        raise RuntimeError("装载缺少首次定位核验记录")
    try:
        manager.persist("discarded")
        node.map_service = node._build_offline_map_service_for_map(mid)
        node._preview_snapshot_cache_key = node._preview_snapshot_cache = None
        node._last_seen_map_id = ""
        activate(node, mid, "expansion_install", expected=revision)
        seed = getattr(manager, "seed", None)
        now = time.monotonic()
        wheels = node._expansion_wheels
        if (seed and 0 <= now-seed["captured"] <= 30 and wheels.stopped(now)
                and wheels.observation[2] <= seed["captured"] and not node._motion.latched):
            node._seed_expansion_pose(mid, revision, seed)
    except Exception:
        node._map_trial.reject("热装载或首次定位启动失败")
        raise
