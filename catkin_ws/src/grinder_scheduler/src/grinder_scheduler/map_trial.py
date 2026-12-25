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
        if not (same and fresh and status.get("ready") and status.get("quality_valid")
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
