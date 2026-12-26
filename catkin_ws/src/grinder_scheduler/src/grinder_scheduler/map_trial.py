"""Serialized first localization of installed expansion maps. Never restart motion."""
import json
import time

from .map_publications import _atomic_json, _sync, verify_working_copy, accepted_trial
from .map_activation import new_session
from .map_restore import schedule, recover
from .map_expansion import stopped, stop_message


def require_stop(node):
    if not stopped(node):
        raise RuntimeError(stop_message(node))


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
    require_stop(node)
    state["armed"] = True
    _atomic_json(path, state)
    node._map_trial = Trial(mid, path, state)
    node._stop_expansion_drive()
    if not state.get("base") or state["base"] == revision:
        node._map_trial.reject("缺少独立原图核验凭据，恢复原图")


def resume_interrupted(node, *, before_install=None):
    store = node._map_publications
    for path in store.root.glob("*/installed.json"):
        state = json.loads(path.read_bytes())
        if not state.get("trial") or state.get("accepted"):
            continue
        mid = state["map"]
        if path.parent != store._directory(mid):
            raise RuntimeError("定位核验事务身份不一致，请恢复原设备和项目配置")
        if not store.enabled:
            raise RuntimeError("未完成的续建核验需要地图发布功能")
        if state.get("armed"):
            head = store._index(mid)["head"]
            if head.get("trialOperation") and accepted_trial(store, mid, head):
                _atomic_json(path, dict(state, accepted=True))
                continue
            trial = Trial(mid, path, state)
            trial.reject("定位核验期间服务重启")
            trial.restore(store, node._super_lio_map_root, before_install=before_install)
            if (store._index(mid)["head"] or {}).get("restoredFrom") != state["previous"]:
                raise RuntimeError("未能恢复原地图")


class Trial:
    def __init__(self, mid, path, state):
        self.mid, self.path, self.state = mid, path, state
        self.started = time.monotonic()
        self.last = self.since = None
        self.samples = self.good_frames = 0
        self.reason = state.get("failure", "")

    def reject(self, reason):
        self.reason = reason
        self.state.update(failure=reason, rejectedAt=int(time.time()))
        _atomic_json(self.path, self.state)

    def observe(self, now, stamp, status):
        if self.reason:
            return "rollback"
        same = status.get("map_id") == self.mid and status.get("map_revision") == self.state["asset"]
        fresh = self.started <= stamp <= now and now-stamp <= .5
        if (now-self.started >= 120 or (now-self.started > 5 and now-stamp > 3)
                or (fresh and (status.get("state") in ("ERROR","FAILED","LOST") or
                               (status.get("ready") and not same)))):
            self.reject("新图定位核验超时" if now-self.started >= 120 else "新图定位失败或失联")
            return "rollback"
        frame = status.get("observation_ns", 0) / 1e9
        good = status.get("good_frames", 0)
        parent = (self.state.get("base") and self.state.get("operation")
                  and self.state["base"] != self.state["asset"]
                  and status.get("parent_verified") is True
                  and status.get("parent_revision") == self.state["base"]
                  and status.get("parent_operation") == self.state["operation"]
                  and status.get("parent_observation_ns") == status.get("observation_ns"))
        if not (same and fresh and parent and status.get("base_only") and status.get("base_evidence")
                and status.get("ready") and status.get("quality_valid") and status.get("state") == "READY"
                and good > 0 and self.started <= frame <= stamp and now-frame <= .5):
            self.last = self.since = None
            self.samples = 0
            return "waiting"
        if (self.last is None or frame-self.last > .5 or frame < self.last
                or (frame != self.last and good <= self.good_frames)):
            self.since, self.samples = frame, 0
        if self.last != frame:
            self.samples += 1
            self.last, self.good_frames = frame, good
        return "accept" if self.samples >= 10 and frame-self.since >= 2 else "waiting"

    def restore(self, store, root, *, before_install=None):
        head = store._index(self.mid)["head"]
        op = "auto-rollback-" + self.state["operation"]
        if not store.lookup(self.mid, op):
            if (head["assetRevision"] != self.state["asset"] or
                    head["parentId"] != self.state["previous"] or
                    store.lookup(self.mid, self.state["operation"])["publicationId"] != head["publicationId"]):
                raise ValueError("回退目标已变化")
            _atomic_json(self.path.parent/(head["publicationId"]+".rejected.json"), self.state)
            if not (self.path.parent/"restore.json").exists():
                schedule(store, self.mid, self.state["previous"], head["publishSeq"], op, rollback=True)
        recover(store, root, only=self.mid, operation=op, before_install=before_install)
        head = store._index(self.mid)["head"]
        if head.get("restoredFrom") != self.state["previous"] or not store.lookup(self.mid, op):
            raise RuntimeError("原图恢复未完成")

    def tick(self, node):
        if self.state.get("accepted"):
            if stopped(node):
                _atomic_json(self.path, self.state)
                node._map_trial = None
            return
        with node._localization_status_lock:
            stamp, status = node._localization_status_at, dict(node._localization_status or {})
        action = self.observe(time.monotonic(), stamp, status)
        if not stopped(node):
            # Observe failures and timeouts even when the chassis is offline.
            # Never accept, change maps or accumulate good samples without a stop.
            self.since = self.last = None
            self.samples = 0
            return
        if action == "waiting":
            return
        store = node._map_publications
        if action == "accept":
            try:
                head = verify_working_copy(node, self.mid, self.state["asset"],
                                           service=getattr(node, "map_service", None))
                if (not head or head.get("trialOperation") != self.state["operation"]
                        or head["assetRevision"] != self.state["asset"]):
                    raise ValueError("新图发布凭据已变化")
                if self.state.get("previous"):
                    original = store.resolve(self.mid, self.state["previous"])[0]
                    if head["parentId"] != original["publicationId"] or original["assetRevision"] != self.state["base"]:
                        raise ValueError("原图版本与核验依据不匹配")
                if not stopped(node) or not node._localization_motion_status()[0]:
                    self.last = self.since = None
                    self.samples = 0
                    return
            except Exception:
                self.reject("新图工作副本核验失败")
            else:
                # The receipt is the commit point. A crash before updating the
                # mutable marker must not roll back an already released version.
                accepted = dict(self.state, accepted=True, publicationId=head["publicationId"],
                                verifiedSamples=self.samples, stableSeconds=self.last-self.since,
                                acceptedAt=int(time.time()))
                proof = self.path.parent/(head["publicationId"]+".accepted.json")
                staging = proof.with_suffix(".pending")
                _atomic_json(staging, accepted)
                try:
                    if store._index(self.mid)["head"] != head:
                        self.reject("验收期间地图版本已变化")
                        return
                    # Serialize the commit point with status updates, without holding
                    # the heartbeat lock during grid verification or file fsync.
                    with node._localization_status_lock:
                        if (not stopped(node) or getattr(node, "_map_switching", False)
                                or getattr(node, "_navigation_refresh_pending", False)):
                            self.last = self.since = None
                            self.samples = 0
                            return
                        if self.observe(time.monotonic(), node._localization_status_at,
                                        node._localization_status or {}) != "accept":
                            return
                        staging.replace(proof)
                        self.state = accepted
                    _sync(proof.parent)
                finally:
                    staging.unlink(missing_ok=True)
                _atomic_json(self.path, accepted)
                if stopped(node):
                    node._map_trial = None
                return
        node._map_switching = True
        node._stop_expansion_drive()
        node._prepare_for_map_mode_switch("expansion_rollback")
        require_stop(node)
        node._ensure_super_lio_proxies()
        require_stop(node)
        if not node._super_lio_stop_proxy().success:
            raise RuntimeError("等待停止新图定位")
        new_session(node)
        node._navigation_refresh_pending = True
        require_stop(node)
        self.restore(store, node._super_lio_map_root, before_install=lambda: require_stop(node))
        require_stop(node)
        node._load_map_registry_state()
        node._drawing_obstacle_store = None
        if node._current_map_id() == self.mid:
            node.map_service = node._build_offline_map_service_for_map(self.mid)
            node._preview_snapshot_cache_key = node._preview_snapshot_cache = None
            node._last_seen_map_id = ""
        node._clear_navigation_costmaps()
        require_stop(node)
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
    if not stopped(node):
        return
    if not node._map_switching:
        manager.seed = stationary_seed(node, mid, d["base"], time.monotonic())
    node._map_switching = True
    node._navigation_refresh_pending = True
    node._stop_expansion_drive()
    node._prepare_for_map_mode_switch("expansion_install")
    node._ensure_super_lio_proxies()
    require_stop(node)
    if not node._super_lio_stop_proxy().success:
        raise RuntimeError("等待原图定位退出")
    require_stop(node)
    recover(store, node._super_lio_map_root, only=mid, operation=op,
            before_install=lambda: require_stop(node))
    require_stop(node)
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
        require_stop(node)
        activate(node, mid, "expansion_install", expected=revision)
        seed = getattr(manager, "seed", None)
        now = time.monotonic()
        wheels = node._expansion_wheels
        if (seed and 0 <= now-seed["captured"] <= 30 and stopped(node)
                and wheels.observation[2] <= seed["captured"] and not node._motion.latched):
            node._seed_expansion_pose(mid, revision, seed)
    except Exception:
        node._map_trial.reject("热装载或首次定位启动失败")
        raise
