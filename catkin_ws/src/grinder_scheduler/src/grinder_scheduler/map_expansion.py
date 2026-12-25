"""Scheduler-owned expansion lease. Heavy replay runs outside the ROS process."""
import base64
import hashlib
import math
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time
import uuid

from .map_activation import new_session
from .map_restore import qualified
from .map_publications import _atomic_json, _digest, verify_working_copy
from .map_asset_revision import get_or_compute_map_asset_revision


def check(value, message):
    if not value:
        raise ValueError(message)


def active(node):
    return bool(getattr(node, "_map_trial", None) or
                getattr(getattr(node, "_expansion", None), "occupied", False))


def cancel(node):
    manager = getattr(node, "_expansion", None)
    if manager and manager.occupied:
        manager.interrupted = True


class WheelEvidence:
    """Require consecutive fresh, distinct driver samples, including zero targets."""
    def __init__(self):
        self.observation = None

    def observe(self, msg, now, ros_now):
        stamp = msg.header.stamp.to_sec()
        old = self.observation
        if old and stamp == old[0] and msg.feedback_valid:
            # Driver can republish a sample. It neither advances nor refreshes evidence.
            if not any((msg.target_left_wheel_speed, msg.target_right_wheel_speed,
                        msg.feedback_left_wheel_speed, msg.feedback_right_wheel_speed)):
                return
        if (not msg.feedback_valid or not 0 < stamp or not 0 <= ros_now-stamp <= .5
                or (old and stamp <= old[0])):
            self.observation = None
            return
        zero = not any((msg.feedback_left_wheel_speed, msg.feedback_right_wheel_speed,
                        msg.target_left_wheel_speed, msg.target_right_wheel_speed))
        continuous = old and now-old[1] <= .5 and stamp-old[0] <= .5 and old[3]
        self.observation = (stamp, now, old[2] if continuous else now,
                            (old[3]+1 if continuous else 1) if zero else 0)

    def fresh(self, now):
        sample = self.observation
        return bool(sample and 0 <= now-sample[1] <= .5)

    def stopped(self, now):
        sample = self.observation
        return bool(sample and 0 <= now-sample[1] <= .5 and
                    sample[3] >= 3 and sample[1]-sample[2] >= .3)


def speed_limit(requested):
    # A zero request would otherwise fall back to the ordinary chassis limit.
    if not math.isfinite(requested) or requested < 0:
        return float("nan")
    return min(requested, .15) if requested > 0 else .15


def drive_safe(node):
    status = node.last_chassis_status
    return (node._chassis_connection_for_report() and node._expansion_wheels.fresh(time.monotonic())
            and not status.disc_enabled
            and status.disc_speed_feedback == 0 and not node._motion.latched
            and node._localization_motion_status()[0])


def permit(node, segment):
    if getattr(node, "_map_trial", None):
        return False
    manager = getattr(node, "_expansion", None)
    if not manager or not manager.occupied:
        return not segment
    return bool(segment and manager.driving == segment and not manager.interrupted
                and time.monotonic() < manager.deadline and time.monotonic()-manager.last_progress < 1.2
                and drive_safe(node))


class Expansion:
    def __init__(self, node, publication=False):
        self.node = node
        self.store = node._map_publications
        self.publication = publication
        self.local_tracking = self.free_space = self.automatic = self.hot = False
        self.occupied = self.interrupted = False
        self.driving = ""
        self.deadline = 0.
        self.data = None
        self.worker = None
        self.path = None
        self.lock = threading.RLock()
        self.receipts = {}
        self.last_progress = 0.

    def persist(self, phase, reason=""):
        d = self.data
        d.update(state=phase, reason=reason, version=d["version"]+1)
        _atomic_json(self.path, d)
        self.occupied = phase not in ("stored", "discarded", "interrupted")
        if not self.occupied:
            self.driving = ""
            self.interrupted = False

    def select(self, mid):
        path = self.store._directory(mid)/"expansion.json"
        if self.path == path:
            return
        check(not self.occupied, "请先结束当前地图补扫")
        self.path = path
        self.data = None
        if path.exists():
            self.data = json.loads(path.read_bytes())
            check(self.data["map"] == mid, "草稿地图不匹配")
            if self.data["state"] == "pending":
                if self.store.lookup(mid, self.data["operation"]):
                    self.persist("discarded")
                elif (path.parent/"restore.json").exists():
                    self.occupied = True
                else:
                    self.persist("stored", "未完成发布，请重新校验")
            elif self.data["state"] not in ("stored", "discarded", "interrupted"):
                # A crash may happen after the recorder sealed the segment but
                # before the scheduler checkpointed it. Only adopt a complete seal.
                d = self.data
                if (not d.get("testFor") and d["state"] == "sealing" and d["segment"] not in d["parts"]
                        and (path.parent/d["segment"]/"seal").is_file()):
                    try:
                        info = json.loads((path.parent/d["segment"]/"session.json").read_bytes())
                        if (info.pop("checksum") == _digest(info) and info["state"] == "sealed"
                                and not info["reason"] and info["map_id"] == mid
                                and info["map_revision"] == d["base"] and info["publication"] == d["parent"]):
                            d["parts"].append(d["segment"])
                            d["frames"] += len(info["frames"])
                    except (OSError, ValueError, KeyError):
                        pass
                d["current"] = 0
                self.persist("interrupted", "上次采集已中断，仅保留完整段，请重新定位后继续")

    def parent(self, request, ready=True):
        node = self.node
        check(request.map_session == node._map_session and request.map_session, "地图会话已变化")
        head = self.store._index(request.map_id)["head"]
        check(head and not head.get("deleted") and head["publicationId"] == request.publication_id
              and head["assetRevision"] == request.base_revision, "原地图版本已变化，不能拼接")
        if ready:
            ok, _, status = node._localization_motion_status()
            check(ok and status.get("base_only", True) and status["map_id"] == request.map_id and
                  status["map_revision"] == request.base_revision, "请先在原图可靠区域完成定位")
            check(not node._motion.latched and not node._exec_active
                  and not node._manual_command_active and node.state.value not in ("RUNNING","PAUSED","PLANNING"), "请先停车并确认设备空闲")
            check(drive_safe(node), "请检查底盘连接并等待磨盘停稳")
            check(node._expansion_wheels.stopped(time.monotonic()), "请等待左右车轮反馈连续停稳")
            verify_working_copy(node, request.map_id, request.base_revision, head=head)
        return head

    def launch(self, module, *args):
        env = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
        env["PYTHONPATH"] = os.pathsep.join(sys.path)
        self.worker = subprocess.Popen([sys.executable, "-B", "-m", "grinder_scheduler."+module,
                                        *map(str, args)], env=env, stdin=subprocess.DEVNULL)
        self.last_progress = time.monotonic()

    def start(self, request):
        d = self.data
        d["testFor"] = ""
        if request.action == "recheck":
            check(d["parts"], "请先封存补扫段")
            tests = d.setdefault("tests", {})
            d["testFor"] = next((x for x in d["parts"] if x not in tests), d["parts"][-1])
        check(d["testFor"] or len(d["parts"]) < 8, "最多八段，请先完成校验")
        check(shutil.disk_usage(self.path.parent).free > 1024**3, "存储空间不足")
        segment = uuid.uuid4().hex
        d.update(segment=segment, current=0, candidate="", job="", result={})
        self.capture_start = time.monotonic()
        self.persist("preparing")
        self.deadline = time.monotonic()+6
        self.launch("expansion_record", self.path.parent/ d["base"], self.path.parent/segment,
                    "--map-id", d["map"], "--publication-id", d["parent"], "--controlled",
                    "--duration", "100", *(["--local"] if self.local_tracking and not d["testFor"] else []))

    def stop_wheels(self):
        self.driving = ""
        self.node._stop_expansion_drive()

    def interrupt(self):
        self.data["current"] = 0
        self.stop_wheels()
        if self.worker and self.worker.poll() is None:
            self.worker.terminate()
        self.worker = None
        self.persist("interrupted", "补扫中断，仅保留已封存段，恢复需重新核验原图")

    def tick(self):
        # Hash a completed candidate outside the command lock. Publish checks the
        # file signatures again and recovery always verifies the installed bytes.
        with self.lock:
            job = (self.path.parent/self.data["job"] if self.occupied and self.data["state"]=="verifying"
                   and self.worker and self.worker.poll()==0 else None)
        if job is not None and (job/"result.json").exists():
            get_or_compute_map_asset_revision(job/"bundle")
        with self.lock:
            if not self.occupied or self.data["state"] == "pending":
                return
            d = self.data
            now = time.monotonic()
            phase = d["state"]
            if (self.interrupted or now > self.deadline or self.node._motion.latched
                    or (phase in ("preparing","recording","sealing") and not drive_safe(self.node))):
                self.interrupt()
                return
            if not self.worker:
                return
            code = self.worker.poll()
            if phase == "verifying":
                if code is None:
                    return
                self.worker = None
                result = self.path.parent/d["job"]/"result.json"
                if code or not result.exists():
                    self.persist("paused", "校验失败，请检查回访、接缝和重复结构")
                else:
                    d["result"] = json.loads(result.read_bytes())
                    d["candidate"] = _digest(d["result"])
                    self.persist("review")
                return
            root = self.path.parent/d["segment"]
            if code is None:
                if phase == "recording" and now-self.capture_start >= 95:
                    self.stop_wheels()
                    self.pause_at = now
                    self.persist("sealing", "采集到时，等待左右轮停稳")
                    phase = "sealing"
                if phase == "sealing" and not (root/"seal").exists():
                    if self.node._expansion_wheels.stopped(now):
                        (root/"seal").touch(exist_ok=False)
                    elif now-self.pause_at > 3:
                        self.interrupt()
                        return
                progress = root/"progress.json"
                if progress.exists():
                    update = json.loads(progress.read_bytes())
                    d["local"] = bool(update.get("local"))
                    count = update["frames"]
                    if count > d["current"]:
                        d["current"] = count
                        self.last_progress = now
                        if phase == "preparing":
                            self.persist("recording")
                            self.driving = d["segment"]
                if now-self.last_progress > (1.2 if phase == "recording" else 30):
                    self.interrupt()
                return
            self.worker = None
            self.stop_wheels()
            session = root/"session.json"
            info = json.loads(session.read_bytes()) if session.exists() else {}
            if (code or phase != "sealing" or not (root/"seal").is_file()
                    or info.pop("checksum", None) != _digest(info) or info.get("state") != "sealed"
                    or info.get("reason") or info.get("map_id") != d["map"]
                    or info.get("map_revision") != d["base"] or info.get("publication") != d["parent"]
                    or not self.node._expansion_wheels.stopped(now)):
                d["current"] = 0
                self.persist("paused", "本段不完整，未参与合并，请继续补扫")
                return
            if d.get("testFor"):
                source = self.path.parent/d["testFor"]
                session = json.loads((source/"session.json").read_bytes())
                meta = session["frames"][0]["meta"]
                # Never populate survey truth from the estimated trajectory.
                _atomic_json(source/"survey.template.json", dict(
                    policy="fixed-base-r3.1", site_approved=False,
                    calibration=_digest([meta["imu_from_lidar"], meta["imu_from_base"]]),
                    session=session["checksum"], recheck=_digest(info),
                    controls=[dict(frame=None, imu_xyz=[], map_xyz=[]) for _ in range(3)]))
                d["tests"][d["testFor"]] = d["segment"]
                d["current"] = 0
                self.persist("paused", "独立复测已封存，不参与建图 · 已复测 %d/%d 段" %
                             (len(d["tests"]), len(d["parts"])))
                return
            d["parts"].append(d["segment"])
            d["frames"] += len(info["frames"])
            d["current"] = 0
            self.persist("paused")

    def command(self, req):
        op, mid = req.action, req.map_id
        self.select(mid)
        d = self.data
        phase = d["state"] if d else "none"
        if op == "query":
            if (self.occupied and req.draft_id == d["id"] and req.map_session == self.node._map_session
                    and req.segment_id == d["segment"] and time.monotonic() < self.deadline):
                self.deadline = time.monotonic()+6
            return
        if op == "start":
            check(phase in ("none", "discarded") and not req.draft_id, "已有草稿，请先恢复或放弃")
            head = self.parent(req)
            check(not self.node._edit_drafts().data.get("active"), "请先结束建图编辑")
            self.data = dict(map=mid, parent=req.publication_id, base=req.base_revision,
                             seq=head["publishSeq"], id=uuid.uuid4().hex, version=0, parts=[],
                             frames=0, state="stored", segment="", candidate="", current=0)
            self.interrupted = False
            self.occupied = True
            self.stop_wheels()
            self.parent(req)
            self.start(req)
            return
        check(d and phase not in ("discarded","pending") and req.map_session == self.node._map_session
              and (req.draft_id, req.revision, req.segment_id, req.publication_id, req.base_revision,
                   req.candidate_id) == (d["id"], d["version"], d["segment"], d["parent"], d["base"],
                                         d["candidate"]), "草稿已变化，请刷新")
        if self.occupied and (self.interrupted or time.monotonic() >= self.deadline):
            self.interrupt()
            raise ValueError("补扫已中断，请重新查询")
        self.deadline = time.monotonic()+6
        if op == "pause" and phase == "recording":
            self.stop_wheels()
            self.pause_at = time.monotonic()
            self.persist("sealing", "已下发停车，等待左右轮停稳后封存")
        elif op in ("resume","recheck") and phase in ("stored","paused","interrupted","review"):
            self.parent(req)
            self.occupied = True
            self.stop_wheels()
            self.start(req)
        elif op in ("stash","discard") and phase in ("paused","review","stored","interrupted","preparing"):
            if self.worker:
                self.interrupt()
            self.persist("stored" if op == "stash" else "discarded")
        elif op == "freeze" and phase in ("paused","stored","interrupted","review"):
            self.parent(req)
            check(d["parts"], "尚无完整采集段")
            self.occupied = True
            self.stop_wheels()
            _, assets, layers = self.store.resolve(mid,d["parent"], verify_assets=False)
            d.update(job=uuid.uuid4().hex, candidate="", result={})
            job = self.path.parent/d["job"]
            job.mkdir()
            _atomic_json(job/"input.json", dict(map=mid, revision=d["base"], parent=d["parent"],
                         assets=str(assets.resolve()), layers=layers,
                         tests=d.get("tests", {}), free_space=self.free_space, automatic=self.automatic,
                         segments=[str((self.path.parent/x).resolve()) for x in d["parts"]]))
            self.persist("verifying")
            self.launch("expansion_candidate", job)
        elif op == "publish" and phase == "review":
            self.parent(req)
            check(self.eligible() and req.inherit_layers and req.keep_crop, "候选未通过或未确认继承范围")
            path = self.path.parent/"restore.json"
            check(not path.exists(), "已有待恢复版本")
            job = path.parent/d["job"]
            result = json.loads((job/"result.json").read_bytes())
            check(_digest(result) == d["candidate"] and
                  _digest(json.loads((job/"layers.json").read_bytes())) == result["layers"]
                  and get_or_compute_map_asset_revision(job/"bundle") == result["asset"],
                  "候选已变化，请重新校验")
            record = self.node._find_recorded_map_by_id(mid)
            check(get_or_compute_map_asset_revision(record["bundle_dir"]) == d["base"], "原图文件已变化")
            check(not self.interrupted and time.monotonic() < self.deadline and drive_safe(self.node)
                  and self.node._expansion_wheels.stopped(time.monotonic()), "续建已中断或车轮未停稳")
            d["operation"] = "expand-"+d["id"]+"-"+d["candidate"]
            intent = dict(self.store._identity(mid), target=d["parent"], expected=d["seq"],
                          operation=d["operation"], expansion=d["job"], candidate=d["candidate"])
            # Lock out old-map writes until the boot transaction and localization recheck.
            self.persist("pending", "已提交，等待停车后切换并核验定位" if self.hot else
                         "已提交，需重启板端服务装载新版本并重新定位")
            try:
                _atomic_json(path, intent)
            except Exception:
                if not path.exists():
                    self.persist("review")
                raise
            new_session(self.node)
            if self.hot:
                self.node._hot_pending = True
        else:
            raise ValueError("当前阶段不允许此操作")

    def eligible(self):
        d = self.data
        if not self.publication or d["state"] != "review":
            return False
        result = d["result"]
        return ((not result.get("automatic") or self.automatic)
                and (not result.get("grid", {}).get("free_added") or self.free_space)
                and qualified(result) and result["grid"]["conflicts"] == 0 and result["grid"]["occupied_added"] > 0
                and result["yaw"] == 0 and result["parent"] == d["parent"]
                and result["base"] == d["base"] and _digest(result) == d["candidate"])

    def handle(self, req, pb):
        reply = pb.MapExpansionResponse(request_id=req.request_id, result=pb.RESULT_FAILED)
        with self.lock:
            try:
                check(req.request_id and len(req.request_id) <= 80 and req.map_id, "请求缺少编号或地图")
                signature = hashlib.sha256(req.SerializeToString()).digest()
                prior = self.receipts.get(req.request_id)
                if prior:
                    check(prior[0] == signature, "重复操作编号")
                    return prior[1]
                self.command(req)
                d = self.data
                reply.free_mb = shutil.disk_usage(self.store.root).free//1024**2
                reply.state = "none"
                b = reply.binding
                b.map_session = self.node._map_session
                b.map_id = req.map_id
                if d and d["state"] != "discarded":
                    b.base_revision, b.publication_id = d["base"], d["parent"]
                    b.draft_id, b.revision = d["id"], d["version"]
                    b.segment_id, b.candidate_id = d["segment"], d["candidate"]
                    reply.frames, reply.segments = d["frames"]+d["current"], len(d["parts"])
                    reply.state, reply.message = d["state"], d["reason"]
                    if d.get("local") and reply.state == "recording":
                        reply.message = "局部跟踪 · 请立即返回原图重叠区，恢复原图定位后再暂停"
                    if d.get("testFor") and reply.state == "recording":
                        reply.message = "独立复测 · 第 %d 段 · 请沿原图重叠区域移动并回访" % (d["parts"].index(d["testFor"])+1)
                    if d["state"] == "review":
                        result = d["result"]
                        reply.added_points = result["points"]
                        reply.added_cells = result["grid"]["occupied_added"]
                        reply.conflicts = result["grid"]["conflicts"]
                        png = (self.path.parent/d["job"]/"compare.png").read_bytes()
                        check(_digest(base64.b64encode(png).decode()) == result["preview"], "预览已变化")
                        reply.preview_png = png
                        reply.publishable = self.eligible()
                        if not qualified(result):
                            reply.message = "仅供对比 · " + result.get("review_reason", "缺少完整验收证据")
                        elif reply.publishable:
                            reply.message = ("自动验收" if result.get("automatic") else "控制点验收") + "、接缝和独立复测通过，装载后仍需核验定位"
                        elif reply.conflicts or not reply.added_cells:
                            reply.message = "原图存在冲突或没有新增障碍栅格，不能发布"
                        else:
                            reply.message = "未开放正式发布或原图绑定不匹配"
                        if result["grid"].get("free_added"):
                            reply.message += " · 绿色新增可通行 %d 格，仍受禁区和规划限制" % result["grid"]["free_added"]
                reply.result = pb.RESULT_SUCCESS
                if req.action != "query":
                    if len(self.receipts) >= 64:
                        self.receipts.pop(next(iter(self.receipts)))
                    self.receipts[req.request_id] = signature, reply
            except Exception as err:
                reply.message = str(err)
                if self.occupied and self.data and not self.worker and self.data["state"] in (
                        "preparing","verifying","stored","interrupted"):
                    self.interrupt()
            return reply
