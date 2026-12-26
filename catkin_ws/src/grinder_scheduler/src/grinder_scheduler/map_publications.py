"""Read-only legacy catalog and opt-in local publication boundary (Linux)."""
from functools import lru_cache
from copy import deepcopy
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile
import uuid
import time
import threading

from grinder_scheduler.map_asset_revision import ASSET_FILES, compute_map_asset_revision, get_or_compute_map_asset_revision
from grinder_scheduler import expansion_contract as contract

_canonical = contract._canonical
_digest = contract._digest
_sync = contract._sync
_atomic_json = contract._atomic_json


class MapPublicationStore:
    def __init__(self, root, project_id, device_id, enabled=False):
        self.root = Path(root) / "map_publications"
        self.project = str(project_id or "").strip()
        self.device = str(device_id or "").strip()
        self.enabled = enabled
        self.sync_enabled = False
        self.sync_configuration_error = False
        self.sync_lock = threading.RLock()
        self.recovery_block = ""

    def check_recovery_identity(self):
        """Working bundles are shared by all identities. Check before any recovery writes."""
        paths = (path for name in ("restore.json", "installed.json", "unpublished.json")
                 for path in self.root.glob("*/" + name))
        for path in paths:
            data = json.loads(path.read_bytes())
            if path.name == "installed.json":
                if data.get("verified") is True and not (data.get("trial") and not data.get("accepted")):
                    continue
                mid = data["map"]
            else:
                mid = data["mapId"]
            if (not self.enabled or path.parent != self._directory(mid) or
                    (path.name == "restore.json" and any(data.get(k) != v for k,v in self._identity(mid).items()))):
                self.recovery_block = "未完成的地图事务与当前设备或项目身份不一致，请恢复原配置后重启"
                raise RuntimeError(self.recovery_block)

    def _identity(self, map_id):
        return dict(projectId=self.project, deviceId=self.device, mapId=map_id)

    def _directory(self, map_id):
        return self.root / _digest(self._identity(map_id))

    def _index(self, map_id):
        path = self._directory(map_id) / "index.json"
        try:
            data = json.loads(path.read_bytes())
        except FileNotFoundError:
            return {"identity": self._identity(map_id), "head": None, "operations": {}}
        head = data["head"]
        if (data["identity"] != self._identity(map_id) or not isinstance(head, dict)
                or not isinstance(head.get("publishSeq"), int) or head["publishSeq"] < 1
                or not head.get("publicationId") or not isinstance(data["operations"], dict)):
            raise ValueError("invalid publication index")
        return data

    def require_writable(self, mid):
        """Check durable state before touching registry, layers, or the working bundle."""
        if self.recovery_block:
            raise ValueError(self.recovery_block)
        if not self.enabled or not mid:
            return
        folder = self._directory(mid)
        if (folder/"restore.json").exists():
            raise ValueError("地图装载或恢复中，请等待完成")
        marker = folder/"installed.json"
        if marker.exists():
            state = self.installation(mid, self._index(mid)["head"])
            if state.get("trial") and not state.get("accepted"):
                raise ValueError("新图尚未完成定位核验，请先使用该地图")
        head = self._index(mid)["head"]
        if head and head.get("trialOperation") and not accepted_trial(self,mid,head):
            raise ValueError("新图核验凭据缺失，禁止修改")

    def lookup(self, map_id, operation_id):
        return self._index(map_id)["operations"].get(operation_id)

    def commit(self, map_id, bundle, *, operation_id, expected_seq, asset_revision,
               name, planning_revision, template_revision, drawing_layer_version,
               layers=None, deleted=False, restored_from="", save_receipt=None, created_at=None, trial=False, raw_revision="", audit=None):
        """Expose a complete snapshot only by replacing the publication index."""
        if not self.enabled:
            raise PermissionError("publication writes disabled")
        if not self.device or not map_id.strip() or not operation_id.strip():
            raise ValueError("missing publication identity")
        if (not name.strip() or not planning_revision.strip() or not template_revision.strip()
                or type(drawing_layer_version) is not int or not 0 <= drawing_layer_version < 2**32):
            raise ValueError("invalid layer references")
        import fcntl
        directory = self._directory(map_id)
        directory.mkdir(parents=True, exist_ok=True)
        _sync(self.root.parent)
        _sync(self.root)
        content = dict(self._identity(map_id), name=name, assetRevision=asset_revision,
                       planningRevision=planning_revision, templateRevision=template_revision,
                       drawingLayerVersion=drawing_layer_version)
        if raw_revision:
            content["rawGridRevision"] = raw_revision
        if layers is not None:
            content.update(layerHash=_digest(layers), deleted=bool(deleted))
        request = _digest([expected_seq, content, restored_from]) if restored_from else _digest([expected_seq, content])
        with (directory / "writer.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            index = self._index(map_id)
            previous = index["operations"].get(operation_id)
            if previous:
                if previous["request"] != request:
                    raise ValueError("operation conflict")
                return previous
            head = index["head"] or {}
            seq = head.get("publishSeq", 0)
            if seq != expected_seq:
                raise ValueError("stale publication")
            if compute_map_asset_revision(bundle) != asset_revision:
                raise ValueError("asset revision mismatch")
            if raw_revision and grid_revision(Path(bundle)/"map.yaml", Path(bundle)/"map.pgm") != raw_revision:
                raise GridMismatch("发布底图与资产不一致")
            if restored_from:
                source = self.resolve(map_id, restored_from, verify_assets=False)[0]
                if (not restorable(self, map_id, source) or source["assetRevision"] != asset_revision
                        or source["layerHash"] != content.get("layerHash")):
                    raise ValueError("restore source rejected, unverified or changed")
            if restored_from or head.get("contentHash") != _digest(content):
                assets = directory / asset_revision
                if not assets.exists():
                    with tempfile.TemporaryDirectory(dir=directory) as stage:
                        for filename in ASSET_FILES:
                            with open(Path(bundle) / filename, "rb") as src, open(Path(stage) / filename, "wb") as dst:
                                shutil.copyfileobj(src, dst, 1024 * 1024)
                                dst.flush()
                                os.fsync(dst.fileno())
                        if compute_map_asset_revision(stage) != asset_revision:
                            raise ValueError("bundle changed during snapshot")
                        _sync(stage)
                        os.rename(stage, assets)
                elif compute_map_asset_revision(assets) != asset_revision:
                    raise ValueError("damaged asset snapshot")
                head = dict(content, schemaVersion=1, publishSeq=seq + 1, publicationId=uuid.uuid4().hex,
                            contentHash=_digest(content), parentId=head.get("publicationId", ""))
                if trial:
                    head["trialOperation"] = operation_id
                    if audit is not None:
                        evidence = dict(audit, publicationId=head["publicationId"], parentId=head["parentId"],
                                        operation=operation_id, asset=asset_revision, createdAt=int(time.time()))
                        head["auditHash"] = _digest(evidence)
                        _atomic_json(directory/(head["publicationId"]+".audit.json"), evidence)
                if layers is not None:
                    _atomic_json(directory / (head["publicationId"] + ".layers.json"), layers)
                    head.update(schemaVersion=2, createdAt=int(created_at or time.time()), restoredFrom=restored_from,
                                syncIntent="delete" if deleted else "display")
                _atomic_json(directory / (head["publicationId"] + ".json"), head)
                index["head"] = head
            result = dict(request=request, publicationId=head["publicationId"], publishSeq=head["publishSeq"])
            if save_receipt:
                result["save"] = save_receipt
            index["operations"][operation_id] = result
            _atomic_json(directory / "index.json", index)
            marker = directory / "installed.json"
            # Older rollback clients cleared the trial with this exact sentinel.
            # Only a restore with an independently verified source can replace it.
            if restored_from and marker.is_file() and json.loads(marker.read_bytes()) == {"trial": False}:
                _atomic_json(marker, dict(map=map_id, asset=asset_revision, operation=operation_id,
                                          previous=head["parentId"], verified=False, trial=False,
                                          rollback=operation_id.startswith("auto-rollback-")))
            self.installation(map_id, head, persist=True)
            return result

    def installation(self, mid, head, persist=False):
        """A crash between index and marker writes is repaired from the operation journal."""
        path = self._directory(mid)/"installed.json"
        if not path.is_file():
            return None
        state = json.loads(path.read_bytes())
        if state.get("map") != mid:
            raise ValueError("安装记录地图不一致")
        op = state["operation"]
        receipt = self.lookup(mid, op)
        if not receipt or not head:
            raise ValueError("缺少安装操作凭据")
        pid = receipt["publicationId"]
        if state.get("publicationId", pid) != pid:
            raise ValueError("安装记录与操作不一致")
        if pid != head["publicationId"]:
            # Only supersede a proven ancestor. Never clear a pending trial.
            previous = self.resolve(mid, pid, verify_assets=False)[0]
            if (previous["assetRevision"] != state["asset"] or not restorable(self, mid, previous)
                    or (state.get("trial") and not state.get("accepted"))):
                raise ValueError("旧安装尚未核验")
            if head.get("trialOperation"):
                raise ValueError("新图安装凭据不一致")
            same_asset = state["asset"] == head["assetRevision"]
            # Require fresh localization and navigation for a replacement asset.
            current = next((key for key,value in self._index(mid)["operations"].items()
                            if value["publicationId"] == head["publicationId"]), None)
            if not current:
                raise ValueError("当前版本缺少操作记录")
            state = dict(map=mid, asset=head["assetRevision"], operation=current, verified=same_asset and state.get("verified") is True,
                         previous=pid, trial=False, rollback=False)
            pid = head["publicationId"]
        if head["assetRevision"] != state["asset"]:
            raise ValueError("装载资产与当前版本不一致")
        state["publicationId"] = pid
        if persist:
            _atomic_json(path,state)
        return state

    def describe(self, response, find_record, node=None):
        response.map_contract_version = 1
        response.device_id = self.device
        response.project_id = self.project
        for item in response.items:
            record = find_record(item.map_id) or {}
            bundle = record.get("bundle_dir")
            if not bundle:
                continue
            try:
                if not all((Path(bundle) / f).is_file() and (Path(bundle) / f).stat().st_size
                           for f in ASSET_FILES):
                    item.asset_state = 2
                    continue
                item.asset_state = 1
                if get_or_compute_map_asset_revision(bundle) != item.map_revision:
                    item.asset_state = 3
                    continue
                head = self._index(item.map_id)["head"] if self.device else None
                if self.enabled and node is not None:
                    try:
                        verify_working_copy(node, item.map_id, item.map_revision, record, head)
                    except GridMismatch:
                        item.asset_state = 3
                        item.sync_state = "grid_mismatch"
                        continue
                    except (ValueError, OSError, RuntimeError, KeyError, TypeError):
                        item.asset_state = 3
                        intent = self._directory(item.map_id)/"restore.json"
                        item.sync_state = "unpublished"
                        if intent.exists():
                            item.sync_state = ("install_pending" if "expansion" in json.loads(intent.read_bytes())
                                               else "restore_pending")
                        continue
                if not head:
                    continue
                if head.get("deleted") or head["assetRevision"] != item.map_revision:
                    item.asset_state = 3
                    continue
                if head["drawingLayerVersion"] != item.drawing_layer_version or head["name"] != item.name:
                    continue
                item.planning_revision = head["planningRevision"]
                item.template_revision = head["templateRevision"]
                item.publication_id = head["publicationId"]
                item.publish_seq = head["publishSeq"]
                if head.get("syncIntent") and self.enabled:
                    status = self.status(item.map_id, head)
                    item.sync_state = status["state"]
                    item.sync_attempts = status.get("attempts",0)
                    item.sync_stage = status.get("stage","")
                    item.retry_after_unix = status.get("next",0)
                    item.cloud_ack_seq = status.get("ackSeq",0)
                    item.cloud_publication_id = status.get("ackId","")
                marker = self._directory(item.map_id)/"installed.json"
                if marker.is_file():
                    installed = self.installation(item.map_id, head)
                    if installed.get("trial") and not installed.get("accepted"):
                        item.sync_state = "rollback_pending" if installed.get("failure") else "trial"
                    elif installed.get("rollback") and not installed.get("verified"):
                        item.sync_state = "rolled_back"
            except (OSError, KeyError, TypeError, ValueError, OverflowError, RuntimeError):
                self._strip_item(item)
                item.asset_state = 3

    @staticmethod
    def _strip_item(item):
        for key in ("asset_state", "publish_seq", "publication_id", "planning_revision", "template_revision",
                    "sync_state","sync_attempts","sync_stage","retry_after_unix","cloud_ack_seq","cloud_publication_id"):
            item.ClearField(key)

    def strip(self, response):
        for key in ("map_contract_version", "device_id", "project_id"):
            response.ClearField(key)
        for item in response.items:
            self._strip_item(item)

    def history(self, map_id):
        head = self._index(map_id)["head"]
        directory = self._directory(map_id)
        while head:
            pid = head["publicationId"]
            if len(pid) != 32 or uuid.UUID(hex=pid).hex != pid:
                raise ValueError("invalid publication ID")
            stored = json.loads((directory / (pid+".json")).read_bytes())
            if stored != head or any(head[k] != v for k,v in self._identity(map_id).items()):
                raise ValueError("publication identity mismatch")
            yield head
            if not head["parentId"]:
                break
            parent = uuid.UUID(hex=head["parentId"]).hex
            prior = json.loads((directory / (parent+".json")).read_bytes())
            if prior["publishSeq"]+1 != head["publishSeq"] or prior["publicationId"] != parent:
                raise ValueError("invalid publication ancestry")
            head = prior

    def resolve(self, map_id, publication_id, *, verify_assets=True):
        head = next((h for h in self.history(map_id) if h["publicationId"] == publication_id),None)
        if not head or not head.get("layerHash"):
            raise ValueError("publication is unavailable")
        directory = self._directory(map_id)
        layers = json.loads((directory / (publication_id+".layers.json")).read_bytes())
        revision = head["assetRevision"]
        if len(revision)!=64 or any(c not in "0123456789abcdef" for c in revision):
            raise ValueError("invalid asset revision")
        assets = directory / revision
        # Freeze verifies the immutable parent in the worker before and after replay.
        if _digest(layers) != head["layerHash"] or (verify_assets and (
                compute_map_asset_revision(assets) != head["assetRevision"] or
                ("rawGridRevision" in head and grid_revision(assets/"map.yaml", assets/"map.pgm")
                 != head["rawGridRevision"]))):
            raise ValueError("damaged publication")
        if head.get("auditHash"):
            evidence = json.loads((directory/(publication_id+".audit.json")).read_bytes())
            if (_digest(evidence) != head["auditHash"] or evidence["publicationId"] != publication_id
                    or evidence["operation"] != head.get("trialOperation")
                    or evidence["asset"] != revision or evidence["parentId"] != head["parentId"]):
                raise ValueError("续建验收记录不一致")
        return head, assets, layers

    def restore(self, map_id, publication_id, operation_id, expected_seq, delete=False):
        self.require_writable(map_id)
        head, assets, layers = self.resolve(map_id, publication_id)
        if (not restorable(self, map_id, head)
                or not restorable(self, map_id, self._index(map_id)["head"])
                or (delete and head["publishSeq"] != expected_seq)):
            raise ValueError("invalid restore source")
        return self.commit(map_id, assets, operation_id=operation_id, expected_seq=expected_seq,
            asset_revision=head["assetRevision"], name=head["name"], layers=layers,
            planning_revision=head["planningRevision"], template_revision=head["templateRevision"],
            drawing_layer_version=head["drawingLayerVersion"], deleted=delete, restored_from=publication_id,
            raw_revision=head.get("rawGridRevision",""))

    def _receipt(self, map_id):
        try:
            return json.loads((self._directory(map_id)/"transfer.json").read_bytes())
        except FileNotFoundError:
            return {}

    def status(self, map_id, head):
        result = self._receipt(map_id)
        if not self.project:
            return dict(state="unbound")
        if not self.sync_enabled:
            return dict(result,state="local")
        if self.sync_configuration_error:
            return dict(result, state="configuration_error")
        if result.get("state") == "conflict":
            return result
        if result.get("id") != head["publicationId"] and result.get("state") not in ("retry","uploading"):
            return dict(result,state="queued",stage="",attempts=0,next=0)
        if result.get("state") == "confirmed" and (
                result.get("ackId") != head["publicationId"] or type(result.get("ackSeq")) is not int
                or result.get("ackSeq") != head["publishSeq"]):
            return dict(result, state="conflict")
        if result.get("state") == "confirmed" and not result.get("verifiedExport"):
            return dict(result, state="uploaded")
        return result

    def retry(self, map_id, publication_id):
        with self.sync_lock:
            head = self._index(map_id)["head"]
            status = self.status(map_id, head)["state"] if head else None
            if status not in ("retry", "conflict") or head["publicationId"] != publication_id:
                raise ValueError("版本已变化或当前状态不可重试")
            receipt = self._receipt(map_id)
            if status == "conflict":
                if receipt.get("state") == "confirmed":
                    # Re-query the current export, never re-upload on a damaged receipt.
                    receipt["authorityDone"] = head["publishSeq"] - 1
                    receipt.pop("ackId", None)
                    receipt.pop("ackSeq", None)
                # An explicit reconciliation must query before any further upload.
                receipt.update(state="retry", reconcile=True)
            _atomic_json(self._directory(map_id)/"transfer.json",dict(receipt,next=0))

    def pump(self, transport, authority=None):
        """One operation per map per pass. A missing receipt means replay from the manifest."""
        if not self.sync_enabled or self.sync_configuration_error or not self.project or not self.root.exists():
            return
        for path in self.root.glob("*/index.json"):
            try:
                identity = json.loads(path.read_bytes())["identity"]
                mid = identity["mapId"]
                if identity != self._identity(mid) or path.parent != self._directory(mid):
                    continue
                self._transfer(mid, transport, authority)
            except Exception:
                import logging
                logging.exception("Publication recovery failed for %s",path.parent.name)

    def _transfer(self, mid, transport, authority):
        receipt = self._directory(mid)/"transfer.json"
        with self.sync_lock:
            progress = self._receipt(mid)
            if progress.get("state") == "conflict" or progress.get("next",0)>time.time():
                return
            if progress.get("reconcile") and not authority:
                return
            head = self._index(mid)["head"]
            # A later authority must reconcile previous file-only deliveries in order.
            cursor = "authorityDone" if authority else "done"
            done = progress.get(cursor, progress.get("ackSeq",0))
            if not head or done >= head["publishSeq"]:
                return
            h = None
            for item in self.history(mid):
                if item["publishSeq"] <= done:
                    break
                if item.get("syncIntent"):
                    h = item
            if h is None:
                return
            pid = h["publicationId"]
            folder = self._directory(mid)
            if (folder/(pid+".rejected.json")).exists():
                # Keep the rejected version in local history only.
                progress[cursor] = h["publishSeq"]
                _atomic_json(receipt, dict(progress, state="queued"))
                return
            marker = folder/"installed.json"
            if marker.exists():
                trial = json.loads(marker.read_bytes())
                if trial.get("trial") and not trial.get("accepted") and trial["asset"] == h["assetRevision"]:
                    return
            if h.get("trialOperation") and not accepted_trial(self, mid, h):
                return
            if progress.get("id") != pid:
                progress.update(id=pid,attempts=0,files={})
            progress.update(state="uploading",stage="verify",next=0,attempts=progress.get("attempts", 0)+1)
            _atomic_json(receipt,progress)
        try:
            _,assets,_ = self.resolve(mid,pid)
            progress["stage"] = "project"
            if transport.get_project_id() != self.project:
                raise ValueError("project mismatch")
            # The local chain includes rejected trials. The platform only sees
            # the last confirmed predecessor (or the last file-only export).
            parent = progress.get("ackId" if authority else "exportId")
            if parent is None:
                # Migrate old receipts without assuming a skipped version was delivered.
                parent = next((prior["publicationId"] for prior in self.history(mid)
                               if prior["publishSeq"] < h["publishSeq"] and prior.get("syncIntent")
                               and not (folder/(prior["publicationId"]+".rejected.json")).exists()), "")
            export = dict(self._identity(mid),publicationId=pid,publishSeq=h["publishSeq"],
                          parentId=parent,assetRevision=h["assetRevision"],mapName=h["name"],
                          scope="display",deleted=h["deleted"])
            if parent != h["parentId"]:
                export["localParentId"] = h["parentId"]
            if h.get("restoredFrom") and not h["deleted"]:
                export["restoredFrom"] = h["restoredFrom"]
            export["exportManifestId"] = _digest(export)
            if not h["deleted"]:
                from grinder_scheduler.display_export import prepare_export
                job = dict(map_id=mid, map_name=h["name"], local_map_dir=str(assets),
                           export_json=json.dumps(export), publication=export)
                names, data, manifest = job["prepared"] = prepare_export(job)
                hashes = manifest["sha256"].copy()
                hashes[names["map_info.json"]] = hashlib.sha256(data["map_info.json"]).hexdigest()
                export["fileSha256"] = hashes
            progress["stage"] = "query"
            ack = authority.query(deepcopy(export)) if authority else None
            if ack is None:
                if progress.get("reconcile"):
                    progress.update(state="conflict", stage="query")
                    _atomic_json(receipt,progress)
                    return
                if not h["deleted"]:
                    progress["stage"] = "files"
                    def checkpoint(filename, signature, completed=False):
                        files = progress.setdefault("files",{})
                        progress["stage"] = filename
                        if completed:
                            files[filename] = signature
                        _atomic_json(receipt,progress)
                        return files.get(filename) == signature

                    transport._upload_map(dict(job, checkpoint=checkpoint))
                    self.resolve(mid, pid)
                if authority:
                    progress["stage"] = "commit"
                    ack = authority.commit(deepcopy(export))
            if authority:
                if not ack:
                    raise RuntimeError("missing receipt")
                if (ack.get("committed") is not True or
                        any(type(ack.get(k)) is not type(v) or ack[k] != v for k,v in export.items())):
                    progress.update(state="conflict")
                    _atomic_json(receipt,progress)
                    return
                progress["verifiedExport"] = _digest(export)
                progress.update(ackId=pid,ackSeq=h["publishSeq"],authorityDone=h["publishSeq"],state="confirmed")
            else:
                progress["state"] = "local_delete" if h["deleted"] else "uploaded"
            progress.pop("reconcile",None)
            if h["publishSeq"] >= progress.get("done",0):
                progress.update(done=h["publishSeq"], exportId=pid)
            progress.update(stage="",next=0)
        except Exception:
            progress.update(state="retry",next=int(time.time())+min(3600,5*2**min(progress["attempts"],10)))
        _atomic_json(receipt,progress)

def _overlay_key(path):
    try:
        st = path.stat()
    except FileNotFoundError:
        return None
    return (st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns, st.st_ctime_ns)


@lru_cache(maxsize=16)
def _layer_digest(path, signature, metadata):
    # Keep metadata and digest only, never the potentially large NPY or base64.
    import base64
    layers = json.loads(metadata)
    if signature is not None:
        layers["overlay"] = base64.b64encode(path.read_bytes()).decode("ascii")
    return _digest(layers)


def working_layer_hash(node, mid, record):
    path = Path(node._map_state_dir(mid))/"overlay.npy"
    signature = _overlay_key(path)
    metadata = snapshot_layers(node, mid, record, include_overlay=False)
    encoded = _canonical(metadata)
    calculate = _layer_digest if len(encoded) <= 65536 else _layer_digest.__wrapped__
    digest = calculate(path, signature, encoded)
    if _overlay_key(path) != signature:
        raise ValueError("核验期间地图图层已变化")
    return digest


def snapshot_layers(node, map_id, record, include_overlay=True):
    directory = Path(node._map_state_dir(map_id))
    meta = directory/"map_overlay_state.json"
    regions = json.loads(meta.read_bytes())["regions"] if meta.exists() else {}
    layer = node._drawings().inspect_layer(map_id)
    if layer.get("pending") or layer.get("corrupt"):
        raise ValueError("图纸尚未提交")
    import base64
    overlay = directory/"overlay.npy"
    drawing = {k:v for k,v in layer.items() if k not in ("pending","last_response","last_request_id")}
    layers = dict(regions=regions,drawing=drawing,
        alignment={k:v for k,v in record.items() if k.endswith("_deg") or
                   k in ("alignment_yaw","raw_grid_alignment_yaw","alignment_source_frame_id","alignment_frame_id")},
        overlay=base64.b64encode(overlay.read_bytes()).decode("ascii") if include_overlay and overlay.exists() else "")
    return layers


def restorable(store, mid, h):
    return bool(h and h.get("layerHash") and not h["deleted"] and
            not (store._directory(mid)/(h["publicationId"]+".rejected.json")).exists() and
            (not h.get("trialOperation") or accepted_trial(store, mid, h)))


def accepted_trial(store, mid, head):
    proof = store._directory(mid)/(head["publicationId"]+".accepted.json")
    if not proof.is_file():
        return False
    verified = json.loads(proof.read_bytes())
    return (verified.get("publicationId", head["publicationId"]) == head["publicationId"]
            and verified.get("asset") == head["assetRevision"] and verified.get("map") == mid
            and verified.get("operation") == head["trialOperation"] and verified.get("accepted") is True)


def expansion_block(alignment):
    # Display angles and initial heading metadata do not rotate the stored
    # raster. Non-zero physical grid yaw remains unsupported by MapService.
    import math
    for key, value in alignment.items():
        if value is None or ("yaw" not in key and not key.endswith("_deg")):
            continue
        if not math.isfinite(float(value)):
            return "地图角度无效，请先复核方向"
        if key not in ("app_rotation_deg", "rotation_alignment_delta_deg", "alignment_yaw",
                       "alignment_yaw_deg", "raw_grid_alignment_yaw") and abs(float(value)) > 1e-8:
            return "地图包含未识别的坐标变换，请先复核原图"
    return ""


class GridMismatch(ValueError):
    pass


@lru_cache(maxsize=24)
def _grid_digest(yaml_path, pgm_path, signature):
    from .map_grid_utils import SavedMapCache, occupancy_revision, read_grid_yaml
    cache = SavedMapCache()
    raster = cache.load("", yaml_path, pgm_path, read_grid_yaml)
    if raster.signature != signature:
        raise GridMismatch("作业底图引用不一致或正在更改")
    return occupancy_revision(cache.grid(raster), raster.resolution, raster.origin_x, raster.origin_y)


def grid_revision(yaml_path, pgm_path):
    from .map_grid_utils import file_signature
    paths = str(yaml_path), str(pgm_path)
    sig = tuple(map(file_signature, paths))
    digest = _grid_digest(*paths, sig)
    if sig != tuple(map(file_signature, paths)):
        raise GridMismatch("作业底图正在更改")
    return digest


def verify_raw_grid(node, mid, record, head=None, service=None):
    directory = Path(node._map_state_dir(mid))/"raw_grid"
    if hasattr(node, "_saved_raw_grid_paths_for_map"):
        paths = node._saved_raw_grid_paths_for_map(mid)
    elif directory.exists() or record.get("raw_grid_yaml_path"):
        paths = (record.get("raw_grid_yaml_path") or directory/"map.yaml",
                 record.get("raw_grid_image_path") or directory/"map.pgm")
    else:
        # Asset-only inventory tools have no runtime grid.
        if head and head.get("rawGridRevision"):
            raise GridMismatch("缺少作业底图")
        return ""
    try:
        base = Path(record["bundle_dir"])
        expected = grid_revision(base/"map.yaml", base/"map.pgm")
        if (grid_revision(*paths) != expected or
                (head and head.get("rawGridRevision",expected) != expected) or
                (service is not None and service.raw_grid_revision() != expected)):
            raise GridMismatch("作业底图与发布资产不一致，请恢复底图或复核旧图坐标")
        return expected
    except (OSError, ValueError, RuntimeError) as exc:
        raise GridMismatch("作业底图缺失或与发布资产不一致，请恢复底图并复核坐标") from exc


def verify_working_copy(node, map_id, revision, record=None, head=None, *, service=None):
    """Shared gate for catalog, activation, preview and dispatch. No writes."""
    record = record or node._find_recorded_map_by_id(map_id) or {}
    bundle = record.get("bundle_dir")
    if not bundle or not revision or get_or_compute_map_asset_revision(bundle) != revision:
        raise ValueError("底图文件已改变，请核对版本")
    if record.get("map_revision") and record["map_revision"] != revision:
        raise ValueError("地图登记版本与资产不一致")
    store = getattr(node, "_map_publications", None)
    if store and store.recovery_block:
        raise ValueError(store.recovery_block)
    if not store or not store.enabled:
        if store and hasattr(node, "_saved_raw_grid_paths_for_map"):
            verify_raw_grid(node, map_id, record, service=service)
        return None
    head = head or store._index(map_id)["head"]
    verify_raw_grid(node, map_id, record, head, service)
    directory = store._directory(map_id)
    if (directory/"restore.json").exists():
        raise ValueError("地图等待装载，请重启服务并重新定位")
    if (directory/"unpublished.json").exists():
        raise ValueError("本地修改未发布，请重新保存地图")
    if not head:
        return None  # Legacy, never published.
    if head.get("trialOperation") and not accepted_trial(store, map_id, head):
        trial = store.installation(map_id, head) or {}
        if (not trial.get("trial") or trial.get("operation") != head["trialOperation"]
                or trial.get("asset") != revision or trial.get("accepted")):
            raise ValueError("新图核验记录异常")
    if (head.get("deleted") or head["assetRevision"] != revision
            or head["name"] != record.get("name")
            or (head.get("layerHash") and working_layer_hash(node,map_id,record) != head["layerHash"])):
        raise ValueError("工作地图与正式版本不一致，请核对并重新保存")
    return head


def confirm_installation(node, mid, revision):
    store = node._map_publications
    if not store.enabled:
        return
    path = store._directory(mid)/"installed.json"
    if not path.is_file():
        return
    state = store.installation(mid, store._index(mid)["head"], persist=True)
    if state.get("trial") and not state.get("accepted"):
        raise ValueError("新图尚未完成定位复测")
    if state["verified"]:
        return
    ready, _, status = node._localization_motion_status()
    if (not ready or status.get("map_id") != mid or status.get("map_revision") != revision
            or state["asset"] != revision):
        raise ValueError("装载后尚未完成当前版本定位核验")
    state.update(verified=True, verified_at=int(time.time()))
    _atomic_json(path, state)


def publish_saved(node, map_id, operation="", save_receipt=None):
    store = getattr(node,"_map_publications",None)
    if not store or not store.enabled or not map_id or node._is_live_map_id(map_id) or node._is_editing_draft(map_id):
        return
    record = node._find_recorded_map_by_id(map_id)
    if not record:
        raise ValueError("未找到待发布地图")
    directory = store._directory(map_id)
    directory.mkdir(parents=True, exist_ok=True)
    store.require_writable(map_id)
    marker = directory/"unpublished.json"
    _atomic_json(marker, dict(mapId=map_id, operation=operation, asset=record["map_revision"]))
    if get_or_compute_map_asset_revision(record["bundle_dir"]) != record["map_revision"]:
        raise ValueError("底图文件与登记版本不一致")
    raw_revision = verify_raw_grid(node, map_id, record)
    layers = snapshot_layers(node, map_id, record)
    regions, drawing = layers["regions"], layers["drawing"]
    planning = dict(layers,regions={k:v for k,v in regions.items() if k!="work_regions"})
    head = store._index(map_id)["head"] or {}
    seq = head.get("publishSeq",0)
    op = str(operation or uuid.uuid4().hex)
    previous = store.lookup(map_id,op)
    if previous:
        if previous["publicationId"] != head["publicationId"] or head.get("layerHash") != _digest(layers) or (
                record["map_revision"],record["name"]) != (head["assetRevision"],head["name"]):
            raise ValueError("发布请求编号与现有版本冲突")
        result = previous
    else:
        result = store.commit(map_id, record["bundle_dir"], operation_id=op, expected_seq=seq,
            asset_revision=record["map_revision"], name=record["name"], layers=layers, save_receipt=save_receipt, raw_revision=raw_revision,
            planning_revision=_digest([record["map_revision"],planning]),
            template_revision=_digest(regions.get("work_regions",[])),
            drawing_layer_version=drawing.get("info",{}).get("version",0))
    marker.unlink(missing_ok=True)
    _sync(directory)
    return result
