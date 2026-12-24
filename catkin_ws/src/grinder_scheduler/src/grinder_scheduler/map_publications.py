"""Read-only legacy catalog and opt-in local publication boundary (Linux)."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile
import uuid

from grinder_scheduler.map_asset_revision import ASSET_FILES, compute_map_asset_revision


def _canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def _digest(value):
    return hashlib.sha256(_canonical(value)).hexdigest()


def _sync(directory):
    fd = os.open(str(directory), os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _atomic_json(path, value):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as handle:
        tmp = Path(handle.name)
        try:
            handle.write(_canonical(value))
            handle.flush()
            os.fsync(handle.fileno())
            handle.close()
            os.replace(tmp, path)
            _sync(path.parent)
        finally:
            tmp.unlink(missing_ok=True)


class MapPublicationStore:
    def __init__(self, root, project_id, device_id, enabled=False):
        self.root = Path(root) / "map_publications"
        self.project = str(project_id or "").strip()
        self.device = str(device_id or "").strip()
        self.enabled = enabled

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

    def lookup(self, map_id, operation_id):
        return self._index(map_id)["operations"].get(operation_id)

    def commit(self, map_id, bundle, *, operation_id, expected_seq, asset_revision,
               name, planning_revision, template_revision, drawing_layer_version):
        """Offline only. The atomic index is the sole visibility point, never the legacy registry."""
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
        request = _digest([expected_seq, content])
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
            if head.get("contentHash") != _digest(content):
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
                _atomic_json(directory / (head["publicationId"] + ".json"), head)
                index["head"] = head
            result = dict(request=request, publicationId=head["publicationId"], publishSeq=head["publishSeq"])
            index["operations"][operation_id] = result
            _atomic_json(directory / "index.json", index)
            return result

    def describe(self, response, find_record):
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
                head = self._index(item.map_id)["head"] if self.device else None
                if not head:
                    continue
                if head["assetRevision"] != item.map_revision:
                    item.asset_state = 3
                    continue
                if head["drawingLayerVersion"] != item.drawing_layer_version or head["name"] != item.name:
                    continue
                item.planning_revision = head["planningRevision"]
                item.template_revision = head["templateRevision"]
                item.publication_id = head["publicationId"]
                item.publish_seq = head["publishSeq"]
            except (OSError, KeyError, TypeError, ValueError, OverflowError):
                self._strip_item(item)

    @staticmethod
    def _strip_item(item):
        for key in ("asset_state", "publish_seq", "publication_id", "planning_revision", "template_revision"):
            item.ClearField(key)

    def strip(self, response):
        for key in ("map_contract_version", "device_id", "project_id"):
            response.ClearField(key)
        for item in response.items:
            self._strip_item(item)
