import base64
import io
import json
import mimetypes
import os
import queue
import re
import subprocess
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid

import rospy

try:
    import paho.mqtt.client as mqtt
except Exception:
    mqtt = None


def _timestamp_ms():
    return str(int(time.time() * 1000))


def _response_data(payload):
    if not isinstance(payload, dict):
        return None
    for key in ("data", "response", "result"):
        if key in payload and payload[key] is not None:
            return payload[key]
    return None


def _response_ok(payload):
    if not isinstance(payload, dict):
        return False
    if "success" in payload:
        return bool(payload.get("success"))
    if "successful" in payload:
        value = payload.get("successful")
        if isinstance(value, str):
            return value.strip().lower() == "true"
        return bool(value)
    code = payload.get("code", 0)
    return str(code).strip().lower() in ("0", "200", "sucess", "success", "ccflowsucess")


def _response_message(payload):
    if not isinstance(payload, dict):
        return "invalid response"
    return str(payload.get("msg", payload.get("message", "")) or "")


class PublicationAuthority:
    """Optional same-platform manifest receipts. File-service success is not an ACK."""
    def __init__(self, client, query_path, commit_path):
        self.client = client
        self.paths = (query_path, commit_path)

    def _send(self, export, path):
        client = self.client
        if (not all(isinstance(p, str) and re.fullmatch(r"/[A-Za-z0-9_./-]+", p)
                    and not p.startswith("//") and ".." not in p for p in self.paths)
                or self.paths[0] == self.paths[1] or not client._platform_token):
            raise ValueError("invalid publication authority configuration")
        try:
            result = client._request_json(client.platform_base_url, path, method="POST",
                                          body=export, headers={"token":client._platform_token})
        except urllib.error.HTTPError as exc:
            if exc.code == 409:
                return {"conflict": True}
            if exc.code in (401, 403):
                client._file_token = ""
            raise
        if not isinstance(result, dict) or not result:
            raise ValueError("missing publication receipt")
        if result.get("conflict") is True:
            return {"conflict": True}
        if result.get("committed") is not True and result != {"found":False}:
            raise ValueError("invalid publication receipt")
        return result

    def query(self, export):
        result = self._send(export, self.paths[0])
        return None if result.get("found") is False and len(result)==1 else result

    def commit(self, export):
        return self._send(export, self.paths[1])


class PlatformFileSync:
    def __init__(
        self,
        platform_base_url,
        username,
        password,
        configured_project_id,
        file_base_url,
        remote_root_name="GrinderProject",
        enabled=False,
        timeout_sec=30.0,
        map_delete_retry_sec=30.0,
        map_delete_retry_max_sec=1800.0,
        pending_delete_path="",
        publication_query_path="",
        publication_commit_path="",
    ):
        self.enabled = bool(enabled)
        self.platform_base_url = str(platform_base_url or "").rstrip("/")
        self.authority = (PublicationAuthority(self, publication_query_path, publication_commit_path)
                          if publication_query_path or publication_commit_path else None)
        self.file_base_url = str(file_base_url or "").rstrip("/")
        self.username = str(username or "")
        self.password = str(password or "")
        self.configured_project_id = str(configured_project_id or "").strip()
        self.remote_root_name = str(remote_root_name or "GrinderProject").strip() or "GrinderProject"
        self.timeout_sec = max(3.0, float(timeout_sec))
        self.project_id = ""
        self.project_name = ""
        self._platform_token = ""
        self._file_token = ""
        self._jobs = queue.Queue(maxsize=8)
        self._stop_event = threading.Event()
        self._thread = None
        self._lock = threading.Lock()
        self._operation_lock = threading.Lock()
        self.publications = None
        self._map_job_generations = {}
        self._map_delete_retry_sec = max(1.0, float(map_delete_retry_sec))
        self._map_delete_retry_max_sec = max(
            self._map_delete_retry_sec,
            float(map_delete_retry_max_sec),
        )
        self._pending_delete_path = str(pending_delete_path or "").strip()
        self._pending_delete_jobs = {}

    def start(self):
        if not self.enabled:
            return
        if not self.username or not self.password:
            rospy.logwarn("Platform file sync disabled: platform username/password is empty")
            self.enabled = False
            return
        if not self.publications:
            self._load_pending_delete_jobs()
        else:
            # Legacy jobs delete maps/<id> recursively. Never replay them in versioned mode.
            self.publications.sync_enabled = True
        self._thread = threading.Thread(target=self._worker, name="grinder-file-sync", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_event.set()
        try:
            self._jobs.put_nowait(None)
        except queue.Full:
            pass
        if self._thread is not None:
            self._thread.join(timeout=3.0)

    def enqueue_map(self, map_id, map_name, local_map_dir, export_manifest=None):
        if not self.enabled:
            return False
        target_map_id = str(map_id or "").strip()
        with self._lock:
            generation = self._map_job_generations.get(target_map_id, 0) + 1
            self._map_job_generations[target_map_id] = generation
        job = {
            "map_id": target_map_id,
            "map_name": str(map_name or "").strip(),
            "local_map_dir": str(local_map_dir or "").strip(),
            "export_json": json.dumps(export_manifest, ensure_ascii=False) if export_manifest is not None else None,
            "generation": generation,
        }
        if not job["map_id"]:
            rospy.logwarn("Map file upload skipped: map_id is empty")
            return False
        try:
            self._jobs.put_nowait(job)
            rospy.loginfo("Map file upload queued: map_id=%s", job["map_id"])
            return True
        except queue.Full:
            rospy.logwarn("Map file upload queue is full: map_id=%s", job["map_id"])
            return False

    def get_project_id(self):
        with self._lock:
            return self.project_id

    def delete_map(self, map_id):
        target_map_id = str(map_id or "").strip()
        if not target_map_id:
            return False, "map_id is empty"
        if not self.enabled:
            return False, "platform file sync is disabled"
        try:
            with self._lock:
                self._map_job_generations[target_map_id] = (
                    self._map_job_generations.get(target_map_id, 0) + 1
                )
            with self._operation_lock:
                if not self.get_project_id() or not self._file_token:
                    self._authenticate()
                deleted_files, deleted_folders = self._delete_remote_map(target_map_id)
            rospy.loginfo(
                "Remote map files deleted: project_id=%s map_id=%s files=%d folders=%d",
                self.project_id,
                target_map_id,
                deleted_files,
                deleted_folders,
            )
            return True, "remote map deleted: files={} folders={}".format(
                deleted_files, deleted_folders
            )
        except Exception as exc:
            rospy.logerr("Remote map delete failed: map_id=%s error=%s", target_map_id, exc)
            return False, str(exc)

    def enqueue_map_delete(self, map_id):
        """Queue remote deletion without making the local delete depend on HTTP.

        The queue is persisted when a state path is configured, so a temporary
        platform outage does not lose the remote cleanup after a scheduler
        restart. A map upload job for the same ID is superseded immediately.
        """
        target_map_id = str(map_id or "").strip()
        if not target_map_id:
            return False, "map_id is empty"
        if not self.enabled:
            return False, "platform file sync is disabled"
        with self._lock:
            self._map_job_generations[target_map_id] = (
                self._map_job_generations.get(target_map_id, 0) + 1
            )
            previous = self._pending_delete_jobs.get(target_map_id, {})
            self._pending_delete_jobs[target_map_id] = {
                "map_id": target_map_id,
                "attempts": int(previous.get("attempts", 0) or 0),
                "next_attempt_at": time.time(),
                "last_error": "",
                "in_progress": False,
            }
            self._save_pending_delete_jobs_locked()
        rospy.loginfo("Remote map delete queued: map_id=%s", target_map_id)
        return True, "remote map delete queued"

    def _load_pending_delete_jobs(self):
        if not self._pending_delete_path or not os.path.exists(self._pending_delete_path):
            return
        try:
            with open(self._pending_delete_path, "r", encoding="utf-8") as handle:
                payload = json.load(handle)
            jobs = payload.get("jobs", {}) if isinstance(payload, dict) else {}
            if not isinstance(jobs, dict):
                return
            with self._lock:
                self._pending_delete_jobs = {}
                for map_id, item in jobs.items():
                    if not isinstance(item, dict):
                        continue
                    target_map_id = str(item.get("map_id", map_id) or "").strip()
                    if not target_map_id:
                        continue
                    self._pending_delete_jobs[target_map_id] = {
                        "map_id": target_map_id,
                        "attempts": max(0, int(item.get("attempts", 0) or 0)),
                        "next_attempt_at": float(item.get("next_attempt_at", time.time()) or time.time()),
                        "last_error": str(item.get("last_error", "") or ""),
                        "in_progress": False,
                    }
            if self._pending_delete_jobs:
                rospy.loginfo(
                    "Loaded pending remote map deletes: count=%d path=%s",
                    len(self._pending_delete_jobs),
                    self._pending_delete_path,
                )
        except Exception as exc:
            rospy.logwarn("Failed to load pending remote map deletes: %s", exc)

    def _save_pending_delete_jobs_locked(self):
        if not self._pending_delete_path:
            return
        try:
            os.makedirs(os.path.dirname(self._pending_delete_path) or ".", exist_ok=True)
            payload = {
                "schema_version": 1,
                "jobs": {
                    map_id: dict(item)
                    for map_id, item in self._pending_delete_jobs.items()
                },
                "saved_at": int(time.time()),
            }
            tmp_path = self._pending_delete_path + ".tmp"
            with open(tmp_path, "w", encoding="utf-8") as handle:
                json.dump(payload, handle, ensure_ascii=False, indent=2)
            os.replace(tmp_path, self._pending_delete_path)
        except Exception as exc:
            rospy.logwarn("Failed to persist pending remote map deletes: %s", exc)

    def _claim_pending_delete_job(self):
        now = time.time()
        with self._lock:
            for map_id, item in self._pending_delete_jobs.items():
                if bool(item.get("in_progress", False)):
                    continue
                if float(item.get("next_attempt_at", 0.0) or 0.0) > now:
                    continue
                item["in_progress"] = True
                self._save_pending_delete_jobs_locked()
                return dict(item)
        return None

    def _finish_pending_delete_job(self, job, error=""):
        map_id = str(job.get("map_id", "") or "").strip()
        if not map_id:
            return
        with self._lock:
            if not error:
                self._pending_delete_jobs.pop(map_id, None)
                self._save_pending_delete_jobs_locked()
                return
            item = self._pending_delete_jobs.get(map_id)
            if item is None:
                return
            attempts = max(0, int(item.get("attempts", 0) or 0)) + 1
            delay = min(
                self._map_delete_retry_max_sec,
                self._map_delete_retry_sec * (2 ** min(attempts - 1, 6)),
            )
            item.update(
                {
                    "attempts": attempts,
                    "next_attempt_at": time.time() + delay,
                    "last_error": str(error),
                    "in_progress": False,
                }
            )
            self._save_pending_delete_jobs_locked()

    def _process_pending_delete_job(self, job):
        map_id = str(job.get("map_id", "") or "").strip()
        try:
            with self._operation_lock:
                if not self.get_project_id() or not self._file_token:
                    self._authenticate()
                deleted_files, deleted_folders = self._delete_remote_map(map_id)
            self._finish_pending_delete_job(job)
            rospy.loginfo(
                "Remote map delete completed: map_id=%s files=%d folders=%d",
                map_id,
                deleted_files,
                deleted_folders,
            )
        except Exception as exc:
            self._finish_pending_delete_job(job, str(exc))
            rospy.logerr(
                "Remote map delete retry failed: map_id=%s attempt=%d next_retry_sec=%.1f error=%s",
                map_id,
                int(job.get("attempts", 0) or 0) + 1,
                min(
                    self._map_delete_retry_max_sec,
                    self._map_delete_retry_sec * (2 ** min(int(job.get("attempts", 0) or 0), 6)),
                ),
                exc,
            )

    def _request_json(self, base_url, path, method="GET", body=None, headers=None):
        url = base_url + path
        request_headers = {"Accept": "application/json"}
        request_headers.update(headers or {})
        data = None
        if body is not None:
            data = json.dumps(body, ensure_ascii=False).encode("utf-8")
            request_headers["Content-Type"] = "application/json"
        request = urllib.request.Request(url, data=data, headers=request_headers, method=method)
        with urllib.request.urlopen(request, timeout=self.timeout_sec) as response:
            raw = response.read().decode("utf-8", errors="replace")
        return json.loads(raw) if raw else {}

    @staticmethod
    def _jwt_user_id(token):
        try:
            segment = token.split(".")[1]
            segment += "=" * (-len(segment) % 4)
            claims = json.loads(base64.urlsafe_b64decode(segment.encode("ascii")).decode("utf-8"))
            return str(
                claims.get("http://schemas.xmlsoap.org/ws/2005/05/identity/claims/nameidentifier", "")
                or claims.get("sub", "")
            )
        except Exception:
            return ""

    def _authenticate(self):
        login = self._request_json(
            self.platform_base_url,
            "/api/app/LoginNew",
            method="POST",
            body={"userName": self.username, "password": self.password, "uuid": "", "code": ""},
        )
        if not _response_ok(login):
            raise RuntimeError("platform login failed: {}".format(_response_message(login)))
        login_data = _response_data(login)
        if not isinstance(login_data, dict):
            raise RuntimeError("platform login returned invalid data")
        platform_token = str(login_data.get("token", "") or "").strip()
        if not platform_token:
            raise RuntimeError("platform login token is empty")
        user_id = self._jwt_user_id(platform_token)
        if not user_id:
            raise RuntimeError("platform login token does not contain user id")

        query = urllib.parse.urlencode({"userId": user_id})
        projects_result = self._request_json(
            self.platform_base_url,
            "/api/app/GetProjectListByUserId?" + query,
            headers={"token": platform_token},
        )
        if not _response_ok(projects_result):
            raise RuntimeError("project query failed: {}".format(_response_message(projects_result)))
        projects = _response_data(projects_result)
        if not isinstance(projects, list) or not projects:
            raise RuntimeError("platform account has no project")
        selected = None
        if self.configured_project_id:
            selected = next(
                (item for item in projects if str(item.get("id", "")) == self.configured_project_id),
                None,
            )
            if selected is None:
                raise RuntimeError("configured projectId is not assigned to platform account")
        elif len(projects) == 1:
            selected = projects[0]
        else:
            raise RuntimeError("platform account has multiple projects; platform_project_id is required")

        with self._lock:
            self._platform_token = platform_token
            # File-management RBAC endpoints belong to the construction
            # platform API and must use the LoginNew user token. The token
            # returned by GetAuthToken is a storage-service token and is
            # rejected by AddFileFolder as having no endpoint policy.
            self._file_token = platform_token
            self.project_id = str(selected.get("id", "") or "")
            self.project_name = str(selected.get("projectName", "") or "")
        rospy.loginfo(
            "Platform authentication success: project_id=%s project_name=%s",
            self.project_id,
            self.project_name,
        )

    def _file_headers(self):
        return {"Authorization": self._file_token}

    @staticmethod
    def _flatten_nodes(value):
        output = []

        def visit(item, inherited_parent_id=""):
            if isinstance(item, list):
                for child in item:
                    visit(child, inherited_parent_id)
            elif isinstance(item, dict):
                normalized = dict(item)
                node_id = str(normalized.get("id", normalized.get("Id", "")) or "").strip()
                parent_id = str(
                    normalized.get("parentId", normalized.get("ParentId", "")) or ""
                ).strip()
                if inherited_parent_id and not parent_id:
                    normalized["parentId"] = inherited_parent_id
                output.append(normalized)
                for key in ("children", "childList", "items"):
                    if isinstance(item.get(key), list):
                        visit(item[key], node_id or inherited_parent_id)

        visit(value)
        return output

    def _document_tree(self):
        result = self._request_json(
            self.file_base_url,
            "/api/app/GetAllFileDocumentTree",
            method="POST",
            body={"projectId": self.project_id},
            headers=self._file_headers(),
        )
        if not _response_ok(result):
            raise RuntimeError("file tree query failed: {}".format(_response_message(result)))
        return self._flatten_nodes(_response_data(result) or [])

    def _create_folder(self, parent_id, name, code=""):
        result = self._request_json(
            self.file_base_url,
            "/api/app/AddFileFolder",
            method="POST",
            body={
                "projectId": self.project_id,
                "parentId": parent_id or None,
                "name": name,
                "code": code or None,
                "type": 3,
                "orderNum": 0,
            },
            headers=self._file_headers(),
        )
        if not _response_ok(result):
            raise RuntimeError("create folder {} failed: {}".format(name, _response_message(result)))
        data = _response_data(result)
        if isinstance(data, str):
            return data
        if isinstance(data, dict):
            return str(data.get("id", data.get("regionId", "")) or "")
        return ""

    def _ensure_folder_path(self, names):
        nodes = self._document_tree()
        parent_id = ""
        for index, name in enumerate(names):
            found = next(
                (
                    item
                    for item in nodes
                    if str(item.get("name", "")) == name
                    and str(item.get("parentId", "") or "") == parent_id
                    and int(item.get("type", item.get("Type", 3)) or 3) == 3
                ),
                None,
            )
            if found is not None:
                parent_id = str(found.get("id", "") or "")
                continue
            code = "grinder-project-root" if index == 0 else ""
            created_id = self._create_folder(parent_id, name, code)
            if not created_id:
                nodes = self._document_tree()
                found = next(
                    (
                        item
                        for item in nodes
                        if str(item.get("name", "")) == name
                        and str(item.get("parentId", "") or "") == parent_id
                    ),
                    None,
                )
                created_id = str(found.get("id", "") or "") if found else ""
            if not created_id:
                raise RuntimeError("created folder cannot be resolved: {}".format(name))
            nodes.append({"id": created_id, "parentId": parent_id or None, "name": name, "type": 3})
            parent_id = created_id
        return parent_id

    def _files_by_folder(self, folder_id):
        files = []
        page_index = 1
        page_size = 200
        while True:
            result = self._request_json(
                self.file_base_url,
                "/api/app/GetFileListByFloder",
                method="POST",
                body={
                    "projectId": self.project_id,
                    "regionId": folder_id,
                    "pageIndex": page_index,
                    "pageSize": page_size,
                    "totalCount": 0,
                    "fileFullName": None,
                },
                headers=self._file_headers(),
            )
            if not _response_ok(result):
                raise RuntimeError(
                    "list remote map folder {} failed: {}".format(
                        folder_id, _response_message(result)
                    )
                )
            data = _response_data(result)
            if not isinstance(data, dict):
                break
            rows = data.get("dataList", data.get("items", data.get("list", [])))
            if not isinstance(rows, list):
                rows = []
            files.extend(item for item in rows if isinstance(item, dict))
            total_rows = int(data.get("totalRows", data.get("totalCount", len(files))) or 0)
            if not rows or len(files) >= total_rows or len(rows) < page_size:
                break
            page_index += 1
        return files

    def _delete_file_ids(self, file_ids):
        unique_ids = sorted({str(item or "").strip() for item in file_ids if str(item or "").strip()})
        if not unique_ids:
            return 0
        result = self._request_json(
            self.file_base_url,
            "/api/app/BatchDeleteFileMain",
            method="POST",
            body={"ids": unique_ids},
            headers=self._file_headers(),
        )
        if not _response_ok(result):
            raise RuntimeError("batch delete remote map files failed: {}".format(_response_message(result)))
        return len(unique_ids)

    def _delete_folder(self, folder_id):
        result = self._request_json(
            self.file_base_url,
            "/api/app/DeleteFileFolder",
            method="POST",
            body={"id": folder_id},
            headers=self._file_headers(),
        )
        if not _response_ok(result):
            raise RuntimeError(
                "delete remote map folder {} failed: {}".format(
                    folder_id, _response_message(result)
                )
            )

    def _delete_remote_map(self, map_id):
        nodes = self._document_tree()
        folder_nodes = []
        by_parent = {}
        by_id = {}
        for item in nodes:
            node_id = str(item.get("id", item.get("Id", "")) or "").strip()
            if not node_id:
                continue
            parent_id = str(item.get("parentId", item.get("ParentId", "")) or "").strip()
            name = str(item.get("name", item.get("Name", "")) or "").strip()
            try:
                node_type = int(item.get("type", item.get("Type", 3)) or 3)
            except (TypeError, ValueError):
                node_type = 3
            normalized = {
                "id": node_id,
                "parent_id": parent_id,
                "name": name,
                "type": node_type,
            }
            by_id[node_id] = normalized
            by_parent.setdefault(parent_id, []).append(normalized)
            if node_type == 3:
                folder_nodes.append(normalized)

        def ancestor_names(node):
            names = []
            seen = set()
            parent_id = node["parent_id"]
            while parent_id and parent_id not in seen:
                seen.add(parent_id)
                parent = by_id.get(parent_id)
                if parent is None:
                    break
                names.append(parent["name"])
                parent_id = parent["parent_id"]
            return names

        map_roots = []
        for node in folder_nodes:
            if node["name"] != map_id:
                continue
            names = ancestor_names(node)
            if "maps" in names and self.remote_root_name in names:
                map_roots.append(node)

        # A missing server directory is an idempotent success.
        if not map_roots:
            rospy.loginfo(
                "Remote map delete skipped because folder does not exist: project_id=%s map_id=%s",
                self.project_id,
                map_id,
            )
            return 0, 0

        folder_depths = {}
        pending = [(root["id"], 0) for root in map_roots]
        while pending:
            folder_id, depth = pending.pop()
            if folder_id in folder_depths and folder_depths[folder_id] >= depth:
                continue
            folder_depths[folder_id] = depth
            for child in by_parent.get(folder_id, []):
                if child["type"] == 3:
                    pending.append((child["id"], depth + 1))

        file_ids = set()
        for folder_id in folder_depths:
            for node in by_parent.get(folder_id, []):
                if node["type"] != 3:
                    file_ids.add(node["id"])
            for item in self._files_by_folder(folder_id):
                file_id = str(item.get("id", item.get("Id", "")) or "").strip()
                if file_id:
                    file_ids.add(file_id)

        deleted_files = self._delete_file_ids(file_ids)
        deleted_folders = 0
        for folder_id, _depth in sorted(
            folder_depths.items(), key=lambda item: item[1], reverse=True
        ):
            self._delete_folder(folder_id)
            deleted_folders += 1
        return deleted_files, deleted_folders

    def _multipart_upload(self, file_path, folder_id, filename=None, file_data=None):
        boundary = "----GrinderBoundary{}".format(uuid.uuid4().hex)
        filename = filename or os.path.basename(file_path)
        content_type = mimetypes.guess_type(filename)[0] or "application/octet-stream"
        preamble = b"".join([
            ("--{}\r\nContent-Disposition: form-data; name=\"RegionId\"\r\n\r\n{}\r\n".format(boundary, folder_id)).encode("utf-8"),
            ("--{}\r\nContent-Disposition: form-data; name=\"File\"; filename=\"{}\"\r\nContent-Type: {}\r\n\r\n".format(boundary, filename.replace('"', "_"), content_type)).encode("utf-8"),
        ])
        trailer = "\r\n--{}--\r\n".format(boundary).encode("utf-8")
        headers = self._file_headers()
        headers["Content-Type"] = "multipart/form-data; boundary={}".format(boundary)
        # Keep the file open through urlopen; urllib/http.client consumes this
        # iterable synchronously. Explicit length avoids chunked transfer for
        # compatibility with the existing file server.
        with (open(file_path, "rb") if file_data is None else io.BytesIO(file_data)) as handle:
            size = os.fstat(handle.fileno()).st_size if file_data is None else len(file_data)
            headers["Content-Length"] = str(len(preamble) + size + len(trailer))

            def body():
                yield preamble
                remaining = size
                while remaining:
                    chunk = handle.read(min(64 * 1024, remaining))
                    if not chunk:
                        raise RuntimeError("upload file truncated: {}".format(filename))
                    remaining -= len(chunk)
                    yield chunk
                yield trailer

            request = urllib.request.Request(
                self.file_base_url + "/api/app/UploadFileToFolder",
                data=body(),
                headers=headers,
                method="POST",
            )
            with urllib.request.urlopen(request, timeout=max(self.timeout_sec, 120.0)) as response:
                result = json.loads(response.read().decode("utf-8", errors="replace"))
        if not _response_ok(result):
            raise RuntimeError("upload {} failed: {}".format(filename, _response_message(result)))

    @staticmethod
    def _map_filename_prefix(map_name, map_id):
        # Keep Chinese names, but exclude path separators, header controls and
        # characters that prevent downloading these files on Windows.
        prefix = re.sub(r'[<>:"/\\|?*\x00-\x1f\x7f]', "_", str(map_name or "").strip())
        prefix = prefix[:80].strip(" .")
        if not prefix:
            prefix = re.sub(r"[^0-9A-Za-z._-]", "_", str(map_id or ""))[:80].strip(" .")
        return prefix or "map"

    def _upload_map(self, job):
        local_dir = job["local_map_dir"]
        prefix = self._map_filename_prefix(job.get("map_name"), job["map_id"])
        # This is the cloud export contract, independent of the full local
        # bundle required by Super-LIO. Never upload plan_map.pcd or extras.
        names = {
            name: "{}_{}".format(prefix, name)
            for name in ("loc_map.pcd", "map.pgm", "map.yaml", "map_info.json")
        }
        for name in names:
            if name == "map_info.json" and job.get("export_json"):
                continue
            if not os.path.isfile(os.path.join(local_dir, name)):
                raise RuntimeError("cloud map file missing: {}".format(name))

        with open(os.path.join(local_dir, "map.yaml"), encoding="utf-8") as handle:
            yaml_text = handle.read()
        yaml_text, replacements = re.subn(
            r"(?m)^image\s*:[^\r\n]*",
            lambda _match: "image: " + json.dumps(names["map.pgm"], ensure_ascii=False),
            yaml_text,
        )
        if replacements != 1:
            raise RuntimeError("cloud map YAML must contain exactly one image field")
        if job.get("export_json"):
            manifest = json.loads(job["export_json"])
        else:
            with open(os.path.join(local_dir, "map_info.json"), encoding="utf-8") as handle:
                manifest = json.load(handle)
        manifest["files"] = {
            "localization": names["loc_map.pcd"],
            "yaml": names["map.yaml"],
            "image": names["map.pgm"],
        }
        # The registry paths describe the local bundle; export relative cloud
        # filenames for the corresponding assets instead.
        if isinstance(manifest.get("map"), dict):
            manifest["map"].pop("plan_pcd_path", None)
            for field, name in (("loc_pcd_path", "loc_map.pcd"),
                                ("yaml_path", "map.yaml"), ("image_path", "map.pgm")):
                if field in manifest["map"]:
                    manifest["map"][field] = names[name]
        cloud_data = {
            "map.yaml": yaml_text.encode("utf-8"),
            "map_info.json": json.dumps(manifest, ensure_ascii=False, indent=2).encode("utf-8"),
        }
        map_parts = [self.remote_root_name, "maps", job["map_id"]]
        publication = job.get("publication")
        if publication:
            if self.get_project_id() != publication["projectId"]:
                raise RuntimeError("publication project mismatch")
            import hashlib
            identity = json.dumps([publication[k] for k in ("projectId","deviceId","mapId")]).encode()
            map_parts = [self.remote_root_name,"map_versions",hashlib.sha256(identity).hexdigest(),
                         publication["publicationId"]]
        folder_id = self._ensure_folder_path(map_parts)
        checkpoint = job.get("checkpoint")
        if publication:
            # Hash the actual export, including the rewritten YAML, not the local bundle.
            manifest["sha256"] = {}
            for source in ("loc_map.pcd","map.pgm","map.yaml"):
                digest = hashlib.sha256()
                if source in cloud_data:
                    digest.update(cloud_data[source])
                else:
                    with open(os.path.join(local_dir,source),"rb") as stream:
                        for block in iter(lambda: stream.read(65536), b""):
                            digest.update(block)
                manifest["sha256"][names[source]] = digest.hexdigest()
            cloud_data["map_info.json"] = json.dumps(manifest,ensure_ascii=False,sort_keys=True).encode()
        for name, remote_name in names.items():
            if publication and self.get_project_id() != publication["projectId"]:
                raise RuntimeError("publication project changed during upload")
            if checkpoint:
                digest = (hashlib.sha256(cloud_data[name]).hexdigest() if name in cloud_data
                          else manifest["sha256"][remote_name])
                signature = [str(folder_id),remote_name,digest]
                if checkpoint(name,signature):
                    continue
            self._multipart_upload(
                os.path.join(local_dir, name), folder_id,
                filename=remote_name, file_data=cloud_data.get(name),
            )
            if checkpoint:
                checkpoint(name,signature,completed=True)
        uploaded = len(names)
        rospy.loginfo(
            "Super-LIO map bundle uploaded: project_id=%s remote=%s files=%d",
            self.project_id,
            "/".join(map_parts),
            uploaded,
        )

    def _worker(self):
        try:
            self._authenticate()
        except Exception as exc:
            rospy.logwarn("Platform startup authentication failed; retry on map upload: %s", exc)
        if self.publications:
            while not self._stop_event.is_set():
                try:
                    if not self.get_project_id() or not self._file_token:
                        self._authenticate()
                    self.publications.pump(self, self.authority)
                except Exception as exc:
                    rospy.logwarn("Publication sync unavailable: %s",exc)
                self._stop_event.wait(5.0)
            return
        while not self._stop_event.is_set():
            pending_delete = self._claim_pending_delete_job()
            if pending_delete is not None:
                self._process_pending_delete_job(pending_delete)
                continue
            try:
                job = self._jobs.get(timeout=0.5)
            except queue.Empty:
                continue
            if job is None:
                break
            try:
                with self._operation_lock:
                    with self._lock:
                        current_generation = self._map_job_generations.get(job.get("map_id", ""), 0)
                    if int(job.get("generation", 0)) != current_generation:
                        rospy.loginfo(
                            "Map file upload skipped because job was superseded: map_id=%s",
                            job.get("map_id", ""),
                        )
                        continue
                    if not self.get_project_id() or not self._file_token:
                        self._authenticate()
                    self._upload_map(job)
            except Exception as exc:
                rospy.logerr("Map file upload failed: map_id=%s error=%s", job.get("map_id", ""), exc)
            finally:
                self._jobs.task_done()


class MqttDeviceReporter:
    def __init__(
        self,
        enabled,
        broker_host,
        broker_port,
        dev_code,
        username,
        password,
        status_provider,
        keepalive_sec=60,
        qos=1,
        status_period_sec=3.0,
        network_latency_enabled=True,
        network_latency_period_sec=5.0,
        network_latency_timeout_ms=1000,
    ):
        self.enabled = bool(enabled)
        self.broker_host = str(broker_host or "")
        self.broker_port = int(broker_port)
        self.dev_code = str(dev_code or "").strip()
        self.username = str(username or "")
        self.password = str(password or "")
        self.status_provider = status_provider
        self.keepalive_sec = max(10, int(keepalive_sec))
        self.qos = max(0, min(2, int(qos)))
        self.status_period_sec = max(0.5, float(status_period_sec))
        self.network_latency_enabled = bool(network_latency_enabled)
        self.network_latency_period_sec = max(1.0, float(network_latency_period_sec))
        self.network_latency_timeout_ms = max(100, int(network_latency_timeout_ms))
        self._client = None
        self._connected = threading.Event()
        self._path_reports = queue.Queue(maxsize=2)
        self._path_worker = None
        self._stop_event = threading.Event()
        self._status_thread = None
        self._latency_thread = None
        self._latency_lock = threading.Lock()
        self._latency_available = False
        self._latency_ms = 0.0
        self.data_topic = "rg/cloud/deviceData/002/{}".format(self.dev_code)
        self.online_topic = "rg/cloud/deviceState/002/{}/online".format(self.dev_code)
        self.offline_topic = "rg/cloud/deviceState/002/{}/offline".format(self.dev_code)

    def start(self):
        if not self.enabled:
            return
        if mqtt is None:
            rospy.logerr("MQTT disabled: python3-paho-mqtt is not installed")
            self.enabled = False
            return
        if not self.dev_code or not self.username or not self.password:
            rospy.logwarn("MQTT disabled: devCode or MQTT credentials is empty")
            self.enabled = False
            return
        client_id = "grinder-{}".format(self.dev_code)
        try:
            callback_version = getattr(mqtt, "CallbackAPIVersion", None)
            if callback_version is not None:
                self._client = mqtt.Client(callback_version.VERSION2, client_id=client_id)
            else:
                self._client = mqtt.Client(client_id=client_id)
        except TypeError:
            self._client = mqtt.Client(client_id=client_id)
        self._client.username_pw_set(self.username, self.password)
        self._client.will_set(
            self.offline_topic,
            json.dumps({"message": "设备因网络断开离线", "timestamp": _timestamp_ms()}, ensure_ascii=False),
            qos=self.qos,
            retain=False,
        )
        self._client.on_connect = self._on_connect
        self._client.on_disconnect = self._on_disconnect
        self._client.connect_async(self.broker_host, self.broker_port, self.keepalive_sec)
        self._client.loop_start()
        self._status_thread = threading.Thread(target=self._status_loop, name="grinder-mqtt-status", daemon=True)
        self._status_thread.start()
        if self.network_latency_enabled:
            self._latency_thread = threading.Thread(
                target=self._latency_loop,
                name="grinder-mqtt-latency",
                daemon=True,
            )
            self._latency_thread.start()

    def stop(self):
        self._stop_event.set()
        if self._path_worker is not None:
            self._path_worker.join(timeout=2.0)
        if self._latency_thread is not None:
            self._latency_thread.join(timeout=2.0)
        if self._client is None:
            return
        if self._connected.is_set():
            try:
                info = self._client.publish(
                    self.offline_topic,
                    json.dumps({"message": "设备程序主动退出", "timestamp": _timestamp_ms()}, ensure_ascii=False),
                    qos=self.qos,
                    retain=False,
                )
                info.wait_for_publish(timeout=2.0)
            except Exception as exc:
                rospy.logwarn("MQTT offline publish failed: %s", exc)
        try:
            self._client.disconnect()
            self._client.loop_stop()
        except Exception:
            pass
        if self._status_thread is not None:
            self._status_thread.join(timeout=2.0)

    def _measure_network_latency(self):
        timeout_sec = max(1, int((self.network_latency_timeout_ms + 999) / 1000))
        try:
            result = subprocess.run(
                ["ping", "-n", "-c", "1", "-W", str(timeout_sec), self.broker_host],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                timeout=(self.network_latency_timeout_ms / 1000.0) + 1.0,
                check=False,
            )
            if result.returncode != 0:
                return False, 0.0
            match = re.search(r"time[=<]([0-9]+(?:\.[0-9]+)?)\s*ms", result.stdout or "")
            if match is None:
                return False, 0.0
            return True, float(match.group(1))
        except (OSError, subprocess.SubprocessError, ValueError):
            return False, 0.0

    def _latency_loop(self):
        while not self._stop_event.is_set():
            available, latency_ms = self._measure_network_latency()
            with self._latency_lock:
                self._latency_available = bool(available)
                self._latency_ms = float(latency_ms) if available else 0.0
            if self._stop_event.wait(self.network_latency_period_sec):
                break

    def _latency_snapshot(self):
        with self._latency_lock:
            return self._latency_available, self._latency_ms

    def _on_connect(self, client, userdata, flags, reason_code, properties=None):
        try:
            code = int(reason_code)
        except Exception:
            code = getattr(reason_code, "value", -1)
        if code != 0:
            rospy.logerr("MQTT login failed: broker=%s:%d reason=%s", self.broker_host, self.broker_port, reason_code)
            return
        if self._path_worker is None:
            self._path_worker = threading.Thread(target=self._send_paths, name="mqtt-path", daemon=True)
            self._path_worker.start()
        self._connected.set()
        client.publish(
            self.online_topic,
            json.dumps({"message": "设备在线", "timestamp": _timestamp_ms()}, ensure_ascii=False),
            qos=self.qos,
            retain=False,
        )
        rospy.loginfo("MQTT login success: broker=%s:%d client_id=grinder-%s", self.broker_host, self.broker_port, self.dev_code)

    def _on_disconnect(self, client, userdata, disconnect_flags=None, reason_code=None, properties=None):
        self._connected.clear()
        if not self._stop_event.is_set():
            rospy.logwarn("MQTT disconnected: reason=%s", reason_code if reason_code is not None else disconnect_flags)

    def _status_loop(self):
        while not self._stop_event.wait(self.status_period_sec):
            if not self._connected.is_set() or self._client is None:
                continue
            try:
                reported = self.status_provider() or {}
                latency_available, latency_ms = self._latency_snapshot()
                reported["mqttBrokerLatencyAvailable"] = bool(latency_available)
                reported["mqttBrokerLatencyMs"] = round(float(latency_ms), 3)
                payload = {"reported": reported, "timestamp": _timestamp_ms()}
                self._client.publish(
                    self.data_topic,
                    json.dumps(payload, ensure_ascii=False, separators=(",", ":")),
                    qos=self.qos,
                    retain=False,
                )
            except Exception as exc:
                rospy.logwarn_throttle(5.0, "MQTT status publish failed: %s", exc)

    def path_reporting_ready(self):
        return self.enabled and self._connected.is_set() and not self._stop_event.is_set()

    def enqueue_path(self, build):
        if not self.path_reporting_ready():
            return False
        try:
            self._path_reports.put_nowait(build)
            return True
        except queue.Full:
            rospy.logwarn("MQTT task path queue full, skipping report")
            return False

    def _send_paths(self):
        while not self._stop_event.is_set():
            try:
                build = self._path_reports.get(timeout=.25)
            except queue.Empty:
                continue
            try:
                if self.path_reporting_ready():
                    report = build()
                    ok, message = self.publish_report("task/path", report)
                    if not ok:
                        rospy.logwarn("MQTT path task=%s failed: %s", report["taskId"], message)
            except Exception as exc:
                rospy.logwarn("MQTT path report failed: %s", exc)
            finally:
                self._path_reports.task_done()
                del build

    def publish_report(self, topic_suffix, reported):
        """Publish one non-periodic business report without blocking control flow."""
        suffix = str(topic_suffix or "").strip().strip("/")
        if not suffix:
            return False, "topic suffix is empty"
        if not self.enabled or self._client is None:
            return False, "MQTT reporter is disabled"
        if not self._connected.is_set():
            return False, "MQTT is not connected"
        try:
            topic = "{}/{}".format(self.data_topic, suffix)
            payload = json.dumps(
                {"reported": reported or {}, "timestamp": _timestamp_ms()},
                ensure_ascii=False,
                separators=(",", ":"),
            )
            info = self._client.publish(topic, payload, qos=self.qos, retain=False)
            success_code = getattr(mqtt, "MQTT_ERR_SUCCESS", 0)
            if int(getattr(info, "rc", success_code)) != int(success_code):
                return False, "MQTT publish rejected: rc={}".format(getattr(info, "rc", -1))
            rospy.loginfo(
                "MQTT business report queued: topic=%s payload_bytes=%d",
                topic,
                len(payload.encode("utf-8")),
            )
            return True, "queued"
        except Exception as exc:
            return False, str(exc)
