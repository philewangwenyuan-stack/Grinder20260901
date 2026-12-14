"""Bounded, read-only ZIP export of managed Grinder startup logs."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager
import errno
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import socket
import stat
import threading
import time
import uuid
import zipfile

from google.protobuf.message import DecodeError

try:
    import fcntl
except ImportError:  # The runtime is Linux, but scheduler unit tests also run on Windows.
    fcntl = None

MIB = 1024 * 1024
MARKER = ".grinder-log-session"
MAINTENANCE_LOCK = ".grinder-log-maintenance.lock"
RUN_NAME = re.compile(r"(?:super_lio_base|startup|sim)_\d{8}_\d{6}_[A-Za-z0-9]{6}")
CACHE_FILE = re.compile(r"[a-f0-9]{32}\.(?:part|zip)")
BLOCK_BYTES = 128 * 1024
CHUNK_BYTES = 48 * 1024
PAGE_SIZE = 200


@contextmanager
def maintenance_lock(root):
    with (root / MAINTENANCE_LOCK).open("a") as guard:
        fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield


def managed_run(path):
    marker = path / MARKER
    return (RUN_NAME.fullmatch(path.name) and not path.is_symlink() and path.is_dir()
            and not marker.is_symlink() and marker.is_file())


def open_log(path):
    return os.fdopen(os.open(str(path), os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW), "rb")


def log_files(run):
    for directory, dirs, names in os.walk(run):
        parent = Path(directory)
        dirs[:] = sorted(name for name in dirs if not name.startswith(".")
                         and not (parent / name).is_symlink())
        for name in sorted(names):
            if name.startswith("."):
                continue
            path = parent / name
            try:
                info = path.lstat()
            except FileNotFoundError:
                continue
            if stat.S_ISREG(info.st_mode):
                yield path, info


class LimitedFile:
    def __init__(self, stream, limit):
        self.stream = stream
        self.limit = limit

    def write(self, data):
        if self.stream.tell() + len(data) > self.limit:
            raise OSError(errno.ENOSPC, "export size limit reached")
        return self.stream.write(data)

    def __getattr__(self, name):
        return getattr(self.stream, name)


class LogArchives:
    CACHE_QUOTA = 8 * 1024 * MIB
    MIN_FREE = 256 * MIB
    SNAPSHOT_LIMIT = 64 * MIB
    MAX_SNAPSHOT_FILES = 128
    RETENTION_SECONDS = 2 * 60 * 60

    def __init__(self, root, current=None):
        self.root = Path(root)
        self.current = Path(current) if current else None
        self.cache = self.root / ".grinder-log-exports"
        self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="log_zip")
        self._closed = threading.Event()
        self._lock = threading.Lock()
        self._exports = {}
        self._pending = None
        self._last_request = 0.0
        self._janitor = None
        if self.cache.is_dir():
            self._start_janitor()

    def close(self):
        self._closed.set()
        self._executor.shutdown(wait=False)

    def _prune_locked(self):
        if not self.cache.exists() or self.cache.is_symlink():
            return
        now = time.monotonic()
        for key, export in list(self._exports.items()):
            if now - export["touched"] > self.RETENTION_SECONDS:
                (self.cache / (export["export_id"] + ".zip")).unlink(missing_ok=True)
                del self._exports[key]
        # Existing files without metadata came from a previous scheduler process.
        wall = time.time()
        tracked = {item["export_id"] for item in self._exports.values()}
        if self._pending:
            tracked.add(self._pending[1])
        for path in self.cache.iterdir():
            if (CACHE_FILE.fullmatch(path.name) and path.stem not in tracked
                    and wall - path.lstat().st_mtime > self.RETENTION_SECONDS):
                path.unlink(missing_ok=True)

    def _reap(self):
        while not self._closed.wait(60):
            with self._lock:
                try:
                    if self._pending:
                        run, _, future = self._pending
                        if future.done() and future.exception() is None:
                            export = future.result()
                            if time.monotonic() - export["touched"] > self.RETENTION_SECONDS:
                                self._exports[run.name] = export
                                self._pending = None
                    self._prune_locked()
                except OSError:
                    pass

    def _start_janitor(self):
        self._janitor = threading.Thread(target=self._reap, name="log_zip_expiry", daemon=True)
        self._janitor.start()

    def _runs(self):
        if self.root.is_dir():
            for run in self.root.iterdir():
                if managed_run(run):
                    yield run

    def clear_managed(self):
        """Clear completed runs while preserving active runs and export leases."""
        if fcntl is None:
            return 0, 0, 0, ()
        protected = [str(self.cache), str(self.root / MAINTENANCE_LOCK)]
        runs = list(self._runs())
        protected.extend(str(run) for run in runs)
        count, size, failures = 0, 0, 0
        if not runs:
            return count, size, failures, tuple(protected)
        try:
            with maintenance_lock(self.root):
                for run in runs:
                    try:
                        with open_log(run / MARKER) as marker:
                            fcntl.flock(marker, fcntl.LOCK_EX | fcntl.LOCK_NB)
                            files = list(log_files(run))
                            shutil.rmtree(run)
                            count += len(files)
                            size += sum(info.st_size for _, info in files)
                    except (FileNotFoundError, BlockingIOError):
                        continue
                    except OSError:
                        failures += 1
        except (BlockingIOError, OSError):
            failures += 1
        return count, size, failures, tuple(protected)

    @staticmethod
    def _entry(run):
        with open_log(run / MARKER) as marker:
            start = os.fstat(marker.fileno()).st_mtime_ns // 1000000
            try:
                fcntl.flock(marker, fcntl.LOCK_SH | fcntl.LOCK_NB)
                active = False
            except BlockingIOError:
                active = True
            kind = {"startup": "研磨日志", "super_lio_base": "定位与研磨日志", "sim": "仿真日志"}
            prefix = run.name.rsplit("_", 3)[0]
            return dict(archive_id=run.name, name=kind[prefix] + "-" + run.name[-6:],
                        started_at_ms=start, active=active,
                        original_bytes=sum(info.st_size for _, info in log_files(run)))

    @staticmethod
    def _positive_env(name, default):
        try:
            value = int(os.environ.get(name, default))
            return value if value > 0 else default
        except ValueError:
            return default

    def list(self, start, end, offset):
        if end and end <= start:
            raise ValueError("invalid_date_range")
        entries = []
        for run in self._runs():
            try:
                entries.append(self._entry(run))
            except FileNotFoundError:
                continue
        entries.sort(key=lambda item: (item["started_at_ms"], item["archive_id"]), reverse=True)
        ended = [item for item in entries if not item["active"]]
        matches = [item for item in ended
                   if item["started_at_ms"] >= start and (not end or item["started_at_ms"] < end)]
        page = matches[offset:offset + PAGE_SIZE]
        active = [item for item in entries if item["active"]]
        if self.current:
            active.sort(key=lambda item: item["archive_id"] == self.current.name, reverse=True)
        return dict(
            entries=page, active_entries=active[:PAGE_SIZE],
            next_page_offset=offset + PAGE_SIZE if offset + PAGE_SIZE < len(matches) else 0,
            archive_count=len(ended), used_bytes=sum(item["original_bytes"] for item in entries),
            retention_count=min(400, self._positive_env("GRINDER_LOG_KEEP_RUNS", 400)),
            retention_bytes=self._positive_env("GRINDER_LOG_TOTAL_MIB", 30720) * MIB,
        )

    def prepare(self, archive_id, known_export):
        if not RUN_NAME.fullmatch(archive_id):
            raise ValueError("invalid_archive")
        run = self.root / archive_id
        with self._lock:
            self._prune_locked()
            cached = self._exports.get(archive_id)
            if cached and (cached["export_id"] == known_export or not cached["snapshot"]):
                cached["touched"] = time.monotonic()
                return self._metadata(cached)
            if self._pending:
                pending_run, export_id, future = self._pending
                if not future.done():
                    return {"export_id": export_id} if pending_run == run else {}
                self._pending = None
                if pending_run == run:
                    result = future.result()
                    self._exports[archive_id] = result
                    return self._metadata(result)
                if not future.cancelled() and future.exception() is None:
                    self._exports[pending_run.name] = future.result()
            if not managed_run(run):
                raise FileNotFoundError("archive_expired")
            self.cache.mkdir(mode=0o700, exist_ok=True)
            if self.cache.is_symlink():
                raise OSError("invalid export cache")
            if self._janitor is None:
                self._start_janitor()
            export_id = uuid.uuid4().hex
            future = self._executor.submit(self._build, run, export_id)
            self._pending = run, export_id, future
            return {"export_id": export_id}

    @staticmethod
    def _metadata(export):
        return {key: export[key] for key in ("export_id", "file_name", "size_bytes", "sha256")}

    def _build(self, run, export_id):
        temporary = self.cache / (export_id + ".part")
        final = self.cache / (export_id + ".zip")
        cap = min(self.CACHE_QUOTA - sum(
            path.lstat().st_size for path in self.cache.iterdir() if CACHE_FILE.fullmatch(path.name)),
            shutil.disk_usage(self.cache).free - self.MIN_FREE)
        if cap <= 0:
            raise OSError(errno.ENOSPC, "no space for log export")
        try:
            with ExitStack() as lease:
                rotation = lease.enter_context(ExitStack())
                # The maintainer only briefly holds this lock when scanning files.
                # Keep active filenames stable while a snapshot is being read.
                rotation.enter_context(maintenance_lock(self.root))
                marker = lease.enter_context(open_log(run / MARKER))
                try:
                    fcntl.flock(marker, fcntl.LOCK_SH | fcntl.LOCK_NB)
                    snapshot = False
                    rotation.close()
                except BlockingIOError:
                    snapshot = True
                manifest = self._write_zip(temporary, cap, run, snapshot, marker)
            digest = hashlib.sha256()
            with temporary.open("rb") as stream:
                for block in iter(lambda: stream.read(BLOCK_BYTES), b""):
                    self._check_open()
                    digest.update(block)
                    time.sleep(0.001)
            size = temporary.stat().st_size
            temporary.replace(final)
            return dict(export_id=export_id, size_bytes=size, sha256=digest.hexdigest(),
                        file_name=run.name + ("-" + export_id[:8] + "-diagnostics" if manifest["snapshot"] else "") + ".zip",
                        touched=time.monotonic(), snapshot=manifest["snapshot"])
        finally:
            temporary.unlink(missing_ok=True)

    def _check_open(self):
        if self._closed.is_set():
            raise OSError("scheduler is shutting down")

    def _write_zip(self, temporary, cap, run, snapshot, marker):
        paths = list(log_files(run))
        boot_rs485 = None
        if snapshot:
            rs485 = run / "rs485"

            def rs485_chronology(path):
                parts = path.relative_to(rs485).parts
                # A rotation batch precedes the live file of the same name.
                rotated = len(parts) > 1 and parts[0].endswith(".parts")
                return (parts[0][:-6] if rotated else parts[0], not rotated, parts[1:])

            boot_rs485 = min((path for path, info in paths
                              if rs485 in path.parents and path.suffix == ".log" and info.st_size),
                             key=rs485_chronology, default=None)

            def priority(item):
                path, info = item
                if path.name == "task_events.log":
                    rank = 0
                elif path.name == "indicator_events.log":
                    rank = 1
                elif path == boot_rs485:
                    rank = 2
                elif rs485 in path.parents and path.parent == rs485:
                    rank = 3
                elif path.name in ("scheduler.log", "move_base_rpp.log", "chassis.log"):
                    rank = 4
                elif rs485 in path.parents and path.suffix == ".log":
                    rank = 5
                else:
                    rank = 6
                return rank, -info.st_mtime_ns

            paths.sort(key=priority)
        manifest = dict(archive_id=run.name, device=socket.gethostname(), snapshot=snapshot,
                        started_at_ms=os.fstat(marker.fileno()).st_mtime_ns // 1000000,
                        exported_at_ms=time.time_ns() // 1000000, files=[])
        remaining = self.SNAPSHOT_LIMIT
        with temporary.open("xb") as output:
            with zipfile.ZipFile(LimitedFile(output, cap), "w", zipfile.ZIP_DEFLATED,
                                 compresslevel=1, allowZip64=True) as archive:
                for path, info in paths:
                    if snapshot and (remaining <= 0 or len(manifest["files"]) >= self.MAX_SNAPSHOT_FILES):
                        break
                    name = path.relative_to(run).as_posix()
                    length = min(info.st_size, remaining, 16 * MIB) if snapshot else info.st_size
                    start = 0 if path == boot_rs485 else info.st_size - length
                    with open_log(path) as source, archive.open("logs/" + name, "w", force_zip64=True) as target:
                        source.seek(start)
                        todo = length
                        while todo:
                            self._check_open()
                            block = source.read(min(todo, BLOCK_BYTES))
                            if not block:
                                raise OSError("log changed while exporting")
                            target.write(block)
                            todo -= len(block)
                            time.sleep(0.001)
                    manifest["files"].append(dict(name=name, offset=start, bytes=length))
                    remaining -= length
                manifest["omitted_files"] = len(paths) - len(manifest["files"])
                archive.writestr("manifest.json", json.dumps(manifest, ensure_ascii=False, indent=2))
        return manifest

    def read(self, archive_id, export_id, offset):
        with self._lock:
            self._prune_locked()
            export = self._exports.get(archive_id)
            if not export or export["export_id"] != export_id:
                raise FileNotFoundError("export_expired")
            if offset >= export["size_bytes"]:
                raise ValueError("invalid_offset")
            wait = self._last_request + 0.035 - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            self._last_request = time.monotonic()
            export["touched"] = self._last_request
            with open_log(self.cache / (export_id + ".zip")) as stream:
                stream.seek(offset)
                length = min(CHUNK_BYTES, export["size_bytes"] - offset)
                data = stream.read(length)
                if len(data) != length:
                    raise OSError("export data is incomplete")
            return dict(export_id=export_id, offset=offset, data=data)

    def release(self, archive_id, export_id):
        with self._lock:
            export = self._exports.get(archive_id)
            if export and export["export_id"] == export_id:
                (self.cache / (export_id + ".zip")).unlink(missing_ok=True)
                del self._exports[archive_id]

    def respond(self, pb, payload):
        request = pb.LogArchiveRequest()
        response = pb.LogArchiveResponse()
        try:
            request.ParseFromString(payload)
            response.request_id = request.request_id[:64]
            if fcntl is None:
                response.result = pb.RESULT_UNSUPPORTED
                return response
            if request.operation == pb.LOG_ARCHIVE_LIST:
                result = self.list(request.start_ms, request.end_ms, request.page_offset)
            elif request.operation == pb.LOG_ARCHIVE_PREPARE:
                result = self.prepare(request.archive_id, request.export_id)
                if not result.get("size_bytes"):
                    response.result = pb.RESULT_BUSY
                    response.message = "preparing" if result else "another_export_preparing"
            elif request.operation == pb.LOG_ARCHIVE_READ:
                result = self.read(request.archive_id, request.export_id, request.offset)
            elif request.operation == pb.LOG_ARCHIVE_RELEASE:
                self.release(request.archive_id, request.export_id)
                result = {}
            else:
                raise ValueError("invalid_operation")
            response.MergeFrom(pb.LogArchiveResponse(**result))
        except DecodeError:
            response.result, response.message = pb.RESULT_INVALID_PARAM, "invalid_request"
        except ValueError as error:
            response.result, response.message = pb.RESULT_INVALID_PARAM, str(error)
        except BlockingIOError:
            response.result, response.message = pb.RESULT_BUSY, "archive_busy"
        except FileNotFoundError as error:
            response.result = pb.RESULT_FAILED
            response.message = str(error) if error.errno is None else "archive_expired"
        except OSError as error:
            response.result = pb.RESULT_FAILED
            response.message = "export_disk_full" if error.errno == errno.ENOSPC else "export_io_failed"
        return response
