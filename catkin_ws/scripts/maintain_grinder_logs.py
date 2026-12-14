#!/usr/bin/env python3
"""Rotate Grinder session logs and prune only directories managed by this tool."""

import fcntl
import os
from pathlib import Path
import re
import shutil
import sys
import tempfile
import time


MIB = 1024 * 1024
DEFAULT_TOTAL_MIB = 30 * 1024
MAX_COMPLETED_RUNS = 400
RUN_NAME = re.compile(r"(?:super_lio_base|startup|sim)_\d{8}_\d{6}_[A-Za-z0-9]{6}")
MARKER = ".grinder-log-session"
EVENT_LOG = "task_events.log"


def files_in(directory):
    for parent, _, names in os.walk(directory, followlinks=False):
        for name in names:
            file = Path(parent) / name
            if not file.is_symlink() and file.is_file():
                yield file


def sessions(root):
    for directory in root.iterdir():
        marker = directory / MARKER
        if (RUN_NAME.fullmatch(directory.name) and not directory.is_symlink()
                and directory.is_dir() and not marker.is_symlink() and marker.is_file()):
            yield marker


def lock_ended(marker):
    handle = marker.open("rb")
    try:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        handle.close()
        return None
    return handle


def rotate_logs(directory, max_file_size):
    for path in list(files_in(directory)):
        if (path.name in (EVENT_LOG, "indicator_events.log") or path.suffix not in (".log", ".jsonl")
                or path.with_name("." + path.name + ".managed").exists()
                or any(parent.endswith(".parts") for parent in path.relative_to(directory).parts[:-1])
                or path.stat().st_size <= max_file_size):
            continue
        volumes = path.with_name(path.name + ".parts")
        if volumes.is_symlink():
            continue
        volumes.mkdir(exist_ok=True)
        batch_number = max((int(item.name[6:]) for item in volumes.iterdir()
                            if re.fullmatch(r"batch-\d+", item.name)), default=0) + 1
        batch = volumes / "batch-{:08d}".format(batch_number)
        # Preserve the open writer's inode. Publish the full batch before
        # truncating, so a partial copy or full disk leaves the source intact.
        with path.open("r+b") as stream:
            original = os.fstat(stream.fileno())
            remaining = original.st_size
            temporary = Path(tempfile.mkdtemp(dir=volumes, prefix=".rotation-"))
            try:
                part = 1
                while remaining:
                    size = min(remaining, max_file_size)
                    with (temporary / "{:06d}.log".format(part)).open("wb") as target:
                        to_copy = size
                        while to_copy:
                            block = stream.read(min(to_copy, 65536))
                            if not block:
                                raise OSError("log shortened during rotation: {}".format(path))
                            target.write(block)
                            to_copy -= len(block)
                    remaining -= size
                    part += 1
                temporary.rename(batch)
                # Compatibility logs may still be open in an external process.
                # Abandon this pass if the writer appended during the copy.
                latest = os.fstat(stream.fileno())
                if (latest.st_size, latest.st_mtime_ns) != (original.st_size, original.st_mtime_ns):
                    shutil.rmtree(batch)
                    continue
                stream.truncate(0)
            finally:
                if temporary.exists():
                    shutil.rmtree(temporary)


def trim_volumes(directory, excess):
    # Only immutable writer-owned batches can be removed during a live run.
    batches = []
    for path in files_in(directory):
        if path.name != "volume.json" or not re.fullmatch(r"batch-\d+", path.parent.name):
            continue
        if not path.parent.parent.name.endswith(".log.parts"):
            continue
        batches.append(path.parent)
    batches.sort(key=lambda batch: batch.stat().st_mtime_ns)
    boot = next((batch for batch in batches if directory / "rs485" in batch.parents), None)
    for batch in batches:
        if excess <= 0:
            break
        if batch == boot:
            continue
        size = sum(path.stat().st_size for path in files_in(batch))
        shutil.rmtree(batch)
        excess -= size
        print("Grinder log budget removed {} ({} bytes)".format(batch, size), file=sys.stderr)
    return excess


def maintain(root, current, max_sessions=MAX_COMPLETED_RUNS, max_total_size=DEFAULT_TOTAL_MIB * MIB,
             max_file_size=16 * MIB):
    with (root / ".grinder-log-maintenance.lock").open("a") as guard:
        fcntl.flock(guard, fcntl.LOCK_EX)
        ended = []
        cache = root / ".grinder-log-exports"
        total = 0 if cache.is_symlink() else sum(path.stat().st_size for path in files_in(cache))
        markers = sorted(sessions(root), key=lambda marker: (marker.stat().st_mtime_ns, marker.parent.name))
        for marker in markers:
            size = sum(path.stat().st_size for path in files_in(marker.parent))
            total += size
            lease = lock_ended(marker)
            if lease is not None:
                lease.close()
                ended.append((marker, size))
        ended_count = len(ended)
        reserve = min(max_total_size // 10, 256 * MIB)
        free = shutil.disk_usage(root).free
        for marker, size in ended:
            if ended_count <= max_sessions and total <= max_total_size and free >= reserve:
                break
            lease = lock_ended(marker)
            if lease is not None:
                with lease:
                    shutil.rmtree(marker.parent)
                total -= size
                ended_count -= 1
                if free < reserve:
                    free = shutil.disk_usage(root).free
        if current.exists():
            rotate_logs(current, max_file_size)
            space = shutil.disk_usage(root)
            excess = max(total - max_total_size, reserve - space.free)
            if excess > 0 and trim_volumes(current, excess) > 0:
                print("Grinder log budget exhausted, preserving boot and task evidence", file=sys.stderr)


def positive_env(name, default, multiplier=1):
    try:
        value = int(os.environ.get(name, str(default)))
        if value > 0:
            return value * multiplier
    except ValueError:
        pass
    print("Invalid {}, using {}".format(name, default), file=sys.stderr)
    return default * multiplier


def main():
    directory = Path(sys.argv[1]).resolve()
    limits = (min(MAX_COMPLETED_RUNS, positive_env("GRINDER_LOG_KEEP_RUNS", MAX_COMPLETED_RUNS)),
              positive_env("GRINDER_LOG_TOTAL_MIB", DEFAULT_TOTAL_MIB, MIB),
              positive_env("GRINDER_LOG_FILE_MIB", 16, MIB))
    while True:
        try:
            lease = lock_ended(directory / MARKER)
            ended = lease is not None
            if ended:
                lease.close()
            maintain(directory.parent, directory, *limits)
            if ended:
                return
        except FileNotFoundError:
            if not directory.exists():
                return
        except OSError as exc:
            print("Grinder log maintenance: {}".format(exc), file=sys.stderr)
        time.sleep(5)


if __name__ == "__main__":
    main()
