#!/usr/bin/env python3
"""Rotate Grinder session logs and prune only directories managed by this tool."""

import errno
import fcntl
import os
from pathlib import Path
import re
import shutil
import sys
import tempfile
import time


MIB = 1024 * 1024
DEFAULT_TOTAL_MIB = 10 * 1024
RUN_NAME = re.compile(r"(?:super_lio_base|startup|sim)_\d{8}_\d{6}_[A-Za-z0-9]{6}")
MARKER = ".grinder-log-session"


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
        if path.suffix not in (".log", ".jsonl") or path.stat().st_size <= max_file_size:
            continue
        # Active handles require a stable inode. Keep the latest bounded tail.
        with path.open("r+b") as stream:
            stream.seek(-max_file_size, os.SEEK_END)
            if stream.tell():
                stream.readline(max_file_size)
            backup = path.with_name(path.name + ".1")
            temporary = None
            try:
                with tempfile.NamedTemporaryFile(dir=path.parent, prefix=".rotation-", delete=False) as target:
                    temporary = Path(target.name)
                    remaining = max_file_size
                    while remaining:
                        block = stream.read(min(remaining, 65536))
                        if not block:
                            break
                        target.write(block)
                        remaining -= len(block)
                os.replace(temporary, backup)
                stream.truncate(0)
            except OSError as exc:
                if exc.errno != errno.ENOSPC:
                    raise
                print("Grinder log maintenance: dropping {} because storage is full".format(path), file=sys.stderr)
                stream.truncate(0)
            finally:
                if temporary is not None and temporary.exists():
                    temporary.unlink()


def maintain(root, current, max_sessions=200, max_total_size=DEFAULT_TOTAL_MIB * MIB, max_file_size=16 * MIB):
    with (root / ".grinder-log-maintenance.lock").open("a") as guard:
        fcntl.flock(guard, fcntl.LOCK_EX)
        ended = []
        total = 0
        markers = sorted(sessions(root), key=lambda marker: (marker.stat().st_mtime_ns, marker.parent.name))
        for marker in markers:
            size = sum(path.stat().st_size for path in files_in(marker.parent))
            total += size
            lease = lock_ended(marker)
            if lease is not None:
                lease.close()
                ended.append((marker, size))
        ended_count = len(ended)
        for marker, size in ended:
            if ended_count <= max_sessions and total <= max_total_size:
                break
            lease = lock_ended(marker)
            if lease is not None:
                with lease:
                    shutil.rmtree(marker.parent)
                total -= size
                ended_count -= 1
        if not current.exists():
            return
        before_rotation = sum(path.stat().st_size for path in files_in(current))
        rotate_logs(current, max_file_size)
        total += sum(path.stat().st_size for path in files_in(current)) - before_rotation
        if total <= max_total_size:
            return
        # Under sustained pressure, free backups first, then discard older
        # contents of live files without unlinking their open handles.
        candidates = sorted(
            (path for path in files_in(current) if path.suffix in (".log", ".jsonl")
             or path.name.endswith((".log.1", ".jsonl.1"))),
            key=lambda path: (path.name.startswith("task_events.log"),
                              path.suffix != ".1", path.stat().st_mtime_ns),
        )
        for path in candidates:
            size = path.stat().st_size
            if path.suffix == ".1":
                path.unlink()
            else:
                with path.open("r+b") as stream:
                    stream.truncate(0)
            total -= size
            if total <= max_total_size:
                break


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
    limits = (min(200, positive_env("GRINDER_LOG_KEEP_RUNS", 200)),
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
