"""Bounded diagnostic file writer. Disk latency never holds the serial bus."""
from collections import deque
import json
import os
from pathlib import Path
import sys
import threading
import time


def rs485_log_path(configured_path, run_log_dir, ros_log_dir, timestamp):
    """Put managed 485 frames inside their startup archive."""
    base = str(configured_path or "")
    if run_log_dir:
        name = os.path.basename(base) or "chassis_rs485_raw.log"
        stem = os.path.splitext(name)[0].lstrip(".") or "chassis_rs485_raw"
        return os.path.join(run_log_dir, "rs485", "{}_{}.log".format(stem, timestamp))
    base = base or os.path.join(ros_log_dir or "temp", "chassis_rs485_raw.log")
    stem, extension = os.path.splitext(base)
    return "{}_{}{}".format(stem, timestamp, extension or ".log")


class VolumeWriter:
    """Single writer per managed file. Never wait for a ZIP reader to release the lock."""
    def __init__(self, path):
        self.path = Path(path)
        self.run = Path(os.environ.get("GRINDER_RUN_LOG_DIR") or self.path.parent)
        try:
            self.limit = int(os.environ.get("GRINDER_LOG_FILE_MIB", "16")) * 1024 * 1024
        except ValueError:
            self.limit = 0
        if self.limit <= 0:
            self.limit = 16 * 1024 * 1024
        self.started = time.time_ns()
        self.records = 0
        self.size = 0
        self.initialized = False
        self.sequence = 0

    def rotate(self):
        import fcntl
        with (self.run.parent / ".grinder-log-maintenance.lock").open("a") as guard:
            try:
                fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                return
            volumes = self.path.with_name(self.path.name + ".parts")
            if volumes.is_symlink():
                raise OSError("invalid volume directory")
            volumes.mkdir(exist_ok=True)
            if not self.sequence:
                self.sequence = max((int(p.name[6:]) for p in volumes.glob("batch-*")
                                     if p.name[6:].isdigit()), default=0)
            self.sequence += 1
            sequence = self.sequence
            batch = volumes / "batch-{:08d}".format(sequence)
            batch.mkdir()
            ended = time.time_ns()
            metadata = dict(sequence=sequence, started_ns=self.started, ended_ns=ended,
                            lines=self.records, bytes=self.size)
            (batch / "volume.json").write_text(json.dumps(metadata), encoding="utf-8")
            self.path.rename(batch / "000001.log")
            self.started = ended
            self.size = self.records = 0

    def write(self, data):
        if not self.initialized:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.path.with_name("." + self.path.name + ".managed").touch()
            if self.path.exists():
                self.size = self.path.stat().st_size
                self.started = self.path.stat().st_mtime_ns
                with self.path.open("rb") as previous:
                    self.records = sum(block.count(b"\n") for block in iter(lambda: previous.read(65536), b""))
            self.initialized = True
        if self.size and self.size + len(data) > self.limit:
            try:
                self.rotate()
            except OSError as exc:
                # A metadata/rename failure must not discard the incoming batch.
                print("Grinder rotation deferred: {}".format(exc), file=sys.stderr)
        with self.path.open("ab") as output:
            output.write(data)
        self.size += len(data)
        self.records += data.count(b"\n")


def drain_stream(stream, path, echo=False):
    writer = VolumeWriter(path)
    while True:
        block = stream.read1(65536)
        if not block:
            return
        if echo:
            sys.stdout.buffer.write(block)
            sys.stdout.buffer.flush()
        try:
            writer.write(block)
        except OSError as exc:
            print("Grinder log write failed: {}".format(exc), file=sys.stderr)


class RawLogWriter:
    def __init__(self, path, capacity=256):
        self.path = path
        self.capacity = capacity
        self.volumes = VolumeWriter(path) if Path(path).parent.name == "rs485" and sys.platform == "linux" else None
        self.condition = threading.Condition()
        self.pending = deque()
        self.running = True
        self.dropped = 0
        self.errors = 0
        self.reported_drops = 0
        self.thread = threading.Thread(target=self._run, name="chassis_raw_log", daemon=True)
        self.thread.start()

    @staticmethod
    def line(message):
        now_ns = time.time_ns()
        seconds = now_ns // 1000000000
        stamp = "{}.{:03d}".format(time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(seconds)),
                                  (now_ns // 1000000) % 1000)
        return "[{}] {}\n".format(stamp, message[:4096])

    def append(self, message):
        line = self.line(message)
        with self.condition:
            if not self.running:
                return
            if len(self.pending) >= self.capacity:
                self.pending.popleft()
                self.dropped += 1
            self.pending.append(line)
            self.condition.notify()

    def _write(self, lines):
        if self.volumes:
            self.volumes.write("".join(lines).encode("utf-8"))
            return
        with open(self.path, "a", encoding="utf-8") as handle:
            handle.writelines(lines)

    def _run(self):
        while True:
            with self.condition:
                while self.running and not self.pending:
                    self.condition.wait()
                if not self.pending and not self.running:
                    return
                batch = [self.pending.popleft() for _ in range(min(64, len(self.pending)))]
                drops = self.dropped
            if drops > self.reported_drops:
                batch.insert(0, self.line("RAW_LOG_DROPPED total={} errors={}".format(drops, self.errors)))
            try:
                self._write(batch)
                self.reported_drops = drops
            except Exception:
                with self.condition:
                    self.errors += 1
                    self.dropped += len(batch)

    def close(self, timeout=.2):
        with self.condition:
            self.running = False
            self.condition.notify_all()
        self.thread.join(timeout)


if __name__ == "__main__":
    drain_stream(sys.stdin.buffer, sys.argv[1], "--echo" in sys.argv)
