import os
from pathlib import Path
import sys
import tempfile
import unittest

if sys.platform.startswith("linux"):
    import fcntl
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from maintain_grinder_logs import MARKER, maintain


@unittest.skipUnless(sys.platform.startswith("linux"), "Linux flock required")
class GrinderLogsTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)

    def run_directory(self, hour, size=25):
        directory = self.root / "startup_20261205_{:02d}0000_A1B2C3".format(hour)
        directory.mkdir()
        marker = directory / MARKER
        marker.touch()
        os.utime(marker, (1000 + hour, 1000 + hour))
        (directory / "node.log").write_bytes(b"x\n" * (size // 2))
        return directory

    def test_keeps_latest_completed_and_never_prunes_active_or_unmanaged(self):
        oldest, other_active, older, latest, current = [self.run_directory(i) for i in range(5)]
        unrelated = self.root / "startup_20261205_000000_LEGACY"
        unrelated.mkdir()
        with (other_active / MARKER).open("rb") as first, (current / MARKER).open("rb") as second:
            fcntl.flock(first, fcntl.LOCK_EX)
            fcntl.flock(second, fcntl.LOCK_EX)
            maintain(self.root, current, max_sessions=1)
            self.assertFalse(oldest.exists())
            self.assertFalse(older.exists())
            self.assertTrue(all(path.exists() for path in (unrelated, other_active, latest, current)))
        maintain(self.root, current, max_sessions=1)
        self.assertFalse(other_active.exists())
        self.assertFalse(latest.exists())
        self.assertTrue(current.exists())

    def test_rotates_active_file_in_place_and_prunes_to_disk_budget(self):
        archived = self.run_directory(0, size=120)
        current = self.run_directory(1, size=100)
        log = current / "node.log"
        with (current / MARKER).open("rb") as marker, log.open("ab") as writer:
            fcntl.flock(marker, fcntl.LOCK_EX)
            original_inode = log.stat().st_ino
            maintain(self.root, current, max_total_size=40, max_file_size=32)
            self.assertFalse(archived.exists())
            self.assertEqual(log.stat().st_ino, original_inode)
            volumes = sorted((current / "node.log.parts").glob("batch-*/*.log"))
            self.assertEqual([32, 32, 32, 4], [part.stat().st_size for part in volumes])
            self.assertEqual(b"x\n" * 50, b"".join(part.read_bytes() for part in volumes))
            writer.write(b"new\n")
        self.assertEqual(log.read_bytes(), b"new\n")

    def test_preserves_multiple_rotations_and_task_events_when_only_active_run_remains(self):
        current = self.run_directory(1, size=40)
        log = current / "node.log"
        events = current / "task_events.log"
        events.write_bytes(b"first event\n" * 10)
        with (current / MARKER).open("rb") as marker, log.open("ab") as writer:
            fcntl.flock(marker, fcntl.LOCK_EX)
            maintain(self.root, current, max_total_size=32, max_file_size=16)
            writer.write(b"y\n" * 20)
            writer.flush()
            maintain(self.root, current, max_total_size=32, max_file_size=16)
        volumes = sorted((current / "node.log.parts").glob("batch-*/*.log"))
        self.assertEqual(6, len(volumes))
        self.assertEqual(b"x\n" * 20 + b"y\n" * 20, b"".join(part.read_bytes() for part in volumes))
        self.assertEqual(b"first event\n" * 10, events.read_bytes())
        self.assertFalse((current / "task_events.log.parts").exists())

    def test_managed_rotation_preserves_boot_and_concurrent_snapshot(self):
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/grinder_chassis_driver/src"))
        from grinder_chassis_driver.raw_log import VolumeWriter
        from unittest.mock import patch
        current = self.run_directory(1, size=0)
        raw = current / "rs485" / "raw.log"
        with patch.dict(os.environ, GRINDER_RUN_LOG_DIR=str(current)):
            writer = VolumeWriter(raw)
        writer.limit = 8
        writer.write(b"boot123\n")
        with (self.root / ".grinder-log-maintenance.lock").open("a") as guard:
            fcntl.flock(guard, fcntl.LOCK_EX)
            writer.write(b"next\n")
            self.assertEqual(raw.read_bytes(), b"boot123\nnext\n")
        writer.write(b"middle\n")
        writer.write(b"latest\n")
        parts = sorted(current.glob("rs485/raw.log.parts/batch-*/*.log"))
        self.assertEqual(b"".join(p.read_bytes() for p in parts) + raw.read_bytes(),
                         b"boot123\nnext\nmiddle\nlatest\n")
        with (current / MARKER).open("rb") as marker:
            fcntl.flock(marker, fcntl.LOCK_EX)
            maintain(self.root, current, max_total_size=1, max_file_size=4)
        self.assertTrue(parts[0].exists())
        self.assertFalse(parts[1].exists())
        self.assertEqual(raw.read_bytes(), b"latest\n")

    def test_disk_budget_removes_oldest_completed_as_a_whole(self):
        oldest, latest, current = [self.run_directory(i, size=40) for i in range(3)]
        for directory in (oldest, latest, current):
            (directory / "task_events.log").write_bytes(b"important\n")
        with (current / MARKER).open("rb") as marker:
            fcntl.flock(marker, fcntl.LOCK_EX)
            maintain(self.root, current, max_total_size=110)
        self.assertFalse(oldest.exists())
        self.assertTrue((latest / "task_events.log").is_file())
        self.assertTrue((current / "task_events.log").is_file())
