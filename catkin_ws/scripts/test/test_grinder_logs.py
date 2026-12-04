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
            self.assertLessEqual((current / "node.log.1").stat().st_size, 32)
            writer.write(b"new\n")
        self.assertEqual(log.read_bytes(), b"new\n")
