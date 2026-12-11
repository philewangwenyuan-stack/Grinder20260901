import hashlib
import io
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time
import unittest
import zipfile

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "catkin_ws/src/grinder_scheduler/src"))
sys.path.insert(0, str(ROOT / "third_party/sl_linka/sdk/python"))
from grinder_scheduler.log_archive import CHUNK_BYTES, LogArchives, MARKER, fcntl
from sl_link.message_gen import sl_link_pb2 as pb


@unittest.skipUnless(fcntl is not None, "Linux flock required")
class LogArchiveTest(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.server = LogArchives(self.root)
        self.server.MIN_FREE = 0
        self.addCleanup(self.server.close)

    def create_run(self, hour, kind="startup"):
        run = self.root / "{}_20261208_{:02d}0000_A1B2C3".format(kind, hour)
        run.mkdir()
        marker = run / MARKER
        marker.touch()
        os.utime(marker, (1000 + hour, 1000 + hour))
        return run

    def request(self, operation, **fields):
        request = pb.LogArchiveRequest(operation=operation, request_id="test-ticket", **fields)
        response = self.server.respond(pb, request.SerializeToString())
        self.assertEqual(response.request_id, request.request_id)
        return response

    def prepare(self, run):
        ticket = ""
        deadline = time.monotonic() + 5
        while True:
            reply = self.request(pb.LOG_ARCHIVE_PREPARE, archive_id=run.name, export_id=ticket)
            if reply.result != pb.RESULT_BUSY:
                return reply
            self.assertLess(time.monotonic(), deadline)
            if reply.export_id:
                ticket = reply.export_id
            time.sleep(.01)

    def test_filters_ended_runs_and_keeps_current_visible(self):
        older, first, current = [self.create_run(hour, "super_lio_base") for hour in range(3)]
        (older / "node.log").write_bytes(b"old")
        (first / "node.log").write_bytes(b"latest")
        with (current / MARKER).open("rb") as marker:
            fcntl.flock(marker, fcntl.LOCK_EX)
            response = self.request(pb.LOG_ARCHIVE_LIST, start_ms=1001000, end_ms=1002000)
        self.assertEqual(response.result, pb.RESULT_SUCCESS)
        self.assertEqual(response.archive_count, 2)
        self.assertEqual(response.used_bytes, 9)
        self.assertEqual([row.archive_id for row in response.entries], [first.name])
        self.assertEqual([row.archive_id for row in response.active_entries], [current.name])

    def test_zip_contains_rotated_files_and_resumes_at_offset(self):
        run = self.create_run(1)
        volume = run / "rs485" / "chassis.log.parts" / "batch-00000001"
        volume.mkdir(parents=True)
        content = os.urandom(2 * CHUNK_BYTES)
        (volume / "000001.log").write_bytes(content)
        (run / "node.log").write_text("latest")
        (run / "indicator_events.log").write_text("indicator")
        (run / "unsafe.log").symlink_to("/etc/passwd")
        export = self.prepare(run)
        self.assertEqual(export.result, pb.RESULT_SUCCESS, export.message)
        self.assertGreater(export.size_bytes, CHUNK_BYTES)
        data = bytearray()
        first = self.request(pb.LOG_ARCHIVE_READ, archive_id=run.name, export_id=export.export_id, offset=0)
        for offset in range(CHUNK_BYTES, export.size_bytes, CHUNK_BYTES):
            block = self.request(pb.LOG_ARCHIVE_READ, archive_id=run.name, export_id=export.export_id, offset=offset)
            self.assertEqual(block.offset, offset)
            data.extend(block.data)
        data = first.data + data
        self.assertEqual(hashlib.sha256(data).hexdigest(), export.sha256)
        with zipfile.ZipFile(io.BytesIO(data)) as archive:
            self.assertEqual(archive.read("logs/rs485/chassis.log.parts/batch-00000001/000001.log"), content)
            self.assertEqual(archive.read("logs/indicator_events.log"), b"indicator")
            self.assertEqual(archive.read("logs/node.log"), b"latest")
            self.assertNotIn("logs/unsafe.log", archive.namelist())
            manifest = json.loads(archive.read("manifest.json"))
            self.assertFalse(manifest["snapshot"])
            self.assertEqual(manifest["archive_id"], run.name)
        released = self.request(pb.LOG_ARCHIVE_RELEASE, archive_id=run.name, export_id=export.export_id)
        self.assertEqual(released.result, pb.RESULT_SUCCESS)
        self.assertEqual(self.request(pb.LOG_ARCHIVE_READ, archive_id=run.name,
                                      export_id=export.export_id).message, "export_expired")
        self.assertTrue(run.is_dir())

    def test_live_export_keeps_indicator_and_boot_rs485_even_under_budget(self):
        run = self.create_run(1)
        rs485 = run / "rs485"
        boot = rs485 / "chassis.log.parts" / "batch-00000001" / "000001.log"
        boot.parent.mkdir(parents=True)
        boot.write_bytes(b"BOOT")
        (rs485 / "chassis.log").write_bytes(b"LATEST")
        (run / "indicator_events.log").write_bytes(b"LED")
        (run / "other.log").write_bytes(b"not needed")
        self.server.SNAPSHOT_LIMIT = 13
        with (run / MARKER).open("rb") as marker:
            fcntl.flock(marker, fcntl.LOCK_EX)
            export = self.prepare(run)
        self.assertEqual(export.result, pb.RESULT_SUCCESS, export.message)
        with zipfile.ZipFile(self.server.cache / (export.export_id + ".zip")) as archive:
            self.assertEqual(archive.read("logs/indicator_events.log"), b"LED")
            self.assertEqual(archive.read("logs/rs485/chassis.log.parts/batch-00000001/000001.log"), b"BOOT")
            self.assertEqual(archive.read("logs/rs485/chassis.log"), b"LATEST")
            self.assertNotIn("logs/other.log", archive.namelist())

    def test_live_export_is_bounded_and_clear_respects_locks(self):
        active, ended, removable = [self.create_run(hour) for hour in range(3)]
        self.server.SNAPSHOT_LIMIT = 4
        (active / "task_events.log").write_bytes(b"12345678")
        (removable / "node.log").write_bytes(b"x")
        with (active / MARKER).open("rb") as active_marker, (ended / MARKER).open("rb") as export_marker:
            fcntl.flock(active_marker, fcntl.LOCK_EX)
            fcntl.flock(export_marker, fcntl.LOCK_SH)
            export = self.prepare(active)
            self.assertEqual(export.result, pb.RESULT_SUCCESS, export.message)
            with zipfile.ZipFile(self.server.cache / (export.export_id + ".zip")) as archive:
                self.assertEqual(archive.read("logs/task_events.log"), b"5678")
                manifest = json.loads(archive.read("manifest.json"))
                self.assertTrue(manifest["snapshot"])
                self.assertEqual(manifest["files"][0]["offset"], 4)
            count, size, _, _ = self.server.clear_managed()
            self.assertEqual((count, size), (1, 1))
            self.assertTrue(active.exists())
            self.assertTrue(ended.exists())
            self.assertFalse(removable.exists())

    def test_rejects_bad_ids_and_reports_cache_quota(self):
        bad = self.request(pb.LOG_ARCHIVE_PREPARE, archive_id="../../etc/passwd")
        self.assertEqual(bad.result, pb.RESULT_INVALID_PARAM)
        self.server.CACHE_QUOTA = 1
        run = self.create_run(1)
        (run / "node.log").write_bytes(b"payload")
        response = self.prepare(run)
        self.assertEqual(response.message, "export_disk_full")
        self.assertEqual(list(self.server.cache.glob("*.part")), [])
