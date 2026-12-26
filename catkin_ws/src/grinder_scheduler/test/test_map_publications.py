import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from sl_link.message_gen import sl_link_pb2 as pb
from grinder_scheduler.map_asset_revision import ASSET_FILES, compute_map_asset_revision
from grinder_scheduler.map_catalog_response import fill_map_catalog_response
from grinder_scheduler.map_publications import MapPublicationStore
from grinder_scheduler.map_inventory import inventory


class PublicationTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.bundle = self.root / "old"
        self.bundle.mkdir()
        for filename in ASSET_FILES:
            (self.bundle / filename).write_bytes(filename.encode())
        self.record = {"bundle_dir": str(self.bundle)}
        self.store = MapPublicationStore(self.root, "", "dev", enabled=True)
        self.params = dict(name="B1", asset_revision=compute_map_asset_revision(self.bundle),
                           planning_revision="p", template_revision="t", drawing_layer_version=0)

    def catalog(self):
        response = pb.MapCatalogResponse()
        fill_map_catalog_response(response, [("B1", "m", str(self.bundle), 1, 0, 0)], lambda _: self.record)
        return response

    def commit(self, op="one", seq=0, **changes):
        return self.store.commit("m", self.bundle, operation_id=op, expected_seq=seq,
                                 **dict(self.params, **changes))

    def test_rejected_and_unverified_versions_cannot_be_restored_offline(self):
        from grinder_scheduler.map_restore import schedule
        from grinder_scheduler.map_publications import _atomic_json
        first = self.commit(layers=dict(a=1))
        trial = self.commit("trial", 1, layers=dict(a=2), trial=True)
        pid = trial["publicationId"]
        folder = self.store._directory("m")
        self.commit("back", 2, layers=dict(a=1), restored_from=first["publicationId"])
        for rejected in (False, True):
            if rejected:
                _atomic_json(folder/(pid+".rejected.json"), dict(failure="failed"))
            with self.assertRaises(ValueError):
                schedule(self.store, "m", pid, 3, "cli")
            with self.assertRaises(ValueError):
                self.store.restore("m", pid, "direct", 3)
            with self.assertRaises(ValueError):
                self.commit("bypass", 3, layers=dict(a=2), restored_from=pid)
            self.assertFalse((folder/"restore.json").exists())
            self.assertEqual(3, self.store._index("m")["head"]["publishSeq"])

    def test_read_only_and_downgrade(self):
        response = self.catalog()
        legacy = response.SerializeToString()
        self.store.describe(response, lambda _: self.record)
        self.assertEqual(1, response.items[0].asset_state)
        self.assertEqual(0, response.items[0].publish_seq)
        self.store.strip(response)
        self.assertEqual(legacy, response.SerializeToString())
        self.assertEqual({"bundle_dir": str(self.bundle)}, self.record)
        self.store = MapPublicationStore(self.root, "", "dev")
        with self.assertRaises(PermissionError):
            self.commit()
        self.assertFalse(self.store.root.exists())
        (self.bundle / "map.pgm").unlink()
        response = self.catalog()
        self.store.describe(response, lambda _: self.record)
        self.assertEqual(2, response.items[0].asset_state)

    def test_retry_restart_conflict_and_isolation(self):
        first = self.commit()
        self.assertEqual(first, self.commit())
        self.assertEqual(first, MapPublicationStore(self.root, "", "dev").lookup("m", "one"))
        self.assertIsNone(MapPublicationStore(self.root, "new", "dev").lookup("m", "one"))
        self.assertEqual(1, self.commit("two", 1)["publishSeq"])
        with self.assertRaises(ValueError):
            self.commit(name="renamed")
        with self.assertRaises(ValueError):
            self.commit("stale")
        second = self.commit("three", 1, template_revision="t2")
        self.assertEqual(2, second["publishSeq"])
        response = self.catalog()
        self.store.describe(response, lambda _: self.record)
        self.assertEqual(second["publicationId"], response.items[0].publication_id)
        self.assertEqual("t2", response.items[0].template_revision)
        self.assertEqual(first, self.commit())

    def test_failed_index_switch_keeps_head(self):
        self.commit()
        import os
        replace = os.replace

        def fail(src, dst):
            if dst.name == "index.json":
                raise OSError("disk full")
            replace(src, dst)

        with patch("grinder_scheduler.map_publications.os.replace", side_effect=fail):
            with self.assertRaises(OSError):
                self.commit("two", 1, name="other")
        self.assertIsNone(self.store.lookup("m", "two"))
        self.assertEqual(2, self.commit("two", 1, name="other")["publishSeq"])

    def test_inventory_copy_does_not_follow_original_paths(self):
        files = {
            "map_registry.json": {"map_registry": {"m": {"bundle_dir": "/production/old"}}},
            "map_states/m/map_overlay_state.json": {"regions": {"work_regions": []}},
            "task_registry.json": {"map_tasks": {"b": {}}, "task_executions": [
                {"map_id": "m", "raw_map_snapshot": {"path": "snapshot"}}]},
            "work_time_statistics.json": {"total_work_ms": 12345},
            ".map-edit-drafts.json": {"items": {"draft_x": {"state": "editing"}}},
        }
        for name, data in files.items():
            path = self.root / name
            path.parent.mkdir(exist_ok=True, parents=True)
            path.write_text(json.dumps(data))
        def snapshot():
            return {p: (p.read_bytes(), p.stat().st_mtime_ns) for p in self.root.rglob("*") if p.is_file()}
        before = snapshot()
        report = inventory(self.root, self.root)
        self.assertEqual(before, snapshot())
        self.assertEqual(self.params["asset_revision"], report["maps"][0]["assetRevision"])
        self.assertEqual(0, report["maps"][0]["workRegionCount"])
        self.assertEqual(["b"], report["bindingOnly"])
        self.assertEqual(1, report["snapshotCount"])
        self.assertEqual(["draft_x"], report["drafts"])
        self.assertEqual(12345, report["totalWorkMs"])

    def test_changed_asset_rejected(self):
        (self.bundle / "map.pgm").write_bytes(b"replaced")
        with self.assertRaises(ValueError):
            self.commit()
        self.assertIsNone(self.store.lookup("m", "one"))
