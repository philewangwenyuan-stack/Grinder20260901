import threading
import os
import time
from types import SimpleNamespace
from unittest.mock import Mock

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")
from sl_link.message_gen import sl_link_pb2 as pb
from grinder_scheduler.map_expansion import Expansion, permit, cancel
from grinder_scheduler.map_activation import busy, exclusive
from grinder_scheduler.map_publications import MapPublicationStore, _atomic_json
from grinder_scheduler.expansion_candidate import build
from grinder_scheduler.map_restore import recover
import test_expansion_validation as fixtures


class Sessions(fixtures.unittest.TestCase):
    def setUp(self):
        fixtures.Validation.setUp(self)
        self.root = self.base.parent
        self.store = MapPublicationStore(self.root, "project", "robot", True)
        self.layers = dict(drawing={}, alignment={}, overlay="", regions={"work_regions":[{"x":1}]})
        self.rev = self.session["map_revision"]
        self.head = self.store.commit("m", self.base, operation_id="parent", expected_seq=0,
            name="M", asset_revision=self.rev, planning_revision="plan", template_revision="t",
            drawing_layer_version=0, layers=self.layers)
        self.pid = self.head["publicationId"]
        self.session["publication"] = self.pid
        self.node = SimpleNamespace(_map_publications=self.store, _map_session=12, _exec_active=False,
            state=SimpleNamespace(value="IDLE"), _manual_command_active=False,
            _motion=SimpleNamespace(latched=False), last_chassis_status=SimpleNamespace(disc_enabled=False,disc_speed_feedback=0),
            _expansion_wheels=SimpleNamespace(fresh=lambda now:True,stopped=lambda now:True),
            _chassis_connection_for_report=lambda:True, _map_state_dir=lambda mid:self.root,
            _find_recorded_map_by_id=lambda mid:dict(bundle_dir=str(self.base), name="M",map_revision=self.rev),
            _drawings=lambda:SimpleNamespace(inspect_layer=lambda mid:{}),
            _edit_drafts=lambda:SimpleNamespace(data={}), _stop_expansion_drive=Mock(),
            _localization_motion_status=lambda:(True, "", dict(map_id="m", map_revision=self.rev)),
            task_config=SimpleNamespace(task_id="old"))
        _atomic_json(self.root/"map_overlay_state.json", self.layers)
        self.manager = self.node._expansion = Expansion(self.node, True)
        self.manager.launch = self.launch
        self.req = pb.MapExpansionRequest(map_session=12, map_id="m", base_revision=self.rev,
                                          publication_id=self.pid, action="start", request_id="first")

    def launch(self, *unused):
        self.manager.worker = Mock()
        self.manager.worker.poll.return_value = None
        self.manager.last_progress = time.monotonic()

    def send(self, binding, action, rid, success=True):
        req = pb.MapExpansionRequest()
        req.CopyFrom(binding)
        req.action, req.request_id = action, rid
        if action == "publish" and success:
            req.keep_crop = req.inherit_layers = True
        response = self.manager.handle(req, pb)
        self.assertEqual(success, response.result == pb.RESULT_SUCCESS, response.message)
        return response

    def prepare(self):
        start = self.manager.handle(self.req, pb)
        self.assertEqual("preparing", start.state, start.message)
        self.assertEqual(start, self.manager.handle(self.req, pb))
        self.assertFalse(permit(self.node, ""))
        self.assertTrue(busy(self.node))
        self.capture = self.manager.path.parent/start.binding.segment_id
        self.capture.mkdir()
        _atomic_json(self.capture/"progress.json", dict(frames=9))
        self.manager.tick()
        self.assertTrue(permit(self.node, start.binding.segment_id))
        self.assertFalse(permit(self.node, "another"))
        return self.send(start.binding, "query", "q")

    def test_sealed_segment_survives_between_checkpoints(self):
        active = self.prepare()
        self.send(active.binding, "pause", "pause")
        self.manager.tick()
        fixtures.Validation.record(self)
        self.manager = self.node._expansion = Expansion(self.node)
        status = self.send(active.binding, "query", "q")
        self.assertEqual(("interrupted", 1, 9), (status.state, status.segments, status.frames))
        self.assertFalse(permit(self.node, active.binding.segment_id))

    def test_pause_requires_stop_and_cannot_resume_by_query(self):
        active = self.prepare()
        self.node._expansion_wheels.stopped = lambda now: False
        self.send(active.binding, "pause", "pause")
        self.manager.tick()
        self.assertFalse((self.capture/"seal").exists())
        self.assertFalse(permit(self.node, active.binding.segment_id))
        self.node._expansion_wheels.stopped = lambda now: True
        self.manager.tick()
        self.assertTrue((self.capture/"seal").is_file())

    def test_recheck_not_merged_with_mapping_segments(self):
        active = self.prepare()
        fixtures.Validation.record(self)
        self.send(active.binding, "pause", "pause")
        self.manager.tick()
        self.manager.worker.poll.return_value = 0
        self.manager.tick()
        paused = self.send(active.binding, "query", "q")
        starting = self.send(paused.binding, "recheck", "r")
        self.capture = self.manager.path.parent/starting.binding.segment_id
        self.capture.mkdir()
        self.session["frames"] = []
        fixtures.Validation.record(self)
        _atomic_json(self.capture/"progress.json", dict(frames=9))
        self.manager.tick()
        test = self.send(starting.binding, "query", "q")
        self.send(test.binding, "pause", "seal")
        self.manager.tick()
        self.manager.worker.poll.return_value = 0
        self.manager.tick()
        self.assertEqual([active.binding.segment_id], self.manager.data["parts"])
        self.assertEqual({active.binding.segment_id:test.binding.segment_id}, self.manager.data["tests"])
        import json
        source = self.manager.path.parent/active.binding.segment_id
        template = json.loads((source/"survey.template.json").read_bytes())
        self.assertFalse(template["site_approved"])
        self.assertEqual(template["recheck"], json.loads((self.capture/"session.json").read_bytes())["checksum"])
        self.assertFalse((source/"survey.json").exists())

    def test_disc_or_lost_chassis_denies_capture_and_motion(self):
        self.node.last_chassis_status.disc_speed_feedback = 200
        self.send(self.req, "start", "disc", False)
        self.node.last_chassis_status.disc_speed_feedback = 0
        active = self.prepare()
        self.node._chassis_connection_for_report = lambda:False
        self.assertFalse(permit(self.node, active.binding.segment_id))
        self.manager.tick()
        self.assertFalse(busy(self.node))

    def test_disconnect_and_reboot(self):
        active = self.prepare()
        cancel(self.node)
        self.assertFalse(permit(self.node, active.binding.segment_id))
        self.manager.tick()
        self.assertFalse(busy(self.node))
        self.assertFalse(permit(self.node, active.binding.segment_id))
        self.manager = self.node._expansion = Expansion(self.node)
        self.assertEqual("interrupted", self.send(active.binding, "query", "again").state)
        self.send(active.binding, "resume", "stale", False)

    def test_lease_and_rejected_controls(self):
        active = self.prepare()
        self.manager.deadline = 0.
        self.assertFalse(permit(self.node, active.binding.segment_id))
        self.manager.tick()
        self.assertFalse(busy(self.node))
        self.assertTrue(self.node._stop_expansion_drive.called)

    def test_legacy_task_gate(self):
        self.prepare()
        self.node._map_mode_delete_lock = threading.RLock()
        self.node.sl_link_server = SimpleNamespace(pb=pb)
        @exclusive("TaskCommand", "TaskCommand")
        def task(node, payload):
            return "allowed"
        for cmd in (pb.TASK_CMD_START, pb.TASK_CMD_RESUME):
            raw = task(self.node, pb.TaskCommand(command=cmd).SerializeToString())[0]
            self.assertEqual(pb.RESULT_BUSY, pb.TaskCommandResponse.FromString(raw).result)
        self.assertEqual("allowed", task(self.node, pb.TaskCommand(command=pb.TASK_CMD_STOP).SerializeToString()))

    def test_seal_stash_review_and_boot(self):
        active = self.prepare()
        fixtures.Validation.record(self)
        sealing = self.send(active.binding, "pause", "pause")
        self.assertFalse(permit(self.node, active.binding.segment_id))
        self.manager.tick()
        self.manager.worker.poll.return_value = 0
        self.manager.tick()
        paused = self.send(sealing.binding, "query", "q")
        self.assertEqual(1, paused.segments)
        stored = self.send(paused.binding, "stash", "stash")
        self.assertFalse(busy(self.node))
        self.send(paused.binding, "freeze", "old", False)
        verifying = self.send(stored.binding, "freeze", "freeze")
        self.assertEqual("verifying", verifying.state)
        build(self.manager.path.parent/self.manager.data["job"])
        self.manager.worker.poll.return_value = 0
        self.manager.tick()
        checked = self.send(verifying.binding, "query", "q")
        self.assertTrue(checked.preview_png)
        self.assertFalse(checked.publishable)
        unqualified = pb.MapExpansionRequest()
        unqualified.CopyFrom(checked.binding)
        unqualified.keep_crop = unqualified.inherit_layers = True
        self.send(unqualified, "publish", "review-only", False)
        self.assertFalse((self.manager.path.parent/"restore.json").exists())
        # Independently surveyed targets and a different scan stream.
        import json
        from grinder_scheduler.map_publications import _digest
        from grinder_scheduler.expansion_record import append, checkpoint
        root = self.capture/"recheck"
        root.mkdir()
        session = dict(self.session, frames=[])
        for i, x in enumerate([0, .15, .3, .5, .7, .5, .3, .15, 0]):
            pts = self.points[::-1]-[x,0,0]
            append(root, session, (20+i)*200000000, fixtures.meta(x+.015, i+1), pts.astype("f4"))
        checkpoint(root, session)
        meta = session["frames"][0]["meta"]
        _atomic_json(self.capture/"survey.json", dict(policy="fixed-base-r3.1", site_approved=True,
            calibration=_digest([meta["imu_from_lidar"], meta["imu_from_base"]]),
            recheck=json.loads((root/"session.json").read_bytes())["checksum"],
            session=self.manager.data["result"]["segments"][0], controls=[
                dict(frame=i, imu_xyz=[x-d,y,.3], map_xyz=[x,y,.3])
                for i,d,x,y in [(0,0,1,1),(1,.15,1,2),(2,.3,2,1)]]))
        verifying = self.send(checked.binding, "freeze", "recheck")
        build(self.manager.path.parent/self.manager.data["job"])
        self.manager.worker.poll.return_value = 0
        self.manager.tick()
        checked = self.send(verifying.binding, "query", "q")
        self.assertTrue(checked.publishable)
        self.manager.publication = False
        self.send(checked.binding, "publish", "disabled", False)
        self.manager.publication = True
        self.send(checked.binding, "publish", "no_confirmation", False)
        pgm = self.manager.path.parent/self.manager.data["job"]/"bundle/map.pgm"
        original = pgm.read_bytes()
        pgm.write_bytes(b"changed")
        altered = pb.MapExpansionRequest()
        altered.CopyFrom(checked.binding)
        altered.keep_crop = altered.inherit_layers = True
        self.send(altered, "publish", "altered", False)
        self.assertFalse((self.manager.path.parent/"restore.json").exists())
        pgm.write_bytes(original)
        pending = self.send(checked.binding, "publish", "apply")
        self.assertEqual("pending", pending.state)
        self.assertEqual(1, self.store._index("m")["head"]["publishSeq"])
        self.assertIsNone(self.node.current_path)
        root = self.root/"maps"
        root.mkdir()
        self.base.rename(root/"m")
        _atomic_json(self.root/"map_registry.json", dict(map_registry={"m":{}}))
        recover(self.store,root)
        recover(self.store,root)
        head = self.store._index("m")["head"]
        self.assertEqual(2, head["publishSeq"])
        self.assertEqual(self.pid, head["parentId"])
        self.assertNotEqual(self.rev, head["assetRevision"])
        self.assertEqual(self.layers, self.store.resolve("m",head["publicationId"])[2])
        self.assertEqual(self.rev, self.store.resolve("m",self.pid)[0]["assetRevision"])

        # A failed trial must restore the exact parent as a new publication.
        from grinder_scheduler.map_trial import arm, resume_interrupted
        self.node._super_lio_map_root = root
        arm(self.node, "m", head["assetRevision"])
        trial = self.node._map_trial
        self.assertFalse(permit(self.node, ""))
        self.assertEqual("rollback", trial.observe(trial.started+121, trial.started, {}))
        resume_interrupted(self.node)
        resume_interrupted(self.node)
        rolled = self.store._index("m")["head"]
        self.assertEqual(3, rolled["publishSeq"])
        self.assertEqual(self.pid, rolled["restoredFrom"])
        self.assertEqual(self.rev, rolled["assetRevision"])
        self.assertEqual(self.layers, self.store.resolve("m",rolled["publicationId"])[2])
        for name in ("map.yaml","map.pgm","loc_map.pcd","plan_map.pcd"):
            self.assertEqual((root/"m"/name).read_bytes(),
                             (self.store._directory("m")/self.rev/name).read_bytes())
