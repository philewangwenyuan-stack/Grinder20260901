import threading
from pathlib import Path
import os
import time
from types import SimpleNamespace
from unittest.mock import Mock

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")
from sl_link.message_gen import sl_link_pb2 as pb
from grinder_scheduler.map_expansion import Expansion, permit, cancel
from grinder_scheduler.map_activation import busy, exclusive
from grinder_scheduler.map_publications import MapPublicationStore, _atomic_json
from functools import partial
from expansion_reference import candidate
from grinder_scheduler.expansion_candidate import build as build_candidate
from grinder_scheduler.map_restore import recover
import test_expansion_validation as fixtures

build = partial(build_candidate, worker=candidate.build)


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
            _motion=SimpleNamespace(latched=False), _disc_evidence=SimpleNamespace(stopped=lambda now:True), last_chassis_status=SimpleNamespace(disc_enabled=False,disc_speed_feedback=0),
            _expansion_wheels=SimpleNamespace(fresh=lambda now:True,stopped=lambda now:True),
            _chassis_connection_for_report=lambda:True, _map_state_dir=lambda mid:self.root,
            _find_recorded_map_by_id=lambda mid:dict(bundle_dir=str(self.base), name="M",map_revision=self.rev),
            _drawings=lambda:SimpleNamespace(inspect_layer=lambda mid:{}),
            _edit_drafts=lambda:SimpleNamespace(data={}), _stop_expansion_drive=Mock(),
            _localization_motion_status=lambda:(True, "", dict(map_id="m", map_revision=self.rev, quality_valid=True)),
            task_config=SimpleNamespace(task_id="old"))
        _atomic_json(self.root/"map_overlay_state.json", self.layers)
        self.manager = self.node._expansion = Expansion(self.node, True)
        self.manager.launch = self.launch
        self.req = pb.MapExpansionRequest(map_session=12, map_id="m", base_revision=self.rev,
                                          publication_id=self.pid, action="start", request_id="first")

    def test_cleanup_protects_sources_receipts_and_unrelated_files(self):
        from grinder_scheduler.expansion_cleanup import collect
        manager = self.manager
        folder = self.store._directory("m")
        source, test, job, orphan, unknown, survey = [str(i)*32 for i in range(1,7)]
        for name in (source, test, orphan, survey):
            (folder/name).mkdir()
            _atomic_json(folder/name/"session.json", dict(schema=1,map_id="m",publication=self.pid))
        (folder/survey/"survey.json").touch()
        (folder/unknown).mkdir()
        (folder/job).mkdir()
        _atomic_json(folder/job/"input.json", dict(map="m",parent=self.pid,segments=[source]))
        draft = dict(map="m", state="stored", parts=[source], tests={source:test}, job=job)
        _atomic_json(folder/"expansion.json",draft)
        self.assertEqual(collect(manager),0)
        later = time.time()+90000
        (folder/"restore.json").touch()
        self.assertEqual(collect(manager,later),0)
        (folder/"restore.json").unlink()
        self.assertEqual(collect(manager,later),1)
        self.assertFalse((folder/orphan).exists())
        for name in (source,test,job,unknown,survey,self.rev):
            self.assertTrue((folder/name).exists())
        _atomic_json(folder/"expansion.json",dict(draft,state="discarded"))
        self.assertEqual(collect(manager,later),3)
        self.assertTrue((folder/unknown).exists() and (folder/survey).exists())
        self.store.resolve("m",self.pid)

    def test_broken_candidate_releases_gate_and_preserves_segments(self):
        manager = self.manager
        manager.select("m")
        job = manager.path.parent/"broken"
        job.mkdir(parents=True)
        (job/"result.json").write_text("{}")
        manager.data = dict(state="verifying", job=job.name, version=1, parts=["sealed"],
                            current=0, candidate="stale", result={}, map="m")
        manager.occupied = True
        self.launch()
        manager.worker.poll.return_value = 0
        manager.deadline = time.monotonic()+6
        manager.tick()
        manager.tick()
        self.assertEqual("interrupted", manager.data["state"])
        self.assertEqual(["sealed"], manager.data["parts"])
        self.assertFalse(manager.data["candidate"])
        self.assertFalse(manager.occupied)
        self.assertIsNone(manager.worker)
        self.node._stop_expansion_drive.assert_called()

    def test_cancelled_candidate_skips_hash_and_cannot_reenter_review(self):
        from unittest.mock import patch
        for reason in ("cancel", "timeout", "emergency", "worker_error"):
            with self.subTest(reason=reason):
                manager = self.manager
                manager.select("m")
                manager.data = dict(state="verifying", job="obsolete", version=1, parts=["sealed"],
                                    current=0, candidate="", result={}, map="m")
                manager.occupied = True
                self.launch()
                manager.worker.poll.return_value = 1 if reason == "worker_error" else 0
                manager.deadline = time.monotonic()+(-1 if reason == "timeout" else 6)
                manager.interrupted = reason == "cancel"
                self.node._motion.latched = reason == "emergency"
                with patch.object(manager, "_read_candidate") as read:
                    manager.tick()
                    read.assert_not_called()
                self.assertFalse(manager.occupied)
                self.assertEqual("interrupted", manager.data["state"])
                self.assertEqual(["sealed"], manager.data["parts"])

    def test_cancel_during_hash_discards_finished_candidate(self):
        from unittest.mock import patch
        manager = self.manager
        manager.select("m")
        manager.data = dict(state="verifying", job="old", version=1, parts=["sealed"],
                            current=0, candidate="", result={}, map="m", base=self.rev, parent=self.pid)
        manager.occupied = True
        self.launch()
        manager.worker.poll.return_value = 0
        manager.deadline = time.monotonic()+6

        def finish(job):
            cancel(self.node)
            return dict(map="m", base=self.rev, parent=self.pid), "obsolete"

        with patch.object(manager, "_read_candidate", side_effect=finish):
            manager.tick()
        self.assertFalse(manager.occupied)
        self.assertFalse(manager.data["candidate"])
        self.assertEqual("interrupted", manager.data["state"])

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

    def test_nonzero_grid_yaw_blocks_before_recording(self):
        (self.base/"map.yaml").write_text("resolution: 0.05\norigin: [0,0,0.4]\n")
        self.assertTrue(self.send(self.req, "query", "rotated").blocked_reason)
        self.send(self.req, "start", "bad-grid", False)
        self.assertFalse(self.manager.occupied)

    def test_recheck_not_merged_with_mapping_segments(self):
        active = self.prepare()
        fixtures.Validation.record(self)
        self.send(active.binding, "pause", "pause")
        self.manager.tick()
        self.manager.worker.poll.return_value = 0
        self.manager.tick()
        paused = self.send(active.binding, "query", "q")
        self.assertEqual(paused.parts[0].segment_id, active.binding.segment_id)
        self.assertEqual(paused.parts[0].validation, "missing")
        paused.binding.recheck_segment_id = "absent"
        self.send(paused.binding, "recheck_part", "bad", False)
        paused.binding.recheck_segment_id = active.binding.segment_id
        starting = self.send(paused.binding, "recheck_part", "r")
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

    def test_old_command_cannot_reattach_or_extend_a_different_lease(self):
        active = self.prepare()
        replay = self.manager.handle(self.req, pb)
        self.assertEqual(pb.RESULT_FAILED, replay.result)
        self.assertEqual("recording", self.manager.data["state"])
        for field in ("base_revision", "publication_id", "draft_id", "segment_id"):
            wrong = pb.MapExpansionRequest()
            wrong.CopyFrom(active.binding)
            setattr(wrong, field, "old")
            before = self.manager.deadline
            self.send(wrong, "query", "query-old")
            self.assertEqual(before, self.manager.deadline)

    def test_verification_failure_is_actionable_without_leaking_paths(self):
        from grinder_scheduler.map_expansion import candidate_failure
        path = self.root/"failure.json"
        _atomic_json(path, {"reason": "insufficient_storage"})
        self.assertIn("存储空间不足", candidate_failure(self.root))
        _atomic_json(path, {"reason": "/private/path"})
        self.assertNotIn("/private/path", candidate_failure(self.root))
        path.write_bytes(b"{")
        self.assertIn("校验失败", candidate_failure(self.root))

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

    def test_automatic_acceptance_and_hot_switch(self):
        import json
        import threading
        import numpy as np
        from grinder_scheduler.map_trial import hot_install
        from expansion_reference.expansion_record import append, checkpoint
        manager, node = self.manager, self.node
        manager.automatic = manager.hot = True
        active = self.prepare()
        fixtures.Validation.record(self)
        self.send(active.binding,"pause","pause")
        manager.tick()
        manager.worker.poll.return_value = 0
        manager.tick()
        paused = self.send(active.binding,"query","q")
        test = self.send(paused.binding,"recheck","verify")
        root = manager.path.parent/test.binding.segment_id
        root.mkdir()
        session = dict(self.session,frames=[])
        for i, x in enumerate([0,.15,.3,.5,.7,.5,.3,.15,0]):
            pts = np.vstack((self.points[::-1],self.novel[::-1])) - [x,0,0]
            append(root,session,(20+i)*200000000,fixtures.meta(x+.015,i+1),pts.astype("f4"))
        checkpoint(root,session)
        _atomic_json(root/"progress.json", dict(frames=9))
        manager.tick()
        test = self.send(test.binding,"query","q")
        self.send(test.binding,"pause","pause2")
        manager.tick()
        manager.worker.poll.return_value = 0
        manager.tick()
        paused = self.send(test.binding,"query","q")
        verifying = self.send(paused.binding,"freeze","freeze")
        build(manager.path.parent/manager.data["job"])
        manager.worker.poll.return_value = 0
        manager.tick()
        checked = self.send(verifying.binding,"query","q")
        self.assertTrue(checked.publishable, checked.message)
        self.assertTrue(manager.data["result"]["automatic"])
        self.assertFalse(manager.data["result"]["controls_verified"])
        self.send(checked.binding,"publish","publish")
        self.assertTrue(node._hot_pending)
        maps = self.root/"maps"
        maps.mkdir()
        self.base.rename(maps/"m")
        _atomic_json(self.root/"map_registry.json", dict(map_registry={"m":{}}))
        node._super_lio_map_root = maps
        node._manual_drive_lock = threading.Lock()
        node._localization_status_lock = threading.Lock()
        node._map_switching = False
        node._is_live_map_id = node._is_editing_draft = lambda mid: False
        node._current_map_id = lambda:"m"
        node._stop_expansion_drive = node._prepare_for_map_mode_switch = Mock()
        node._ensure_super_lio_proxies = Mock()
        node._super_lio_stop_proxy = Mock(return_value=SimpleNamespace(success=True))
        node._load_map_registry_state = Mock()
        node._find_recorded_map_by_id = lambda mid: json.loads((self.root/"map_registry.json").read_bytes())["map_registry"][mid]
        node._build_offline_map_service_for_map = Mock()
        node._set_active_map_id = Mock()
        node._clear_navigation_costmaps = Mock(return_value=True)
        node._super_lio_start_localization_proxy = Mock(return_value=SimpleNamespace(success=True))
        node._super_lio_status_proxy = Mock(side_effect=[
            SimpleNamespace(state="IDLE",active_map_id=""),
            SimpleNamespace(state="LOCALIZING",active_map_id="m",active_map_revision=manager.data["result"]["asset"])])
        node.ros_data_bridge = Mock()
        node.ros_data_bridge.get_pose.return_value = dict(odom_available=True,odom_received_monotonic=time.monotonic(),
            x=1,y=2,heading_deg=0,linear_speed_mps=0,angular_speed_radps=0)
        node._localization_motion_status=lambda:(True,"",dict(map_id="m",map_revision=self.rev,quality_valid=True))
        node._seed_expansion_pose = Mock()
        node._expansion_wheels.observation = (1,1,1,5)
        node._expansion_wheels.stopped=lambda now:False
        hot_install(node,manager)
        node._super_lio_stop_proxy.assert_not_called()
        node._expansion_wheels.stopped=lambda now:True
        hot_install(node,manager)
        node._seed_expansion_pose.assert_called_once()
        self.assertIsNotNone(node._map_trial)
        self.assertFalse(permit(node,""))
        self.assertEqual("discarded",manager.data["state"])
        self.assertEqual(2,self.store._index("m")["head"]["publishSeq"])

    def test_corrupt_preview_can_retry_without_recollecting(self):
        active = self.prepare()
        fixtures.Validation.record(self)
        sealing = self.send(active.binding, "pause", "pause")
        self.manager.tick()
        self.manager.worker.poll.return_value = 0
        self.manager.tick()
        paused = self.send(sealing.binding, "query", "q")
        verifying = self.send(paused.binding, "freeze", "freeze")
        broken = self.manager.path.parent/self.manager.data["job"]
        build(broken)
        (broken/"compare.png").write_bytes(b"broken")
        self.manager.worker.poll.return_value = 0
        self.manager.tick()
        status = self.send(verifying.binding, "query", "q")
        self.assertEqual("interrupted", status.state)
        self.assertEqual(1, status.segments)
        self.assertFalse(status.publishable)
        self.assertFalse(busy(self.node))
        retry = self.send(status.binding, "freeze", "retry")
        next_job = self.manager.path.parent/self.manager.data["job"]
        self.assertNotEqual(broken, next_job)
        build(next_job)
        self.manager.worker.poll.return_value = 0
        self.manager.tick()
        review = self.send(retry.binding, "query", "q")
        self.assertEqual("review", review.state)
        self.assertTrue(review.preview_png)
        self.assertFalse((self.manager.path.parent/"restore.json").exists())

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
        from expansion_reference.expansion_record import append, checkpoint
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
        import json
        archive = self.store._directory("m")/(head["publicationId"]+".audit.json")
        proof = json.loads(archive.read_bytes())
        self.assertEqual(proof["base"], self.rev)
        self.assertTrue(proof["fixedFrame"] and proof["evidence"]["checks"])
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
        reference = root/"m"/"trial-reference.json"
        incoming = json.loads(reference.read_bytes())
        self.assertEqual(incoming["operation"], trial.state["operation"])
        self.assertEqual(incoming["base"], self.rev)
        self.assertEqual(incoming["asset"], head["assetRevision"])
        self.assertEqual(Path(incoming["path"]), self.store._directory("m")/self.rev)
        self.assertEqual("rollback", trial.observe(trial.started+121, trial.started, {}))
        resume_interrupted(self.node)
        resume_interrupted(self.node)
        self.assertFalse(reference.exists())
        rolled = self.store._index("m")["head"]
        self.assertEqual(3, rolled["publishSeq"])
        self.assertEqual(self.pid, rolled["restoredFrom"])
        self.assertEqual(self.rev, rolled["assetRevision"])
        self.assertEqual(self.layers, self.store.resolve("m",rolled["publicationId"])[2])
        for name in ("map.yaml","map.pgm","loc_map.pcd","plan_map.pcd"):
            self.assertEqual((root/"m"/name).read_bytes(),
                             (self.store._directory("m")/self.rev/name).read_bytes())
