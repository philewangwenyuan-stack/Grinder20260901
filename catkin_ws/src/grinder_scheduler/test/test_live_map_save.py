#!/usr/bin/env python3

import json
import os
import sys
import tempfile
import threading
import types
import unittest
from types import SimpleNamespace
from unittest import mock


os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")


REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../.."))
PYTHON_SDK = os.path.join(REPO_ROOT, "third_party", "sl_linka", "sdk", "python")
if PYTHON_SDK not in sys.path:
    sys.path.insert(0, PYTHON_SDK)


_original_modules = {}


def _stub_module(name, **symbols):
    _original_modules.setdefault(name, sys.modules.get(name))
    module = types.ModuleType(name)
    for symbol_name, value in symbols.items():
        setattr(module, symbol_name, value)
    sys.modules[name] = module


class _Dummy:
    pass


# Generated ROS modules are unavailable before Catkin runs on edit-only hosts.
_stub_module("rospy", logwarn=lambda *_args, **_kwargs: None,
             loginfo=lambda *_args, **_kwargs: None)
_stub_module("diagnostic_msgs")
_stub_module(
    "diagnostic_msgs.msg",
    DiagnosticArray=_Dummy,
    DiagnosticStatus=_Dummy,
    KeyValue=_Dummy,
)
_stub_module("actionlib_msgs")
_stub_module("actionlib_msgs.msg", GoalID=_Dummy)
_stub_module("sensor_msgs")
_stub_module("sensor_msgs.msg", JointState=_Dummy)
_stub_module("geometry_msgs")
_stub_module(
    "geometry_msgs.msg",
    PointStamped=_Dummy,
    Pose=_Dummy,
    PoseStamped=_Dummy,
    PoseWithCovarianceStamped=_Dummy,
    Twist=_Dummy,
)
_stub_module("nav_msgs")
_stub_module("nav_msgs.msg", OccupancyGrid=_Dummy, Odometry=_Dummy, Path=_Dummy)
_stub_module("nav_msgs.srv", LoadMap=_Dummy)
_stub_module("std_msgs")
_stub_module("std_msgs.msg", Bool=_Dummy, Int16=_Dummy, UInt16=_Dummy, String=_Dummy)
_stub_module("std_srvs")
_stub_module("std_srvs.srv", Empty=_Dummy, Trigger=_Dummy, TriggerResponse=_Dummy)
_stub_module(
    "grinder_chassis_driver.msg",
    ChassisStatus=_Dummy,
    WheelSpeedCommand=_Dummy,
    WheelSpeedState=_Dummy,
)
_stub_module("grinder_chassis_driver.srv", EnableChassis=_Dummy)
_stub_module(
    "grinder_scheduler.msg",
    MapPreviewMetadata=_Dummy,
    SchedulerStatus=_Dummy,
)
_stub_module(
    "grinder_scheduler.srv",
    GetSuperLioStatus=_Dummy,
    SaveSuperLioMap=_Dummy,
    StartSuperLioLocalization=_Dummy,
    SetSuperLioInitialPose=_Dummy,
)
_stub_module("grinder_scheduler.ros_data_bridge", RosDataBridge=_Dummy)
_stub_module("grinder_scheduler.local_rtsp_server", LocalRtspStreamServer=_Dummy)
_stub_module("grinder_scheduler.media_streamer", FFmpegMediaStreamer=_Dummy)
_stub_module("grinder_scheduler.planner_adapter", PlannerAdapter=_Dummy)
_stub_module(
    "grinder_scheduler.platform_integration",
    MqttDeviceReporter=_Dummy,
    PlatformFileSync=_Dummy,
)
_stub_module("grinder_scheduler.sl_linka_adapter", SlLinkAServer=_Dummy)

from sl_link.message_gen import sl_link_pb2 as pb  # noqa: E402
from grinder_scheduler import scheduler_node as scheduler_module  # noqa: E402


SchedulerNode = scheduler_module.SchedulerNode

# Scope generated-message stand-ins to this import. In particular, subsequent
# grid/transport tests must see the real map service and ROS messages.
for _name, _original in _original_modules.items():
    if _original is None:
        sys.modules.pop(_name, None)
    else:
        sys.modules[_name] = _original


def _node(map_root=""):
    node = SchedulerNode.__new__(SchedulerNode)
    node._live_map_id = "LIVE_MAP"
    node._active_map_id = "LIVE_MAP"
    node._map_registry = {}
    node._super_lio_map_root = map_root
    node._map_mode_delete_lock = threading.Lock()
    return node


class MapActivationTest(unittest.TestCase):
    def setUp(self):
        import time
        from grinder_scheduler.map_asset_revision import ASSET_FILES, compute_map_asset_revision
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        node = self.node = _node(tmp.name)
        node.sl_link_server = SimpleNamespace(pb=pb)
        for filename in ASSET_FILES:
            with open(os.path.join(tmp.name, filename), "wb") as handle:
                handle.write(b"POINTS 1\nDATA ascii\n0 0 0\n" if filename.endswith(".pcd")
                             else b"image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n" if filename.endswith(".yaml") else b"grid")
        self.rev = compute_map_asset_revision(tmp.name)
        node._map_registry["m"] = {"map_id": "m", "map_revision": self.rev, "bundle_dir": tmp.name}
        node._map_session = 1
        node._localization_status_lock = threading.Lock()
        node._manual_drive_lock = threading.Lock()
        node.task_config = SimpleNamespace(map_id="LIVE_MAP", task_id="old")
        node._localization_heartbeat_timeout_sec = 1
        node._localization_status_at = time.monotonic()
        node._localization_status = {}
        node._ensure_super_lio_proxies = mock.Mock()
        node._prepare_for_map_mode_switch = mock.Mock()
        node._clear_navigation_costmaps = mock.Mock(return_value=True)
        node._save_local_state = mock.Mock()
        status = self.status = SimpleNamespace(state="IDLE", active_map_id="", active_map_revision="", residual_nodes=[])
        node._super_lio_status_proxy = lambda: status

        def start(map_id):
            status.state, status.active_map_id, status.active_map_revision = "LOCALIZING", map_id, self.rev
            return SimpleNamespace(success=True)

        def select(map_id, **kwargs):
            node._active_map_id = node.task_config.map_id = map_id

        node._set_active_map_id = mock.Mock(side_effect=select)
        node._super_lio_start_localization_proxy = mock.Mock(side_effect=start)
        node._super_lio_set_initial_pose_proxy = mock.Mock()

    def activate(self, operation="one", session=1, revision=None):
        request = pb.MapModeRequest(mode=pb.MAP_MODE_LOCALIZATION, enabled=True, target_map_id="m",
            expected_map_revision=revision or self.rev, activation_id=operation, expected_map_session=session)
        return pb.MapModeResponse.FromString(self.node.handle_map_mode_request(request.SerializeToString())[0])

    def ready(self):
        import time
        self.status.state = "READY"
        self.node._localization_status_at = time.monotonic()
        self.node._localization_status = dict(ready=True, state="READY", map_id="m", map_revision=self.rev)

    def test_retired_radar_queries_are_read_only_and_unavailable(self):
        node = self.node
        raw, msg, comp = node.handle_radar_system_status_request(pb.RadarSystemStatusRequest().SerializeToString())
        self.assertEqual((msg,comp), (pb.MSG_ID_RADAR_SYSTEM_STATUS_RESPONSE,pb.COMP_SYSTEM))
        status = pb.RadarSystemStatusResponse.FromString(raw)
        self.assertEqual((status.result,status.available,status.status,status.timestamp_ns),
                         (pb.RESULT_FAILED,False,"",0))
        sync = pb.RadarMapSyncResponse.FromString(
            node.handle_radar_map_sync_request(pb.RadarMapSyncRequest().SerializeToString())[0])
        self.assertEqual((sync.result,sync.sent), (pb.RESULT_FAILED,False))
        node._super_lio_start_localization_proxy.assert_not_called()
        node._save_local_state.assert_not_called()

    def test_legacy_sync_retains_numbers_and_uses_super_lio_activation(self):
        node = self.node
        def sync(operation):
            request = pb.MapSyncRequest(operation=operation, map_id="m")
            raw, msg, comp = node.handle_map_sync_request(request.SerializeToString())
            self.assertEqual((msg,comp), (pb.MSG_ID_MAP_SYNC_RESPONSE,pb.COMP_SCHEDULER))
            reply = pb.MapSyncResponse.FromString(raw)
            self.assertEqual(operation,reply.operation)
            return reply
        self.assertEqual(pb.RESULT_FAILED,sync(1).result)
        node._super_lio_start_localization_proxy.assert_not_called()
        node._save_local_state.assert_not_called()
        reply = sync(2)
        self.assertEqual((pb.RESULT_SUCCESS,"m",self.rev),(reply.result,reply.map_id,reply.map_revision))
        self.ready()
        self.assertEqual("map_already_active_import_skipped",sync(2).message)
        node._super_lio_start_localization_proxy.assert_called_once_with(map_id="m")

    def test_validation_telemetry_is_scoped_and_does_not_grant_ready(self):
        node = self.node
        snapshot = dict(map_id="m", map_revision=self.rev)
        node._expansion_status_callback(SimpleNamespace(data=json.dumps(dict(
            snapshot, state="recording", frames=8, reason=""))))
        report = pb.DeviceStatusReport()
        node._report_expansion(report, dict(snapshot, map_id="other"), True)
        self.assertFalse(report.expansion_state)
        node._report_expansion(report, snapshot, False)
        self.assertEqual("failed", report.expansion_state)
        self.assertFalse(report.localization_ready)
        node._report_expansion(report, snapshot, True)
        self.assertEqual(8, report.expansion_keyframes)
        self.assertEqual("offline_only", report.expansion_candidate)
        node._expansion_sample = (-10., node._expansion_sample[1])
        expired = pb.DeviceStatusReport()
        node._report_expansion(expired, snapshot, True)
        self.assertFalse(expired.expansion_state)

    def test_reuse_converging_ready_and_legacy_import(self):
        node = self.node
        self.assertEqual(pb.RESULT_SUCCESS, self.activate().result)
        self.assertEqual(pb.RESULT_SUCCESS, self.activate().result)
        self.ready()
        for operation in ("second", "third"):
            self.assertTrue(node._localization_motion_status()[0])
            self.assertEqual(pb.RESULT_SUCCESS, self.activate(operation, node._map_session).result)
        legacy = pb.MapImportToRadarRequest(map_id="m")
        response = pb.MapImportToRadarResponse.FromString(
            node.handle_map_import_to_radar_request(legacy.SerializeToString())[0])
        self.assertFalse(response.imported)
        self.assertEqual(pb.RESULT_SUCCESS, response.result)
        node._super_lio_start_localization_proxy.assert_called_once()
        node._prepare_for_map_mode_switch.assert_called_once()
        node._set_active_map_id.assert_called_once()
        node._clear_navigation_costmaps.assert_called_once()
        node._super_lio_set_initial_pose_proxy.assert_not_called()
        node._save_local_state.assert_not_called()

    def test_delayed_configuration_plan_and_start_cannot_rearm(self):
        node = self.node
        node._exec_active = False
        node.state = scheduler_module.SchedulerState.IDLE
        self.assertEqual(pb.RESULT_SUCCESS, self.activate().result)
        self.ready()
        config = pb.TaskConfig(task_id="old", map_id="m", expected_map_revision=self.rev, expected_map_session=1)
        reply = pb.TaskConfigResponse.FromString(node.handle_task_config(config.SerializeToString())[0])
        self.assertEqual(pb.RESULT_FAILED, reply.result)
        plan = pb.PathPlanRequest(task_id="old", map_id="m")
        reply = pb.PathPlanResponse.FromString(node.handle_path_plan_request(plan.SerializeToString())[0])
        self.assertEqual(pb.RESULT_INVALID_PARAM, reply.result)
        node.task_config.task_id = "old"
        node._start_execution = mock.Mock(side_effect=AssertionError("late START"))
        command = pb.TaskCommand(task_id="old", command=pb.TASK_CMD_START)
        reply = pb.TaskCommandResponse.FromString(node.handle_task_command(command.SerializeToString())[0])
        self.assertEqual(pb.RESULT_INVALID_PARAM, reply.result)
        node._start_execution.assert_not_called()

    def test_disable_activation_keeps_old_import_available(self):
        self.node._map_activation_enabled = False
        self.assertEqual(pb.RESULT_FAILED, self.activate().result)
        self.node._prepare_for_map_mode_switch.assert_not_called()
        legacy = pb.MapImportToRadarRequest(map_id="m")
        reply = pb.MapImportToRadarResponse.FromString(
            self.node.handle_map_import_to_radar_request(legacy.SerializeToString())[0])
        self.assertEqual(pb.RESULT_SUCCESS, reply.result, reply.message)

    def test_busy_and_stale_requests_do_not_mutate(self):
        node = self.node
        for state in ("RUNNING", "PAUSED", "PLANNING"):
            node.state = SimpleNamespace(value=state)
            self.assertEqual(pb.RESULT_BUSY, self.activate().result)
            for method, message, response in (
                    (node.handle_map_import_to_radar_request, pb.MapImportToRadarRequest, pb.MapImportToRadarResponse),
                    (node.handle_map_sync_request, pb.MapSyncRequest, pb.MapSyncResponse),
                    (node.handle_map_delete_request, pb.MapDeleteRequest, pb.MapDeleteResponse),
                    (node.handle_map_save_request, pb.MapSaveRequest, pb.MapSaveResponse),
                    (node.handle_map_edit_command, pb.MapEditCommand, pb.MapEditResponse),
                    (node.handle_map_alignment_request, pb.MapAlignmentRequest, pb.MapAlignmentResponse),
                    (node.handle_live_map_cache_clear_request, pb.LiveMapCacheClearRequest, pb.LiveMapCacheClearResponse),
                    (node.handle_radar_relocalization_request, pb.RadarRelocalizationRequest, pb.RadarRelocalizationResponse)):
                self.assertEqual(pb.RESULT_BUSY, response.FromString(method(message().SerializeToString())[0]).result)
            resume = pb.MapDraftRequest(operation=pb.MAP_DRAFT_RESUME, request_id="resume")
            self.assertEqual(pb.RESULT_BUSY, pb.MapDraftResponse.FromString(
                node.handle_map_draft_request(resume.SerializeToString())[0]).result)
        node.state = None
        with node._map_mode_delete_lock:
            self.assertEqual(pb.RESULT_BUSY, self.activate().result)
        node._manual_command_active = True
        self.assertEqual(pb.RESULT_BUSY, self.activate().result)
        node._manual_command_active = False
        self.assertEqual(pb.RESULT_FAILED, self.activate(session=999).result)
        self.assertEqual(pb.RESULT_FAILED, self.activate(revision="other").result)
        os.unlink(os.path.join(node._super_lio_map_root, "map.pgm"))
        self.assertEqual(pb.RESULT_FAILED, self.activate().result)
        node._prepare_for_map_mode_switch.assert_not_called()
        node._super_lio_start_localization_proxy.assert_not_called()

    def test_editor_preview_does_not_replace_live_path_or_task(self):
        node = self.node
        node.state = None
        node._exec_active = False
        node._active_map_id = "m"
        node.current_path = original = object()
        node._task_bindings = {"m::old": {"task_id": "old"}}
        node._build_offline_map_service_for_map = mock.Mock(return_value=object())
        node._set_active_map_id = mock.Mock(side_effect=AssertionError("unexpected activation"))

        def plan(trial, payload, **kwargs):
            self.assertTrue(trial._editor_trial)
            self.assertIsNone(trial.current_path)
            self.assertFalse(kwargs["task_scoped"])
            trial._task_bindings["trial"] = {}
            trial.current_path = object()
            return b"preview"

        with mock.patch.object(SchedulerNode, "_handle_path_plan_request_impl_core", plan):
            self.assertEqual(b"preview", node.handle_path_plan_request(pb.PathPlanRequest(map_id="m").SerializeToString()))
            cross = node.handle_path_plan_request(pb.PathPlanRequest(map_id="other").SerializeToString())
            self.assertEqual(pb.RESULT_INVALID_PARAM, pb.PathPlanResponse.FromString(cross[0]).result)
        self.assertIs(node.current_path, original)
        self.assertEqual("old", node.task_config.task_id)
        self.assertEqual(["m::old"], list(node._task_bindings))

    def test_reading_other_cad_does_not_mark_it_stale_or_switch(self):
        from grinder_scheduler.drawing_obstacles import DrawingStore
        node = self.node
        node.state = SimpleNamespace(value="RUNNING")
        store = DrawingStore(None)
        node._drawings = lambda: store
        node._drawing_binding = lambda target: {"map_revision": "other", "width": 10, "height": 10}
        info = {"version": 3, "status": 1, "binding": {"map_revision": self.rev}}
        store._get = lambda target: {"info": info}
        store._write = mock.Mock(side_effect=AssertionError("read wrote layer"))
        self.assertEqual((2, 3), store.summary("m", "other"))
        request = pb.DrawingDraftRequest(request_id="read", operation=pb.DRAWING_CAPABILITIES, map_id="m")
        reply = pb.DrawingDraftResponse.FromString(node.handle_drawing_draft_request(request.SerializeToString())[0])
        self.assertEqual(pb.RESULT_SUCCESS, reply.result, reply.message)
        self.assertEqual(2, reply.layer.status)
        self.assertEqual(1, info["status"])
        node._set_active_map_id.assert_not_called()
        store._write.assert_not_called()

    def test_failed_refresh_and_expired_heartbeat_block_start(self):
        node = self.node
        node._clear_navigation_costmaps.side_effect = [False, True]
        self.assertEqual(pb.RESULT_FAILED, self.activate().result)
        self.ready()
        self.assertFalse(node._localization_motion_status()[0])
        self.assertEqual(pb.RESULT_SUCCESS, self.activate().result)
        node._super_lio_start_localization_proxy.assert_called_once()
        self.assertTrue(node._localization_motion_status()[0])
        node._localization_status_at -= 10
        self.assertFalse(node._localization_motion_status()[0])
        self.ready()
        node._localization_status["map_revision"] = "other"
        self.assertFalse(node._localization_motion_status()[0])


class LiveMapSaveTest(unittest.TestCase):
    def test_scheduler_export_uses_detached_allowlist(self):
        with tempfile.TemporaryDirectory() as root:
            node = _node(root)
            node.platform_file_sync = mock.Mock(enabled=False)
            node._map_registry["m"] = {"map_id": "m", "bundle_dir": root, "path": root,
                                       "thumb_b64": "preview", "map_revision": "original"}
            node._task_bindings = {"m::task": {"map_id": "m", "task_id": "task",
                                                "task_result": {"image_b64": "private"}}}
            local = os.path.join(root, "map_info.json")
            with open(local, "wb") as handle:
                handle.write(b'{"assetRevision":"original"}')
            self.assertFalse(node._queue_saved_map_upload("m", "floor"))
            node.platform_file_sync.enqueue_map.assert_not_called()
            node.platform_file_sync.enabled = True
            self.assertTrue(node._queue_saved_map_upload("m", "floor"))
            export = node.platform_file_sync.enqueue_map.call_args.kwargs["export_manifest"]
            self.assertEqual({"map_id": "m", "map_revision": "original"}, export["map"])
            self.assertEqual({"map_id": "m", "task_id": "task"}, export["taskBindings"]["m::task"])
            with open(local, "rb") as handle:
                self.assertEqual(b'{"assetRevision":"original"}', handle.read())

    def test_catalog_retry_bound_to_project_device_and_head(self):
        with tempfile.TemporaryDirectory() as root:
            node = _node(root)
            node.sl_link_server = SimpleNamespace(pb=pb)
            node._map_catalog_include_thumbnails = False
            node._map_catalog_max_items = 200
            node._map_catalog_max_thumbnail_b64_total = 0
            store = scheduler_module.MapPublicationStore(root, "project", "dev", True)
            store.retry = mock.Mock()
            node._map_publications = store
            node._drawing_catalog_status = lambda response: None
            node._iter_recorded_maps = lambda **kwargs: []
            req = pb.MapCatalogRequest(map_contract_version=1, retry_map_id="m",
                retry_publication_id="pid", expected_device="dev", expected_project="project", expected_head="pid")
            def call():
                data, _, _ = node.handle_map_catalog_request(req.SerializeToString(), paged=True)
                return pb.MapCatalogResponse.FromString(data)
            for field in ("expected_project", "expected_device", "expected_head"):
                saved = getattr(req, field)
                setattr(req, field, "other")
                self.assertEqual(pb.RESULT_FAILED, call().result)
                store.retry.assert_not_called()
                setattr(req, field, saved)
            self.assertEqual(pb.RESULT_SUCCESS, call().result)
            store.retry.assert_called_once_with("m", "pid")
            req.expected_project = req.expected_device = req.expected_head = ""
            self.assertEqual(pb.RESULT_SUCCESS, call().result)
            self.assertEqual(2, store.retry.call_count)

    def test_catalog_roundtrip_preserves_legacy_registry(self):
        with tempfile.TemporaryDirectory() as root:
            node = _node(root)
            node.sl_link_server = SimpleNamespace(pb=pb)
            node._map_catalog_include_thumbnails = False
            node._map_catalog_max_items = 200
            node._map_catalog_max_thumbnail_b64_total = 0
            node._map_publications = scheduler_module.MapPublicationStore(root, "", "dev")
            node._drawing_catalog_status = lambda response: None
            node._save_map_registry_state = mock.Mock()
            record = {"map_id": "m", "name": "floor", "bundle_dir": root}
            node._map_registry["m"] = dict(record)
            for name in ("map.yaml", "map.pgm", "loc_map.pcd", "plan_map.pcd"):
                with open(os.path.join(root, name), "wb") as handle:
                    handle.write(b"test")
            for version in (0, 1):
                request = pb.MapCatalogRequest(map_contract_version=version)
                data, _, _ = node.handle_map_catalog_request(request.SerializeToString())
                response = pb.MapCatalogResponse.FromString(data)
                self.assertEqual(pb.RESULT_SUCCESS, response.result, response.message)
                self.assertEqual(version, response.map_contract_version)
                self.assertEqual(version, response.items[0].asset_state)
                self.assertEqual(64, len(response.items[0].map_revision))
                self.assertEqual(record, node._map_registry["m"])
            node._save_map_registry_state.assert_not_called()
            node._map_publications.device = "D" * 65000
            data, _, _ = node.handle_map_catalog_request(request.SerializeToString())
            response = pb.MapCatalogResponse.FromString(data)
            self.assertEqual(0, response.map_contract_version)
            self.assertEqual("m", response.items[0].map_id)
            node._map_registry["m"]["name"] = "n" * 65000
            data, _, _ = node.handle_map_catalog_request(request.SerializeToString())
            self.assertLessEqual(len(data), 65000)
            response = pb.MapCatalogResponse.FromString(data)
            self.assertEqual(pb.RESULT_FAILED, response.result)
            self.assertFalse(response.items)

    def test_map_delete_commits_local_delete_before_remote_queue(self):
        with tempfile.TemporaryDirectory() as map_root:
            bundle_dir = os.path.join(map_root, "saved-map")
            os.makedirs(bundle_dir)
            with open(os.path.join(bundle_dir, "loc_map.pcd"), "w", encoding="utf-8") as handle:
                handle.write("map")

            node = _node(map_root)
            node._map_registry["saved-map"] = {
                "map_id": "saved-map",
                "name": "测试地图",
                "bundle_dir": bundle_dir,
            }
            node._map_delete_require_remote_success = False
            node._active_map_id = "LIVE_MAP"
            node._task_bindings = {}
            node._task_obstacle_regions = {}
            node._task_obstacle_regions_lock = mock.Mock()
            node._last_task_result = {}
            node._current_map_id = mock.Mock(return_value="LIVE_MAP")
            node._prepare_for_map_mode_switch = mock.Mock()
            node._ensure_super_lio_proxies = mock.Mock()
            node._unregister_saved_map = mock.Mock()
            node._remove_map_overlay_states_for_aliases = mock.Mock()
            node._remove_planned_path_debug_for_map = mock.Mock()
            node._remove_task_bindings_for_map_aliases = mock.Mock()
            node._save_local_state = mock.Mock()
            node.platform_file_sync = SimpleNamespace(
                enqueue_map_delete=mock.Mock(return_value=(True, "queued"))
            )
            node.sl_link_server = SimpleNamespace(pb=pb)

            request = pb.MapDeleteRequest(map_id="saved-map")
            payload, message_id, component_id = node.handle_map_delete_request(
                request.SerializeToString()
            )
            response = pb.MapDeleteResponse.FromString(payload)

            self.assertEqual(message_id, pb.MSG_ID_MAP_DELETE_RESPONSE)
            self.assertEqual(component_id, pb.COMP_SCHEDULER)
            self.assertEqual(response.result, pb.RESULT_SUCCESS)
            self.assertTrue(response.deleted)
            self.assertTrue(response.local_deleted)
            self.assertFalse(response.remote_deleted)
            self.assertTrue(response.remote_delete_pending)
            self.assertFalse(os.path.exists(bundle_dir))
            node.platform_file_sync.enqueue_map_delete.assert_called_once_with("saved-map")

    def test_stale_live_registry_record_cannot_enter_metadata_only_branch(self):
        node = _node()
        node.sl_link_server = SimpleNamespace(pb=pb)
        node._map_registry["LIVE_MAP"] = {
            "map_id": "LIVE_MAP",
            "bundle_dir": "stale-live-bundle",
        }
        node._saved_map_id_for_request = mock.Mock(
            side_effect=RuntimeError("live_request_reached_export_path")
        )
        request = pb.MapSaveRequest(map_id="LIVE_MAP", map_name="地下")

        payload, message_id, component_id = node.handle_map_save_request(
            request.SerializeToString()
        )
        response = pb.MapSaveResponse.FromString(payload)

        self.assertEqual(message_id, pb.MSG_ID_MAP_SAVE_RESPONSE)
        self.assertEqual(component_id, pb.COMP_SCHEDULER)
        self.assertEqual(response.result, pb.RESULT_FAILED)
        self.assertEqual(response.message, "live_request_reached_export_path")
        node._saved_map_id_for_request.assert_called_once_with("LIVE_MAP")

    def test_live_request_gets_unique_saved_map_id(self):
        with tempfile.TemporaryDirectory() as map_root:
            os.makedirs(os.path.join(map_root, "20260918_153000_01"))
            node = _node(map_root)
            node._map_registry["20260918_153000"] = {
                "map_id": "20260918_153000",
                "bundle_dir": os.path.join(map_root, "20260918_153000"),
            }
            with mock.patch.object(scheduler_module, "datetime") as fake_datetime:
                fake_datetime.now.return_value.strftime.return_value = "20260918_153000"
                target_map_id = node._saved_map_id_for_request("LIVE_MAP")

            self.assertEqual(target_map_id, "20260918_153000_02")
            self.assertFalse(node._is_live_map_id(target_map_id))

    def test_non_live_request_preserves_explicit_map_id(self):
        node = _node()
        self.assertEqual(node._saved_map_id_for_request("factory_floor"), "factory_floor")

    def test_registry_load_filters_stale_live_map_without_rewriting(self):
        with tempfile.TemporaryDirectory() as state_dir:
            node = _node()
            node._persist_state_enabled = True
            node._persist_state_dir = state_dir
            node._map_registry_state_file = os.path.join(state_dir, "map_registry.json")
            valid_bundle = os.path.join(state_dir, "saved-map")
            payload = {
                "schema_version": 2,
                "map_registry": {
                    "LIVE_MAP": {
                        "map_id": "LIVE_MAP",
                        "bundle_dir": os.path.join(state_dir, "LIVE_MAP"),
                    },
                    "saved-map": {
                        "map_id": "saved-map",
                        "bundle_dir": valid_bundle,
                    },
                },
            }
            with open(node._map_registry_state_file, "w", encoding="utf-8") as handle:
                json.dump(payload, handle)

            node._load_map_registry_state()

            self.assertNotIn("LIVE_MAP", node._map_registry)
            self.assertIn("saved-map", node._map_registry)
            with open(node._map_registry_state_file, "r", encoding="utf-8") as handle:
                self.assertEqual(payload, json.load(handle))

    def test_registry_save_filters_live_map_defensively(self):
        with tempfile.TemporaryDirectory() as state_dir:
            node = _node()
            node._persist_state_enabled = True
            node._persist_state_dir = state_dir
            node._map_registry_state_file = os.path.join(state_dir, "map_registry.json")
            node._map_registry = {
                "LIVE_MAP": {"map_id": "LIVE_MAP", "bundle_dir": "reserved"},
                "saved-map": {"map_id": "saved-map", "bundle_dir": "valid"},
            }

            node._save_map_registry_state()

            self.assertNotIn("LIVE_MAP", node._map_registry)
            with open(node._map_registry_state_file, "r", encoding="utf-8") as handle:
                saved = json.load(handle)
            self.assertNotIn("LIVE_MAP", saved["map_registry"])


if __name__ == "__main__":
    unittest.main()
