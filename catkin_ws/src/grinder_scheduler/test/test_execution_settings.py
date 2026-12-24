"""Task start applies process speed before enabling motion; no ROS/hardware required."""
import ast
import bisect
import math
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
import unittest
import tempfile
from functools import wraps
from unittest import mock

SOURCE = Path(__file__).resolve().parents[1] / "src/grinder_scheduler/scheduler_node.py"
sys.path.insert(0, str(SOURCE.parent.parent))
from grinder_scheduler.models import SchedulerState, TaskConfigModel
from grinder_scheduler.disc_control import DiscControl
from grinder_scheduler.pillar_grinding import DiscFeedback
from grinder_scheduler.task_runtime_parameters import TaskRuntimeParameters
from grinder_scheduler.region_process import base_region_id, point_region_id, capture_region_recipes
sys.path.insert(0, str(SOURCE.parents[3] / 'grinder_chassis_driver/src'))
from grinder_chassis_driver.motion_safety import MotionInterlock, MotionCancelled, motion_action
sys.path.insert(0, str(SOURCE.parents[5] / 'third_party/sl_linka/sdk/python'))
from sl_link.message_gen import sl_link_pb2 as pb


class RosTime(float):
    def to_sec(self):
        return float(self)

    def __sub__(self, other):
        return SimpleNamespace(to_sec=lambda: float(self) - float(other))


def production_scheduler(params, writes):
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    names = {
        "_execution_run_speed", "_apply_execution_speed_limit", "_update_navigation_speed_limit",
        "_read_rpp_settings", "_start_execution", "_prepare_region_process_execution", "_apply_region_process_for_path_point",
        "_finish_path_execution", "_try_advance_to_next_region", "_set_error", "_resume_execution",
        "_task_cover_disc_speed_rpm", "_disc_uturn_active", "_publish_task_runtime_disc_speed", "_task_disc_adjustments",
        "_apply_disc_state_for_path_point", "_publish_disc_travel_state", "_rpp_line_corner_callback",
        "handle_task_runtime_settings", "_tick_disc_start", "_tick_disc_motion_guard", "_fill_disc_telemetry",
        "_stop_execution", "handle_task_command", "handle_task_config", "_handle_settings_write_without_draft",
        "_rpp_values_from_message", "_fill_rpp_message", "handle_map_metrics_request",
        "handle_map_preview_request", "_map_service_for_preview", "_is_live_map_id",
    }
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "SchedulerNode")
    # This harness extracts execution methods only; map-edit mixins are not used.
    cls.bases = []
    cls.body = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
    defaults = next(n for n in tree.body if isinstance(n, ast.Assign)
                    and any(isinstance(t, ast.Name) and t.id == "RPP_PARAMETER_DEFAULTS" for t in n.targets))

    class Client:
        def __init__(self, namespace, **kwargs):
            self.namespace = namespace

        def update_configuration(self, values):
            writes.append(dict(values))
            params.update({self.namespace + "/" + key: value for key, value in values.items()})
            return dict(values)

    from grinder_scheduler.map_activation import exclusive
    namespace = dict(exclusive=exclusive,
        base_region_id=base_region_id, point_region_id=point_region_id, capture_region_recipes=capture_region_recipes,
        TaskConfigModel=TaskConfigModel,
        MotionCancelled=MotionCancelled, math=math, bisect=bisect, time=time, SchedulerState=SchedulerState,
        DynamicReconfigureClient=Client, motion_action=motion_action,
        Bool=lambda **kw: SimpleNamespace(**kw), UInt16=lambda **kw: SimpleNamespace(**kw),
        Int16=lambda **kw: SimpleNamespace(**kw),
        rospy=SimpleNamespace(
            Time=SimpleNamespace(now=lambda: RosTime(10.0)),
            get_param=lambda name, default=None: params.get(name, default),
            set_param=lambda name, value: params.__setitem__(name, value),
            logwarn=mock.Mock(), logerr=mock.Mock(), loginfo=mock.Mock(), logwarn_throttle=mock.Mock()),
    )
    decorator = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "localization_arming")
    names = ast.parse("RPP_PARAMETER_NAMES = tuple(RPP_PARAMETER_DEFAULTS)").body[0]
    namespace.update(wraps=wraps, DEFAULT_LIVE_MAP_ID="LIVE_MAP", PREVIEW_MAX_EDGE_CAP=640)
    exec(compile(ast.Module(body=[defaults, names, decorator, cls], type_ignores=[]), str(SOURCE), "exec"), namespace)
    return namespace["SchedulerNode"]


class TaskStartSpeedTest(unittest.TestCase):
    def setUp(self):
        self.params = {}
        self.writes = []
        n = self.node = production_scheduler(self.params, self.writes)()
        n._current_map_id = lambda: "map-a"
        n._is_editing_draft = lambda map_id: False
        n._drawing_ensure_map = mock.Mock()
        n._drawing_preflight = lambda: True
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        n._motion = MotionInterlock(str(Path(directory.name) / 'motion.json'))
        n._localization_arm_lock = threading.Lock()
        n._localization_arm_count = 0
        n._localization_arming_cancelled = False
        n.state = SchedulerState.READY
        n._exec_active = False
        n.task_config = TaskConfigModel(task_id="task-a")
        n.sl_link_server = SimpleNamespace(pb=pb)
        n._chassis_settings = dict(run_speed=.03)
        n._max_chassis_run_speed = .2
        n._navigation_speed_reconfigure_namespace = "/move_base/RegulatedPurePursuitController"
        n._navigation_speed_reconfigure_parameter = "desired_linear_vel"
        n._navigation_speed_reconfigure_timeout = 1.
        n._navigation_speed_client = None
        n._navigation_speed_lock = threading.Lock()
        self.params[n._navigation_speed_reconfigure_namespace + "/desired_linear_vel"] = .05
        n.current_path = SimpleNamespace(points=[dict(x=0., y=0.)],
                                         nav_path=SimpleNamespace(header=SimpleNamespace(frame_id="map")))
        n._collision_imminent_lock = threading.Lock()
        n._collision_imminent_active = False
        n._super_lio_status_proxy = lambda: SimpleNamespace(
            state="READY", localization_ready=True,
            active_map_id="map-a", active_map_revision="revision-a")
        n._localization_motion_status = lambda: (
            True, "ready", {"map_id": "map-a", "map_revision": "revision-a"})
        n._tf_buffer = None
        n._continuation_checkpoint = None
        n._sorted_work_region_ids = lambda: []
        n._active_segments = [dict()]
        n._exec_mode = "path"
        n._configured_disc_speed_rpm = lambda: 1200
        n._disc_uturn_corners = []
        n._rpp_line_corner = None
        n._disc_follow_path_type = True
        n._disc_travel_spin_enabled = True
        n._disc_travel_speed_rpm = 300
        n.current_path_index = 0
        n._disc_uturn_speed_ratio = .80
        n._pillar_grinding = None
        n._safe_stop_motion = mock.Mock()
        for name in ("_ensure_super_lio_proxies", "_sync_task_regions_from_overlay",
                     "_prepare_task_continuation_start", "_set_chassis_enabled", "_reset_disc_motion_guard",
                     "_init_segment_execution_cursor", "_set_cmd_vel_forward_runtime_active",
                     "_publish_path_to_navigation", "_publish_active_segment_plan", "_send_active_segment_goal",
                     "_begin_task_execution_record", "_rebuild_active_segments"):
            setattr(n, name, mock.Mock())
        for name in ("work_mode_pub", "disc_speed_pub", "disc_enable_pub", "light_pub"):
            setattr(n, name, SimpleNamespace(publish=mock.Mock()))

    def report_corner(self, x, y, stamp=10.0, frame="map"):
        self.node._rpp_line_corner_callback(SimpleNamespace(
            header=SimpleNamespace(frame_id=frame, stamp=stamp),
            point=SimpleNamespace(x=x, y=y)))

    def test_start_requires_two_fresh_status_and_rpm_samples(self):
        n = self.node
        n._disc_control = DiscControl(dict(verify_start=True))
        n._disc_last_mode = "transition"
        n._nav_watch = mock.Mock()
        n._record_field_event = mock.Mock()
        n._collision_imminent_snapshot = lambda: False
        n._apply_disc_state_for_path_point({"path_type": "work"})
        self.assertTrue(n._disc_control.waiting)
        self.assertFalse(n._set_cmd_vel_forward_runtime_active.call_args.args[0])
        for stamp, status, target in [(10, 10, 1200), (11, 11, 300), (12, 12, 1200),
                                      (12, 12, 1200), (13, 12, 1200), (13, 13, 1200)]:
            n._pillar_feedback = lambda *_: DiscFeedback(stamp, 1199, target, status)
            n._tick_disc_start()
            self.assertEqual(status == 13, n._send_active_segment_goal.called)
        self.assertTrue(n._set_cmd_vel_forward_runtime_active.call_args.args[0])
        self.assertFalse(n._disc_control.waiting)

    def test_missing_feedback_pauses_without_release(self):
        n = self.node
        n._disc_control = DiscControl(dict(verify_start=True))
        n._disc_control.arm(1200, 1., 1.)
        n._collision_imminent_snapshot = lambda: False
        n._record_field_event = mock.Mock()
        n._pillar_feedback = lambda *_: None
        n._pause_execution = mock.Mock()
        with mock.patch("time.monotonic", return_value=13.):
            n._tick_disc_start()
        n._pause_execution.assert_called_once_with(reason="disc_feedback_missing")
        n._set_cmd_vel_forward_runtime_active.assert_not_called()
        n._send_active_segment_goal.assert_not_called()

    def test_corner_idle_is_bounded_and_wheel_stall_beats_motion_command(self):
        n = self.node
        n.state = SchedulerState.RUNNING
        n._exec_active = n._disc_motion_guard_enabled = n._disc_auto_cover_desired = True
        n._disc_control = DiscControl({})
        n._disc_motion_guard_stopped = False
        n._disc_stop_linear_threshold = n._disc_stop_angular_threshold = .01
        n._disc_cmd_vel_stale_sec = 1.
        n._disc_switch_min_interval = 2.
        n._disc_stop_hold_sec = 3.
        n._disc_last_switch_time = 0
        n._last_cmd_vel_linear, n._last_cmd_vel_angular = .1, 0.
        n._wheel_odom_snapshot = lambda: dict(available=True, linear_mps=0., angular_radps=0.)
        n._record_field_event = mock.Mock()
        n._disc_uturn_corners = [(3., 3., 0.)]
        n._active_segment_last_progress_s = 3.
        for stamp in (100., 103., 105.):
            with mock.patch("time.monotonic", return_value=stamp):
                n._last_cmd_vel_time = stamp
                self.report_corner(3., 0.)
                n._tick_disc_motion_guard()
                self.assertEqual(stamp == 105., n._disc_motion_guard_stopped)
        self.assertFalse(n.disc_enable_pub.publish.call_args.args[0].data)
        with mock.patch("time.monotonic", return_value=106.):
            self.assertFalse(n._disc_uturn_active())

    def test_disc_telemetry_distinguishes_target_measured_and_missing(self):
        n = self.node
        n.state = SchedulerState.RUNNING
        n._exec_active = True
        n._disc_control = DiscControl({})
        n._disc_motion_guard_stopped = n._pillar_control_enabled = False
        n._disc_last_mode = "uturn"
        n.last_chassis_status = SimpleNamespace(disc_speed_target=960)
        n._pillar_feedback = lambda *_: DiscFeedback(10, 951, 960, 10)
        report = pb.DeviceStatusReport()
        n._fill_disc_telemetry(report, True)
        result = pb.DeviceStatusReport.FromString(report.SerializeToString())
        self.assertEqual((1200, 960, 951, "uturn"), (result.disc_setpoint_rpm, result.disc_target_rpm,
                                                   result.disc_measured_rpm, result.disc_control_mode))
        report = pb.DeviceStatusReport()
        n._fill_disc_telemetry(report, False)
        self.assertFalse(report.disc_feedback_valid)
        self.assertFalse(report.HasField("disc_measured_rpm"))
        self.assertFalse(report.HasField("disc_target_rpm"))

    def test_connection_starts_at_low_rpm_before_navigation_and_switches_to_cover(self):
        n = self.node
        n.current_path.points[0]["path_type"] = "connection"
        commands = mock.Mock()
        commands.attach_mock(n.disc_speed_pub.publish, "rpm")
        commands.attach_mock(n.disc_enable_pub.publish, "disc_enable")
        commands.attach_mock(n._set_cmd_vel_forward_runtime_active, "forward")
        commands.attach_mock(n._send_active_segment_goal, "goal")
        self.assertTrue(n._start_execution()[0])
        self.assertEqual(["rpm", "disc_enable", "forward", "goal"],
                         [call[0] for call in commands.mock_calls])
        self.assertEqual(300, n.disc_speed_pub.publish.call_args.args[0].data)
        self.assertTrue(n.disc_enable_pub.publish.call_args.args[0].data)
        n._apply_disc_state_for_path_point({"path_type": "region-a__lap_1"})
        self.assertEqual(1200, n.disc_speed_pub.publish.call_args.args[0].data)

    def test_uturn_scales_both_corner_phases_with_full_speed_across_the_lane(self):
        n = self.node
        n.state = SchedulerState.RUNNING
        n._disc_auto_cover_desired = True
        n._disc_last_mode = "cover"
        n._disc_uturn_corners = [(3., 3., 0.), (3.6, 3., .6)]
        n._active_segment_last_progress_s = 2.93
        point = {"path_type": "region-a__lap_1"}
        self.report_corner(3., 0.)
        n._apply_disc_state_for_path_point(point)
        n._apply_disc_state_for_path_point(point)
        n._publish_task_runtime_disc_speed(1001)
        n._configured_disc_speed_rpm = lambda: 1001
        n._active_segment_last_progress_s = 3.1
        self.report_corner(0., 0., frame="")
        n._apply_disc_state_for_path_point(point)
        n._active_segment_last_progress_s = 3.54
        self.report_corner(3., .6)
        n._apply_disc_state_for_path_point(point)
        n._active_segment_last_progress_s = 3.63
        self.report_corner(3., .6)
        n._apply_disc_state_for_path_point(point)
        self.report_corner(0., 0., frame="")
        n._apply_disc_state_for_path_point(point)
        self.assertEqual([960, 801, 1001, 801, 1001],
                         [call.args[0].data for call in n.disc_speed_pub.publish.call_args_list])
        n.disc_enable_pub.publish.assert_not_called()
        n._reset_disc_motion_guard.assert_not_called()

    def test_start_in_uturn_commands_reduced_rpm_and_pillar_recovery_takes_priority(self):
        n = self.node
        n._disc_uturn_corners = [(3., 3., 0.)]
        n._active_segment_last_progress_s = 3.0
        self.report_corner(3., 0.)
        self.assertTrue(n._start_execution()[0])
        self.assertEqual(960, n.disc_speed_pub.publish.call_args.args[0].data)
        n._pillar_grinding = SimpleNamespace(recovery_needed=True)
        n._pillar_control_enabled = True
        self.assertEqual(1200, n._task_cover_disc_speed_rpm())

    def test_uturn_uses_configured_ratio(self):
        n = self.node
        n._disc_uturn_speed_ratio = .75
        self.assertEqual(900, n._task_cover_disc_speed_rpm(1200, uturn=True))
        self.assertEqual(1200, n._task_cover_disc_speed_rpm(1200, uturn=False))
        n._disc_uturn_speed_ratio = 1.0
        self.assertEqual(1200, n._task_cover_disc_speed_rpm(1200, uturn=True))
        n._disc_uturn_corners = [(3., 3., 0.)]
        n._active_segment_last_progress_s = 3.
        self.report_corner(3., 0.)
        self.assertFalse(n._disc_uturn_active())

    def test_protobuf_runtime_edit_changes_corner_ratio_and_returns_pillar_setpoint(self):
        n = self.node
        n.state = SchedulerState.RUNNING
        n._disc_auto_cover_desired = True
        n._chassis_settings["disc_speed_rpm"] = 1200
        n._task_runtime_parameters = TaskRuntimeParameters()
        n._task_runtime_max_disc_speed_rpm = 1500
        n._pillar_grinding = SimpleNamespace(
            recovery_needed=False, settings=SimpleNamespace(low_rpm=100, rpm_tolerance=40))
        n._pillar_control_enabled = True
        n._disc_uturn_corners = [(3., 3., 0.)]
        n._active_segment_last_progress_s = 3.
        self.report_corner(3., 0.)
        n._field_log = object()
        n._record_field_event = mock.Mock()
        request = pb.TaskRuntimeSettingsRequest(task_id="task-a", disc_uturn_speed_ratio=.75, pillar_low_speed_rpm=145)
        payload, message_id, _ = n.handle_task_runtime_settings(request.SerializeToString(), request_seq=19)
        response = pb.TaskRuntimeSettingsResponse.FromString(payload)
        self.assertEqual(pb.MSG_ID_TASK_RUNTIME_SETTINGS_RESPONSE, message_id)
        self.assertEqual(pb.RESULT_SUCCESS, response.result)
        self.assertEqual((.75, 145), (response.disc_uturn_speed_ratio, response.pillar_low_speed_rpm))
        self.assertEqual(900, n.disc_speed_pub.publish.call_args.args[0].data)
        self.assertEqual(19, n._record_field_event.call_args.kwargs["request_seq"])
        self.assertEqual({"disc_uturn_speed_ratio": .75, "pillar_low_speed_rpm": 145},
                         n._record_field_event.call_args.kwargs["applied"])
        n._record_field_event.reset_mock()
        query = pb.TaskRuntimeSettingsRequest(task_id="task-a")
        n.handle_task_runtime_settings(query.SerializeToString(), request_seq=20)
        n._record_field_event.assert_not_called()

    def test_uturn_rejects_unrelated_stale_or_wrong_frame_corner(self):
        n = self.node
        n._disc_uturn_corners = [(3., 3., 0.)]
        n._active_segment_last_progress_s = 3.
        for x, y, stamp, frame in ((3., .1, 10., "map"), (3., 0., 9., "map"),
                                   (3., 0., 10.1, "map"), (3., 0., 10., "odom")):
            self.report_corner(x, y, stamp, frame)
            self.assertFalse(n._disc_uturn_active())

    def test_start_uses_point_03_process_speed_instead_of_point_05_rpp_setting(self):
        n = self.node
        n._set_chassis_enabled.side_effect = lambda enabled: self.assertEqual(
            .03, self.params[n._navigation_speed_reconfigure_namespace + "/desired_linear_vel"])
        self.assertTrue(n._start_execution()[0])
        self.assertEqual([{"desired_linear_vel": .03}], self.writes)
        self.assertEqual(SchedulerState.RUNNING, n.state)

    def command(self, command, task_id="task-a"):
        request = pb.TaskCommand(command=command, task_id=task_id)
        return pb.TaskCommandResponse.FromString(self.node.handle_task_command(request.SerializeToString())[0])

    def test_resume_requires_the_current_paused_task(self):
        n = self.node
        for state in (SchedulerState.COMPLETED, SchedulerState.STOPPED, SchedulerState.READY):
            n.state = state
            self.assertNotEqual(pb.RESULT_SUCCESS, self.command(pb.TASK_CMD_RESUME).result)
            self.assertFalse(n._resume_execution()[0])
        n.state = SchedulerState.PAUSED
        self.assertNotEqual(pb.RESULT_SUCCESS, self.command(pb.TASK_CMD_RESUME, "old").result)
        n._send_active_segment_goal.assert_not_called()
        n.disc_enable_pub.publish.assert_not_called()
        n._set_cmd_vel_forward_runtime_active.assert_not_called()

    def test_empty_and_unknown_task_commands_have_no_output(self):
        n = self.node
        empty = pb.TaskCommandResponse.FromString(n.handle_task_command(b"")[0])
        self.assertEqual(pb.RESULT_INVALID_PARAM, empty.result)
        self.assertEqual(pb.RESULT_INVALID_PARAM, self.command(999).result)
        n._safe_stop_motion.assert_not_called()
        n.disc_enable_pub.publish.assert_not_called()

    def test_duplicate_start_and_task_config_leave_running_task_intact(self):
        n = self.node
        self.assertTrue(n._start_execution()[0])
        generation = n._motion.generation
        self.assertEqual(pb.RESULT_BUSY, self.command(pb.TASK_CMD_START).result)
        config = pb.TaskConfig(task_id="new", map_id="other")
        n._validate_requested_map_id = mock.Mock()
        reply = pb.TaskConfigResponse.FromString(n.handle_task_config(config.SerializeToString())[0])
        self.assertEqual(pb.RESULT_BUSY, reply.result)
        self.assertEqual(generation, n._motion.generation)
        self.assertEqual("task-a", n.task_config.task_id)
        n._validate_requested_map_id.assert_not_called()
        n._begin_task_execution_record.assert_called_once()

    def test_task_config_resend_retains_matching_preview(self):
        n = self.node
        n.task_config.map_id = "map-a"
        n.task_config.selected_work_region_ids = ["a"]
        n.current_path.task_id = "task-a"
        n._continuation_identity = lambda: (n.task_config.map_id, tuple(n.task_config.selected_work_region_ids))
        n._validate_requested_map_id = lambda *args: (True, "map-a")
        n._drawings = lambda: mock.Mock()
        n._drawing_binding = lambda map_id: {}
        n._task_obstacle_regions_lock = threading.Lock()
        n._task_obstacle_regions = {}
        n._task_obstacle_binding_key = lambda map_id, task_id: (map_id, task_id)
        n._task_config_auto_plan_enabled = False
        for name in ("_merge_task_obstacle_regions_for_planning", "_sync_task_map_binding",
                     "_invalidate_path_preview_payload_cache", "_invalidate_path_preview_overlay_base_cache",
                     "_save_local_state"):
            setattr(n, name, mock.Mock())
        approved = n.current_path
        for region, expected in (("a", approved), ("b", None)):
            request = pb.TaskConfig(task_id="task-a", map_id="map-a", selected_work_region_ids=[region])
            reply = pb.TaskConfigResponse.FromString(n.handle_task_config(request.SerializeToString())[0])
            self.assertEqual(pb.RESULT_SUCCESS, reply.result, reply.message)
            self.assertIs(expected, n.current_path)

    def test_idle_stop_sends_safe_outputs_without_overwriting_result(self):
        n = self.node
        n.state = SchedulerState.COMPLETED
        n._drawing_forget_task = mock.Mock()
        n._finalize_task_result = mock.Mock()
        self.assertEqual(pb.RESULT_SUCCESS, self.command(pb.TASK_CMD_STOP).result)
        n._safe_stop_motion.assert_called_once()
        self.assertFalse(n.disc_enable_pub.publish.call_args[0][0].data)
        n._finalize_task_result.assert_not_called()

    def test_failed_next_region_keeps_error_and_finalizes_once(self):
        n = self.node
        n.state = SchedulerState.RUNNING
        n._exec_active = True
        n._current_plan_scope = "single"
        n.task_config.active_work_region_id = "a"
        n._sorted_work_region_ids = lambda: ["a", "b"]
        n._publish_disc_travel_state = mock.Mock()
        n._mark_current_region_repeat_done = mock.Mock()
        n._finalize_task_result = mock.Mock()

        def fail_plan():
            n._set_error("区域 b：无法生成作业线")
            return False

        n._plan_current_task = fail_plan
        n._finish_path_execution()
        self.assertEqual(SchedulerState.ERROR, n.state)
        n._finalize_task_result.assert_called_once_with(stop_reason="区域 b：无法生成作业线")
        self.assertFalse(n.disc_enable_pub.publish.call_args[0][0].data)

    def test_app_rpp_mask_applies_and_saves_only_selected_fields(self):
        n = self.node
        fields = pb.RppSettings.DESCRIPTOR.fields
        omitted = {31, 33, 34, 43}  # RobotSettingsViewModel.RPP_FIELD_MASK
        mask = sum(1 << (field.number - 1) for field in fields if field.number not in omitted)
        message = pb.RppSettings()
        baseline = {}
        for field in fields:
            is_bool = field.type == field.TYPE_BOOL
            setattr(message, field.name, True if is_bool else field.number)
            baseline[field.name] = False if is_bool else 0

        expected = {field.name: getattr(message, field.name) for field in fields if field.number not in omitted}
        n._read_rpp_settings = lambda: dict(baseline)
        n._apply_rpp_settings = mock.Mock(side_effect=dict)
        n._save_rpp_settings_to_yaml = mock.Mock()
        request = pb.SettingsWriteRequest(rpp=message, rpp_field_mask=mask, save_rpp_default=True,
                                          apply_rpp_temporarily=True)
        payload = request.SerializeToString()
        response = pb.SettingsWriteResponse.FromString(n._handle_settings_write_without_draft(payload)[0])
        self.assertEqual(pb.RESULT_SUCCESS, response.result, response.message)
        n._apply_rpp_settings.assert_called_once_with(expected)
        n._save_rpp_settings_to_yaml.assert_called_once_with(expected)
        for field in fields:
            self.assertEqual(expected.get(field.name, baseline[field.name]), getattr(response.rpp, field.name))
        self.assertEqual(len(fields), len(n._rpp_values_from_message(message)))

        n.state = SchedulerState.RUNNING
        n._apply_rpp_settings.reset_mock()
        n._save_rpp_settings_to_yaml.reset_mock()
        response = pb.SettingsWriteResponse.FromString(n._handle_settings_write_without_draft(payload)[0])
        self.assertEqual(pb.RESULT_BUSY, response.result)
        n._apply_rpp_settings.assert_not_called()
        n._save_rpp_settings_to_yaml.assert_not_called()

    def test_preview_and_metrics_read_other_maps_without_switching(self):
        n = self.node
        n.state = SchedulerState.RUNNING
        n._live_map_id = "LIVE_MAP"
        n._map_registry = {"map-b": {"name": "Other map", "map_revision": "revision-b"}}
        n._find_recorded_map_by_id = n._map_registry.get
        n._validate_requested_map_id = mock.Mock()
        n._set_active_map_id = mock.Mock()
        n._preview_max_edge_cap = 640
        n._sanitize_preview_edge = lambda edge, **kwargs: edge
        n.ros_data_bridge = SimpleNamespace(get_pose=lambda: {})
        n._apply_localization_covariance = mock.Mock()
        n._apply_alignment_yaw_to_response = mock.Mock()
        n._preview_meta = lambda *args: (8, 8, 1)
        active_service = n.map_service = mock.Mock()
        snapshot = SimpleNamespace(map_version=1, width=8, height=8, origin_x=0, origin_y=0,
                                   frame_id="map", resolution=.05, preview_data=b"bytes", overlay_json="")
        other_service = SimpleNamespace(create_preview=mock.Mock(return_value=snapshot))
        n._build_offline_map_service_for_map = mock.Mock(return_value=other_service)
        for target, expected in (("map-b", "map-b"), ("", "LIVE_MAP")):
            payload = pb.MapPreviewRequest(map_id=target).SerializeToString()
            response = pb.MapPreviewResponse.FromString(n.handle_map_preview_request(payload)[0])
            self.assertEqual(pb.RESULT_SUCCESS, response.result, response.message)
            self.assertEqual(expected, response.map_id)
            n._build_offline_map_service_for_map.assert_called_with(expected)
        payload = pb.MapMetricsRequest(map_id="map-b").SerializeToString()
        response = pb.MapMetricsResponse.FromString(n.handle_map_metrics_request(payload)[0])
        self.assertEqual(pb.RESULT_SUCCESS, response.result)
        self.assertEqual("Other map", response.map_name)
        n._validate_requested_map_id.assert_not_called()
        n._set_active_map_id.assert_not_called()
        active_service.create_preview.assert_not_called()
        self.assertEqual("map-a", n._current_map_id())
        self.assertEqual(SchedulerState.RUNNING, n.state)

    def test_start_can_increase_previous_rpp_target_within_safety_limit(self):
        self.node._chassis_settings["run_speed"] = .1
        self.assertTrue(self.node._start_execution()[0])
        self.assertEqual({"desired_linear_vel": .1}, self.writes[-1])

    def test_start_fails_closed_when_navigation_update_fails(self):
        n = self.node
        n._update_navigation_speed_limit = mock.Mock(return_value=False)
        self.assertFalse(n._start_execution()[0])
        n._safe_stop_motion.assert_called_once()
        n._set_chassis_enabled.assert_not_called()
        n.disc_enable_pub.publish.assert_not_called()
        self.assertEqual(SchedulerState.READY, n.state)

    def test_zero_process_speed_cannot_start(self):
        n = self.node
        n._chassis_settings["run_speed"] = 0.
        self.assertFalse(n._start_execution()[0])
        n._safe_stop_motion.assert_called_once()
        n._set_chassis_enabled.assert_not_called()
        self.assertEqual([], self.writes)

    def test_each_start_reapplies_map_recipe_after_manual_settings_change(self):
        n = self.node
        n.map_service = SimpleNamespace(get_process_settings=lambda region_id: dict(run_speed=.03, disc_speed_rpm=925))
        n.current_path.points[0]["path_type"] = "region-a"
        n._configured_disc_speed_rpm = lambda: n._chassis_settings["disc_speed_rpm"]
        for manual_speed, manual_rpm in ((.15, 500), (.1, 1200)):
            n.state = SchedulerState.STOPPED
            n._exec_active = False
            n._chassis_settings.update(run_speed=manual_speed, disc_speed_rpm=manual_rpm)
            self.assertTrue(n._start_execution()[0])
            self.assertEqual({"desired_linear_vel": .03}, self.writes[-1])
            self.assertEqual(925, n._chassis_settings["disc_speed_rpm"])
            self.assertEqual(925, n.disc_speed_pub.publish.call_args[0][0].data)

    def region_node(self):
        n = self.node
        recipes = {"region-a": dict(run_speed=.03, disc_speed_rpm=925),
                   "region-b": dict(run_speed=.07, disc_speed_rpm=1200)}
        n.map_service = SimpleNamespace(get_process_settings=lambda rid: dict(recipes.get(rid, {})))
        n.current_path.points = [dict(x=0., y=0., path_type="region-a__lap_1"),
                                 dict(x=1., y=0., path_type="connection"),
                                 dict(x=2., y=0., path_type="region-b__lap_1")]
        n._configured_disc_speed_rpm = lambda: n._chassis_settings["disc_speed_rpm"]
        n._pause_execution = mock.Mock()
        return n

    def test_regions_have_independent_speed_and_rpm_and_connection_does_not_switch(self):
        n = self.region_node()
        self.assertTrue(n._start_execution()[0])
        self.assertEqual(.03, n._chassis_settings["run_speed"])
        n._set_cmd_vel_forward_runtime_active.reset_mock()
        before = len(self.writes)
        self.assertTrue(n._apply_region_process_for_path_point(dict(path_type="connection")))
        self.assertTrue(n._apply_region_process_for_path_point(dict(path_type="region-a__lap_2")))
        self.assertEqual(before, len(self.writes))
        self.assertEqual("region-a", n._applied_process_region_id)
        self.assertTrue(n._apply_region_process_for_path_point(dict(path_type="region-b__lap_1")))
        self.assertEqual({"desired_linear_vel": .07}, self.writes[-1])
        self.assertEqual(1200, n.disc_speed_pub.publish.call_args[0][0].data)
        self.assertEqual(False, n._set_cmd_vel_forward_runtime_active.call_args_list[0].args[0])
        self.assertEqual(True, n._set_cmd_vel_forward_runtime_active.call_args_list[-1].args[0])
        self.assertTrue(n._apply_region_process_for_path_point(dict(path_type="region-a__lap_3")))
        self.assertEqual({"desired_linear_vel": .03}, self.writes[-1])
        self.assertEqual(925, n.disc_speed_pub.publish.call_args[0][0].data)

    def test_missing_region_recipe_blocks_start_instead_of_inheriting_a_neighbor(self):
        n = self.region_node()
        n.map_service.get_process_settings = lambda rid: dict(run_speed=.03, disc_speed_rpm=925) if rid == "region-a" else {}
        success, message = n._start_execution()
        self.assertFalse(success)
        self.assertIn("region-b", message)
        n.disc_enable_pub.publish.assert_not_called()
        self.assertEqual([], self.writes)

    def test_start_from_second_region_uses_its_recipe_before_tool_enable(self):
        n = self.region_node()
        n.current_path_index = 2
        self.assertTrue(n._start_execution()[0])
        self.assertEqual("region-b", n._applied_process_region_id)
        self.assertEqual({"desired_linear_vel": .07}, self.writes[-1])
        self.assertEqual(1200, n.disc_speed_pub.publish.call_args[0][0].data)

    def test_region_speed_apply_failure_stops_and_never_reenables_motion(self):
        n = self.region_node()
        self.assertTrue(n._start_execution()[0])
        n._set_cmd_vel_forward_runtime_active.reset_mock()
        n._apply_execution_speed_limit = mock.Mock(return_value=False)
        self.assertFalse(n._apply_region_process_for_path_point(dict(path_type="region-b")))
        n._pause_execution.assert_called_once_with(reason="region_process_apply_failed")
        n._safe_stop_motion.assert_called_once()
        self.assertEqual("region-a", n._applied_process_region_id)
        self.assertTrue(all(not c.args[0] for c in n._set_cmd_vel_forward_runtime_active.call_args_list))

    def test_stop_during_region_apply_cannot_reenable_wheels(self):
        n = self.region_node()
        self.assertTrue(n._start_execution()[0])
        n._set_cmd_vel_forward_runtime_active.reset_mock()
        def stopped():
            n._motion.invalidate()
            raise MotionCancelled("stopped")
        n._apply_execution_speed_limit = stopped
        self.assertFalse(n._apply_region_process_for_path_point(dict(path_type="region-b")))
        self.assertTrue(all(not c.args[0] for c in n._set_cmd_vel_forward_runtime_active.call_args_list))

    def test_process_speed_does_not_raise_navigation_safety_cap(self):
        self.node._chassis_settings["run_speed"] = .2
        self.params[self.node._navigation_speed_reconfigure_namespace + "/max_linear_vel"] = .08
        self.assertTrue(self.node._start_execution()[0])
        self.assertEqual({"desired_linear_vel": .08}, self.writes[-1])
        self.assertEqual(.08, self.node._read_rpp_settings()["max_linear_vel"])

    def test_invalid_or_zero_navigation_limit_blocks_start(self):
        n = self.node
        for limit in (0., -1., float("nan"), float("inf")):
            with self.subTest(limit=limit):
                self.params[n._navigation_speed_reconfigure_namespace + "/max_linear_vel"] = limit
                self.assertFalse(n._start_execution()[0])
        n._set_chassis_enabled.assert_not_called()
        self.assertEqual([], self.writes)

    def test_start_uses_configured_teb_parameter_without_reading_rpp(self):
        n = self.node
        n._navigation_speed_reconfigure_parameter = "max_vel_x"
        n._read_rpp_settings = mock.Mock(side_effect=AssertionError("TEB must not query RPP"))
        self.assertTrue(n._start_execution()[0])
        self.assertEqual({"max_vel_x": .03}, self.writes[-1])


if __name__ == "__main__":
    unittest.main()
