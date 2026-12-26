#!/usr/bin/env python3

import ast
import json
import math
import os
import re
import shutil
import struct
import sys
import secrets
import threading
import time
import zlib
import base64
import bisect
import contextlib
from datetime import datetime
from collections import deque
from copy import copy, deepcopy
from dataclasses import asdict
from functools import wraps

import cv2
import numpy as np
import rospy
try:
    from dynamic_reconfigure.client import Client as DynamicReconfigureClient
except Exception:
    DynamicReconfigureClient = None
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from actionlib_msgs.msg import GoalID
from grinder_scheduler.disc_control import DiscControl
from grinder_scheduler.disc_coverage import DiscCoverage
from grinder_scheduler.navigation_watch import NavigationWatch, map_identity, matches_grid
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped, Twist
from grinder_chassis_driver.msg import ChassisStatus, WheelSpeedCommand, WheelSpeedState
from grinder_chassis_driver.srv import EnableChassis
from nav_msgs.msg import Odometry, Path
from nav_msgs.srv import LoadMap
from std_msgs.msg import Bool, Int16, UInt16, String
from grinder_chassis_driver.indicator_emergency import EmergencyIndicatorSource
from grinder_scheduler.region_process import base_region_id, point_region_id, capture_region_recipes
from grinder_chassis_driver.motion_safety import MotionInterlock, MotionCancelled, GuardedPublisher, motion_action
from grinder_chassis_driver.raw_log import RawLogWriter
from std_srvs.srv import Empty, Trigger, TriggerResponse
from grinder_scheduler.srv import (
    GetSuperLioStatus,
    SaveSuperLioMap,
    SetSuperLioInitialPose,
    StartSuperLioLocalization,
)

try:
    import tf2_ros
    from tf.transformations import euler_from_quaternion
except Exception:
    tf2_ros = None
    euler_from_quaternion = None

from grinder_scheduler.ros_data_bridge import RosDataBridge
from grinder_scheduler.system_health import SystemHealthSampler, fill_system_status
from grinder_scheduler.log_archive import LogArchives, managed_run
from pathlib import Path as FsPath
from grinder_scheduler.path_geometry import sample_segment, segment_point_spacing
from grinder_scheduler.pillar_grinding_ros import PillarGrindingMixin
from grinder_scheduler.local_rtsp_server import LocalRtspStreamServer
from grinder_scheduler.map_service import MapService
from grinder_scheduler.drawing_scheduler import region_response_frames
from grinder_scheduler.map_edit_drafts import MapEditDraftMixin
from google.protobuf.json_format import ParseDict
from grinder_scheduler.map_grid_utils import MapGridSource, MapPayloadBuilder, occupancy_grid_array
from grinder_scheduler.media_streamer import FFmpegMediaStreamer
from grinder_scheduler.map_catalog_response import fill_map_catalog_response
from grinder_scheduler import task_snapshot
from grinder_scheduler.map_activation import activate, exclusive, new_session
from grinder_scheduler import map_expansion
from grinder_scheduler.map_publications import MapPublicationStore
from grinder_scheduler.map_asset_revision import get_or_compute_map_asset_revision
from grinder_scheduler.models import (
    explicit_region_start,
    explicit_region_end,
    PlannerPath,
    SchedulerState,
    TaskConfigModel,
    is_planning_direction,
    normalize_planning_direction,
)
from grinder_scheduler.msg import MapPreviewMetadata, SchedulerStatus
from grinder_scheduler.planner_adapter import PlannerAdapter
from grinder_scheduler.task_continuation import coverage_continuation
from grinder_scheduler.task_runtime_parameters import TaskRuntimeParameters
from grinder_scheduler.work_time_statistics import WorkTimeStatistics
from grinder_scheduler.platform_integration import MqttDeviceReporter, PlatformFileSync
from grinder_scheduler.sl_linka_adapter import SlLinkAServer
from grinder_scheduler.metrics_registry import MetricsRegistry
from grinder_scheduler.metrics_exporter import MetricsExporter


# 调度器与模式管理器是两个进程，各自保存本进程的计数和耗时分布。
metrics = MetricsRegistry()


def localization_arming(method):
    """Keep startup/resume visible to the localization watchdog during waits."""
    @wraps(method)
    def run(self, *args, **kwargs):
        with self._localization_arm_lock:
            self._localization_arm_count += 1
        try:
            return method(self, *args, **kwargs)
        finally:
            with self._localization_arm_lock:
                self._localization_arm_count -= 1
                if self._localization_arm_count == 0:
                    self._localization_arming_cancelled = False
    return run

PREVIEW_MAX_EDGE_CAP = 640
DEFAULT_LIVE_MAP_ID = "LIVE_MAP"
PERSISTED_PATH_SCHEMA = 1
DEFAULT_ROBOT_FOOTPRINT = [
    (-0.60, 0.47),
    (1.00, 0.47),
    (1.00, -0.47),
    (-0.60, -0.47),
]

# Keep this list limited to parameters that materially change tracking,
# straight-line behavior, speed limiting, or collision stopping. The names
# intentionally match RegulatedPurePursuitConfig so dynamic_reconfigure can
# apply the same dictionary without an adapter table.
RPP_PARAMETER_DEFAULTS = {
    "desired_linear_vel": 0.06,
    "max_linear_vel": 0.15,
    "max_angular_vel": 0.25,
    "max_linear_accel": 0.4,
    "max_angular_accel": 0.4,
    "lookahead_dist": 0.8,
    "min_lookahead_dist": 0.3,
    "max_lookahead_dist": 1.2,
    "lookahead_time": 1.5,
    "use_velocity_scaled_lookahead_dist": False,
    "use_fixed_curvature_lookahead": True,
    "curvature_lookahead_dist": 0.45,
    "use_regulated_linear_velocity_scaling": True,
    "regulated_linear_scaling_min_radius": 1.2,
    "regulated_linear_scaling_min_speed": 0.01,
    "use_collision_detection": False,
    "use_fixed_distance_collision_detection": True,
    "use_footprint_expansion_collision_detection": True,
    "collision_front_clearance_m": 0.25,
    "collision_side_clearance_m": 0.10,
    "collision_stop_distance_m": 1.8,
    "collision_scan_half_angle_rad": 0.35,
    "collision_scan_timeout_s": 1.5,
    "max_allowed_time_to_collision_up_to_carrot": 5.0,
    "collision_confirm_scans": 15,
    "collision_clear_confirm_scans": 3,
    "prediction_collision_confirm_cycles": 1,
    "collision_min_valid_points": 10,
    "use_cost_regulated_linear_velocity_scaling": False,
    "cost_scaling_dist": 0.5,
    "cost_scaling_gain": 1.0,
    "use_rotate_to_heading": False,
    "rotate_to_heading_angular_vel": 0.2,
    "rotate_to_heading_min_angle": 0.45,
    "goal_dist_tol": 0.12,
    "angle_tol": 0.05,
    "allow_reversing": False,
    "use_approach_velocity_scaling": False,
    "approach_velocity_scaling_dist": 0.2,
    "min_approach_linear_velocity": 0.01,
    "use_command_velocity_for_accel_limit": False,
    "use_command_angular_velocity_for_accel_limit": False,
    "command_velocity_memory_timeout": 1.0,
    "max_robot_pose_search_dist": 2.5,
    "trans_stopped_vel": 0.01,
    "theta_stopped_vel": 0.01,
    "collision_side_only_when_turning": True,
    "collision_side_turning_min_angular_vel": 0.015,
    "use_corner_aware_rotate_to_heading": True,
    "rotate_to_heading_exit_angle": 0.08,
    "rotate_to_heading_stable_cycles": 3,
    "rotate_to_heading_corner_distance": 0.03,
}
RPP_PARAMETER_NAMES = tuple(RPP_PARAMETER_DEFAULTS.keys())


def _format_ts_s(ts_value):
    try:
        ts = int(float(ts_value))
    except Exception:
        return ""
    if ts <= 0:
        return ""
    return datetime.fromtimestamp(ts).strftime("%Y-%m-%d %H:%M:%S")


def _detect_runtime_base_dir():
    env_base = os.environ.get("GRINDER_BASE_DIR", "").strip()
    if env_base:
        return os.path.abspath(os.path.expanduser(os.path.expandvars(env_base)))
    # scheduler_node.py -> grinder_scheduler/src/grinder_scheduler/scheduler_node.py
    # repo root (Grinder) is 5 levels up.
    return os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../../../"))


def _resolve_runtime_path(path_value, base_dir):
    if path_value is None:
        return ""
    normalized = os.path.expanduser(os.path.expandvars(str(path_value).strip()))
    if not normalized:
        return ""
    if os.path.isabs(normalized):
        return os.path.normpath(normalized)
    return os.path.normpath(os.path.join(base_dir, normalized))


class DiscEventPublisher:
    """Record only requests accepted by the existing guarded publisher."""
    def __init__(self, node, publisher, field):
        self.node = node
        self.publisher = publisher
        self.field = field

    def publish(self, message):
        with self.node._motion.lock:
            self.publisher.publish(message)
            source = sys._getframe(1).f_code.co_name
            request = dict(self.node._disc_request, source=source, generation=self.node._motion.generation)
            request[self.field] = message.data
            self.node._disc_request = request
            self.node._record_field_event("disc_request", changed=self.field, **request)

    def __getattr__(self, name):
        return getattr(self.publisher, name)


class SchedulerNode(MapEditDraftMixin, PillarGrindingMixin):
    @staticmethod
    def _sanitize_preview_edge(value, default_edge=PREVIEW_MAX_EDGE_CAP, cap_edge=PREVIEW_MAX_EDGE_CAP):
        if value is None:
            edge = int(default_edge)
        else:
            try:
                edge = int(value)
            except Exception:
                edge = int(default_edge)
        edge = max(64, edge)
        return min(int(cap_edge), edge)

    def __init__(self):
        self._motion = MotionInterlock(rospy.get_param(
            "~motion_emergency_file", "~/.ros/grinder_safety/scheduler_emergency.json"),
            legacy_path=rospy.get_param("~indicator_emergency_file", "~/.ros/grinder_indicator/scheduler_emergency.json"))
        self._emergency_reset_lock = threading.Lock()
        self._indicator_clear_generation = None
        self._emergency_reset_message = ""
        self._driver_emergency_latched = False
        self._driver_emergency_deferred = False
        self.state = SchedulerState.STOPPED if self._motion.latched else SchedulerState.IDLE
        self._collision_imminent_topic = rospy.get_param(
            "~collision_imminent_topic", "/rpp/collision_imminent"
        )
        self._collision_imminent_lock = threading.Lock()
        self._collision_imminent_active = False
        self._rpp_collision_detail = ""
        self._rpp_collision_detail_at = 0.0
        rospy.Subscriber("/rpp/collision_detail", String, self._rpp_detail_callback, queue_size=1)
        self._collision_pause_latched = False
        self._indicator_pause_reason = ""
        self._localization_status_lock = threading.Lock()
        self._localization_status = None
        self._localization_status_at = 0.0
        self._localization_pause_reason = ""
        self._localization_arm_lock = threading.Lock()
        self._localization_arm_count = 0
        self._localization_arming_cancelled = False
        self.task_config = TaskConfigModel()
        self._load_robot_config_from_params()
        self._robot_footprint = self._normalize_footprint(
            rospy.get_param("~footprint", DEFAULT_ROBOT_FOOTPRINT)
        )
        self._base_laser_tf = {
            "base_laser_x": float(rospy.get_param("~base_laser_x", 0.15)),
            "base_laser_y": float(rospy.get_param("~base_laser_y", 0.0)),
            "base_laser_z": float(rospy.get_param("~base_laser_z", 0.0)),
            "base_laser_roll_deg": float(rospy.get_param("~base_laser_roll_deg", 0.0)),
            "base_laser_pitch_deg": float(rospy.get_param("~base_laser_pitch_deg", 0.0)),
            "base_laser_yaw_deg": float(rospy.get_param("~base_laser_yaw_deg", 0.0)),
        }
        self._progress_history = deque(maxlen=180)
        self.last_error = ""
        self.replan_requested = False
        self.current_path = None
        self._continuation_checkpoint = None
        self.current_path_index = 0
        self._path_arc_lengths = []
        self._disc_uturn_corners = []
        self._rpp_line_corner = None
        self._active_segments = []
        self._active_segment_index = 0
        self._active_segment_start_s = 0.0
        self._active_segment_last_progress_s = 0.0
        self._active_segment_stall_progress_s = 0.0
        self._active_segment_last_progress_update_time = time.time()
        self._active_segment_last_switch_time = 0.0
        self._active_segment_goal_sent_index = -1
        self._goal_points = []
        self._goal_segment_yaw_threshold_deg = max(
            1.0, float(rospy.get_param("~path_goal_segment_yaw_threshold_deg", 25.0))
        )
        self._corner_mid_enabled = bool(rospy.get_param("~path_corner_mid_enabled", True))
        self._corner_mid_min_length = max(0.05, float(rospy.get_param("~path_corner_mid_min_length", 0.05)))
        self._corner_mid_short_ratio = max(0.1, float(rospy.get_param("~path_corner_mid_short_ratio", 0.6)))
        self._corner_mid_parallel_threshold_deg = max(
            1.0, float(rospy.get_param("~path_corner_mid_parallel_threshold_deg", 35.0))
        )
        self._corner_mid_turn_min_angle_deg = max(
            1.0, float(rospy.get_param("~path_corner_mid_turn_min_angle_deg", 45.0))
        )
        self.last_chassis_status = None
        self._chassis_status_received_monotonic = None
        self.last_wheel_speed_state = None
        self._expansion_wheels = map_expansion.WheelEvidence()
        self._disc_evidence = map_expansion.DiscEvidence()
        self._wheel_speed_state_lock = threading.Lock()
        self._wheel_odom_lock = threading.Lock()
        self._wheel_odom_topic = str(
            rospy.get_param("~wheel_odom_topic", "/odom_wheel")
        ).strip() or "/odom_wheel"
        self._wheel_odom_timeout_sec = max(
            0.1, float(rospy.get_param("~wheel_odom_timeout_sec", 1.0))
        )
        self._wheel_odom_linear_speed_mps = 0.0
        self._wheel_odom_angular_speed_radps = 0.0
        self._wheel_odom_received_monotonic = 0.0
        self._wheel_speed_feedback_radius_m = max(
            1.0e-6, float(rospy.get_param("~wheel_speed_feedback_radius_m", 0.1475))
        )
        self._wheel_speed_feedback_gear_ratio = max(
            1.0e-6, float(rospy.get_param("~wheel_speed_feedback_gear_ratio", 60.0))
        )
        self._exec_mode = str(rospy.get_param("~path_execution_mode", "move_base_goal")).strip().lower()
        if self._exec_mode != "move_base_goal":
            rospy.logwarn(
                "path_execution_mode=%s is deprecated in scheduler; force to move_base_goal (cmd_vel now handled by chassis_driver)",
                self._exec_mode,
            )
            self._exec_mode = "move_base_goal"
        # Segment execution uses this only to trigger move_base with the active segment endpoint.
        self._exec_goal_topic = rospy.get_param("~path_goal_topic", "/move_base_simple/goal")
        self._task_enable_topic = rospy.get_param("~task_enable_topic", "/chassis/task_enable")
        self._task_enable_runtime_active = False
        self._path_plan_request_use_all_regions = bool(rospy.get_param("~path_plan_request_use_all_regions", True))
        self._exec_goal_reach_dist = max(0.05, float(rospy.get_param("~path_goal_reach_dist", 0.12)))
        self._exec_goal_interval = max(0.1, float(rospy.get_param("~path_goal_interval", 1.0)))
        self._exec_segment_timeout = max(2.0, float(rospy.get_param("~path_segment_timeout", 10.0)))
        self._active_segment_plan_topic = rospy.get_param(
            "~active_segment_plan_topic", "/grinder/navigation/active_segment_plan"
        )
        self._active_segment_publish_hz = max(
            0.2, float(rospy.get_param("~active_segment_publish_hz", 3.0))
        )
        self._active_segment_point_spacing = segment_point_spacing(
            rospy.get_param("~active_segment_point_spacing", 0.3))
        self._active_segment_plan_cache = None
        self._segment_switch_distance_m = max(
            0.05, float(rospy.get_param("~path_segment_switch_distance_m", 2.8))
        )
        self._segment_short_progress_ratio = min(
            0.99,
            max(0.1, float(rospy.get_param("~path_segment_short_progress_ratio", 0.85))),
        )
        self._segment_next_lane_leadin_m = max(
            0.0, float(rospy.get_param("~path_segment_next_lane_leadin_m", 0.7))
        )
        self._segment_overlap_behind_m = max(
            0.0, float(rospy.get_param("~path_segment_overlap_behind_m", 0.3))
        )
        self._active_segment_goal_refresh_s = max(
            0.0, float(rospy.get_param("~active_segment_goal_refresh_s", 8.0))
        )
        self._active_segment_progress_epsilon_m = max(
            0.001, float(rospy.get_param("~active_segment_progress_epsilon_m", 0.1))
        )
        self._exec_max_linear = max(0.05, float(rospy.get_param("~path_exec_max_linear", 0.35)))
        self._exec_max_angular = max(0.1, float(rospy.get_param("~path_exec_max_angular", 0.9)))
        self._exec_k_linear = max(0.05, float(rospy.get_param("~path_exec_k_linear", 0.8)))
        self._exec_k_angular = max(0.05, float(rospy.get_param("~path_exec_k_angular", 1.5)))
        self._exec_active = False
        self._exec_goal_index = 0
        self._exec_last_send_time = 0.0
        self._exec_last_force_send_time = 0.0
        self._exec_goal_start_time = 0.0
        self._exec_publish_start_pose_once = False
        self._exec_region_order = []
        self._exec_region_index = -1
        self._exec_region_repeat_done = {}
        self._disc_follow_path_type = bool(rospy.get_param("~disc_follow_path_type", True))
        default_uturn_ratio = 0.80
        uturn_ratio = rospy.get_param("~disc_uturn_speed_ratio", default_uturn_ratio)
        if type(uturn_ratio) not in (int, float) or not 0 < uturn_ratio <= 1:
            rospy.logwarn("Invalid disc_uturn_speed_ratio %r, using %.2f", uturn_ratio, default_uturn_ratio)
            uturn_ratio = default_uturn_ratio
        self._disc_uturn_speed_ratio = uturn_ratio
        self._disc_travel_spin_enabled = bool(
            rospy.get_param("~disc_travel_spin_enabled", False)
        )
        self._disc_travel_speed_rpm = max(
            0,
            min(32767, int(rospy.get_param("~disc_travel_speed_rpm", 300))),
        )
        self._disc_lift_supported = bool(rospy.get_param("~disc_lift_supported", False))
        self._disc_last_mode = ""  # "cover" | "uturn" | "transition" | ""
        self._disc_auto_cover_desired = False
        self._disc_control = DiscControl(rospy.get_param("~disc_control", {}))
        self._init_pillar_grinding()
        self._disc_motion_guard_enabled = bool(rospy.get_param("~disc_motion_guard_enabled", True))
        self._disc_stop_linear_threshold = max(
            0.0, float(rospy.get_param("~disc_stop_linear_threshold", 0.01))
        )
        self._disc_stop_angular_threshold = max(
            0.0, float(rospy.get_param("~disc_stop_angular_threshold", 0.01))
        )
        self._disc_resume_linear_threshold = max(
            self._disc_stop_linear_threshold,
            float(rospy.get_param("~disc_resume_linear_threshold", 0.02)),
        )
        self._disc_resume_angular_threshold = max(
            self._disc_stop_angular_threshold,
            float(rospy.get_param("~disc_resume_angular_threshold", 0.03)),
        )
        self._disc_stop_hold_sec = max(0.1, float(rospy.get_param("~disc_stop_hold_sec", 1.0)))
        self._disc_switch_min_interval = max(
            0.0, float(rospy.get_param("~disc_switch_min_interval", 2.0))
        )
        self._disc_cmd_vel_stale_sec = max(
            0.1, float(rospy.get_param("~disc_cmd_vel_stale_sec", 1.0))
        )
        self._last_cmd_vel_time = 0.0
        self._last_cmd_vel_linear = 0.0
        self._last_cmd_vel_angular = 0.0
        self._disc_motion_guard_stopped = False
        self._disc_last_switch_time = 0.0
        self._task_stop_reason = ""
        self._last_task_result = {}
        # Task result color palette (repeat index -> color, BGR).
        self._task_result_palette_bgr = [
            (74, 201, 245),   # 1
            (90, 210, 120),   # 2
            (180, 170, 70),   # 3
            (220, 120, 70),   # 4
            (200, 90, 160),   # 5
            (160, 70, 210),   # 6
            (80, 80, 230),    # 7
        ]
        self._current_plan_scope = "single"
        self._task_bindings = {}
        self._task_execution_records = []
        self._active_task_execution_id = ""
        self._coverage = None
        self._task_trajectory_lock = threading.RLock()
        self._task_trajectory_sample_interval_sec = max(
            0.1,
            float(rospy.get_param("~task_trajectory_sample_interval_sec", 1.0)),
        )
        self._task_trajectory_default_max_points = max(
            1,
            int(rospy.get_param("~task_trajectory_default_max_points", 3600)),
        )
        self._task_trajectory_max_duration_sec = max(
            self._task_trajectory_sample_interval_sec,
            float(rospy.get_param("~task_trajectory_max_duration_sec", 14400.0)),
        )
        self._task_trajectory_max_samples = max(
            1,
            int(
                math.ceil(
                    self._task_trajectory_max_duration_sec
                    / self._task_trajectory_sample_interval_sec
                )
            ),
        )
        self._task_trajectory_max_points = max(
            self._task_trajectory_default_max_points,
            min(
                self._task_trajectory_max_samples,
                int(rospy.get_param("~task_trajectory_max_points", 14400)),
            ),
        )
        self._task_trajectory_next_sample_monotonic = 0.0
        self._task_obstacle_regions = {}
        self._task_obstacle_regions_lock = threading.RLock()
        self._map_registry = {}
        # Serialize lifecycle transitions with deletion of the active map.
        # SL-Link dispatch runs deletion separately so slow startup checks do
        # not starve it or unrelated commands.
        self._map_mode_delete_lock = threading.RLock()
        new_session(self)
        self._map_switching = False
        self._map_trial = None
        self._hot_pending = False
        self._navigation_refresh_pending = False
        self._max_chassis_run_speed = max(
            0.01,
            float(rospy.get_param("~max_chassis_run_speed", 0.2)),
        )
        default_run_speed = float(rospy.get_param("~default_chassis_run_speed", 0.2))
        self._navigation_speed_reconfigure_namespace = str(
            rospy.get_param(
                "~navigation_speed_reconfigure_namespace",
                "/move_base/TebLocalPlannerROS",
            )
        ).strip() or "/move_base/TebLocalPlannerROS"

        self._navigation_speed_reconfigure_parameter = str(
            rospy.get_param(
                "~navigation_speed_reconfigure_parameter",
                "max_vel_x",
            )
        ).strip() or "max_vel_x"
        
        self._navigation_speed_reconfigure_timeout = max(
            0.1,
            float(rospy.get_param("~navigation_speed_reconfigure_timeout", 1.0)),
        )
        self._navigation_speed_client = None
        self._navigation_speed_lock = threading.Lock()
        self._rpp_reconfigure_client = None
        self._rpp_reconfigure_lock = threading.Lock()
        self._costmap_reconfigure_clients = {}
        self._costmap_reconfigure_lock = threading.Lock()
        self._map_delete_require_remote_success = bool(
            rospy.get_param("~map_delete_require_remote_success", False)
        )
        self._chassis_settings = {
            "work_mode": 1,  # 1:auto, 2:manual
            "disc_speed_rpm": 1200,
            "run_speed": max(0.0, min(self._max_chassis_run_speed, default_run_speed)),
            "max_turn_speed_ratio": 1.0,
        }
        self._task_runtime_parameters = TaskRuntimeParameters()
        self._task_runtime_max_disc_speed_rpm = max(0, min(32767, int(
            rospy.get_param("~task_runtime_max_disc_speed_rpm", 1500)
        )))
        self._live_map_id = str(rospy.get_param("~live_map_id", DEFAULT_LIVE_MAP_ID)).strip() or DEFAULT_LIVE_MAP_ID
        self._active_map_id = self._live_map_id
        self._last_seen_map_id = ""
        runtime_base_param = rospy.get_param("~runtime_base_dir", "").strip()
        self._runtime_base_dir = (
            _resolve_runtime_path(runtime_base_param, os.getcwd())
            if runtime_base_param
            else _detect_runtime_base_dir()
        )
        self._metrics_exporter = None
        ros_log_dir = os.environ.get("GRINDER_RUN_LOG_DIR") or os.environ.get("ROS_LOG_DIR")
        managed_logs = FsPath(ros_log_dir) if ros_log_dir else None
        self._log_archives = LogArchives(
            managed_logs.parent if managed_logs and managed_run(managed_logs)
            else FsPath(self._runtime_base_dir) / "catkin_ws" / "logs",
            current=managed_logs,
        )
        self._field_log = RawLogWriter(os.path.join(ros_log_dir, "task_events.log")) if ros_log_dir else None
        self._last_disc_feedback_log = (None, 0.0)
        if bool(rospy.get_param("~metrics_export_enabled", True)):
            metrics_dir = rospy.get_param(
                "~metrics_export_dir",
                os.path.join(ros_log_dir, "metrics") if ros_log_dir else
                os.path.join(self._runtime_base_dir, "temp", "grinder_metrics"),
            )
            self._metrics_exporter = MetricsExporter(
                metrics, metrics_dir, "grinder_scheduler",
                interval_sec=rospy.get_param("~metrics_export_interval_sec", 10.0),
                logwarn=rospy.logwarn,
            )
            self._metrics_exporter.start()
        self._preview_max_edge_cap = max(64, int(rospy.get_param("~preview_max_edge_cap", PREVIEW_MAX_EDGE_CAP)))
        self._robot_config_yaml_path = _resolve_runtime_path(
            rospy.get_param("~robot_config_yaml_path", "catkin_ws/src/grinder_scheduler/config/scheduler.yaml"),
            self._runtime_base_dir,
        )
        self._costmap_common_config_yaml_path = _resolve_runtime_path(
            rospy.get_param(
                "~costmap_common_config_yaml_path",
                "catkin_ws/src/2-dnavigation-package/2dnavigation/teb_local_planner_tutorials/cfg/diff_drive/costmap_common_params.yaml",
            ),
            self._runtime_base_dir,
        )
        self._rpp_config_yaml_path = _resolve_runtime_path(
            rospy.get_param(
                "~rpp_config_yaml_path",
                "catkin_ws/src/2-dnavigation-package/2dnavigation/teb_local_planner_tutorials/cfg/diff_drive/rpp_local_planner_params.yaml",
            ),
            self._runtime_base_dir,
        )
        self._apply_base_laser_tf_params()
        self._initial_map_preview_enabled = bool(rospy.get_param("~initial_map_preview_enabled", False))
        self._initial_map_preview_saved = False
        self._initial_map_preview_dir = _resolve_runtime_path(
            rospy.get_param("~initial_map_preview_dir", "temp"),
            self._runtime_base_dir,
        )
        self._initial_map_preview_max_edge = self._sanitize_preview_edge(
            rospy.get_param("~initial_map_preview_max_edge", PREVIEW_MAX_EDGE_CAP),
            cap_edge=self._preview_max_edge_cap,
        )
        self._initial_map_preview_format = rospy.get_param("~initial_map_preview_format", "jpg")
        self._planned_path_preview_dir = _resolve_runtime_path(
            rospy.get_param("~planned_path_preview_dir", "temp"),
            self._runtime_base_dir,
        )
        self._planned_path_debug_dir = _resolve_runtime_path(
            rospy.get_param("~planned_path_debug_dir", "temp/path_debug"),
            self._runtime_base_dir,
        )
        self._planned_path_debug_enabled = bool(rospy.get_param("~planned_path_debug_enabled", False))
        self._planned_path_preview_max_edge = self._sanitize_preview_edge(
            rospy.get_param("~planned_path_preview_max_edge", PREVIEW_MAX_EDGE_CAP),
            cap_edge=self._preview_max_edge_cap,
        )
        self._planned_path_preview_format = rospy.get_param("~planned_path_preview_format", "jpg")
        self._planned_path_preview_save_on_plan = bool(
            rospy.get_param("~planned_path_preview_save_on_plan", False)
        )
        self._planned_path_preview_save_response_file = bool(
            rospy.get_param("~planned_path_preview_save_response_file", False)
        )
        self._preview_rga_enabled = bool(rospy.get_param("~preview_rga_enabled", False))
        self._preview_rga_backend = str(rospy.get_param("~preview_rga_backend", "auto") or "auto").strip().lower()
        if self._preview_rga_backend not in ("auto", "librga"):
            rospy.logwarn(
                "Invalid preview_rga_backend=%s, fallback to auto",
                self._preview_rga_backend,
            )
            self._preview_rga_backend = "auto"
        self._preview_rga_available = self._detect_preview_rga_available()
        if self._preview_rga_enabled:
            if self._preview_rga_available:
                rospy.logwarn(
                    "preview_rga_enabled=true and /dev/rga exists, but Python RGA render path is not wired yet; fallback to OpenCV."
                )
            else:
                rospy.logwarn(
                    "preview_rga_enabled=true but RGA device/backend is unavailable; fallback to OpenCV."
                )
        self._planned_path_preview_include_overlay = bool(rospy.get_param("~planned_path_preview_include_overlay", True))
        # Path preview annotation policy:
        # disable direction arrows / target index overlays to keep the preview clean.
        self._planned_path_preview_show_direction = False
        self._planned_path_preview_arrow_step = max(
            1, int(rospy.get_param("~planned_path_preview_arrow_step", 10))
        )
        self._planned_path_preview_arrow_len_px = max(
            4, int(rospy.get_param("~planned_path_preview_arrow_len_px", 12))
        )
        self._preview_snapshot_cache_key = None
        self._preview_snapshot_cache = None
        self._path_preview_payload_cache_key = None
        self._path_preview_payload_cache = None
        self._path_plan_request_cache_key = None
        self._path_plan_request_cache_path_version = 0
        self._path_preview_crop_cache_key = None
        self._path_preview_crop_cache_bbox = None
        self._path_preview_overlay_base_cache_key = None
        self._path_preview_overlay_base_cache = None
        self._task_config_auto_plan_enabled = bool(rospy.get_param("~task_config_auto_plan_enabled", False))
        requested_use_all = bool(rospy.get_param("~plan_use_all_work_regions", False))
        # Single-region planning policy:
        # even if param is set, enforce one work region per planning request.
        self._plan_use_all_work_regions = False
        if requested_use_all:
            rospy.logwarn("plan_use_all_work_regions is ignored: single-region planning mode is enforced.")
        self._reload_navigation_map_on_plan = bool(rospy.get_param("~reload_navigation_map_on_plan", True))
        self._persist_state_enabled = bool(rospy.get_param("~persist_state_enabled", True))
        # Runtime-task persistence switch:
        # False => task is realtime-only and must be re-sent by APP every launch.
        self._persist_runtime_task_state = bool(rospy.get_param("~persist_runtime_task_state", False))
        self._persist_state_dir = _resolve_runtime_path(
            rospy.get_param("~persist_state_dir", "temp/grinder_scheduler_state"),
            self._runtime_base_dir,
        )
        self._save_state_on_plan_success = bool(rospy.get_param("~save_state_on_plan_success", False))
        self._map_registry_state_file = os.path.join(self._persist_state_dir, "map_registry.json")
        self._task_registry_state_file = os.path.join(self._persist_state_dir, "task_registry.json")
        self._task_obstacle_regions_state_file = os.path.join(
            self._persist_state_dir,
            "task_obstacle_regions.json",
        )
        self._live_preview_enabled = bool(rospy.get_param("~live_preview_enabled", True))
        self._live_preview_hz = max(0.1, float(rospy.get_param("~live_preview_hz", 1.0)))
        self._live_preview_max_edge = self._sanitize_preview_edge(
            rospy.get_param("~live_preview_max_edge", PREVIEW_MAX_EDGE_CAP),
            cap_edge=self._preview_max_edge_cap,
        )
        self._live_preview_format = rospy.get_param("~live_preview_format", "jpg")
        self._live_preview_file = _resolve_runtime_path(
            rospy.get_param("~live_preview_file", "temp/aurora_map_preview_latest.jpg"),
            self._runtime_base_dir,
        )
        self._live_preview_next_time = 0.0
        self._live_map_enabled = bool(rospy.get_param("~live_map_enabled", True))
        self._live_map_hz = max(0.1, float(rospy.get_param("~live_map_hz", 1.0)))
        self._live_map_dir = _resolve_runtime_path(
            rospy.get_param("~live_map_dir", "temp/live_map"),
            self._runtime_base_dir,
        )
        self._live_map_yaml_name = rospy.get_param("~live_map_yaml_name", "map.yaml")
        self._live_map_image_name = rospy.get_param("~live_map_image_name", "map1.pgm")
        self._live_map_next_time = 0.0
        self._live_map_crop_to_free_space = bool(rospy.get_param("~live_map_crop_to_free_space", True))
        self._live_map_crop_margin_m = max(0.0, float(rospy.get_param("~live_map_crop_margin_m", 0.5)))
        self._live_map_cache_clear_mode = str(
            rospy.get_param("~live_map_cache_clear_mode", "all")
        ).strip().lower()
        if self._live_map_cache_clear_mode not in ("all", "memory_only"):
            self._live_map_cache_clear_mode = "all"
        self._live_map_align_to_initial_yaw = bool(
            rospy.get_param("~live_map_align_to_initial_yaw", True)
        )
        self._live_map_source_frame = str(rospy.get_param("~live_map_source_frame", "map")).strip() or "map"
        self._live_map_aligned_frame = str(rospy.get_param("~live_map_aligned_frame", "map_aligned")).strip() or "map_aligned"
        self._sl_link_input_points_frame = str(
            rospy.get_param("~sl_link_input_points_frame", self._live_map_source_frame)
        ).strip() or self._live_map_source_frame
        if self._sl_link_input_points_frame not in (self._live_map_source_frame, self._live_map_aligned_frame):
            rospy.logwarn(
                "Invalid sl_link_input_points_frame=%s, fallback to %s",
                self._sl_link_input_points_frame,
                self._live_map_source_frame,
            )
            self._sl_link_input_points_frame = self._live_map_source_frame
        self._live_map_align_yaw_timeout = max(
            0.01, float(rospy.get_param("~live_map_align_yaw_timeout", 0.05))
        )
        self._live_map_last_rotated_version = None
        self._live_map_last_rotated_yaw = None
        self._live_map_last_rotated_grid = None
        self._live_map_last_rotated_origin = None
        self._initial_pose_alignment_yaw = None
        self._live_map_app_rotation_deg = None
        self._live_map_rotation_alignment_delta_deg = None
        self._tf_buffer = None
        self._tf_listener = None
        if self._live_map_align_to_initial_yaw and tf2_ros is not None:
            try:
                self._tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
                self._tf_listener = tf2_ros.TransformListener(self._tf_buffer)
            except Exception as exc:
                rospy.logwarn("Failed to init tf2 listener for live map alignment: %s", exc)
                self._tf_buffer = None
                self._tf_listener = None
        self._saved_map_thumb_max_edge = max(64, int(rospy.get_param("~saved_map_thumb_max_edge", 192)))
        self._saved_map_thumb_jpeg_quality = max(30, min(95, int(rospy.get_param("~saved_map_thumb_jpeg_quality", 70))))
        self._map_publications = MapPublicationStore(
            self._persist_state_dir, rospy.get_param("~platform_project_id", ""),
            rospy.get_param("~mqtt_dev_code", ""))
        self._map_publications.enabled = bool(rospy.get_param("~map_publications_enabled", False))
        if self._map_publications.enabled and not (self._persist_state_enabled and self._map_publications.device):
            raise ValueError("map_publications_enabled requires persist_state_enabled and mqtt_dev_code")
        self._map_activation_enabled = bool(rospy.get_param("~map_activation_enabled", True))
        self._task_snapshots_enabled = (self._persist_state_enabled and self._map_activation_enabled and
                                        bool(self._map_publications.device) and
                                        bool(rospy.get_param("~task_snapshots_enabled", False)))
        self._candidate_task = self._starting_snapshot = self._snapshot_execution = None
        self._start_journal = task_snapshot.StartJournal(self._persist_state_dir) if self._persist_state_enabled else None
        self._map_catalog_max_items = max(1, int(rospy.get_param("~map_catalog_max_items", 200)))
        self._map_catalog_include_thumbnails = bool(rospy.get_param("~map_catalog_include_thumbnails", True))
        self._map_catalog_max_thumbnail_b64_total = max(
            0, int(rospy.get_param("~map_catalog_max_thumbnail_b64_total", 512000))
        )
        self._last_manual_enable_try = 0.0
        self._manual_wheel_radius_m = max(
            1e-6,
            float(rospy.get_param("/chassis_driver/cmd_vel_wheel_radius_m", 0.1)),
        )
        self._manual_gear_ratio = max(
            1e-6,
            float(rospy.get_param("/chassis_driver/cmd_vel_gear_ratio", 60.0)),
        )
        self._manual_speed_scale = max(
            1e-6,
            float(rospy.get_param("/chassis_driver/cmd_vel_scale", 1.0)),
        )
        self._manual_max_abs_wheel_rpm = max(
            1,
            int(abs(float(rospy.get_param("/chassis_driver/cmd_vel_max_abs_wheel_rpm", 1500.0)))),
        )
        self._manual_reverse_guard_sec = max(0.0, float(rospy.get_param("~manual_reverse_guard_sec", 0.3)))
        self._manual_reverse_ramp_sec = max(0.1, float(rospy.get_param("~manual_reverse_ramp_sec", 0.3)))
        self._manual_reverse_until = 0.0
        self._manual_drive_transition = None
        self._manual_last_left_cmd = 0
        self._manual_last_right_cmd = 0
        self._manual_drive_lock = threading.Lock()
        from grinder_scheduler.manual_delivery import ManualDelivery
        self._manual_delivery = ManualDelivery()
        self._manual_command_timeout_sec = max(
            0.1,
            float(rospy.get_param("~manual_command_timeout_sec", 1.0)),
        )
        self._manual_last_command_monotonic = 0.0
        self._manual_command_active = False
        self._map_request_encoding = str(rospy.get_param("~map_request_encoding", "png")).strip().lower()
        self._nav_map_yaml_path = _resolve_runtime_path(
            rospy.get_param(
                "~navigation_map_yaml_path",
                "catkin_ws/src/2-dnavigation-package/2dnavigation/teb_local_planner_tutorials/maps/map.yaml",
            ),
            self._runtime_base_dir,
        )
        self._localization_backend = str(
            rospy.get_param("~localization_backend", "super_lio")
        ).strip().lower()
        if self._localization_backend != "super_lio":
            raise RuntimeError("only localization_backend=super_lio is supported")
        self._super_lio_map_root = os.path.abspath(os.path.expanduser(
            str(rospy.get_param("~super_lio_map_root", "/home/neardi/work/Grinder/maps"))
        ))
        self._super_lio_service_timeout_sec = max(
            1.0, float(rospy.get_param("~super_lio_service_timeout_sec", 30.0))
        )
        self._super_lio_start_mapping_service = "/super_lio_mode/start_mapping"
        self._super_lio_save_map_service = "/super_lio_mode/save_map"
        self._super_lio_start_localization_service = "/super_lio_mode/start_localization"
        self._super_lio_stop_service = "/super_lio_mode/stop"
        self._super_lio_status_service = "/super_lio_mode/get_status"
        self._super_lio_start_mapping_proxy = None
        self._super_lio_save_map_proxy = None
        self._super_lio_start_localization_proxy = None
        self._super_lio_stop_proxy = None
        self._super_lio_status_proxy = None
        self._localization_heartbeat_timeout_sec = 0.5
        self._super_lio_set_initial_pose_proxy = None
        self._initial_pose_position_variance = max(
            0.0, float(rospy.get_param("~initial_pose_position_variance", 0.25))
        )
        self._initial_pose_yaw_variance = max(
            0.0, float(rospy.get_param("~initial_pose_yaw_variance", 0.06853891945200942))
        )
        self._clear_costmaps_proxy = None
        self._change_map_service = rospy.get_param("~change_map_service", "/change_map")
        self._radar_system_status_topic = rospy.get_param(
            "~radar_system_status_topic",
            "/slamware_ros_sdk_server_node/system_status",
        )
        self._radar_relocalization_status_topic = rospy.get_param(
            "~radar_relocalization_status_topic",
            "/slamware_ros_sdk_server_node/relocalization_status",
        )
        self._radar_system_status_lock = threading.Lock()
        self._radar_system_status_available = False
        self._radar_system_status = ""
        self._radar_system_status_timestamp_ns = 0
        self._radar_relocalization_status_lock = threading.Lock()
        self._radar_relocalization_raw_available = False
        self._radar_relocalization_raw_status = ""
        self._radar_relocalization_raw_timestamp_ns = 0
        self._radar_relocalization_aggregate_status = "idle"
        self._radar_relocalization_aggregate_timestamp_ns = 0
        self._change_map_proxy = None

        self._map_payload_builder = MapPayloadBuilder(metrics=metrics)
        self._map_preview_grayscale = bool(rospy.get_param("~map_preview_grayscale", False))
        self.map_service = MapService()
        self._draw_region_id_on_preview = bool(rospy.get_param("~draw_region_id_on_preview", True))
        self._draw_region_label_on_preview = bool(rospy.get_param("~draw_region_label_on_preview", True))
        self.map_service.set_draw_region_id_on_preview(self._draw_region_id_on_preview)
        self.map_service.set_draw_region_label_on_preview(self._draw_region_label_on_preview)
        self.map_service.configure_preview_rga(
            self._preview_rga_enabled,
            self._preview_rga_backend,
            self._preview_rga_available,
        )
        self.ros_data_bridge = RosDataBridge(
            image_inputs_enabled=bool(rospy.get_param("~image_inputs_enabled", False)),
            map_topic=rospy.get_param("~map_topic", "/slamware_ros_sdk_server_node/map"),
            odom_topic=rospy.get_param("~odom_topic", "/slamware_ros_sdk_server_node/odom"),
            left_image_topic=rospy.get_param("~left_image_topic", "/slamware_ros_sdk_server_node/left_image_raw"),
            right_image_topic=rospy.get_param("~right_image_topic", "/slamware_ros_sdk_server_node/right_image_raw"),
            first_frame_save_dir=_resolve_runtime_path(
                rospy.get_param("~first_frame_save_dir", "temp"),
                self._runtime_base_dir,
            ),
            save_first_frame_on_startup=bool(rospy.get_param("~save_first_frame_on_startup", False)),
            use_depth_colorized_image=rospy.get_param("~use_depth_colorized_image", True),
            depth_image_colorized_topic=rospy.get_param("~depth_image_colorized_topic", "/slamware_ros_sdk_server_node/depth_image_colorized"),
            localization_quality_position_reference_m=rospy.get_param(
                "~localization_quality_position_reference_m", 0.1
            ),
            localization_quality_heading_reference_deg=rospy.get_param(
                "~localization_quality_heading_reference_deg", 10.0
            ),
            localization_quality_unavailable_variance=rospy.get_param(
                "~localization_quality_unavailable_variance", 1.0e6
            ),
        )
        # State loading may rebuild an offline MapService and query the bridge.
        # The bridge must therefore exist before persisted state is restored.
        if self._persist_state_enabled:
            from grinder_scheduler.map_restore import recover
            from grinder_scheduler.map_trial import resume_interrupted
            self._recover_maps_before_startup(recover, resume_interrupted)
        else:
            self._map_publications.check_recovery_identity()
        self._load_local_state()
        self._work_time_statistics = WorkTimeStatistics(
            os.path.join(self._persist_state_dir, "work_time_statistics.json"),
            self._task_registry_state_file,
        )
        self.planner = PlannerAdapter(
            _resolve_runtime_path(
                rospy.get_param("~planner_script_path", "third_party/path_planner/mst27/mst27.py"),
                self._runtime_base_dir,
            )
        )
        stream_name = str(rospy.get_param("~stream_name", "auto") or "").strip()
        if not stream_name or stream_name.lower() == "auto":
            stream_name = str(rospy.get_param("~mqtt_dev_code", "grinder_main") or "grinder_main").strip()
        stream_push_url = str(rospy.get_param("~stream_url", "") or "").replace("{stream}", stream_name)
        stream_play_url = str(rospy.get_param("~stream_play_url", "") or "").replace("{stream}", stream_name)
        self.media_streamer = FFmpegMediaStreamer(
            stream_url=stream_push_url,
            play_url=stream_play_url,
            fps=rospy.get_param("~stream_fps", 10),
            width=rospy.get_param("~stream_width", 640),
            bitrate_kbps=rospy.get_param("~stream_bitrate_kbps", 800),
            keyframe_interval=rospy.get_param("~stream_keyframe_interval", 20),
            enabled=rospy.get_param("~stream_enabled", False),
        )
        self.local_stream_server = LocalRtspStreamServer(
            host=rospy.get_param("~local_rtsp_host", "0.0.0.0"),
            public_host=rospy.get_param("~local_rtsp_public_host", "auto"),
            port=rospy.get_param("~local_rtsp_port", 8554),
            fps=rospy.get_param("~local_rtsp_fps", 12),
            width=rospy.get_param("~local_rtsp_width", 960),
            enabled=rospy.get_param("~local_rtsp_enabled", False),
            start_server=rospy.get_param("~local_rtsp_start_server", True),
            preferred_encoder=str(rospy.get_param("~local_rtsp_encoder", "auto")).strip().lower(),
            bitrate_kbps=rospy.get_param("~local_rtsp_bitrate_kbps", 800),
            keyframe_interval=rospy.get_param("~local_rtsp_keyframe_interval", 15),
            mediamtx_path=_resolve_runtime_path(
                rospy.get_param("~local_rtsp_mediamtx_path", "tools/mediamtx/mediamtx"),
                self._runtime_base_dir,
            ),
            log_dir=_resolve_runtime_path(
                rospy.get_param("~local_rtsp_log_dir", os.path.join(ros_log_dir, "rtsp") if ros_log_dir else "temp"),
                self._runtime_base_dir,
            ),
        )
        self._local_rtsp_max_frame_age = max(0.1, float(rospy.get_param("~local_rtsp_max_frame_age", 0.4)))
        self.local_stream_server.start()

        self._global_plan_topic = rospy.get_param("~global_plan_topic", "/grinder/GlobalPlanner/plan")
        self.global_plan_pub = rospy.Publisher(self._global_plan_topic, Path, queue_size=1, latch=True)
        self.active_segment_plan_pub = rospy.Publisher(
            self._active_segment_plan_topic, Path, queue_size=1, latch=True
        )
        self._nav_watch = NavigationWatch(self._active_segment_goal_refresh_s,
                                          rospy.get_param("~navigation_recovery", {}))
        self._action_goal_pub = None
        if self._exec_goal_topic == "/move_base_simple/goal" and self._nav_watch.enabled:
            from move_base_msgs.msg import MoveBaseActionGoal, MoveBaseActionResult
            self._action_goal_type = MoveBaseActionGoal
            self._action_goal_pub = rospy.Publisher("/move_base/goal", MoveBaseActionGoal, queue_size=1)
            rospy.Subscriber("/move_base/result", MoveBaseActionResult, self._nav_watch.result, queue_size=10)
        self.goal_pub = rospy.Publisher(self._exec_goal_topic, PoseStamped, queue_size=10)
        self.move_base_cancel_pub = rospy.Publisher("/move_base/cancel", GoalID, queue_size=1)
        self.task_enable_pub = rospy.Publisher(self._task_enable_topic, Bool, queue_size=10, latch=True)
        self.status_pub = rospy.Publisher("/scheduler/status", SchedulerStatus, queue_size=10)
        self.preview_meta_pub = rospy.Publisher("/scheduler/map_preview_metadata", MapPreviewMetadata, queue_size=10, latch=True)
        self.diagnostics_pub = rospy.Publisher("/diagnostics", DiagnosticArray, queue_size=10)

        self.wheel_cmd_pub = rospy.Publisher("/chassis/wheel_speed_cmd", WheelSpeedCommand, queue_size=1, tcp_nodelay=True)
        self.disc_speed_pub = rospy.Publisher("/chassis/disc_speed_cmd", Int16, queue_size=10)
        self.disc_enable_pub = rospy.Publisher("/chassis/disc_enable_cmd", Bool, queue_size=10)
        self.work_mode_pub = rospy.Publisher("/chassis/work_mode_cmd", UInt16, queue_size=10)
        self.disc_lift_pub = rospy.Publisher("/chassis/disc_lift_cmd", UInt16, queue_size=10)
        self.light_pub = rospy.Publisher("/chassis/light_cmd", Bool, queue_size=10)
        self.chassis_emergency_stop_pub = rospy.Publisher("/chassis/emergency_stop", Bool, queue_size=1)
        self.control_activity_pub = rospy.Publisher("/scheduler/control_activity", String, queue_size=1)
        self._indicator_emergency = EmergencyIndicatorSource(
            "/scheduler", "~/.ros/grinder_indicator/scheduler_emergency.json"
        )

        if self._motion.latched:
            self._indicator_emergency.observe()
        safe_data = lambda msg: not bool(msg.data)
        safe_wheels = lambda msg: msg.left_wheel_speed == 0 and msg.right_wheel_speed == 0
        for name, safe in (("task_enable_pub", safe_data), ("disc_speed_pub", safe_data),
                           ("disc_enable_pub", safe_data), ("wheel_cmd_pub", safe_wheels),
                           ("work_mode_pub", lambda msg: False), ("disc_lift_pub", lambda msg: False),
                           ("goal_pub", lambda msg: False), ("global_plan_pub", lambda msg: False),
                           ("active_segment_plan_pub", lambda msg: False)):
            setattr(self, name, GuardedPublisher(getattr(self, name), self._motion, safe))
        self._disc_request = {}
        self.disc_enable_pub = DiscEventPublisher(self, self.disc_enable_pub, "requested_enable")
        self.disc_speed_pub = DiscEventPublisher(self, self.disc_speed_pub, "requested_rpm")
        self.motion_safety_pub = rospy.Publisher("/scheduler/motion_safety", String, queue_size=1, latch=True)
        self._restore_indicator_reset()
        rospy.Service("/scheduler/reset_emergency_stop", Trigger, self._reset_emergency_stop)
        rospy.Subscriber("/chassis/motion_safety", String, self._driver_motion_safety, queue_size=1)
        self._emergency_status_timer = rospy.Timer(rospy.Duration(0.5), self._emergency_status_tick)
        rospy.Subscriber("/chassis/status", ChassisStatus, self._chassis_status_callback, queue_size=10)
        rospy.Subscriber("/chassis/wheel_speed_state", WheelSpeedState, self._wheel_speed_state_callback, queue_size=10)
        rospy.Subscriber(
            self._wheel_odom_topic,
            Odometry,
            self._wheel_odom_callback,
            queue_size=10,
            tcp_nodelay=True,
        )
        rospy.Subscriber("/cmd_vel", Twist, self._cmd_vel_callback, queue_size=10)
        rospy.Subscriber("/rpp/line_corner_activity", PointStamped,
                         self._rpp_line_corner_callback, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber(
            self._collision_imminent_topic,
            Bool,
            self._collision_imminent_callback,
            queue_size=10,
        )
        rospy.Subscriber(
            "/super_lio/localization_status", DiagnosticArray,
            self._localization_status_callback, queue_size=1,
        )
        self._expansion = None
        if (self._map_activation_enabled and self._map_publications.enabled
                and rospy.get_param("~super_lio_expansion_validation", False) is True
                and rospy.get_param("~super_lio_expansion_sessions", False) is True):
            self._expansion = map_expansion.Expansion(self,
                rospy.get_param("~super_lio_expansion_publication", False) is True)
            self._expansion.local_tracking = rospy.get_param("~super_lio_expansion_local_tracking", False) is True
            self._expansion.free_space = rospy.get_param("~super_lio_expansion_free_space", False) is True
            self._expansion.automatic = rospy.get_param("~super_lio_expansion_automatic", False) is True
            self._expansion.hot = rospy.get_param("~super_lio_expansion_hot", False) is True
            threading.Thread(target=self._expansion_watch, daemon=True).start()
        if self._map_publications.enabled:
            threading.Thread(target=self._trial_watch, daemon=True).start()
        self._expansion_sample = None
        if rospy.get_param("~super_lio_expansion_validation", False) is True:
            rospy.Subscriber("/super_lio/validation/status", String,
                             self._expansion_status_callback, queue_size=1)
        self._localization_watchdog_timer = rospy.Timer(
            rospy.Duration(0.1), self._localization_watchdog_tick
        )
        rospy.Service("~plan_now", Trigger, self._handle_plan_now)

        self.enable_service = rospy.ServiceProxy("/chassis/enable", EnableChassis)

        self.sl_link_server = SlLinkAServer(
            sdk_dir=_resolve_runtime_path(
                rospy.get_param("~sl_linka_python_sdk_dir", "third_party/sl_linka/sdk/python"),
                self._runtime_base_dir,
            ),
            host=rospy.get_param("~sl_linka_host", "0.0.0.0"),
            port=rospy.get_param("~sl_linka_port", 8002),
            control_port=rospy.get_param("~sl_linka_control_port", 8003),
            session_timeout_sec=rospy.get_param("~sl_linka_session_timeout_sec", 3.0),
            manual_timeout_sec=self._manual_command_timeout_sec,
            bulk_bytes_per_sec=rospy.get_param("~sl_linka_bulk_bytes_per_sec", 1048576),
            bulk_manual_bytes_per_sec=rospy.get_param("~sl_linka_bulk_manual_bytes_per_sec", 262144),
            bulk_burst_bytes=rospy.get_param("~sl_linka_bulk_burst_bytes", 8192),
            data_send_timeout_sec=rospy.get_param("~sl_linka_data_send_timeout_sec", 2.0),
            control_send_timeout_sec=rospy.get_param("~sl_linka_control_send_timeout_sec", 1.0),
            callback_handler=self,
            tls=rospy.get_param("~sl_linka_tls", {}),
            rx_diagnostic_logging=rospy.get_param("~sl_linka_rx_diagnostic_logging", False),
            rx_sample_interval_sec=rospy.get_param("~sl_linka_rx_sample_interval_sec", 1.0),
            rx_stats_interval_sec=rospy.get_param("~sl_linka_rx_stats_interval_sec", 60.0),
            metrics_registry=metrics,
        )
        self.sl_link_server.start()

        platform_password = str(rospy.get_param("~platform_password", "") or "").strip()
        if not platform_password:
            platform_password = os.environ.get("GRINDER_PLATFORM_PASSWORD", "").strip()
        self.platform_file_sync = PlatformFileSync(
            platform_base_url=rospy.get_param("~platform_base_url", ""),
            publication_query_path=rospy.get_param("~map_publication_query_path", ""),
            publication_commit_path=rospy.get_param("~map_publication_commit_path", ""),
            username=rospy.get_param("~platform_username", ""),
            password=platform_password,
            configured_project_id=rospy.get_param("~platform_project_id", ""),
            file_base_url=rospy.get_param("~file_server_base_url", ""),
            remote_root_name=rospy.get_param("~file_remote_root_name", "GrinderProject"),
            enabled=rospy.get_param("~file_upload_on_map_save", False),
            timeout_sec=rospy.get_param("~platform_http_timeout_sec", 30.0),
            map_delete_retry_sec=rospy.get_param("~map_delete_retry_sec", 30.0),
            map_delete_retry_max_sec=rospy.get_param("~map_delete_retry_max_sec", 1800.0),
            pending_delete_path=os.path.join(
                self._persist_state_dir,
                "pending_remote_map_deletes.json",
            ),
        )
        if self._map_publications.enabled:
            self.platform_file_sync.publications = self._map_publications
        self.platform_file_sync.start()
        self._map_publications.sync_enabled = self.platform_file_sync.enabled

        mqtt_username = str(rospy.get_param("~mqtt_username", "") or "").strip()
        mqtt_password = str(rospy.get_param("~mqtt_password", "") or "").strip()
        if not mqtt_username:
            mqtt_username = os.environ.get("MQTT_USERNAME", os.environ.get("MQTT_ACCESS_KEY", "")).strip()
        if not mqtt_password:
            mqtt_password = os.environ.get("MQTT_PASSWORD", os.environ.get("MQTT_ACCESS_SECRET", "")).strip()
        self.mqtt_reporter = MqttDeviceReporter(
            enabled=rospy.get_param("~mqtt_enabled", False),
            broker_host=rospy.get_param("~mqtt_broker_host", "localhost"),
            broker_port=rospy.get_param("~mqtt_broker_port", 1883),
            dev_code=rospy.get_param("~mqtt_dev_code", ""),
            username=mqtt_username,
            password=mqtt_password,
            status_provider=self._mqtt_status_snapshot,
            keepalive_sec=rospy.get_param("~mqtt_keepalive_sec", 60),
            qos=rospy.get_param("~mqtt_qos", 1),
            status_period_sec=rospy.get_param("~mqtt_status_period_sec", 3.0),
            network_latency_enabled=rospy.get_param("~mqtt_network_latency_enabled", False),
            network_latency_period_sec=rospy.get_param("~mqtt_network_latency_period_sec", 5.0),
            network_latency_timeout_ms=rospy.get_param("~mqtt_network_latency_timeout_ms", 1000),
        )
        self.mqtt_reporter.start()

        tick_hz = max(1.0, float(rospy.get_param("~scheduler_tick_hz", 5.0)))
        stream_push_hz = max(5.0, float(rospy.get_param("~stream_push_hz", 20.0)))
        self._system_health = SystemHealthSampler(disk_path=_detect_runtime_base_dir())
        self.timer = rospy.Timer(rospy.Duration(1.0 / tick_hz), self._tick)
        self.stream_timer = rospy.Timer(rospy.Duration(1.0 / stream_push_hz), self._stream_tick)
        self.active_segment_timer = rospy.Timer(
            rospy.Duration(1.0 / self._active_segment_publish_hz),
            self._publish_active_segment_tick,
        )
        self.manual_drive_watchdog_timer = rospy.Timer(
            rospy.Duration(0.05),
            self._manual_drive_watchdog_tick,
        )
        # Default: do not allow chassis to consume /cmd_vel until task starts.
        self.task_enable_pub.publish(Bool(data=False))

    def _set_cmd_vel_forward_runtime_active(self, enabled, publish_zero=False, reason=""):
        # Compatibility wrapper: runtime task control now uses /chassis/task_enable.
        with self._motion.lock:
            if enabled:
                self._motion.check()
                grinding = getattr(self, "_pillar_grinding", None)
                if self._disc_control.waiting or (grinding is not None and grinding.hold_started is not None):
                    return
            enabled = bool(enabled)
            changed = (self._task_enable_runtime_active != enabled)
            if changed or not enabled:
                self._task_enable_runtime_active = enabled
                self.task_enable_pub.publish(Bool(data=enabled))
                if not enabled and getattr(self, "_nav_watch", None) is not None and reason in (
                        "task_pause", "task_stop", "task_complete", "scheduler_error", "task_replan",
                        "disc_start_check"):
                    previous = self._nav_watch.cancel()
                    if previous and self._action_goal_pub is not None:
                        self.move_base_cancel_pub.publish(GoalID(id=previous))
                rospy.loginfo(
                    "task_enable runtime %s%s",
                    "enabled" if enabled else "disabled",
                    (" reason={}".format(reason) if reason else ""),
                )

    def _stream_tick(self, _event):
        left, right, left_stamp, right_stamp = self.ros_data_bridge.get_latest_frames()
        now = rospy.Time.now()
        max_age = rospy.Duration.from_sec(self._local_rtsp_max_frame_age)
        if left is not None and left_stamp and left_stamp != rospy.Time(0):
            if now > left_stamp and (now - left_stamp) > max_age:
                rospy.logwarn_throttle(
                    2.0,
                    "Drop stale left frame for RTSP: age=%.3fs (max=%.3fs)",
                    (now - left_stamp).to_sec(),
                    self._local_rtsp_max_frame_age,
                )
                left = None
        if right is not None and right_stamp and right_stamp != rospy.Time(0):
            if now > right_stamp and (now - right_stamp) > max_age:
                rospy.logwarn_throttle(
                    2.0,
                    "Drop stale right frame for RTSP: age=%.3fs (max=%.3fs)",
                    (now - right_stamp).to_sec(),
                    self._local_rtsp_max_frame_age,
                )
                right = None
        if left is not None:
            self.local_stream_server.push_frame("left", left)
            # SRS uses the same left camera source as TileCarrier.
            self.media_streamer.push_frames(left, None)
        if right is not None:
            self.local_stream_server.push_frame("right", right)

    def _publish_path_to_navigation(self, publish_goal=False, reason=""):
        try:
            if self.current_path is None or self.current_path.nav_path is None or not self.current_path.nav_path.poses:
                return
            msg = self._build_navigation_path_for_move_base()
            self.global_plan_pub.publish(msg)
            if publish_goal:
                self._publish_path_endpoint_goal(reason=reason or "sync_with_global_plan")
            rospy.loginfo_throttle(2.0, "Published planned path to navigation: points=%d", len(msg.poses))
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "Failed to publish path to navigation: %s", exc)

    @motion_action(cancel_result=None, replace=False)
    def _publish_active_segment_tick(self, _event):
        if self.state != SchedulerState.RUNNING or not self._exec_active:
            return
        self._publish_active_segment_plan(reason="timer")

    def _reset_active_segment_state(self):
        self._active_segment_plan_cache = None
        self._path_arc_lengths = []
        self._disc_uturn_corners = []
        self._active_segments = []
        self._active_segment_index = 0
        self._active_segment_start_s = 0.0
        self._active_segment_last_progress_s = 0.0
        self._active_segment_stall_progress_s = 0.0
        self._active_segment_last_progress_update_time = time.time()
        self._active_segment_last_switch_time = 0.0
        self._active_segment_goal_sent_index = -1

    def _path_cumulative_lengths(self, points):
        lengths = []
        total = 0.0
        prev = None
        for point in list(points or []):
            x = float(point.get("x", 0.0))
            y = float(point.get("y", 0.0))
            if prev is not None:
                total += math.hypot(x - prev[0], y - prev[1])
            lengths.append(float(total))
            prev = (x, y)
        return lengths

    def _ensure_path_arc_lengths(self):
        if self.current_path is None or not self.current_path.points:
            self._path_arc_lengths = []
            return []
        if len(self._path_arc_lengths) != len(self.current_path.points):
            self._path_arc_lengths = self._path_cumulative_lengths(self.current_path.points)
        return self._path_arc_lengths

    def _index_at_arc_length(self, target_s):
        path_s = self._ensure_path_arc_lengths()
        if not path_s:
            return 0
        target_s = float(target_s)
        return max(0, min(len(path_s) - 1, int(bisect.bisect_left(path_s, target_s))))

    def _build_path_direction_runs(self):
        runs = []
        if self.current_path is None or not self.current_path.points:
            return runs
        points = self.current_path.points
        path_s = self._ensure_path_arc_lengths()
        n = len(points)
        cursor = 0
        cached_xy = [(float(p.get("x", 0.0)), float(p.get("y", 0.0))) for p in points]
        while cursor < n:
            end_idx = self._resolve_straight_segment_end_index(cursor)
            end_idx = max(cursor, min(n - 1, int(end_idx)))
            runs.append(
                {
                    "start": int(cursor),
                    "end": int(end_idx),
                    "goal": int(end_idx),
                    "path_type": str(points[cursor].get("path_type", "") or ""),
                    "length": self._segment_length(cached_xy, cursor, end_idx),
                    "yaw": self._segment_yaw(cached_xy, cursor, end_idx),
                    "start_s": float(path_s[cursor]) if path_s else 0.0,
                    "end_s": float(path_s[end_idx]) if path_s else 0.0,
                }
            )
            if end_idx >= n - 1:
                break
            # Adjacent edge runs share their boundary vertex. Advancing past
            # it would omit a whole edge in a sparse corner-only path.
            cursor = end_idx if end_idx > cursor else cursor + 1
        return runs

    def _rebuild_active_segments(self):
        self._active_segment_plan_cache = None
        self._active_segments = []
        self._disc_uturn_corners = []
        self._active_segment_index = 0
        self._active_segment_start_s = 0.0
        self._active_segment_last_progress_s = 0.0
        self._active_segment_stall_progress_s = 0.0
        self._active_segment_last_progress_update_time = time.time()
        self._active_segment_last_switch_time = 0.0
        self._active_segment_goal_sent_index = -1
        if self.current_path is None or not self.current_path.points:
            self._path_arc_lengths = []
            return
        points = self.current_path.points
        path_s = self._path_cumulative_lengths(points)
        self._path_arc_lengths = path_s
        if len(points) == 1:
            self._active_segments = [
                {
                    "run_pos": 0,
                    "start_index": 0,
                    "end_index": 0,
                    "start_s": 0.0,
                    "end_s": 0.0,
                    "length": 0.0,
                }
            ]
            return

        runs = self._build_path_direction_runs()
        self._disc_uturn_corners = self._build_disc_uturn_corners(runs)
        if not runs:
            self._active_segments = [
                {
                    "run_pos": 0,
                    "start_index": 0,
                    "end_index": len(points) - 1,
                    "start_s": 0.0,
                    "end_s": float(path_s[-1]),
                    "length": float(path_s[-1]),
                }
            ]
            return

        turn_positions = set()
        for pos in range(len(runs)):
            try:
                if self._should_insert_corner_mid(runs, pos):
                    turn_positions.add(pos)
            except Exception:
                pass

        for pos, run in enumerate(runs):
            if pos in turn_positions:
                continue
            start_s = float(run.get("start_s", 0.0))
            end_s = float(run.get("end_s", start_s))
            end_index = int(run.get("end", 0))
            if pos + 1 < len(runs):
                next_run = runs[pos + 1]
                if pos + 1 in turn_positions:
                    end_s = float(next_run.get("end_s", end_s))
                    end_index = int(next_run.get("end", end_index))
                    if pos + 2 < len(runs):
                        lead_run = runs[pos + 2]
                        lead_start_s = float(lead_run.get("start_s", end_s))
                        lead_end_s = float(lead_run.get("end_s", lead_start_s))
                        end_s = min(lead_end_s, lead_start_s + float(self._segment_next_lane_leadin_m))
                        end_index = self._index_at_arc_length(end_s)
                else:
                    lead_start_s = float(next_run.get("start_s", end_s))
                    lead_end_s = float(next_run.get("end_s", lead_start_s))
                    if lead_end_s > lead_start_s:
                        end_s = min(lead_end_s, lead_start_s + float(self._segment_next_lane_leadin_m))
                        end_index = self._index_at_arc_length(end_s)
            if end_s <= start_s + 1e-6 and int(run.get("end", 0)) < len(points) - 1:
                continue
            self._active_segments.append(
                {
                    "run_pos": int(pos),
                    "start_index": int(run.get("start", 0)),
                    "end_index": int(end_index),
                    "start_s": float(start_s),
                    "end_s": float(end_s),
                    "length": max(0.0, float(end_s) - float(start_s)),
                }
            )

        if not self._active_segments:
            self._active_segments = [
                {
                    "run_pos": 0,
                    "start_index": 0,
                    "end_index": len(points) - 1,
                    "start_s": 0.0,
                    "end_s": float(path_s[-1]),
                    "length": float(path_s[-1]),
                }
            ]
        rospy.loginfo("Active path segments rebuilt: count=%d", len(self._active_segments))

    def _interpolate_path_point_at_s(self, target_s):
        points = self.current_path.points if self.current_path is not None else []
        path_s = self._ensure_path_arc_lengths()
        if not points:
            return {}
        if len(points) == 1 or not path_s:
            return dict(points[0])
        target_s = max(0.0, min(float(target_s), float(path_s[-1])))
        if target_s >= float(path_s[-1]):
            return dict(points[-1])
        idx = max(0, min(len(points) - 2, bisect.bisect_right(path_s, target_s) - 1))
        while idx + 1 < len(path_s) - 1 and target_s > float(path_s[idx + 1]) + 1e-9:
            idx += 1
        s0 = float(path_s[idx])
        s1 = float(path_s[idx + 1])
        denom = max(1e-9, s1 - s0)
        ratio = max(0.0, min(1.0, (target_s - s0) / denom))
        base = dict(points[idx + 1] if ratio >= 1.0 - 1e-12 else points[idx])
        x0 = float(points[idx].get("x", 0.0))
        y0 = float(points[idx].get("y", 0.0))
        x1 = float(points[idx + 1].get("x", 0.0))
        y1 = float(points[idx + 1].get("y", 0.0))
        base["x"] = x0 + (x1 - x0) * ratio
        base["y"] = y0 + (y1 - y0) * ratio
        if "row" in points[idx] and "row" in points[idx + 1]:
            base["row"] = float(points[idx].get("row", 0.0)) + (
                float(points[idx + 1].get("row", 0.0)) - float(points[idx].get("row", 0.0))
            ) * ratio
        if "col" in points[idx] and "col" in points[idx + 1]:
            base["col"] = float(points[idx].get("col", 0.0)) + (
                float(points[idx + 1].get("col", 0.0)) - float(points[idx].get("col", 0.0))
            ) * ratio
        base["point_type"] = "segment_boundary"
        base["index"] = min(len(points) - 1, bisect.bisect_right(path_s, target_s) - 1)
        return base

    def _slice_path_points_by_arc(self, start_s, end_s):
        points = self.current_path.points if self.current_path is not None else []
        path_s = self._ensure_path_arc_lengths()
        if not points:
            return []
        if not path_s:
            return [dict(p) for p in points]
        start_s = max(0.0, min(float(start_s), float(path_s[-1])))
        end_s = max(start_s, min(float(end_s), float(path_s[-1])))
        sliced = [self._interpolate_path_point_at_s(start_s)]
        first = bisect.bisect_right(path_s, start_s)
        last = bisect.bisect_left(path_s, end_s)
        for idx in range(first, last):
            sliced.append(dict(points[idx]))
        if end_s > start_s:
            sliced.append(self._interpolate_path_point_at_s(end_s))

        # Arc bounds already exclude the two synthetic boundary vertices.
        # Keep original coincident events and very short geometric corners.
        return sliced

    def _path_tangent_quaternion_for_points(self, points, index):
        if not points:
            return self._yaw_to_quaternion(0.0)
        index = max(0, min(len(points) - 1, int(index)))
        cx = float(points[index].get("x", 0.0))
        cy = float(points[index].get("y", 0.0))
        for next_idx in range(index + 1, len(points)):
            nx = float(points[next_idx].get("x", 0.0))
            ny = float(points[next_idx].get("y", 0.0))
            if math.hypot(nx - cx, ny - cy) > 1e-6:
                return self._yaw_to_quaternion(math.atan2(ny - cy, nx - cx))
        for prev_idx in range(index - 1, -1, -1):
            px = float(points[prev_idx].get("x", 0.0))
            py = float(points[prev_idx].get("y", 0.0))
            if math.hypot(cx - px, cy - py) > 1e-6:
                return self._yaw_to_quaternion(math.atan2(cy - py, cx - px))
        return self._yaw_to_quaternion(0.0)

    def _path_tangent_quaternion_at_s(self, target_s):
        points = self.current_path.points if self.current_path is not None else []
        path_s = self._ensure_path_arc_lengths()
        if len(points) < 2 or not path_s:
            return self._yaw_to_quaternion(0.0)
        target_s = max(0.0, min(float(target_s), float(path_s[-1])))
        chosen = 0
        for idx in range(len(points) - 1):
            if float(path_s[idx]) - 1e-6 <= target_s <= float(path_s[idx + 1]) + 1e-6:
                chosen = idx
                break
        if chosen >= len(points) - 1:
            chosen = len(points) - 2
        x0 = float(points[chosen].get("x", 0.0))
        y0 = float(points[chosen].get("y", 0.0))
        x1 = float(points[chosen + 1].get("x", 0.0))
        y1 = float(points[chosen + 1].get("y", 0.0))
        if math.hypot(x1 - x0, y1 - y0) <= 1e-6:
            return self._path_tangent_quaternion_for_points(points, chosen)
        return self._yaw_to_quaternion(math.atan2(y1 - y0, x1 - x0))

    def _build_navigation_path_from_segment_points(self, segment_points):
        nav_path = Path()
        source_frame = (
            self.current_path.nav_path.header.frame_id
            if self.current_path is not None
            and self.current_path.nav_path is not None
            and self.current_path.nav_path.header.frame_id
            else self._live_map_source_frame
        )
        nav_path.header.frame_id = source_frame
        nav_path.header.stamp = rospy.Time(0)
        for idx, point in enumerate(segment_points):
            quat = self._path_tangent_quaternion_for_points(segment_points, idx)
            pose = PoseStamped()
            pose.header.frame_id = nav_path.header.frame_id
            pose.header.stamp = rospy.Time(0)
            pose.pose.position.x = float(point.get("x", 0.0))
            pose.pose.position.y = float(point.get("y", 0.0))
            pose.pose.orientation.x = float(quat["x"])
            pose.pose.orientation.y = float(quat["y"])
            pose.pose.orientation.z = float(quat["z"])
            pose.pose.orientation.w = float(quat["w"])
            nav_path.poses.append(pose)
        return nav_path

    def _active_segment_window_s(self):
        if not self._active_segments:
            return None
        index = max(0, min(int(self._active_segment_index), len(self._active_segments) - 1))
        segment = self._active_segments[index]
        end_s = float(segment.get("end_s", 0.0))
        start_s = float(self._active_segment_start_s)
        if start_s >= end_s:
            start_s = float(segment.get("start_s", 0.0))
        start_s = max(0.0, min(start_s, end_s))
        return start_s, end_s, segment

    def _publish_active_segment_plan(self, reason=""):
        try:
            if self.current_path is None or not self.current_path.points:
                return
            if not self._active_segments:
                self._rebuild_active_segments()
            window = self._active_segment_window_s()
            if window is None:
                return
            start_s, end_s, _segment = window
            spacing = self._active_segment_point_spacing
            cache_key = (id(self.current_path), id(self.current_path.points),
                         self.current_path.path_version, len(self.current_path.points),
                         self.current_path.nav_path.header.frame_id if self.current_path.nav_path else self._live_map_source_frame,
                         start_s, end_s, spacing)
            cached = self._active_segment_plan_cache
            if cached is not None and cached[0] == cache_key:
                msg = cached[1]
            else:
                segment_points = self._slice_path_points_by_arc(start_s, end_s)
                if not segment_points:
                    return
                segment_points = sample_segment(segment_points, spacing)
                msg = self._build_navigation_path_from_segment_points(segment_points)
                self._active_segment_plan_cache = (cache_key, msg)
            self.active_segment_plan_pub.publish(msg)
            rospy.loginfo_throttle(
                2.0,
                "Published active segment plan: segment=%d/%d points=%d reason=%s",
                int(self._active_segment_index) + 1,
                len(self._active_segments),
                len(msg.poses),
                reason or "<empty>",
            )
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "Failed to publish active segment plan: %s", exc)

    @motion_action(cancel_result=False, replace=False)
    def _send_active_segment_goal(self, force=False, reason=""):
        if getattr(self, "_disc_control", None) and self._disc_control.waiting:
            return
        if self.current_path is None or not self.current_path.points:
            return
        if not self._active_segments:
            self._rebuild_active_segments()
        if not self._active_segments:
            return
        segment_index = max(0, min(int(self._active_segment_index), len(self._active_segments) - 1))
        if (not force) and self._active_segment_goal_sent_index == segment_index:
            return
        segment = self._active_segments[segment_index]
        goal_s = float(segment.get("end_s", 0.0))
        endpoint = self._interpolate_path_point_at_s(goal_s)
        goal_index = self._index_at_arc_length(goal_s)
        quat = self._path_tangent_quaternion_at_s(goal_s)
        target = self._build_navigation_goal_msg(endpoint, goal_index, quat)
        watch = getattr(self, "_nav_watch", None)
        if watch is None:
            self.goal_pub.publish(target)
        else:
            with self._motion.commit():
                goal_id = watch.sent(retry=reason in ("stalled_goal_refresh", "last_segment_stalled_refresh"))
                if self._action_goal_pub is None:
                    self.goal_pub.publish(target)
                else:
                    goal = self._action_goal_type()
                    goal.header.stamp = rospy.Time.now()
                    goal.goal_id = GoalID(stamp=goal.header.stamp, id=goal_id)
                    goal.goal.target_pose = target
                    self._action_goal_pub.publish(goal)
            self._record_field_event("navigation_goal", goal_id=goal_id, segment=segment_index,
                                     reason=reason, retries=watch.retries)
        self._active_segment_goal_sent_index = segment_index
        self._exec_goal_start_time = time.time()
        rospy.loginfo(
            "Published active segment goal: segment=%d/%d path_index=%d x=%.3f y=%.3f reason=%s",
            segment_index + 1,
            len(self._active_segments),
            int(goal_index),
            float(endpoint.get("x", 0.0)),
            float(endpoint.get("y", 0.0)),
            reason or "<empty>",
        )

    def _project_pose_to_path_progress(self, x, y, min_s=None, max_s=None):
        points = self.current_path.points if self.current_path is not None else []
        path_s = self._ensure_path_arc_lengths()
        if not points:
            return {"progress_s": 0.0, "index": 0, "distance": float("inf")}
        if len(points) == 1 or not path_s:
            return {
                "progress_s": 0.0,
                "index": 0,
                "distance": math.hypot(float(points[0].get("x", 0.0)) - x, float(points[0].get("y", 0.0)) - y),
            }
        min_bound = 0.0 if min_s is None else min(float(path_s[-1]), max(0.0, float(min_s)))
        max_bound = float(path_s[-1]) if max_s is None else min(float(path_s[-1]), max(0.0, float(max_s)))
        if max_bound < min_bound:
            max_bound = min_bound
        best = {"progress_s": min_bound, "index": 0, "distance": float("inf")}
        first = max(0, bisect.bisect_left(path_s, min_bound - 1e-6) - 1)
        last = min(len(points) - 1, bisect.bisect_right(path_s, max_bound + 1e-6))
        for idx in range(first, last):
            s0 = float(path_s[idx])
            s1 = float(path_s[idx + 1])
            if s1 < min_bound - 1e-6 or s0 > max_bound + 1e-6:
                continue
            x0 = float(points[idx].get("x", 0.0))
            y0 = float(points[idx].get("y", 0.0))
            x1 = float(points[idx + 1].get("x", 0.0))
            y1 = float(points[idx + 1].get("y", 0.0))
            dx = x1 - x0
            dy = y1 - y0
            seg_len_sq = dx * dx + dy * dy
            if seg_len_sq <= 1e-12:
                raw_s = s0
            else:
                t = ((float(x) - x0) * dx + (float(y) - y0) * dy) / seg_len_sq
                t = max(0.0, min(1.0, t))
                raw_s = s0 + (s1 - s0) * t
            raw_s = max(min_bound, min(max_bound, raw_s))
            if s1 > s0 + 1e-9:
                ratio = max(0.0, min(1.0, (raw_s - s0) / (s1 - s0)))
            else:
                ratio = 0.0
            px = x0 + dx * ratio
            py = y0 + dy * ratio
            distance = math.hypot(px - float(x), py - float(y))
            if distance < float(best["distance"]):
                best = {
                    "progress_s": float(raw_s),
                    "index": min(len(points) - 1, max(0, bisect.bisect_right(path_s, raw_s) - 1)),
                    "distance": float(distance),
                }
        if best["distance"] == float("inf"):
            nearest_idx = self._index_at_arc_length(min_bound)
            interp = points[nearest_idx] if 0 <= nearest_idx < len(points) else points[0]
            best = {
                "progress_s": float(min_bound),
                "index": int(nearest_idx),
                "distance": math.hypot(float(interp.get("x", 0.0)) - float(x), float(interp.get("y", 0.0)) - float(y)),
            }
        return best

    def _project_robot_to_active_segment(self, pose=None):
        if pose is None:
            pose = self.ros_data_bridge.get_pose()
        window = self._active_segment_window_s()
        if window is None:
            return self._project_pose_to_path_progress(float(pose.get("x", 0.0)), float(pose.get("y", 0.0)))
        start_s, end_s, _segment = window
        return self._project_pose_to_path_progress(
            float(pose.get("x", 0.0)),
            float(pose.get("y", 0.0)),
            min_s=start_s,
            max_s=end_s,
        )

    def _activate_segment(self, segment_index, projection=None, send_goal=True, reason=""):
        if not self._active_segments:
            self._rebuild_active_segments()
        if not self._active_segments:
            return False
        segment_index = max(0, min(int(segment_index), len(self._active_segments) - 1))
        if projection is None:
            pose = self.ros_data_bridge.get_pose()
            projection = self._project_pose_to_path_progress(float(pose.get("x", 0.0)), float(pose.get("y", 0.0)))
        progress_s = float(projection.get("progress_s", 0.0))
        self._active_segment_index = segment_index
        self._active_segment_start_s = max(0.0, progress_s - float(self._segment_overlap_behind_m))
        self._active_segment_last_progress_s = progress_s
        self._active_segment_stall_progress_s = progress_s
        self._active_segment_last_progress_update_time = time.time()
        self._active_segment_goal_sent_index = -1
        self.current_path_index = max(self.current_path_index, int(projection.get("index", self.current_path_index)))
        self._publish_active_segment_plan(reason=reason or "segment_activate")
        if send_goal:
            self._send_active_segment_goal(force=True, reason=reason or "segment_activate")
        return True

    def _init_segment_execution_cursor(self):
        if self.current_path is None or not self.current_path.points:
            self.current_path_index = 0
            self._reset_active_segment_state()
            return
        if not self._active_segments:
            self._rebuild_active_segments()
        pose = self.ros_data_bridge.get_pose()
        checkpoint = getattr(self, "_continuation_checkpoint", None)
        if getattr(self, "_starting_snapshot", None):
            # Overlapping passes can have identical nearest points. Start at the
            # confirmed approach, never project the start onto a later pass.
            projection = self._project_pose_to_path_progress(
                float(pose.get("x",0.0)), float(pose.get("y",0.0)), min_s=0.0, max_s=0.03)
        elif checkpoint and checkpoint["path"] is self.current_path:
            segment_index = min(checkpoint["segment_index"], len(self._active_segments) - 1)
            segment = self._active_segments[segment_index]
            projection = self._project_pose_to_path_progress(
                float(pose.get("x", 0.0)), float(pose.get("y", 0.0)),
                min_s=max(float(segment["start_s"]), checkpoint["progress_s"] - 0.05),
                max_s=float(segment["end_s"]))
        else:
            projection = self._project_pose_to_path_progress(float(pose.get("x", 0.0)), float(pose.get("y", 0.0)))
        progress_s = float(projection.get("progress_s", 0.0))
        target_index = len(self._active_segments) - 1 if self._active_segments else 0
        for idx, segment in enumerate(self._active_segments):
            if float(segment.get("end_s", 0.0)) > progress_s + 0.05:
                target_index = idx
                break
        self.current_path_index = int(projection.get("index", 0))
        self._activate_segment(target_index, projection=projection, send_goal=False, reason="cursor_init")

    def _switch_to_next_active_segment(self, projection):
        if not self._active_segments:
            return False
        if self._active_segment_index >= len(self._active_segments) - 1:
            return False
        now = time.time()
        if now - float(self._active_segment_last_switch_time) < 0.2:
            return False
        self._active_segment_last_switch_time = now
        next_index = int(self._active_segment_index) + 1
        return self._activate_segment(
            next_index,
            projection=projection,
            send_goal=True,
            reason="segment_switch",
        )

    def _refresh_active_segment_goal_if_stalled(self, now, reason="stalled_goal_refresh"):
        watch = getattr(self, "_nav_watch", None)
        if watch is not None and watch.enabled:
            corner = self._rpp_line_corner
            turning = corner is not None and 0 <= (rospy.Time.now() - corner.header.stamp).to_sec() <= 0.4
            heading = self.ros_data_bridge.get_pose().get("heading_deg") if turning else None
            decision = watch.decision(turning, heading)
            if decision == "retry":
                self._publish_active_segment_plan(reason=reason)
                self._send_active_segment_goal(force=True, reason=reason)
                return True
            if decision:
                self._record_field_event("navigation_failure", goal_id=watch.goal, reason=decision,
                                         retries=watch.retries, segment=self._active_segment_index)
                self._pause_execution(reason="navigation")
                self.last_error = "导航异常，任务已暂停 " + decision
                rospy.logerr("%s", self.last_error)
            return False
        if float(self._active_segment_goal_refresh_s) <= 0.0:
            return False
        stalled_for = float(now) - float(self._active_segment_last_progress_update_time)
        if stalled_for < float(self._active_segment_goal_refresh_s):
            return False
        rospy.logwarn_throttle(
            2.0,
            "Active segment progress stalled for %.2fs; refreshing segment plan and move_base goal",
            stalled_for,
        )
        self._publish_active_segment_plan(reason=reason)
        self._send_active_segment_goal(force=True, reason=reason)
        self._active_segment_last_progress_update_time = float(now)
        return True

    @motion_action(cancel_result=None)
    def _finish_path_execution(self, stop_reason="completed"):
        if self.state != SchedulerState.RUNNING or self.current_path is None or not self.current_path.points:
            return
        self._continuation_checkpoint = None
        if getattr(self,"_snapshot_execution",None):
            task_snapshot.advance_laps(self,finished=True)
        else:
            self._mark_current_region_repeat_done()
        if self._try_advance_to_next_region() or self.state != SchedulerState.RUNNING:
            return
        self._exec_active = False
        self._disc_auto_cover_desired = False
        self._reset_disc_motion_guard()
        self._set_cmd_vel_forward_runtime_active(False, publish_zero=True, reason="task_complete")
        self.disc_enable_pub.publish(Bool(data=False))
        self.light_pub.publish(Bool(data=False))
        self._safe_stop_motion()
        self._exec_region_order = []
        self._exec_region_index = -1
        self.state = SchedulerState.COMPLETED
        self._task_stop_reason = str(stop_reason or "completed")
        self._finalize_task_result(stop_reason=self._task_stop_reason)
        rospy.loginfo(
            "Path execution completed: task_id=%s path_version=%s reason=%s",
            self.current_path.task_id,
            self.current_path.path_version,
            self._task_stop_reason,
        )

    def _navigation_alignment_yaw(self):
        if not self._live_map_align_to_initial_yaw:
            return None
        yaw = self._alignment_yaw_for_map_id(self._current_map_id())
        if yaw is None:
            return None
        return float(yaw)

    @staticmethod
    def _yaw_from_quaternion(quat):
        try:
            x = float(quat.get("x", 0.0))
            y = float(quat.get("y", 0.0))
            z = float(quat.get("z", 0.0))
            w = float(quat.get("w", 1.0))
        except Exception:
            return 0.0
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    def _pose_for_sl_link_report(self):
        # SL-LinkA previews and APP edit coordinates use the original map
        # frame. Report the robot position and heading in that same frame;
        # alignment/app rotation values are carried as separate metadata.
        return self.ros_data_bridge.get_pose() or {}

    def _alignment_yaw_deg_for_sl_link_report(self, map_id=None):
        alignment_yaw = (
            self._alignment_yaw_for_map_id(map_id)
            if str(map_id or "").strip()
            else self._navigation_alignment_yaw()
        )
        if alignment_yaw is None:
            return 0.0
        return math.degrees(float(alignment_yaw))

    def _app_rotation_deg_for_map_id(self, map_id=None):
        target_map_id = str(map_id or "").strip() or self._current_map_id()
        if self._is_live_map_id(target_map_id):
            if self._live_map_app_rotation_deg is not None:
                return float(self._live_map_app_rotation_deg)
        else:
            record = self._find_recorded_map_by_id(target_map_id)
            if isinstance(record, dict):
                value = record.get("app_rotation_deg", None)
                if value is not None and str(value).strip() != "":
                    try:
                        value = float(value)
                        if math.isfinite(value):
                            return value
                    except Exception:
                        pass
        # Backward compatibility for maps saved before app_rotation_deg existed.
        return float(self._alignment_yaw_deg_for_sl_link_report(target_map_id))

    def _rotation_alignment_delta_deg_for_map_id(self, map_id=None):
        target_map_id = str(map_id or "").strip() or self._current_map_id()
        # Recompute from the two source values so legacy records that stored a
        # normalized shortest-angle delta cannot change the requested angle.
        return (
            float(self._app_rotation_deg_for_map_id(target_map_id))
            - float(self._alignment_yaw_deg_for_sl_link_report(target_map_id))
        )

    def _apply_alignment_yaw_to_response(self, response, map_id=None):
        alignment_deg = float(self._alignment_yaw_deg_for_sl_link_report(map_id))
        app_rotation_deg = float(self._app_rotation_deg_for_map_id(map_id))
        delta_deg = float(self._rotation_alignment_delta_deg_for_map_id(map_id))
        if hasattr(response, "alignment_yaw_deg"):
            response.alignment_yaw_deg = alignment_deg
        if hasattr(response, "app_rotation_deg"):
            response.app_rotation_deg = app_rotation_deg
        if hasattr(response, "rotation_alignment_delta_deg"):
            response.rotation_alignment_delta_deg = delta_deg

    def _build_navigation_path_for_move_base(self):
        nav_path = Path()
        if self.current_path is None:
            return nav_path
        source_frame = (
            self.current_path.nav_path.header.frame_id
            if self.current_path.nav_path is not None and self.current_path.nav_path.header.frame_id
            else self._live_map_source_frame
        )
        nav_path.header.frame_id = source_frame
        nav_path.header.stamp = rospy.Time.now()
        points = list(self.current_path.points or [])
        cached_xy = [(float(p.get("x", 0.0)), float(p.get("y", 0.0))) for p in points]
        for index, point in enumerate(points):
            quat = self._resolve_point_orientation(point, index, cached_xy)
            pose = PoseStamped()
            pose.header = nav_path.header
            pose.pose.position.x = float(point.get("x", 0.0))
            pose.pose.position.y = float(point.get("y", 0.0))
            pose.pose.orientation.x = float(quat["x"])
            pose.pose.orientation.y = float(quat["y"])
            pose.pose.orientation.z = float(quat["z"])
            pose.pose.orientation.w = float(quat["w"])
            nav_path.poses.append(pose)
        return nav_path

    def _build_navigation_goal_msg(self, point, index, quat=None):
        source_frame = (
            self.current_path.nav_path.header.frame_id
            if self.current_path is not None
            and self.current_path.nav_path is not None
            and self.current_path.nav_path.header.frame_id
            else self._live_map_source_frame
        )
        if quat is None:
            cached_xy = [(float(p.get("x", 0.0)), float(p.get("y", 0.0))) for p in self.current_path.points]
            quat = self._resolve_point_orientation(point, index, cached_xy)
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = source_frame
        msg.pose.position.x = float(point.get("x", 0.0))
        msg.pose.position.y = float(point.get("y", 0.0))
        msg.pose.orientation.x = float(quat["x"])
        msg.pose.orientation.y = float(quat["y"])
        msg.pose.orientation.z = float(quat["z"])
        msg.pose.orientation.w = float(quat["w"])
        return msg

    def _publish_path_endpoint_goal(self, reason=""):
        if self.current_path is None or not self.current_path.points:
            return
        endpoint_index = len(self.current_path.points) - 1
        target_index = endpoint_index
        try:
            pose = self.ros_data_bridge.get_pose() or {}
            rx = float(pose.get("x", 0.0))
            ry = float(pose.get("y", 0.0))
            nearest_index = 0
            nearest_distance = float("inf")
            for idx, point in enumerate(self.current_path.points):
                dist = math.hypot(float(point.get("x", 0.0)) - rx, float(point.get("y", 0.0)) - ry)
                if dist < nearest_distance:
                    nearest_distance = dist
                    nearest_index = idx
            # Keep cursor in sync for status/progress logic.
            self.current_path_index = nearest_index
            target_index = self._select_precomputed_goal_index(nearest_index)
        except Exception:
            target_index = endpoint_index
        endpoint = self.current_path.points[target_index]
        cached_xy = [(float(p.get("x", 0.0)), float(p.get("y", 0.0))) for p in self.current_path.points]
        quat = self._resolve_point_orientation(endpoint, target_index, cached_xy)
        self.goal_pub.publish(self._build_navigation_goal_msg(endpoint, target_index, quat))

    # Backward compatibility for older internal calls; keeps behavior periodic.
    def _select_precomputed_goal_index(self, nearest_index):
        if not self._goal_points:
            return self._resolve_straight_segment_end_index(nearest_index)
        for item in self._goal_points:
            idx = int(item.get("path_index", 0))
            if idx >= int(nearest_index):
                return idx
        return int(self._goal_points[-1].get("path_index", 0))

    def _tick(self, _event):
        raw_map = self.ros_data_bridge.get_map()
        current_map_id = self._current_map_id()
        if raw_map is not None:
            if self._is_live_map_id(current_map_id):
                self.map_service._grinder_map_source = "live"
                self.map_service._grinder_map_id = self._live_map_id
                self.map_service.set_raw_map(raw_map)
            else:
                rospy.loginfo_throttle(
                    5.0,
                    "Skip live raw map update because saved map is active: active_map_id=%s",
                    current_map_id,
                )
            if current_map_id != self._last_seen_map_id:
                self._last_seen_map_id = current_map_id
                self._sync_task_map_binding(update_binding=False)
                self._sync_task_regions_from_overlay()
                rospy.loginfo(
                    "Map switched, loaded task-map binding: map_id=%s task_id=%s selected_regions=%s",
                    self.task_config.map_id or "<empty>",
                    self.task_config.task_id or "<empty>",
                    ",".join(self.task_config.selected_work_region_ids or []) or "<none>",
                )
            if self._initial_map_preview_enabled:
                self._save_initial_map_preview_once()
            self._update_live_preview(raw_map)
            self._update_live_map_files(raw_map)

        if self.replan_requested and self.state == SchedulerState.RUNNING:
            self._replan_execution()

        self._tick_path_execution()
        self._tick_disc_motion_guard()
        self._sample_disc_coverage()
        self._update_progress()
        self._record_task_trajectory_sample()
        self._publish_status()
        self._publish_diagnostics()

    def _save_initial_map_preview_once(self):
        if self._initial_map_preview_saved:
            return
        try:
            snapshot = self.map_service.create_preview(
                self.ros_data_bridge.get_pose(),
                self._initial_map_preview_max_edge,
                self._initial_map_preview_format,
                True,
                **self._map_preview_alignment_kwargs()
            )
            os.makedirs(self._initial_map_preview_dir, exist_ok=True)
            preview_width, preview_height, shrink_factor = self._preview_meta(
                snapshot.width, snapshot.height, self._initial_map_preview_max_edge
            )
            filename = (
                "aurora_map_preview"
                "_s{}"
                "_res{}"
                "_ox{}"
                "_oy{}"
                "_ow{}"
                "_oh{}"
                "_pw{}"
                "_ph{}"
                "_v{}"
                ".{}"
            ).format(
                self._safe_num(shrink_factor),
                self._safe_num(snapshot.resolution),
                self._safe_num(snapshot.origin_x),
                self._safe_num(snapshot.origin_y),
                snapshot.width,
                snapshot.height,
                preview_width,
                preview_height,
                snapshot.map_version,
                snapshot.preview_format,
            )
            full_path = os.path.join(self._initial_map_preview_dir, filename)
            with open(full_path, "wb") as handle:
                handle.write(snapshot.preview_data)
            self._initial_map_preview_saved = True
            rospy.loginfo("Saved initial map preview to %s", full_path)
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "Failed to save initial map preview: %s", exc)

    def _preview_meta(self, orig_w, orig_h, max_edge):
        max_edge = max(64.0, float(max_edge))
        max_wh = float(max(orig_w, orig_h))
        scale = min(max_edge / max_wh, 1.0)
        preview_w = max(1, int(round(float(orig_w) * scale)))
        preview_h = max(1, int(round(float(orig_h) * scale)))
        shrink_factor = (max_wh / float(max(preview_w, preview_h))) if scale < 1.0 else 1.0
        return preview_w, preview_h, shrink_factor

    @staticmethod
    def _apply_response_map_info(response, map_info):
        if not isinstance(map_info, dict):
            return
        response.width = int(map_info.get("width", 0))
        response.height = int(map_info.get("height", 0))
        response.resolution = float(map_info.get("resolution", 0.0))
        response.origin.x = float(map_info.get("origin_x", 0.0))
        response.origin.y = float(map_info.get("origin_y", 0.0))
        response.origin.heading_deg = 0.0
        response.frame_id = str(map_info.get("frame_id", ""))

    @staticmethod
    def _normalize_footprint(value):
        """Return a validated clockwise/counter-clockwise XY polygon."""
        try:
            points = list(value)
        except Exception:
            points = []
        normalized = []
        for point in points:
            try:
                if isinstance(point, dict):
                    x_value = point.get("x")
                    y_value = point.get("y")
                else:
                    x_value, y_value = point[0], point[1]
                x_value = float(x_value)
                y_value = float(y_value)
                if not (math.isfinite(x_value) and math.isfinite(y_value)):
                    continue
                normalized.append((x_value, y_value))
            except Exception:
                continue
        if len(normalized) < 3:
            return list(DEFAULT_ROBOT_FOOTPRINT)
        return normalized

    @staticmethod
    def _format_robot_footprint(footprint):
        return "[{}]".format(
            ", ".join(
                "[{:.6f}, {:.6f}]".format(float(point[0]), float(point[1]))
                for point in footprint
            )
        )

    def _load_robot_config_from_params(self):
        self.task_config.vehicle_width = max(
            0.1, float(rospy.get_param("~vehicle_width", self.task_config.vehicle_width))
        )
        self.task_config.vehicle_length = max(
            0.1, float(rospy.get_param("~vehicle_length", self.task_config.vehicle_length))
        )
        self.task_config.default_path_spacing = max(
            0.2, float(rospy.get_param("~default_path_spacing", self.task_config.default_path_spacing))
        )
        self.task_config.turn_radius = max(
            0.1, float(rospy.get_param("~turn_radius", self.task_config.turn_radius))
        )
        self.task_config.overlap_ratio = max(
            0.0, min(0.95, float(rospy.get_param("~overlap_ratio", self.task_config.overlap_ratio)))
        )
        self.task_config.inflation_radius = max(
            0.0, float(rospy.get_param("~inflation_radius", self.task_config.inflation_radius))
        )
        self.task_config.endpoint_margin = max(
            0.0, float(rospy.get_param("~endpoint_margin", self.task_config.endpoint_margin))
        )
        self.task_config.output_point_spacing = max(
            0.0, float(rospy.get_param("~output_point_spacing", self.task_config.output_point_spacing))
        )
        self.task_config.aligned_obstacle_inflation = max(
            0.0,
            float(rospy.get_param("~aligned_obstacle_inflation", self.task_config.aligned_obstacle_inflation)),
        )
        self.task_config.aligned_obstacle_max_extent = max(
            0.01,
            float(rospy.get_param("~aligned_obstacle_max_extent", self.task_config.aligned_obstacle_max_extent)),
        )
        self.task_config.obstacle_corner_angle_deg = min(
            89.99,
            max(0.01, float(rospy.get_param("~obstacle_corner_angle_deg", self.task_config.obstacle_corner_angle_deg))),
        )
        self.task_config.obstacle_avoidance_distance = max(
            0.0,
            float(rospy.get_param("~obstacle_avoidance_distance", self.task_config.obstacle_avoidance_distance)),
        )

    def _sync_robot_config_to_yaml(self):
        path = self._robot_config_yaml_path
        if not path:
            return
        keys = {
            "vehicle_width": float(self.task_config.vehicle_width),
            "vehicle_length": float(self.task_config.vehicle_length),
            "default_path_spacing": float(self.task_config.default_path_spacing),
            "turn_radius": float(self.task_config.turn_radius),
            "overlap_ratio": float(self.task_config.overlap_ratio),
            "inflation_radius": float(self.task_config.inflation_radius),
            "endpoint_margin": float(self.task_config.endpoint_margin),
            "output_point_spacing": float(self.task_config.output_point_spacing),
            "aligned_obstacle_inflation": float(self.task_config.aligned_obstacle_inflation),
            "aligned_obstacle_max_extent": float(self.task_config.aligned_obstacle_max_extent),
            "obstacle_corner_angle_deg": float(self.task_config.obstacle_corner_angle_deg),
            "obstacle_avoidance_distance": float(self.task_config.obstacle_avoidance_distance),
            "footprint": self._format_robot_footprint(self._robot_footprint),
            "base_laser_x": float(self._base_laser_tf["base_laser_x"]),
            "base_laser_y": float(self._base_laser_tf["base_laser_y"]),
            "base_laser_z": float(self._base_laser_tf["base_laser_z"]),
            "base_laser_roll_deg": float(self._base_laser_tf["base_laser_roll_deg"]),
            "base_laser_pitch_deg": float(self._base_laser_tf["base_laser_pitch_deg"]),
            "base_laser_yaw_deg": float(self._base_laser_tf["base_laser_yaw_deg"]),
        }

        def _fmt(value):
            if isinstance(value, str) and value.startswith("["):
                return value
            text = "{:.6f}".format(float(value)).rstrip("0").rstrip(".")
            return text if text else "0"

        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        content = ""
        if os.path.exists(path):
            with open(path, "r", encoding="utf-8") as handle:
                content = handle.read()
        for key, value in keys.items():
            pattern = r"^(\s*" + re.escape(key) + r"\s*:\s*).*$"
            if re.search(pattern, content, flags=re.MULTILINE):
                # Use callable replacement to avoid backreference ambiguity like "\10.5".
                content = re.sub(
                    pattern,
                    lambda m, v=_fmt(value): "{}{}".format(m.group(1), v),
                    content,
                    flags=re.MULTILINE,
                )
            else:
                if content and not content.endswith("\n"):
                    content += "\n"
                content += "{}: {}\n".format(key, _fmt(value))
        tmp_path = path + ".tmp"
        with open(tmp_path, "w", encoding="utf-8") as handle:
            handle.write(content)
        os.replace(tmp_path, path)

    def _sync_footprint_to_costmap_yaml(self):
        """Persist the polygon used by both costmaps for the next move_base start."""
        path = self._costmap_common_config_yaml_path
        if not path or not os.path.exists(path):
            raise RuntimeError("costmap config file does not exist: {}".format(path))
        with open(path, "r", encoding="utf-8") as handle:
            content = handle.read()
        pattern = r"^(\s*footprint\s*:\s*).*$"
        if not re.search(pattern, content, flags=re.MULTILINE):
            raise RuntimeError("costmap config does not contain footprint")
        footprint_text = self._format_robot_footprint(self._robot_footprint)
        content = re.sub(
            pattern,
            lambda match: "{}{}".format(match.group(1), footprint_text),
            content,
            flags=re.MULTILINE,
        )
        tmp_path = path + ".tmp"
        with open(tmp_path, "w", encoding="utf-8") as handle:
            handle.write(content)
        os.replace(tmp_path, path)

    def _reload_robot_config_from_yaml(self):
        path = self._robot_config_yaml_path
        if not path or (not os.path.exists(path)):
            return False

        values = {}
        with open(path, "r", encoding="utf-8") as handle:
            for raw in handle:
                line = raw.strip()
                if (not line) or line.startswith("#") or (":" not in line):
                    continue
                key, value = line.split(":", 1)
                key = key.strip()
                if key not in (
                    "vehicle_width",
                    "vehicle_length",
                    "default_path_spacing",
                    "turn_radius",
                    "overlap_ratio",
                    "inflation_radius",
                    "endpoint_margin",
                    "output_point_spacing",
                    "aligned_obstacle_inflation",
                    "aligned_obstacle_max_extent",
                    "obstacle_corner_angle_deg",
                    "obstacle_avoidance_distance",
                    "footprint",
                    "base_laser_x",
                    "base_laser_y",
                    "base_laser_z",
                    "base_laser_roll_deg",
                    "base_laser_pitch_deg",
                    "base_laser_yaw_deg",
                ):
                    continue
                token = value.split("#", 1)[0].strip()
                if not token:
                    continue
                try:
                    values[key] = ast.literal_eval(token) if key == "footprint" else float(token)
                except Exception:
                    continue

        if not values:
            return False

        if "vehicle_width" in values:
            self.task_config.vehicle_width = max(0.1, float(values["vehicle_width"]))
        if "vehicle_length" in values:
            self.task_config.vehicle_length = max(0.1, float(values["vehicle_length"]))
        if "default_path_spacing" in values:
            self.task_config.default_path_spacing = max(0.2, float(values["default_path_spacing"]))
        if "turn_radius" in values:
            self.task_config.turn_radius = max(0.1, float(values["turn_radius"]))
        if "overlap_ratio" in values:
            self.task_config.overlap_ratio = max(0.0, min(0.95, float(values["overlap_ratio"])))
        if "inflation_radius" in values:
            self.task_config.inflation_radius = max(0.0, float(values["inflation_radius"]))
        if "endpoint_margin" in values:
            self.task_config.endpoint_margin = max(0.0, float(values["endpoint_margin"]))
        if "output_point_spacing" in values:
            self.task_config.output_point_spacing = max(0.0, float(values["output_point_spacing"]))
        if "aligned_obstacle_inflation" in values:
            self.task_config.aligned_obstacle_inflation = max(0.0, float(values["aligned_obstacle_inflation"]))
        if "aligned_obstacle_max_extent" in values:
            self.task_config.aligned_obstacle_max_extent = max(0.01, float(values["aligned_obstacle_max_extent"]))
        if "obstacle_corner_angle_deg" in values:
            self.task_config.obstacle_corner_angle_deg = min(
                89.99, max(0.01, float(values["obstacle_corner_angle_deg"]))
            )
        if "obstacle_avoidance_distance" in values:
            self.task_config.obstacle_avoidance_distance = max(
                0.0, float(values["obstacle_avoidance_distance"])
            )
        if "footprint" in values:
            self._robot_footprint = self._normalize_footprint(values["footprint"])
        for key in (
            "base_laser_x",
            "base_laser_y",
            "base_laser_z",
            "base_laser_roll_deg",
            "base_laser_pitch_deg",
            "base_laser_yaw_deg",
        ):
            if key in values:
                self._base_laser_tf[key] = float(values[key])
        return True

    def _read_rpp_settings(self):
        namespace = self._navigation_speed_reconfigure_namespace.rstrip("/")
        values = {}
        for name, default in RPP_PARAMETER_DEFAULTS.items():
            value = rospy.get_param(namespace + "/" + name, default)
            if isinstance(default, bool):
                values[name] = bool(value)
            elif name in ("collision_confirm_scans", "collision_clear_confirm_scans",
                          "prediction_collision_confirm_cycles", "collision_min_valid_points",
                          "rotate_to_heading_stable_cycles"):
                values[name] = max(0, int(value))
            else:
                values[name] = float(value)
        return values

    @staticmethod
    def _rpp_values_from_message(message, field_mask=0):
        values = {}
        fields = message.DESCRIPTOR.fields_by_name
        integer_names = {
            "collision_confirm_scans",
            "collision_clear_confirm_scans",
            "prediction_collision_confirm_cycles",
            "collision_min_valid_points",
            "rotate_to_heading_stable_cycles",
        }
        for name in RPP_PARAMETER_NAMES:
            field = fields.get(name)
            if field is None or (field_mask and not (field_mask & (1 << (field.number - 1)))):
                continue
            value = getattr(message, name)
            if name in integer_names:
                values[name] = max(0, int(value))
            elif isinstance(RPP_PARAMETER_DEFAULTS[name], bool):
                values[name] = bool(value)
            else:
                values[name] = float(value)
        return values

    @staticmethod
    def _fill_rpp_message(message, values):
        for name in RPP_PARAMETER_DEFAULTS:
            if not hasattr(message, name) or name not in values:
                continue
            setattr(message, name, values[name])

    def _apply_rpp_settings(self, values):
        namespace = self._navigation_speed_reconfigure_namespace.rstrip("/")
        if DynamicReconfigureClient is None:
            raise RuntimeError("dynamic_reconfigure client is unavailable")
        try:
            with self._rpp_reconfigure_lock:
                if self._rpp_reconfigure_client is None:
                    self._rpp_reconfigure_client = DynamicReconfigureClient(
                        namespace,
                        timeout=self._navigation_speed_reconfigure_timeout,
                    )
                client = self._rpp_reconfigure_client
                current = client.get_configuration(timeout=self._navigation_speed_reconfigure_timeout) if hasattr(client, "get_configuration") else {}
                delta = {key: value for key, value in values.items() if current.get(key) != value}
                result = client.update_configuration(delta) if delta else current
            return {
                name: result.get(name, value)
                for name, value in values.items()
            }
        except Exception:
            with self._rpp_reconfigure_lock:
                self._rpp_reconfigure_client = None
            raise

    def _save_rpp_settings_to_yaml(self, values):
        path = self._rpp_config_yaml_path
        if not path:
            raise RuntimeError("rpp_config_yaml_path is empty")
        if not os.path.exists(path):
            raise RuntimeError("RPP config file does not exist: {}".format(path))

        def _format(value):
            if isinstance(value, bool):
                return "true" if value else "false"
            if isinstance(value, int):
                return str(value)
            text = "{:.6f}".format(float(value)).rstrip("0").rstrip(".")
            return text if text else "0"

        with open(path, "r", encoding="utf-8") as handle:
            content = handle.read()
        missing = []
        for key, value in values.items():
            pattern = r"^(\s*" + re.escape(key) + r"\s*:\s*).*$"
            if not re.search(pattern, content, flags=re.MULTILINE):
                missing.append(key)
                continue
            content = re.sub(
                pattern,
                lambda match, v=_format(value): "{}{}".format(match.group(1), v),
                content,
                flags=re.MULTILINE,
            )
        if missing:
            raise RuntimeError("RPP config keys missing: {}".format(", ".join(sorted(missing))))
        tmp_path = path + ".tmp"
        with open(tmp_path, "w", encoding="utf-8") as handle:
            handle.write(content)
        os.replace(tmp_path, path)

    def _apply_robot_footprint(self):
        footprint_text = self._format_robot_footprint(self._robot_footprint)
        success = True
        if DynamicReconfigureClient is None:
            success = False
        else:
            for namespace in ("/move_base/global_costmap", "/move_base/local_costmap"):
                try:
                    with self._costmap_reconfigure_lock:
                        client = self._costmap_reconfigure_clients.get(namespace)
                        if client is None:
                            client = DynamicReconfigureClient(
                                namespace,
                                timeout=self._navigation_speed_reconfigure_timeout,
                            )
                            self._costmap_reconfigure_clients[namespace] = client
                        client.update_configuration({"footprint": footprint_text})
                except Exception as exc:
                    success = False
                    with self._costmap_reconfigure_lock:
                        self._costmap_reconfigure_clients.pop(namespace, None)
                    rospy.logwarn(
                        "Could not dynamically update costmap footprint namespace=%s: %s",
                        namespace,
                        exc,
                    )
        # Keep the parameter server and the next costmap restart consistent,
        # even when move_base is not currently running.
        for namespace in ("/move_base/global_costmap", "/move_base/local_costmap"):
            rospy.set_param(namespace + "/footprint", footprint_text)
        return success

    def _apply_base_laser_tf_params(self):
        values = self._base_laser_tf
        runtime_values = {
            "base_to_laser_x": float(values["base_laser_x"]),
            "base_to_laser_y": float(values["base_laser_y"]),
            "base_to_laser_z": float(values["base_laser_z"]),
            "base_to_laser_roll": math.radians(float(values["base_laser_roll_deg"])),
            "base_to_laser_pitch": math.radians(float(values["base_laser_pitch_deg"])),
            "base_to_laser_yaw": math.radians(float(values["base_laser_yaw_deg"])),
        }
        for key, value in runtime_values.items():
            rospy.set_param("/super_lio_mode_manager/" + key, value)
            rospy.set_param("~" + key, value)
        # The static_transform_publisher is intentionally not replaced while
        # running: a second TF publisher would create competing transforms.
        # The mode manager will use these values on its next mode reload.
        return runtime_values

    def _safe_num(self, value):
        text = "{:.4f}".format(float(value)).rstrip("0").rstrip(".")
        if text == "-0":
            text = "0"
        return text.replace("-", "m").replace(".", "p")

    def _detect_preview_rga_available(self):
        # RK3588 exposes RGA as /dev/rga. The Python render path still needs a
        # librga binding before we can safely replace OpenCV operations.
        return os.path.exists("/dev/rga")

    def _update_live_preview(self, raw_map):
        if not self._live_preview_enabled:
            return
        if self.state == SchedulerState.PLANNING:
            rospy.loginfo_throttle(2.0, "Skip live preview update while planning")
            return
        now = time.time()
        if now < self._live_preview_next_time:
            return
        self._live_preview_next_time = now + (1.0 / self._live_preview_hz)
        try:
            snapshot = self.map_service.create_preview(
                self.ros_data_bridge.get_pose(),
                self._live_preview_max_edge,
                self._live_preview_format,
                True,
                **self._map_preview_alignment_kwargs()
            )
            os.makedirs(os.path.dirname(self._live_preview_file) or ".", exist_ok=True)
            tmp_path = self._live_preview_file + ".tmp"
            with open(tmp_path, "wb") as handle:
                handle.write(snapshot.preview_data)
            os.replace(tmp_path, self._live_preview_file)
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "Failed to update live map preview: %s", exc)

    def _update_live_map_files(self, raw_map):
        if not self._live_map_enabled:
            return
        if self.state == SchedulerState.PLANNING:
            rospy.loginfo_throttle(2.0, "Skip live map export while planning")
            return
        now = time.time()
        if now < self._live_map_next_time:
            return
        self._live_map_next_time = now + (1.0 / self._live_map_hz)
        try:
            map_info = self.map_service.get_map_info()
            composed_map = self.map_service.compose_map()
            if map_info is not None and composed_map is not None:
                self._export_runtime_map(
                    raw_map,
                    self._live_map_dir,
                    self._live_map_yaml_name,
                    self._live_map_image_name,
                    grid_override=composed_map,
                    map_info_override=map_info,
                )
            else:
                self._export_runtime_map(raw_map, self._live_map_dir, self._live_map_yaml_name, self._live_map_image_name)
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "Failed to export live map files: %s", exc)

    def _export_runtime_map(
        self,
        raw_map,
        out_dir,
        yaml_name,
        image_name,
        grid_override=None,
        map_info_override=None,
        align_to_initial_yaw=None,
        crop_to_free_space=None,
    ):
        os.makedirs(out_dir, exist_ok=True)
        if grid_override is not None and map_info_override is not None:
            width = int(map_info_override["width"])
            height = int(map_info_override["height"])
            grid = np.array(grid_override, dtype=np.int16).reshape((height, width))
            origin_x = float(map_info_override["origin_x"])
            origin_y = float(map_info_override["origin_y"])
            resolution = float(map_info_override["resolution"])
            map_version = int(map_info_override.get("map_version", -1))
        else:
            info = raw_map.info
            width = int(info.width)
            height = int(info.height)
            grid = np.array(raw_map.data, dtype=np.int16).reshape((height, width))
            origin_x = float(info.origin.position.x)
            origin_y = float(info.origin.position.y)
            resolution = float(info.resolution)
            map_version = -1

        if align_to_initial_yaw is None:
            align_to_initial_yaw = self._live_map_align_to_initial_yaw
        if crop_to_free_space is None:
            crop_to_free_space = self._live_map_crop_to_free_space

        if (
            bool(align_to_initial_yaw)
            and self._tf_buffer is not None
            and euler_from_quaternion is not None
            and width > 0
            and height > 0
        ):
            yaw = self._lookup_live_map_alignment_yaw()
            if yaw is not None and abs(float(yaw)) > 1e-6:
                cache_hit = (
                    self._live_map_last_rotated_grid is not None
                    and self._live_map_last_rotated_origin is not None
                    and map_version >= 0
                    and self._live_map_last_rotated_version == map_version
                    and self._live_map_last_rotated_yaw is not None
                    and abs(float(self._live_map_last_rotated_yaw) - float(yaw)) < 1e-9
                )
                if cache_hit:
                    grid = self._live_map_last_rotated_grid
                    origin_x, origin_y = self._live_map_last_rotated_origin
                    height, width = grid.shape[:2]
                else:
                    grid, origin_x, origin_y = self._rotate_grid_to_aligned_frame(
                        grid, origin_x, origin_y, resolution, float(yaw)
                    )
                    height, width = grid.shape[:2]
                    self._live_map_last_rotated_version = map_version
                    self._live_map_last_rotated_yaw = float(yaw)
                    self._live_map_last_rotated_grid = grid
                    self._live_map_last_rotated_origin = (float(origin_x), float(origin_y))

        if bool(crop_to_free_space) and width > 0 and height > 0:
            free_rows, free_cols = np.where(grid == 0)
            if free_rows.size > 0 and free_cols.size > 0:
                margin_cells = int(round(self._live_map_crop_margin_m / max(resolution, 1e-6)))
                min_row = max(0, int(free_rows.min()) - margin_cells)
                max_row = min(height - 1, int(free_rows.max()) + margin_cells)
                min_col = max(0, int(free_cols.min()) - margin_cells)
                max_col = min(width - 1, int(free_cols.max()) + margin_cells)
                grid = grid[min_row:max_row + 1, min_col:max_col + 1]
                height, width = grid.shape[:2]
                origin_x += float(min_col) * resolution
                origin_y += float(min_row) * resolution
                rospy.loginfo_throttle(
                    5.0,
                    "Live map cropped to free-space bbox: size=%dx%d margin=%.2fm",
                    width,
                    height,
                    self._live_map_crop_margin_m,
                )
        image = np.full((height, width), 205, dtype=np.uint8)
        image[grid == 0] = 254
        image[grid >= 100] = 0
        image = np.flipud(image)

        image_path = os.path.join(out_dir, image_name)
        yaml_path = os.path.join(out_dir, yaml_name)
        if not cv2.imwrite(image_path, image):
            raise RuntimeError("Failed to write map image: {}".format(image_path))
        yaml_text = "\n".join(
            [
                "image: {}".format(image_name),
                "resolution: {:.6f}".format(resolution),
                "origin: [{:.6f}, {:.6f}, 0.000000]".format(origin_x, origin_y),
                "negate: 0",
                "occupied_thresh: 0.65",
                "free_thresh: 0.196",
                "",
            ]
        )
        tmp_yaml = yaml_path + ".tmp"
        with open(tmp_yaml, "w", encoding="utf-8") as handle:
            handle.write(yaml_text)
        os.replace(tmp_yaml, yaml_path)
        return yaml_path, image_path

    def _save_raw_grid_snapshot_for_map(self, map_id, raw_map, alignment_yaw=None):
        target_map_id = str(map_id or "").strip()
        if not target_map_id or raw_map is None:
            return "", ""
        self._invalidate_raw_map_caches()
        out_dir = os.path.join(self._map_state_dir(target_map_id), "raw_grid")
        yaml_path, image_path = self._export_runtime_map(
            raw_map,
            out_dir,
            "map.yaml",
            "map.pgm",
            align_to_initial_yaw=False,
            crop_to_free_space=False,
        )
        record = self._find_recorded_map_by_id(target_map_id)
        saved_yaw_for_log = None
        if isinstance(record, dict):
            record["raw_grid_yaml_path"] = yaml_path
            record["raw_grid_image_path"] = image_path
            record["raw_grid_saved_at"] = int(time.time())
            saved_yaw = alignment_yaw
            if saved_yaw is None and self._live_map_align_to_initial_yaw:
                saved_yaw = self._lookup_live_map_alignment_yaw()
            if saved_yaw is not None:
                try:
                    saved_yaw = float(saved_yaw)
                    if math.isfinite(saved_yaw):
                        record["alignment_yaw"] = saved_yaw
                        record["alignment_yaw_deg"] = math.degrees(saved_yaw)
                        record["alignment_source_frame_id"] = self._live_map_source_frame
                        record["alignment_frame_id"] = self._live_map_aligned_frame
                        saved_yaw_for_log = saved_yaw
                except Exception:
                    pass
            try:
                record["raw_grid_width"] = int(raw_map.info.width)
                record["raw_grid_height"] = int(raw_map.info.height)
                record["raw_grid_resolution"] = float(raw_map.info.resolution)
                record["raw_grid_origin_x"] = float(raw_map.info.origin.position.x)
                record["raw_grid_origin_y"] = float(raw_map.info.origin.position.y)
                record["raw_grid_frame_id"] = str(raw_map.header.frame_id or "")
            except Exception:
                pass
            self._save_map_registry_state()
        rospy.loginfo(
            "Saved raw grid snapshot for map: map_id=%s yaml=%s image=%s alignment_yaw=%s",
            target_map_id,
            yaml_path,
            image_path,
            "{:.6f}".format(float(saved_yaw_for_log)) if saved_yaw_for_log is not None else "<none>",
        )
        return yaml_path, image_path

    def _is_live_map_id(self, map_id):
        text = str(map_id or "").strip()
        return text in ("", self._live_map_id, DEFAULT_LIVE_MAP_ID)

    def _allocate_saved_map_id(self):
        base_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        candidate = base_id
        suffix = 1
        map_root_value = str(getattr(self, "_super_lio_map_root", "") or "").strip()
        map_root = os.path.abspath(map_root_value) if map_root_value else ""
        while self._find_recorded_map_by_id(candidate) is not None or (
            map_root and os.path.exists(os.path.join(map_root, candidate))
        ):
            candidate = "{}_{:02d}".format(base_id, suffix)
            suffix += 1
        return candidate

    def _saved_map_id_for_request(self, requested_map_id):
        requested = str(requested_map_id or "").strip()
        if self._is_live_map_id(requested):
            return self._allocate_saved_map_id()
        return requested

    def _purge_live_map_registry_entries(self):
        removed = []
        for registry_key, record in list((self._map_registry or {}).items()):
            key_text = str(registry_key or "").strip()
            record_map_id = ""
            if isinstance(record, dict):
                record_map_id = str(record.get("map_id", key_text) or "").strip()
            if self._is_live_map_id(key_text) or self._is_live_map_id(record_map_id):
                self._map_registry.pop(registry_key, None)
                removed.append(record_map_id or key_text or DEFAULT_LIVE_MAP_ID)
        return removed

    def _saved_raw_grid_paths_for_map(self, map_id):
        if self._is_editing_draft(map_id):
            paths = self._super_lio_bundle_paths(map_id)
            return paths["yaml_path"], paths["image_path"]
        target_map_id = str(map_id or "").strip()
        if not target_map_id:
            return "", ""
        record = self._find_recorded_map_by_id(target_map_id)
        yaml_path = ""
        image_path = ""
        if isinstance(record, dict):
            yaml_path = str(record.get("raw_grid_yaml_path", "") or "").strip()
            image_path = str(record.get("raw_grid_image_path", "") or "").strip()
        if not yaml_path:
            yaml_path = os.path.join(self._map_state_dir(target_map_id), "raw_grid", "map.yaml")
        if not image_path:
            image_path = os.path.join(os.path.dirname(yaml_path), "map.pgm")
        return yaml_path, image_path

    def _load_raw_grid_yaml(self, yaml_path):
        from grinder_scheduler.map_grid_utils import read_grid_yaml
        return read_grid_yaml(yaml_path)

    def _get_map_payload_builder(self):
        # __new__-based offline fixtures do not run node initialization.
        if not hasattr(self, "_map_payload_builder"):
            self._map_payload_builder = MapPayloadBuilder(metrics=metrics)
        return self._map_payload_builder

    def _invalidate_raw_map_caches(self):
        builder = getattr(self, "_map_payload_builder", None)
        if builder is not None:
            builder.clear()

    def _load_saved_raw_grid(self, map_id):
        yaml_path, image_path = self._saved_raw_grid_paths_for_map(map_id)
        return self._get_map_payload_builder().saved.load(
            str(map_id), yaml_path, image_path, self._load_raw_grid_yaml)

    def _map_grid_source(self, map_id):
        if self._is_live_map_id(map_id):
            msg, seq = self.ros_data_bridge.get_map_with_seq()
            if msg is None:
                return None
            info = msg.info
            stamp = msg.header.stamp
            stamp_ms = int(getattr(stamp, "secs", 0)) * 1000 + int(getattr(stamp, "nsecs", 0)) // 1000000
            return MapGridSource(
                ("live", seq, id(msg)), int(info.width), int(info.height), float(info.resolution),
                float(info.origin.position.x), float(info.origin.position.y), str(msg.header.frame_id),
                stamp_ms, grid_array=occupancy_grid_array(msg))
        raster = self._load_saved_raw_grid(map_id)
        stamp = rospy.Time.now()
        stamp_ms = int(stamp.secs) * 1000 + int(stamp.nsecs) // 1000000
        return MapGridSource(
            ("saved", str(map_id), raster.signature), raster.image.shape[1], raster.image.shape[0],
            raster.resolution, raster.origin_x, raster.origin_y, "map", stamp_ms, raster=raster)

    def _build_offline_map_service_for_map(self, map_id):
        target_map_id = str(map_id or "").strip()
        source = self._map_grid_source(target_map_id)
        if source is None:
            raise ValueError("Map grid is unavailable: {}".format(target_map_id))
        service = MapService()
        service._grinder_map_source = "live_raw_grid" if self._is_live_map_id(target_map_id) else "offline_raw_grid"
        service._grinder_map_id = target_map_id
        service.set_draw_region_id_on_preview(self._draw_region_id_on_preview)
        service.set_draw_region_label_on_preview(self._draw_region_label_on_preview)
        service.configure_preview_rga(
            self._preview_rga_enabled,
            self._preview_rga_backend,
            self._preview_rga_available,
        )
        if not service.set_raw_grid(source, self._get_map_payload_builder().grid(source)):
            raise ValueError("Invalid raw grid: {}".format(target_map_id))
        service.load_local_state(self._map_state_dir(target_map_id))
        return service

    def _ensure_offline_map_service_for_current_map(self, reason=""):
        current_map_id = self._current_map_id()
        if self._is_live_map_id(current_map_id):
            return False
        source = str(getattr(self.map_service, "_grinder_map_source", "") or "")
        source_map_id = str(getattr(self.map_service, "_grinder_map_id", "") or "")
        if source == "offline_raw_grid" and source_map_id == current_map_id:
            return False
        self.map_service = self._build_offline_map_service_for_map(current_map_id)
        self._preview_snapshot_cache_key = None
        self._preview_snapshot_cache = None
        map_info = self.map_service.get_map_info() or {}
        rospy.loginfo(
            "Forced offline map service for planning: reason=%s map_id=%s map_size=%sx%s resolution=%.4f previous_source=%s previous_map_id=%s",
            reason or "<empty>",
            current_map_id,
            int(map_info.get("width", 0) or 0),
            int(map_info.get("height", 0) or 0),
            float(map_info.get("resolution", 0.0) or 0.0),
            source or "<unknown>",
            source_map_id or "<empty>",
        )
        return True

    def _map_service_for_preview(self, map_id):
        target_map_id = str(map_id or "").strip()
        if self._is_live_map_id(target_map_id):
            service = self.map_service
            if (self._is_live_map_id(self._current_map_id())
                    and getattr(service, "_grinder_map_source", "") != "offline_raw_grid"):
                return service, False
            return self._build_offline_map_service_for_map(self._live_map_id), False
        return self._build_offline_map_service_for_map(target_map_id), True

    def _lookup_live_map_alignment_yaw(self):
        if self._initial_pose_alignment_yaw is not None:
            return self._initial_pose_alignment_yaw
        if self._tf_buffer is not None:
            try:
                transform = self._tf_buffer.lookup_transform(
                    self._live_map_aligned_frame,
                    self._live_map_source_frame,
                    rospy.Time(0),
                    rospy.Duration(self._live_map_align_yaw_timeout),
                )
                q = transform.transform.rotation
                _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
                if math.isfinite(float(yaw)):
                    self._initial_pose_alignment_yaw = float(yaw)
                    rospy.loginfo(
                        "Map preview yaw alignment initialized from tf: %.6f rad",
                        self._initial_pose_alignment_yaw,
                    )
                    return self._initial_pose_alignment_yaw
            except Exception as exc:
                rospy.logwarn_throttle(2.0, "Failed to lookup live map alignment yaw: %s", exc)
        return self._initial_pose_alignment_yaw_from_pose(self.ros_data_bridge.get_initial_pose())

    def _initial_pose_alignment_yaw_from_pose(self, pose):
        if self._initial_pose_alignment_yaw is not None:
            return self._initial_pose_alignment_yaw
        if not isinstance(pose, dict):
            self._initial_pose_alignment_yaw = 0.0
            rospy.logwarn_throttle(
                2.0,
                "Initial pose unavailable; using zero yaw fallback for %s publishing",
                self._live_map_aligned_frame,
            )
            return self._initial_pose_alignment_yaw
        try:
            heading_deg = float(pose.get("heading_deg", 0.0))
        except Exception:
            heading_deg = 0.0
        if not math.isfinite(heading_deg):
            heading_deg = 0.0
        self._initial_pose_alignment_yaw = -math.radians(heading_deg)
        rospy.loginfo("Map preview yaw alignment initialized from odom: %.6f rad", self._initial_pose_alignment_yaw)
        return self._initial_pose_alignment_yaw

    def _alignment_yaw_for_map_id(self, map_id=None):
        if not self._live_map_align_to_initial_yaw:
            return None
        target_map_id = str(map_id or "").strip() or self._current_map_id()
        if self._is_live_map_id(target_map_id):
            return self._lookup_live_map_alignment_yaw()
        record = self._find_recorded_map_by_id(target_map_id)
        if isinstance(record, dict):
            for key in ("alignment_yaw", "raw_grid_alignment_yaw"):
                value = record.get(key, None)
                if value is None or str(value).strip() == "":
                    continue
                try:
                    yaw = float(value)
                    if math.isfinite(yaw):
                        return yaw
                except Exception:
                    continue
        yaw = self._lookup_live_map_alignment_yaw()
        rospy.logwarn_throttle(
            2.0,
            "Saved map alignment yaw missing, fallback to current live yaw: map_id=%s yaw=%s",
            target_map_id,
            "{:.6f}".format(float(yaw)) if yaw is not None else "<none>",
        )
        return yaw

    def _map_preview_alignment_kwargs(self, map_id=None):
        # All externally returned previews stay in the original map frame.
        return {}

    def _path_planning_preview_alignment_kwargs(self, map_id=None):
        # mst27 plans directly in the original map frame. Keep the planning
        # response preview in that same frame instead of rotating its base map.
        return {}

    def _invalidate_preview_caches(self):
        self._preview_snapshot_cache_key = None
        self._preview_snapshot_cache = None
        self._invalidate_path_preview_payload_cache()
        self._invalidate_path_preview_overlay_base_cache()

    def _set_app_rotation_for_map_id(self, map_id, rotation_deg):
        target_map_id = str(map_id or "").strip() or self._current_map_id()
        if not math.isfinite(float(rotation_deg)):
            raise RuntimeError("invalid rotation angle")
        rotation_deg = float(rotation_deg)
        rotation_rad = math.radians(rotation_deg)
        alignment_deg = self._alignment_yaw_deg_for_sl_link_report(target_map_id)
        delta_deg = rotation_deg - alignment_deg
        if self._is_live_map_id(target_map_id):
            self._live_map_app_rotation_deg = rotation_deg
            self._live_map_rotation_alignment_delta_deg = delta_deg
        else:
            if not self._write_app_rotation_to_record(target_map_id, rotation_deg):
                raise RuntimeError("map_id not found: {}".format(target_map_id))
        # A rotation change alters both the planning grid and every planning
        # region. Never allow the next PathPlanRequest to reuse the old path.
        self._path_plan_request_cache_key = None
        self._path_plan_request_cache_path_version = 0
        self._invalidate_preview_caches()
        # Saved-map angles are already written to map_registry.json above;
        # this additionally persists LIVE_MAP rotation in scheduler_state.json.
        self._save_local_state()
        rospy.loginfo(
            "Map APP rotation updated without changing alignment yaw; path cache invalidated: map_id=%s rotation_deg=%.3f alignment_yaw_deg=%.3f delta_deg=%.3f",
            target_map_id or self._live_map_id,
            rotation_deg,
            alignment_deg,
            delta_deg,
        )
        return target_map_id or self._live_map_id, rotation_deg, rotation_rad

    def _write_alignment_yaw_to_record(self, map_id, yaw_rad):
        target_map_id = str(map_id or "").strip()
        if not target_map_id or yaw_rad is None:
            return False
        try:
            yaw_rad = float(yaw_rad)
        except Exception:
            return False
        if not math.isfinite(yaw_rad):
            return False
        record = self._find_recorded_map_by_id(target_map_id)
        if not isinstance(record, dict):
            return False
        record["alignment_yaw"] = yaw_rad
        record["alignment_yaw_deg"] = math.degrees(yaw_rad)
        record["raw_grid_alignment_yaw"] = yaw_rad
        record["raw_grid_alignment_yaw_deg"] = math.degrees(yaw_rad)
        record["alignment_source_frame_id"] = self._live_map_source_frame
        record["alignment_frame_id"] = self._live_map_aligned_frame
        self._save_map_registry_state()
        return True

    def _write_app_rotation_to_record(self, map_id, rotation_deg):
        target_map_id = str(map_id or "").strip()
        if not target_map_id:
            return False
        try:
            rotation_deg = float(rotation_deg)
        except Exception:
            return False
        if not math.isfinite(rotation_deg):
            return False
        record = self._find_recorded_map_by_id(target_map_id)
        if not isinstance(record, dict):
            return False
        record["app_rotation_deg"] = rotation_deg
        record["rotation_alignment_delta_deg"] = (
            rotation_deg - self._alignment_yaw_deg_for_sl_link_report(target_map_id)
        )
        self._save_map_registry_state()
        return True

    def _alignment_yaw_from_map_save_request(self, request, fallback_map_id=None):
        # APP rotation is independent metadata. It must never replace the
        # startup alignment yaw captured from the radar's initial pose.
        return self._alignment_yaw_for_map_id(fallback_map_id)

    def _app_rotation_deg_from_map_save_request(self, request, fallback_map_id=None):
        if bool(getattr(request, "has_rotation_deg", False)):
            rotation_deg = float(getattr(request, "rotation_deg", 0.0))
            if not math.isfinite(rotation_deg):
                raise RuntimeError("invalid rotation_deg")
            return rotation_deg
        return self._app_rotation_deg_for_map_id(fallback_map_id)

    @staticmethod
    def _transform_point_by_yaw(point_x, point_y, yaw):
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        return (
            cos_yaw * float(point_x) - sin_yaw * float(point_y),
            sin_yaw * float(point_x) + cos_yaw * float(point_y),
        )

    def _point_from_aligned_to_source_map(self, point, alignment_yaw):
        source_x, source_y = self._transform_point_by_yaw(
            point.get("x", 0.0),
            point.get("y", 0.0),
            -float(alignment_yaw),
        )
        return {"x": source_x, "y": source_y}

    def _points_from_aligned_to_source_map(self, points, alignment_yaw):
        if not points:
            return []
        return [self._point_from_aligned_to_source_map(point, alignment_yaw) for point in points]

    def _pose_from_aligned_to_source_map(self, pose, alignment_yaw):
        if not isinstance(pose, dict) or not pose:
            return {}
        source_x, source_y = self._transform_point_by_yaw(
            pose.get("x", 0.0),
            pose.get("y", 0.0),
            -float(alignment_yaw),
        )
        source_pose = dict(pose)
        source_pose["x"] = source_x
        source_pose["y"] = source_y
        try:
            source_pose["heading_deg"] = float(pose.get("heading_deg", 0.0)) - math.degrees(float(alignment_yaw))
        except Exception:
            source_pose["heading_deg"] = 0.0
        return source_pose

    @staticmethod
    def _rotate_localization_covariance(covariance, yaw):
        if not isinstance(covariance, dict) or not bool(covariance.get("valid", False)):
            return {"valid": False}
        try:
            c = math.cos(float(yaw))
            s = math.sin(float(yaw))
            xx = float(covariance.get("x_variance", 0.0))
            yy = float(covariance.get("y_variance", 0.0))
            xy = float(covariance.get("xy_covariance", 0.0))
            x_yaw = float(covariance.get("x_yaw_covariance", 0.0))
            y_yaw = float(covariance.get("y_yaw_covariance", 0.0))
            return {
                "valid": True,
                "x_variance": c * c * xx - 2.0 * c * s * xy + s * s * yy,
                "y_variance": s * s * xx + 2.0 * c * s * xy + c * c * yy,
                "xy_covariance": c * s * (xx - yy) + (c * c - s * s) * xy,
                "x_yaw_covariance": c * x_yaw - s * y_yaw,
                "y_yaw_covariance": s * x_yaw + c * y_yaw,
                "yaw_variance": float(covariance.get("yaw_variance", 0.0)),
            }
        except Exception:
            return {"valid": False}

    def _apply_localization_covariance(self, message, pose=None):
        if not hasattr(message, "localization_covariance"):
            return
        if pose is None:
            pose = self._pose_for_sl_link_report()
        covariance = pose.get("localization_covariance") if isinstance(pose, dict) else None
        if not isinstance(covariance, dict) or not bool(covariance.get("valid", False)):
            message.localization_covariance.valid = False
            return
        message.localization_covariance.valid = True
        message.localization_covariance.x_variance = float(covariance.get("x_variance", 0.0))
        message.localization_covariance.y_variance = float(covariance.get("y_variance", 0.0))
        message.localization_covariance.yaw_variance = float(covariance.get("yaw_variance", 0.0))
        message.localization_covariance.xy_covariance = float(covariance.get("xy_covariance", 0.0))
        message.localization_covariance.x_yaw_covariance = float(covariance.get("x_yaw_covariance", 0.0))
        message.localization_covariance.y_yaw_covariance = float(covariance.get("y_yaw_covariance", 0.0))

    def _path_points_for_external_map_frame(self, points):
        # Planned paths are transformed back to the original map frame before
        # storage. Return that representation unchanged to SL-Link clients.
        return deepcopy(list(points or [])), self._live_map_source_frame, 0.0

    def _map_point_to_render_frame(self, point, render_map_info):
        try:
            point_x = float(point.get("x", 0.0))
            point_y = float(point.get("y", 0.0))
        except Exception:
            point_x = 0.0
            point_y = 0.0
        try:
            alignment_yaw = render_map_info.get("alignment_yaw", None)
            if alignment_yaw is not None:
                yaw = float(alignment_yaw)
                if math.isfinite(yaw) and abs(yaw) > 1e-6:
                    point_x, point_y = self._transform_point_by_yaw(point_x, point_y, yaw)
        except Exception:
            pass
        return point_x, point_y

    def _map_point_to_preview_pixel(self, point, render_map_info, scale_x, scale_y, preview_w, preview_h):
        point_x, point_y = self._map_point_to_render_frame(point, render_map_info)
        resolution = max(float(render_map_info["resolution"]), 1e-6)
        col = (point_x - float(render_map_info["origin_x"])) / resolution
        row = (point_y - float(render_map_info["origin_y"])) / resolution
        row = float(render_map_info["height"] - 1) - row
        pixel_x = int(round(col * float(scale_x)))
        pixel_y = int(round(row * float(scale_y)))
        pixel_x = max(0, min(int(preview_w) - 1, pixel_x))
        pixel_y = max(0, min(int(preview_h) - 1, pixel_y))
        return pixel_x, pixel_y

    def _map_points_to_preview_pixels(self, points, render_map_info, scale_x, scale_y, preview_w, preview_h):
        points_list = list(points or [])
        if not points_list:
            return []
        coords = np.zeros((len(points_list), 2), dtype=np.float64)
        for idx, point in enumerate(points_list):
            if not isinstance(point, dict):
                continue
            try:
                coords[idx, 0] = float(point.get("x", 0.0))
                coords[idx, 1] = float(point.get("y", 0.0))
            except Exception:
                coords[idx, 0] = 0.0
                coords[idx, 1] = 0.0
        try:
            alignment_yaw = render_map_info.get("alignment_yaw", None)
            if alignment_yaw is not None:
                yaw = float(alignment_yaw)
                if math.isfinite(yaw) and abs(yaw) > 1e-6:
                    cos_yaw = math.cos(yaw)
                    sin_yaw = math.sin(yaw)
                    x_vals = coords[:, 0].copy()
                    y_vals = coords[:, 1].copy()
                    coords[:, 0] = cos_yaw * x_vals - sin_yaw * y_vals
                    coords[:, 1] = sin_yaw * x_vals + cos_yaw * y_vals
        except Exception:
            pass
        resolution = max(float(render_map_info["resolution"]), 1e-6)
        cols = (coords[:, 0] - float(render_map_info["origin_x"])) / resolution
        rows = (coords[:, 1] - float(render_map_info["origin_y"])) / resolution
        rows = float(render_map_info["height"] - 1) - rows
        pixel_x = np.rint(cols * float(scale_x)).astype(np.int32)
        pixel_y = np.rint(rows * float(scale_y)).astype(np.int32)
        pixel_x = np.clip(pixel_x, 0, max(0, int(preview_w) - 1))
        pixel_y = np.clip(pixel_y, 0, max(0, int(preview_h) - 1))
        return [(int(pixel_x[idx]), int(pixel_y[idx])) for idx in range(len(points_list))]

    @staticmethod
    def _rotate_grid_to_aligned_frame(grid, origin_x, origin_y, resolution, yaw):
        height, width = grid.shape[:2]
        if height <= 0 or width <= 0:
            return grid, origin_x, origin_y
        if abs(float(yaw)) <= 1e-12:
            return grid, origin_x, origin_y

        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        rot = np.array([[cos_yaw, -sin_yaw], [sin_yaw, cos_yaw]], dtype=np.float64)

        x0 = float(origin_x)
        y0 = float(origin_y)
        x1 = x0 + float(width) * float(resolution)
        y1 = y0 + float(height) * float(resolution)
        corners = np.array([[x0, y0], [x1, y0], [x0, y1], [x1, y1]], dtype=np.float64)
        rotated = corners @ rot.T

        min_x = float(rotated[:, 0].min())
        max_x = float(rotated[:, 0].max())
        min_y = float(rotated[:, 1].min())
        max_y = float(rotated[:, 1].max())

        out_width = max(1, int(math.ceil((max_x - min_x) / max(float(resolution), 1e-12))))
        out_height = max(1, int(math.ceil((max_y - min_y) / max(float(resolution), 1e-12))))

        cols = np.arange(out_width, dtype=np.float64)
        rows = np.arange(out_height, dtype=np.float64)
        x_aligned = min_x + (cols + 0.5) * float(resolution)
        y_aligned = min_y + (rows + 0.5) * float(resolution)

        xx, yy = np.meshgrid(x_aligned, y_aligned)
        # Inverse rotation: map = R(-yaw) * aligned.
        x_map = cos_yaw * xx + sin_yaw * yy
        y_map = -sin_yaw * xx + cos_yaw * yy

        src_col = np.floor((x_map - x0) / max(float(resolution), 1e-12)).astype(np.int64)
        src_row = np.floor((y_map - y0) / max(float(resolution), 1e-12)).astype(np.int64)

        valid = (
            (src_col >= 0)
            & (src_col < int(width))
            & (src_row >= 0)
            & (src_row < int(height))
        )
        out_grid = np.full((out_height, out_width), -1, dtype=np.int16)
        if int(np.count_nonzero(valid)) > 0:
            out_grid[valid] = grid[src_row[valid], src_col[valid]]

        return out_grid, float(min_x), float(min_y)

    def _navigation_map_identity(self, info, grid):
        map_id = self._current_map_id()
        record = self._find_recorded_map_by_id(map_id) or {}
        return map_identity(map_id, record.get("map_revision", ""), info, grid)

    def _navigation_preflight(self):
        try:
            if getattr(self, "_map_publications", None) is not None:
                from grinder_scheduler.map_publications import verify_working_copy
                mid = self._current_map_id()
                if not self._is_live_map_id(mid):
                    record = self._find_recorded_map_by_id(mid) or {}
                    verify_working_copy(self, mid, record.get("map_revision"), record, service=self.map_service)
            info = self.map_service.get_map_info()
            from grinder_scheduler.navigation_watch import execution_grid
            snapshot = bool(getattr(self, "_snapshot_execution", None))
            extra = () if snapshot else self._task_obstacle_regions_for(self._current_map_id(), self.task_config.task_id)
            grid = execution_grid(self.planner, self.map_service.compose_map(), info,
                                  self.task_config, extra, snapshot=snapshot)
            planned = getattr(self.current_path, "navigation_identity", None)
            if not planned or planned != self._navigation_map_identity(info, grid):
                raise ValueError("地图或障碍物已更新，请重新规划")
            if self._reload_navigation_map_on_plan:
                # LoadMap reads synchronously. Keep task-only exclusions out of the startup map.
                import tempfile
                directory = os.path.dirname(os.path.abspath(self._nav_map_yaml_path))
                os.makedirs(directory, exist_ok=True)
                with tempfile.TemporaryDirectory(prefix="execution-", dir=directory) as runtime:
                    path, _ = self._export_runtime_map(
                        None, runtime, "map.yaml", "map1.pgm", grid_override=grid,
                        map_info_override=info, align_to_initial_yaw=False, crop_to_free_space=False)
                    loaded = self._reload_navigation_map(path)
            else:
                loaded = self.ros_data_bridge.get_map()
            if loaded is None or not matches_grid(loaded, info, grid):
                raise ValueError("导航地图加载失败或内容不一致")
            if self._action_goal_pub is not None and not self._action_goal_pub.get_num_connections():
                raise ValueError("导航目标服务未连接")
            if getattr(self, "_map_publications", None) is not None and not self._is_live_map_id(mid):
                from grinder_scheduler.map_publications import confirm_installation
                confirm_installation(self, mid, record.get("map_revision"))
            self._record_field_event("navigation_map_verified", **planned)
            return ""
        except Exception as exc:
            self._record_field_event("navigation_map_blocked", reason=str(exc))
            rospy.logerr("Navigation preflight failed: %s", exc)
            return str(exc) or "导航地图校验失败"

    def _reload_navigation_map(self, yaml_path):
        try:
            if self._change_map_proxy is None:
                self._change_map_proxy = rospy.ServiceProxy(self._change_map_service, LoadMap)
            _, previous = self.ros_data_bridge.get_map_with_seq()
            response = self._change_map_proxy(map_url=yaml_path)
            if int(response.result) != 0:
                return None
            # The bundled ROS1 server sets only result. Verify its latched /map instead.
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and not rospy.is_shutdown():
                message, sequence = self.ros_data_bridge.get_map_with_seq()
                if message is not None and sequence > previous:
                    return message
                time.sleep(0.02)
            return None
        except Exception as exc:
            rospy.logwarn("Failed to reload navigation map via %s: %s", self._change_map_service, exc)
            return None

    def _ensure_super_lio_proxies(self):
        service_names = (
            self._super_lio_start_mapping_service,
            self._super_lio_save_map_service,
            self._super_lio_start_localization_service,
            self._super_lio_stop_service,
            self._super_lio_status_service,
            "/super_lio_mode/set_initial_pose",
        )
        for service_name in service_names:
            rospy.wait_for_service(service_name, timeout=self._super_lio_service_timeout_sec)
        if self._super_lio_start_mapping_proxy is None:
            self._super_lio_start_mapping_proxy = rospy.ServiceProxy(
                self._super_lio_start_mapping_service, Trigger
            )
        if self._super_lio_save_map_proxy is None:
            self._super_lio_save_map_proxy = rospy.ServiceProxy(
                self._super_lio_save_map_service, SaveSuperLioMap
            )
        if self._super_lio_start_localization_proxy is None:
            self._super_lio_start_localization_proxy = rospy.ServiceProxy(
                self._super_lio_start_localization_service, StartSuperLioLocalization
            )
        if self._super_lio_stop_proxy is None:
            self._super_lio_stop_proxy = rospy.ServiceProxy(
                self._super_lio_stop_service, Trigger
            )
        if self._super_lio_status_proxy is None:
            self._super_lio_status_proxy = rospy.ServiceProxy(
                self._super_lio_status_service, GetSuperLioStatus
            )
        if self._super_lio_set_initial_pose_proxy is None:
            self._super_lio_set_initial_pose_proxy = rospy.ServiceProxy(
                "/super_lio_mode/set_initial_pose", SetSuperLioInitialPose
            )

    def _fill_super_lio_lifecycle_fields(self, response, include_identity=True):
        """Copy current manager identity and cleanup status into an APP response."""
        try:
            self._ensure_super_lio_proxies()
            status = self._super_lio_status_proxy()
            fields = [
                ("lifecycle_state", str(status.state)),
                ("residual_nodes", list(status.residual_nodes or [])),
            ]
            if include_identity:
                fields.extend((
                    ("map_id", str(status.active_map_id or "")),
                    ("map_revision", str(status.active_map_revision or "")),
                ))
            for field, value in fields:
                if hasattr(response, field):
                    if field == "residual_nodes":
                        del response.residual_nodes[:]
                        response.residual_nodes.extend(value)
                    else:
                        setattr(response, field, value)
        except Exception as exc:
            if hasattr(response, "lifecycle_state") and not response.lifecycle_state:
                response.lifecycle_state = "UNAVAILABLE"
            rospy.logwarn("Unable to attach Super-LIO lifecycle status: %s", exc)

    def _prepare_for_map_mode_switch(self, reason):
        if self._exec_active or self.state in (SchedulerState.RUNNING, SchedulerState.PAUSED):
            raise RuntimeError("Task active; map switch rejected")
        else:
            self._set_cmd_vel_forward_runtime_active(False, publish_zero=True, reason=reason)
            self._safe_stop_motion()
            self.disc_enable_pub.publish(Bool(data=False))
        self.move_base_cancel_pub.publish(GoalID())

    def _clear_navigation_costmaps(self):
        try:
            rospy.wait_for_service("/move_base/clear_costmaps", timeout=3.0)
            if self._clear_costmaps_proxy is None:
                self._clear_costmaps_proxy = rospy.ServiceProxy(
                    "/move_base/clear_costmaps", Empty
                )
            self._clear_costmaps_proxy()
            return True
        except Exception as exc:
            rospy.logwarn("Failed to clear move_base costmaps after map switch: %s", exc)
            self._clear_costmaps_proxy = None
            return False

    def _super_lio_bundle_paths(self, map_id):
        safe_id = re.sub(r"[^0-9A-Za-z._-]", "_", str(map_id or "").strip()).strip("._")[:96]
        if not safe_id:
            raise RuntimeError("map_id is empty or invalid")
        bundle_dir = os.path.abspath(os.path.join(self._super_lio_map_root, safe_id))
        if os.path.commonpath([bundle_dir, self._super_lio_map_root]) != self._super_lio_map_root:
            raise RuntimeError("map bundle escapes configured map root")
        return {
            "bundle_dir": bundle_dir,
            "loc_pcd_path": os.path.join(bundle_dir, "loc_map.pcd"),
            "plan_pcd_path": os.path.join(bundle_dir, "plan_map.pcd"),
            "yaml_path": os.path.join(bundle_dir, "map.yaml"),
            "image_path": os.path.join(bundle_dir, "map.pgm"),
            "manifest_path": os.path.join(bundle_dir, "map_info.json"),
        }

    def _map_state_dirname(self, map_id):
        text = str(map_id or "").strip() or self._live_map_id
        safe = re.sub(r"[^0-9A-Za-z._-]", "_", text)
        safe = safe.strip("._") or "LIVE_MAP"
        return safe[:96]

    def _map_state_dir(self, map_id=None):
        effective = self._current_map_id() if map_id is None else map_id
        return os.path.join(self._persist_state_dir, "map_states", self._map_state_dirname(effective))

    def _remove_map_overlay_state_for_map(self, map_id):
        if not self._persist_state_enabled:
            return False
        target_dir = self._map_state_dir(map_id)
        if not os.path.isdir(target_dir):
            return False
        try:
            shutil.rmtree(target_dir)
            rospy.loginfo("Removed map overlay state: map_id=%s dir=%s", map_id, target_dir)
            return True
        except Exception as exc:
            rospy.logwarn("Failed to remove map overlay state for map_id=%s dir=%s: %s", map_id, target_dir, exc)
            return False

    def _remove_map_overlay_states_for_aliases(self, aliases):
        removed = 0
        seen = set()
        for alias in list(aliases or []):
            text = str(alias or "").strip()
            if not text:
                continue
            dirname = self._map_state_dirname(text)
            if dirname in seen:
                continue
            seen.add(dirname)
            if self._remove_map_overlay_state_for_map(text):
                removed += 1
        return removed

    def _clear_live_map_files(self):
        target_dir = os.path.abspath(str(self._live_map_dir or "").strip())
        if not target_dir:
            raise RuntimeError("live_map_dir is empty")
        if os.path.isdir(target_dir):
            shutil.rmtree(target_dir)
        os.makedirs(target_dir, exist_ok=True)
        rospy.loginfo("Cleared LIVE_MAP files dir: %s", target_dir)

    def _overlay_region_counts(self):
        try:
            regions = self.map_service.get_overlay_regions() or {}
        except Exception:
            regions = {}
        work_count = len(list(regions.get("work_regions", []) or [])) if isinstance(regions, dict) else 0
        obstacle_count = len(list(regions.get("obstacle_regions", []) or [])) if isinstance(regions, dict) else 0
        erase_count = len(list(regions.get("erase_regions", []) or [])) if isinstance(regions, dict) else 0
        crop_count = 1 if isinstance(regions, dict) and isinstance(regions.get("crop_region"), dict) else 0
        return int(work_count), int(obstacle_count), int(erase_count), int(crop_count)

    def _stored_overlay_region_counts_for_map(self, map_id):
        target_dir = self._map_state_dir(map_id)
        meta_path = os.path.join(target_dir, "map_overlay_state.json")
        try:
            if not os.path.exists(meta_path):
                return (0, 0, 0, 0)
            with open(meta_path, "r", encoding="utf-8") as handle:
                data = json.load(handle)
            regions = data.get("regions", {}) if isinstance(data, dict) else {}
            work_count = len(list(regions.get("work_regions", []) or [])) if isinstance(regions, dict) else 0
            obstacle_count = len(list(regions.get("obstacle_regions", []) or [])) if isinstance(regions, dict) else 0
            erase_count = len(list(regions.get("erase_regions", []) or [])) if isinstance(regions, dict) else 0
            crop_count = 1 if isinstance(regions, dict) and isinstance(regions.get("crop_region"), dict) else 0
            return int(work_count), int(obstacle_count), int(erase_count), int(crop_count)
        except Exception as exc:
            rospy.logwarn("Failed to inspect stored overlay state for map_id=%s: %s", map_id, exc)
            return (0, 0, 0, 0)

    def _save_map_overlay_state_for_map(self, map_id, allow_empty_overwrite=False):
        if not self._persist_state_enabled or getattr(getattr(self, "_map_trial", None), "reason", ""):
            return
        try:
            target_dir = self._map_state_dir(map_id)
            current_counts = self._overlay_region_counts()
            stored_counts = self._stored_overlay_region_counts_for_map(map_id)
            is_live_map = str(map_id or "").strip() in ("", self._live_map_id, DEFAULT_LIVE_MAP_ID)
            if (
                (not bool(allow_empty_overwrite))
                and (not is_live_map)
                and sum(current_counts) <= 0
                and sum(stored_counts) > 0
            ):
                rospy.logwarn(
                    "Skip saving empty overlay over existing saved-map regions: map_id=%s current=%s stored=%s",
                    str(map_id),
                    str(current_counts),
                    str(stored_counts),
                )
                return
            os.makedirs(target_dir, exist_ok=True)
            self.map_service.save_local_state(target_dir)
            rospy.loginfo(
                "Saved map overlay state: map_id=%s dir=%s regions=%s allow_empty_overwrite=%s",
                str(map_id),
                target_dir,
                str(current_counts),
                str(bool(allow_empty_overwrite)).lower(),
            )
        except Exception as exc:
            rospy.logwarn("Failed to save overlay state for map_id=%s: %s", map_id, exc)

    def _copy_map_overlay_state(self, src_map_id, dst_map_id, overwrite=True):
        if not self._persist_state_enabled:
            return False
        src_dir = self._map_state_dir(src_map_id)
        dst_dir = self._map_state_dir(dst_map_id)
        if not os.path.isdir(src_dir):
            return False
        try:
            if overwrite and os.path.isdir(dst_dir):
                shutil.rmtree(dst_dir)
            os.makedirs(os.path.dirname(dst_dir), exist_ok=True)
            shutil.copytree(src_dir, dst_dir, dirs_exist_ok=overwrite)
            rospy.loginfo(
                "Copied map overlay state: %s -> %s",
                str(src_map_id),
                str(dst_map_id),
            )
            return True
        except Exception as exc:
            rospy.logwarn(
                "Failed to copy map overlay state: %s -> %s, err=%s",
                str(src_map_id),
                str(dst_map_id),
                str(exc),
            )
            return False

    def _load_map_overlay_state_for_map(self, map_id):
        if not self._persist_state_enabled:
            return False
        target_dir = self._map_state_dir(map_id)
        loaded = False
        try:
            loaded = bool(self.map_service.load_local_state(target_dir))
        except Exception:
            loaded = False
        if loaded:
            rospy.loginfo("Loaded map overlay state: map_id=%s dir=%s", map_id, target_dir)
            return True
        # one-time compatibility: fallback to legacy single-file overlay state
        legacy_meta = os.path.join(self._persist_state_dir, "map_overlay_state.json")
        if os.path.exists(legacy_meta):
            try:
                legacy_loaded = bool(self.map_service.load_local_state(self._persist_state_dir))
            except Exception:
                legacy_loaded = False
            if legacy_loaded:
                self._save_map_overlay_state_for_map(map_id)
                rospy.loginfo(
                    "Migrated legacy overlay state into map-specific state: map_id=%s dir=%s",
                    map_id,
                    target_dir,
                )
                return True
        self.map_service.reset_local_state()
        rospy.loginfo("No overlay state for map_id=%s, reset to empty overlay", map_id)
        return False

    def _save_local_state(self, allow_empty_saved_map_overlay=False):
        if not self._persist_state_enabled or getattr(getattr(self, "_map_trial", None), "reason", ""):
            return
        try:
            os.makedirs(self._persist_state_dir, exist_ok=True)
            self._save_map_overlay_state_for_map(
                self._current_map_id(),
                allow_empty_overwrite=bool(allow_empty_saved_map_overlay),
            )
            self._save_map_registry_state()
            self._save_task_registry_state()
            self._save_task_obstacle_regions_state()
            payload = {
                "chassis_settings": dict(self._chassis_settings),
                "active_map_id": self._current_map_id(),
                # LIVE_MAP is not present in map_registry.json. Persist its
                # APP rotation here so a scheduler restart does not silently
                # fall back to alignment_yaw for the next planning request.
                "live_map_app_rotation_deg": self._live_map_app_rotation_deg,
                "live_map_rotation_alignment_delta_deg": self._live_map_rotation_alignment_delta_deg,
                "state": self.state.value,
                "replan_requested": bool(self.replan_requested),
                "saved_at": int(time.time()),
                "persist_runtime_task_state": bool(self._persist_runtime_task_state),
            }
            active_snapshot = getattr(self,"_snapshot_execution",None)
            if active_snapshot:
                payload["chassis_settings"].update(active_snapshot.get("previous_process",{}))
            persist_task = self._persist_runtime_task_state and self.task_config is not getattr(self,"_snapshot_task_config",None)
            if persist_task:
                payload["task_config"] = asdict(self.task_config)
                payload["task_bindings"] = dict(self._task_bindings)
                payload["current_path"] = None
            if persist_task and self.current_path is not None:
                payload["current_path"] = {
                    "planning_schema": PERSISTED_PATH_SCHEMA,
                    "navigation_identity": getattr(self.current_path, "navigation_identity", None),
                    "task_id": self.current_path.task_id,
                    "path_version": int(self.current_path.path_version),
                    "length_m": float(self.current_path.length_m),
                    "points": self.current_path.points,
                    "frame_id": self.current_path.nav_path.header.frame_id if self.current_path.nav_path is not None else "map",
                }
            tmp_path = os.path.join(self._persist_state_dir, "scheduler_state.json.tmp")
            final_path = os.path.join(self._persist_state_dir, "scheduler_state.json")
            with open(tmp_path, "w", encoding="utf-8") as handle:
                json.dump(payload, handle, ensure_ascii=False, indent=2)
            os.replace(tmp_path, final_path)
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "Failed to save scheduler local state: %s", exc)

    def _manual_speed_mps_to_rpm(self, speed_mps):
        speed = max(0.0, float(speed_mps))
        if speed <= 0.0:
            return 0
        wheel_rpm = speed * 60.0 / (2.0 * math.pi * self._manual_wheel_radius_m)
        motor_rpm = wheel_rpm * self._manual_gear_ratio * self._manual_speed_scale
        return max(1, min(self._manual_max_abs_wheel_rpm, int(round(motor_rpm))))

    def _execution_run_speed(self):
        """Resolve the process speed to apply when starting a task."""
        speed = float(self._chassis_settings.get("run_speed", 0.0))
        limit = float(self._max_chassis_run_speed)
        if self._navigation_speed_reconfigure_parameter == "desired_linear_vel":
            settings = self._read_rpp_settings()
            navigation_limit = float(settings["max_linear_vel"])
            if not math.isfinite(navigation_limit):
                raise ValueError("Navigation speed limit must be finite")
            limit = min(limit, navigation_limit)
        if not math.isfinite(speed) or not math.isfinite(limit) or speed <= 0.0 or limit <= 0.0:
            raise ValueError("Task run speed and navigation limit must be positive and finite")
        return min(speed, limit)

    def _apply_execution_speed_limit(self):
        try:
            return self._update_navigation_speed_limit(self._execution_run_speed(), log=True)
        except Exception as exc:
            rospy.logwarn("Cannot apply task process speed: %s", exc)
            return False

    def _update_navigation_speed_limit(self, run_speed, log=False):
        speed = max(0.0, min(self._max_chassis_run_speed, float(run_speed)))
        namespace = self._navigation_speed_reconfigure_namespace.rstrip("/")
        parameter = self._navigation_speed_reconfigure_parameter.strip("/")

        # 即使move_base暂时没有启动，也先保持ROS参数服务器中的值一致。
        rospy.set_param(
            namespace + "/" + parameter,
            speed,
        )

        if DynamicReconfigureClient is None:
            rospy.logwarn_throttle(
                5.0,
                "Navigation speed dynamic update unavailable: "
                "dynamic_reconfigure client is missing",
            )
            return False

        try:
            with self._navigation_speed_lock:
                if self._navigation_speed_client is None:
                    self._navigation_speed_client = DynamicReconfigureClient(
                        namespace,
                        timeout=self._navigation_speed_reconfigure_timeout,
                    )

                result = self._navigation_speed_client.update_configuration(
                    {parameter: speed}
                )

            if log:
                rospy.loginfo(
                    "Navigation speed limit updated: "
                    "namespace=%s parameter=%s value=%.3fm/s",
                    namespace,
                    parameter,
                    float(result.get(parameter, speed)),
                )

            return True

        except Exception as exc:
            # move_base重启后，下次设置速度时重新创建客户端。
            with self._navigation_speed_lock:
                self._navigation_speed_client = None

            rospy.logwarn(
                "Failed to update navigation speed dynamically: "
                "namespace=%s parameter=%s speed=%.3f error=%s",
                namespace,
                parameter,
                speed,
                exc,
            )
            return False

    def _load_local_state(self):
        if not self._persist_state_enabled:
            return
        try:
            os.makedirs(self._persist_state_dir, exist_ok=True)
            state_path = os.path.join(self._persist_state_dir, "scheduler_state.json")
            self._load_map_registry_state()
            self._load_task_obstacle_regions_state()
            if not os.path.exists(state_path):
                self.task_config.map_id = self._current_map_id()
                self._load_map_overlay_state_for_map(self._current_map_id())
                return
            with open(state_path, "r", encoding="utf-8") as handle:
                payload = json.load(handle)
            live_rotation = payload.get("live_map_app_rotation_deg", None)
            try:
                live_rotation = float(live_rotation)
                if math.isfinite(live_rotation):
                    self._live_map_app_rotation_deg = live_rotation
                    self._live_map_rotation_alignment_delta_deg = (
                        live_rotation
                        - self._alignment_yaw_deg_for_sl_link_report(self._live_map_id)
                    )
                else:
                    self._live_map_app_rotation_deg = None
                    self._live_map_rotation_alignment_delta_deg = None
            except (TypeError, ValueError):
                self._live_map_app_rotation_deg = None
                self._live_map_rotation_alignment_delta_deg = None
            if (not self._map_registry) and isinstance(payload.get("map_registry", {}), dict):
                # Legacy embedded registries contain STCM file records. They
                # remain on disk but are not imported into the Super-LIO-only
                # catalog.
                rospy.loginfo("Ignored legacy embedded STCM map registry")
            loaded_chassis = payload.get("chassis_settings", {})
            if isinstance(loaded_chassis, dict):
                self._chassis_settings["work_mode"] = int(loaded_chassis.get("work_mode", self._chassis_settings["work_mode"]))
                self._chassis_settings["disc_speed_rpm"] = int(loaded_chassis.get("disc_speed_rpm", self._chassis_settings["disc_speed_rpm"]))
                loaded_run_speed = float(
                    loaded_chassis.get("run_speed", self._chassis_settings["run_speed"])
                )
                self._chassis_settings["run_speed"] = max(
                    0.0,
                    min(self._max_chassis_run_speed, loaded_run_speed),
                )
                loaded_turn_ratio = float(
                    loaded_chassis.get(
                        "max_turn_speed_ratio",
                        self._chassis_settings["max_turn_speed_ratio"],
                    )
                )
                if loaded_turn_ratio > 0.0:
                    self._chassis_settings["max_turn_speed_ratio"] = max(
                        0.01,
                        min(1.0, loaded_turn_ratio),
                    )
            saved_active_map_id = str(payload.get("active_map_id", "")).strip()
            if saved_active_map_id:
                self._active_map_id = saved_active_map_id
            self._task_bindings = {}
            self.current_path = None
            self.current_path_index = 0
            if self._persist_runtime_task_state:
                self._task_bindings = payload.get("task_bindings", {}) if isinstance(payload.get("task_bindings", {}), dict) else {}
                task_cfg = payload.get("task_config", {})
                self.task_config = TaskConfigModel(
                    task_id=task_cfg.get("task_id", ""),
                    map_id=task_cfg.get("map_id", ""),
                    work_regions=task_cfg.get("work_regions", []),
                    obstacle_regions=task_cfg.get("obstacle_regions", []),
                    erase_regions=task_cfg.get("erase_regions", []),
                    crop_region=task_cfg.get("crop_region", {}),
                    active_work_region_id=task_cfg.get("active_work_region_id", ""),
                    selected_work_region_ids=task_cfg.get("selected_work_region_ids", []),
                    region_repeat_config=task_cfg.get("region_repeat_config", {}),
                    vehicle_width=self.task_config.vehicle_width,
                    vehicle_length=self.task_config.vehicle_length,
                    default_path_spacing=self.task_config.default_path_spacing,
                    global_direction=normalize_planning_direction(
                        task_cfg.get("global_direction", "x")
                    ),
                    turn_radius=self.task_config.turn_radius,
                    overlap_ratio=self.task_config.overlap_ratio,
                    inflation_radius=self.task_config.inflation_radius,
                    endpoint_margin=self.task_config.endpoint_margin,
                    output_point_spacing=self.task_config.output_point_spacing,
                    aligned_obstacle_inflation=self.task_config.aligned_obstacle_inflation,
                    aligned_obstacle_max_extent=self.task_config.aligned_obstacle_max_extent,
                    obstacle_corner_angle_deg=self.task_config.obstacle_corner_angle_deg,
                    obstacle_avoidance_distance=self.task_config.obstacle_avoidance_distance,
                )
                cfg_map_id = str(self.task_config.map_id or "").strip()
                if cfg_map_id:
                    self._active_map_id = cfg_map_id
            self._load_task_registry_state()
            self.task_config.map_id = self._current_map_id()
            self._load_map_overlay_state_for_map(self._current_map_id())
            if self._persist_runtime_task_state:
                self._sync_task_map_binding(update_binding=False)
            self.replan_requested = bool(payload.get("replan_requested", False))

            path_payload = payload.get("current_path")
            if (self._persist_runtime_task_state and isinstance(path_payload, dict)
                    and path_payload.get("planning_schema") == PERSISTED_PATH_SCHEMA
                    and path_payload.get("navigation_identity")
                    and path_payload.get("points")):
                nav_path = self._build_nav_path_from_points(path_payload.get("points", []), path_payload.get("frame_id", "map"))
                self.current_path = PlannerPath(
                    task_id=path_payload.get("task_id", self.task_config.task_id or "task"),
                    path_version=int(path_payload.get("path_version", 0)),
                    points=path_payload.get("points", []),
                    nav_path=nav_path,
                    length_m=float(path_payload.get("length_m", 0.0)),
                    navigation_identity=path_payload["navigation_identity"],
                )
                self.current_path_index = 0
                self._rebuild_active_segments()
            rospy.loginfo("Loaded scheduler local state from %s", self._persist_state_dir)
        except Exception as exc:
            rospy.logwarn("Failed to load scheduler local state: %s", exc)

    def _save_map_registry_state(self):
        if not self._persist_state_enabled or getattr(getattr(self, "_map_trial", None), "reason", ""):
            return
        try:
            removed_live_ids = self._purge_live_map_registry_entries()
            if removed_live_ids:
                rospy.logwarn(
                    "Removed reserved live-map entries before saving map registry: entries=%s",
                    ",".join(removed_live_ids),
                )
            os.makedirs(self._persist_state_dir, exist_ok=True)
            payload = {
                "schema_version": 2,
                "map_registry": dict(self._map_registry),
                "saved_at": int(time.time()),
            }
            tmp_path = self._map_registry_state_file + ".tmp"
            with open(tmp_path, "w", encoding="utf-8") as handle:
                json.dump(payload, handle, ensure_ascii=False, indent=2)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(tmp_path, self._map_registry_state_file)
            if os.name != "nt":
                descriptor = os.open(self._persist_state_dir, os.O_RDONLY)
                try:
                    os.fsync(descriptor)
                finally:
                    os.close(descriptor)
            return True
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "Failed to save map registry state: %s", exc)
            return False

    def _save_task_registry_state(self):
        if not self._persist_state_enabled:
            return
        try:
            os.makedirs(self._persist_state_dir, exist_ok=True)
            now_ts = int(time.time())
            by_map = {}
            for _key, record in dict(self._task_bindings or {}).items():
                if not isinstance(record, dict):
                    continue
                map_id = str(record.get("map_id", "") or "").strip()
                task_id = str(record.get("task_id", "") or "").strip()
                if not map_id:
                    continue
                item = {
                    "map_id": map_id,
                    "task_id": task_id,
                    "selected_work_region_ids": list(record.get("selected_work_region_ids", []) or []),
                    "region_repeat_config": dict(record.get("region_repeat_config", {}) or {}),
                    "active_work_region_id": str(record.get("active_work_region_id", "") or ""),
                    "updated_at": int(record.get("updated_at", now_ts) or now_ts),
                    "task_result": dict(record.get("task_result", {}) or {}),
                }
                # one map keeps one latest task
                old = by_map.get(map_id)
                if (not isinstance(old, dict)) or int(item["updated_at"]) >= int(old.get("updated_at", 0) or 0):
                    by_map[map_id] = item
            payload = {
                "map_tasks": by_map,
                "task_executions": list(self._task_execution_records or []),
                "saved_at": now_ts,
            }
            tmp_path = self._task_registry_state_file + ".tmp"
            with open(tmp_path, "w", encoding="utf-8") as handle:
                json.dump(payload, handle, ensure_ascii=False, indent=2)
            os.replace(tmp_path, self._task_registry_state_file)
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "Failed to save task registry state: %s", exc)

    def _load_task_registry_state(self):
        if not self._persist_state_enabled:
            return
        try:
            if not os.path.exists(self._task_registry_state_file):
                return
            with open(self._task_registry_state_file, "r", encoding="utf-8") as handle:
                payload = json.load(handle)
            map_tasks = payload.get("map_tasks", {}) if isinstance(payload, dict) else {}
            if not isinstance(map_tasks, dict):
                return
            raw_executions = payload.get("task_executions", []) if isinstance(payload, dict) else []
            self._task_execution_records = [
                dict(item)
                for item in list(raw_executions or [])
                if isinstance(item, dict) and str(item.get("execution_id", "") or "").strip()
            ]
            for execution in self._task_execution_records:
                # The in-memory union cannot be resumed after process loss.
                if ("coverage_partial" in execution and execution.get("final_state") == "RUNNING"
                        and not execution.get("finished_at")):
                    execution["coverage_partial"] = True
            restored = 0
            for map_id, item in map_tasks.items():
                if not isinstance(item, dict):
                    continue
                map_id_text = str(map_id or item.get("map_id", "")).strip()
                task_id_text = str(item.get("task_id", "")).strip() or "task"
                if not map_id_text:
                    continue
                key = "{}::{}".format(map_id_text, task_id_text)
                self._task_bindings[key] = {
                    "task_id": task_id_text,
                    "map_id": map_id_text,
                    "selected_work_region_ids": list(item.get("selected_work_region_ids", []) or []),
                    "region_repeat_config": dict(item.get("region_repeat_config", {}) or {}),
                    "active_work_region_id": str(item.get("active_work_region_id", "") or ""),
                    "updated_at": int(item.get("updated_at", int(time.time())) or int(time.time())),
                    "task_result": dict(item.get("task_result", {}) or {}),
                }
                restored += 1
            if restored > 0:
                rospy.loginfo("Loaded task registry state: %d map-bound tasks", restored)
            if self._task_execution_records:
                rospy.loginfo(
                    "Loaded task execution history: records=%d",
                    len(self._task_execution_records),
                )
        except Exception as exc:
            rospy.logwarn("Failed to load task registry state: %s", exc)

    def _save_task_obstacle_regions_state(self):
        if not self._persist_state_enabled:
            return
        try:
            os.makedirs(self._persist_state_dir, exist_ok=True)
            with self._task_obstacle_regions_lock:
                bindings = deepcopy(self._task_obstacle_regions)
            payload = {
                "task_obstacle_regions": bindings,
                "saved_at": int(time.time()),
            }
            tmp_path = self._task_obstacle_regions_state_file + ".tmp"
            with open(tmp_path, "w", encoding="utf-8") as handle:
                json.dump(payload, handle, ensure_ascii=False, indent=2)
            os.replace(tmp_path, self._task_obstacle_regions_state_file)
        except Exception as exc:
            rospy.logwarn_throttle(
                2.0,
                "Failed to save task obstacle regions: %s",
                exc,
            )

    def _load_task_obstacle_regions_state(self):
        if not self._persist_state_enabled:
            return
        try:
            with self._task_obstacle_regions_lock:
                self._task_obstacle_regions = {}
            if not os.path.exists(self._task_obstacle_regions_state_file):
                return
            with open(self._task_obstacle_regions_state_file, "r", encoding="utf-8") as handle:
                payload = json.load(handle)
            bindings = payload.get("task_obstacle_regions", {}) if isinstance(payload, dict) else {}
            if not isinstance(bindings, dict):
                return
            restored = {}
            for key, regions in bindings.items():
                key_text = str(key or "").strip()
                if not key_text or not isinstance(regions, list):
                    continue
                normalized = []
                for region in regions:
                    if not isinstance(region, dict):
                        continue
                    region_id = str(region.get("region_id", "") or "").strip()
                    points = list(region.get("points", []) or [])
                    if not region_id or len(points) < 3:
                        continue
                    normalized.append(deepcopy(region))
                if normalized:
                    restored[key_text] = normalized
            with self._task_obstacle_regions_lock:
                self._task_obstacle_regions = restored
            if restored:
                rospy.loginfo(
                    "Loaded task obstacle regions: task_bindings=%d regions=%d",
                    len(restored),
                    sum(len(items) for items in restored.values()),
                )
        except Exception as exc:
            rospy.logwarn("Failed to load task obstacle regions: %s", exc)

    def _load_map_registry_state(self):
        if not self._persist_state_enabled:
            return
        try:
            self._map_registry = {}
            if not os.path.exists(self._map_registry_state_file):
                return
            with open(self._map_registry_state_file, "r", encoding="utf-8") as handle:
                payload = json.load(handle)
            if isinstance(payload, dict):
                registry = payload.get("map_registry", {})
                if isinstance(registry, dict):
                    # Schema v2 is keyed by map_id and points at a Super-LIO
                    # asset bundle. Legacy STCM records are intentionally left
                    # on disk but are not exposed by the new backend.
                    for key, record in registry.items():
                        if not isinstance(record, dict):
                            continue
                        map_id = str(record.get("map_id", key) or "").strip()
                        bundle_dir = str(record.get("bundle_dir", "") or "").strip()
                        if map_id and bundle_dir:
                            self._map_registry[map_id] = record
            removed_live_ids = self._purge_live_map_registry_entries()
            if removed_live_ids:
                rospy.logwarn(
                    "Ignoring reserved live-map records until next registry save: entries=%s",
                    ",".join(removed_live_ids),
                )
        except Exception as exc:
            rospy.logwarn("Failed to load map registry state: %s", exc)

    def _build_nav_path_from_points(self, points, frame_id):
        nav_path = Path()
        nav_path.header.frame_id = frame_id or "map"
        cached_xy = []
        for item in points:
            cached_xy.append((float(item.get("x", 0.0)), float(item.get("y", 0.0))))
        for idx, item in enumerate(points):
            pose = PoseStamped()
            pose.header.frame_id = nav_path.header.frame_id
            x, y = cached_xy[idx]
            pose.pose.position.x = x
            pose.pose.position.y = y
            quat = self._resolve_point_orientation(item, idx, cached_xy)
            pose.pose.orientation.x = float(quat["x"])
            pose.pose.orientation.y = float(quat["y"])
            pose.pose.orientation.z = float(quat["z"])
            pose.pose.orientation.w = float(quat["w"])
            nav_path.poses.append(pose)
        return nav_path

    def shutdown(self):
        health = getattr(self, "_system_health", None)
        if health is not None:
            health.close()
        statistics = getattr(self, "_work_time_statistics", None)
        if statistics is not None:
            statistics.close()
        if getattr(self, "_metrics_exporter", None) is not None:
            self._metrics_exporter.stop()
        self._save_local_state()
        self.mqtt_reporter.stop()
        self.platform_file_sync.stop()
        self.media_streamer.close()
        self.local_stream_server.stop()
        self.sl_link_server.stop()
        log_archives = getattr(self, "_log_archives", None)
        if log_archives is not None:
            log_archives.close()
        if self._field_log is not None:
            self._field_log.close()

    def _record_field_event(self, event, **details):
        if self._field_log is None:
            return
        self._field_log.append(json.dumps(dict(event=event, task_id=self.task_config.task_id,
                                               timestamp_ms=time.time_ns() // 1000000,
                                               **details), ensure_ascii=True))

    def _recover_maps_before_startup(self, recover, resume_interrupted):
        # No normal control subscribers or APP sessions exist yet. Only subscribe
        # if a journal actually needs to replace files. Never clear a latched stop.
        listeners = []

        def chassis(msg):
            self._disc_evidence.observe(msg, time.monotonic(), rospy.Time.now().to_sec())

        def wheels(msg):
            self._expansion_wheels.observe(msg, time.monotonic(), rospy.Time.now().to_sec())

        def require_parked():
            if not self._disc_evidence.source:
                raise RuntimeError(map_expansion.stop_message(self))
            if not listeners:
                listeners.append(rospy.Subscriber("/chassis/status", ChassisStatus, chassis, queue_size=1))
                listeners.append(rospy.Subscriber("/chassis/wheel_speed_state", WheelSpeedState, wheels, queue_size=1))
            deadline = time.monotonic() + 30.
            while not rospy.is_shutdown() and time.monotonic() < deadline:
                now = time.monotonic()
                if self._disc_evidence.stopped(now) and self._expansion_wheels.stopped(now):
                    return
                time.sleep(.05)
            raise RuntimeError("地图恢复暂停，保留恢复记录。" + map_expansion.stop_message(self))

        try:
            recover(self._map_publications, self._super_lio_map_root, before_install=require_parked)
            resume_interrupted(self, before_install=require_parked)
        finally:
            for listener in listeners:
                listener.unregister()

    def _chassis_status_callback(self, msg):
        self._chassis_status_received_monotonic = time.monotonic()
        self.last_chassis_status = msg
        if hasattr(self, "_disc_evidence"):
            self._disc_evidence.observe(msg, self._chassis_status_received_monotonic, rospy.Time.now().to_sec())
        if getattr(self, "_field_log", None) is not None:
            key = (msg.connected, msg.disc_speed_target, msg.disc_enabled, msg.disc_speed_feedback == 0)
            previous, recorded_at = self._last_disc_feedback_log
            now = self._chassis_status_received_monotonic
            if key != previous or (self._exec_active and now - recorded_at >= 1.0):
                self._last_disc_feedback_log = (key, now)
                self._record_field_event("disc_feedback", connected=msg.connected,
                                         target_rpm=msg.disc_speed_target, actual_rpm=msg.disc_speed_feedback,
                                         feedback_valid=msg.connected, disc_enabled=msg.disc_enabled,
                                         **getattr(self, "_disc_request", {}))
        if getattr(self, "_pillar_speed_source", ""):
            self._pillar_status = (msg.header.stamp.to_sec(), self._chassis_status_received_monotonic,
                                   msg.connected, msg.disc_speed_target, msg.disc_speed_feedback)
        self._sync_deferred_driver_emergency()

    def _chassis_connection_for_report(self):
        if self.last_chassis_status is None:
            return None
        received = getattr(self, "_chassis_status_received_monotonic", None)
        # Diagnostics only: stale driver feedback must not remain 'connected' indefinitely.
        fresh = received is not None and 0.0 <= time.monotonic() - received <= 3.0
        return bool(self.last_chassis_status.connected) and fresh

    def _wheel_speed_state_callback(self, msg):
        with self._wheel_speed_state_lock:
            self.last_wheel_speed_state = msg
            if hasattr(self, "_expansion_wheels"):
                self._expansion_wheels.observe(msg, time.monotonic(), rospy.Time.now().to_sec())
        transition = getattr(self, "_manual_drive_transition", None)
        if transition is not None:
            try:
                transition.observe(float(msg.header.stamp.to_sec()), float(rospy.Time.now().to_sec()),
                    msg.feedback_left_wheel_speed, msg.feedback_right_wheel_speed,
                    msg.target_left_wheel_speed, msg.target_right_wheel_speed, bool(msg.feedback_valid))
            except (AttributeError, TypeError, ValueError):
                transition.observe(0.0, 0.0, 0, 0, 0, 0, False)

    def _wheel_odom_callback(self, msg):
        with self._wheel_odom_lock:
            self._wheel_odom_linear_speed_mps = float(msg.twist.twist.linear.x)
            self._wheel_odom_angular_speed_radps = float(msg.twist.twist.angular.z)
            self._wheel_odom_received_monotonic = time.monotonic()

    def _wheel_odom_snapshot(self):
        with self._wheel_odom_lock:
            linear_speed = self._wheel_odom_linear_speed_mps
            angular_speed = self._wheel_odom_angular_speed_radps
            received_at = self._wheel_odom_received_monotonic
        available = (
            received_at > 0.0
            and (time.monotonic() - received_at) <= self._wheel_odom_timeout_sec
        )
        return {
            "available": bool(available),
            "linear_mps": float(linear_speed) if available else 0.0,
            "angular_radps": float(angular_speed) if available else 0.0,
        }

    def _motor_rpm_to_wheel_mps(self, motor_rpm):
        wheel_rpm = float(motor_rpm) / self._wheel_speed_feedback_gear_ratio
        return wheel_rpm * (2.0 * math.pi * self._wheel_speed_feedback_radius_m) / 60.0

    def _wheel_speed_feedback_snapshot(self):
        with self._wheel_speed_state_lock:
            msg = self.last_wheel_speed_state
        if msg is None or not bool(getattr(msg, "feedback_valid", False)):
            return {
                "available": False,
                "left_mps": 0.0,
                "right_mps": 0.0,
                "vehicle_mps": 0.0,
            }
        left_mps = self._motor_rpm_to_wheel_mps(getattr(msg, "feedback_left_wheel_speed", 0))
        right_mps = self._motor_rpm_to_wheel_mps(getattr(msg, "feedback_right_wheel_speed", 0))
        return {
            "available": True,
            "left_mps": float(left_mps),
            "right_mps": float(right_mps),
            "vehicle_mps": (float(left_mps) + float(right_mps)) * 0.5,
        }

    def _rpp_detail_callback(self, msg):
        self._rpp_collision_detail = str(msg.data)[:1024]
        self._rpp_collision_detail_at = time.monotonic()

    def _rpp_line_corner_callback(self, msg):
        self._rpp_line_corner_at = time.monotonic()
        self._rpp_line_corner = msg if msg.header.frame_id else None

    def _collision_imminent_callback(self, msg):
        active = bool(msg.data)
        with self._collision_imminent_lock:
            changed = active != self._collision_imminent_active
            self._collision_imminent_active = active
            if not active:
                self._collision_pause_latched = False
            should_pause = (
                active
                and not self._collision_pause_latched
                and self.state == SchedulerState.RUNNING
                and self._exec_active
            )
            if should_pause:
                self._collision_pause_latched = True

        if changed:
            rospy.logwarn(
                "Navigation collision imminent changed: topic=%s active=%s",
                self._collision_imminent_topic,
                str(active),
            )
        if not should_pause:
            return

        success, message = self._pause_execution(reason="collision")
        if success:
            rospy.logerr(
                "Task automatically paused by navigation collision imminent: "
                "task_id=%s chassis=stopped disc=off",
                self.task_config.task_id or "<empty>",
            )
        else:
            rospy.logerr(
                "Failed to pause task after navigation collision imminent: "
                "task_id=%s message=%s",
                self.task_config.task_id or "<empty>",
                message,
            )

    def _collision_imminent_snapshot(self):
        with self._collision_imminent_lock:
            return bool(self._collision_imminent_active)

    def _stop_expansion_drive(self):
        self._motion.invalidate()
        with self._motion.lock:
            wheel = WheelSpeedCommand()
            wheel.left_wheel_speed = wheel.right_wheel_speed = 0
            self.wheel_cmd_pub.publish(wheel)
            self.disc_enable_pub.publish(Bool(data=False))
            self._manual_command_active = False
            self._manual_last_left_cmd = self._manual_last_right_cmd = 0
            transition = getattr(self, "_manual_drive_transition", None)
            if transition is not None:
                transition.reset()

    def _seed_expansion_pose(self, mid, revision, seed):
        message = PoseWithCovarianceStamped()
        message.header.frame_id = "map"
        message.header.stamp = rospy.Time.now()
        message.pose.pose.position.x = seed["x"]
        message.pose.pose.position.y = seed["y"]
        half = math.radians(seed["heading_deg"])*.5
        message.pose.pose.orientation.z = math.sin(half)
        message.pose.pose.orientation.w = math.cos(half)
        for index, value in ((0,.04), (7,.04), (14,1e6), (21,1e6), (28,1e6), (35,.03)):
            message.pose.covariance[index] = value
        result = self._super_lio_set_initial_pose_proxy(map_id=mid, map_revision=revision, pose=message)
        if not result.success:
            rospy.logwarn("Expansion seed rejected, awaiting operator initial pose")

    def _trial_watch(self):
        while not rospy.is_shutdown():
            time.sleep(.2)
            if self._map_trial is None and not self._hot_pending:
                continue
            try:
                with self._map_mode_delete_lock:
                    if self._map_trial:
                        self._hot_pending = False
                        self._map_trial.tick(self)
                    elif self._hot_pending:
                        from grinder_scheduler.map_trial import hot_install
                        with self._expansion.lock:
                            hot_install(self, self._expansion)
                            self._hot_pending = self._expansion.data["state"] == "pending"
            except Exception as error:
                rospy.logerr_throttle(3., "Map verification locked: %s", error)
                time.sleep(1.)

    def _expansion_watch(self):
        while not rospy.is_shutdown():
            time.sleep(.2)
            try:
                self._expansion.tick()
            except Exception as error:
                map_expansion.cancel(self)
                self._stop_expansion_drive()
                rospy.logerr_throttle(5., "Expansion stopped: %s", error)
                continue
            try:
                self._expansion.cleanup_if_idle()
            except Exception as error:
                rospy.logwarn_throttle(60., "Expansion cleanup skipped: %s", error)

    def handle_map_expansion_request(self, payload):
        pb = self.sl_link_server.pb
        req = pb.MapExpansionRequest.FromString(payload)
        if not getattr(self, "_expansion", None):
            response = pb.MapExpansionResponse(request_id=req.request_id,
                result=pb.RESULT_FAILED, message="未开放续建验证")
        else:
            with self._map_mode_delete_lock:
                if self._map_trial or getattr(self, "_restore_pending", False):
                    response = pb.MapExpansionResponse(request_id=req.request_id,
                        result=pb.RESULT_BUSY, message="新图核验或回退中")
                else:
                    response = self._expansion.handle(req, pb)
        return response.SerializeToString(), pb.MSG_ID_MAP_EXPANSION_RESPONSE, pb.COMP_SCHEDULER

    def _expansion_status_callback(self, message):
        # Display telemetry only. Never mutate localization, activation or task gates.
        try:
            data = json.loads(message.data[:1024])
            if (isinstance(data, dict) and data.get("state") in ("recording", "failed", "sealed")
                    and type(data.get("frames")) is int and 0 <= data["frames"] <= 600
                    and isinstance(data.get("reason"), str)):
                self._expansion_sample = (time.monotonic(), data)
        except (ValueError, RecursionError):
            return

    def _report_expansion(self, report, snapshot, ready):
        sample = getattr(self, "_expansion_sample", None)
        if not sample or not hasattr(report, "expansion_state"):
            return
        received, data = sample
        running = data["state"] == "recording"
        if (time.monotonic() - received > (1.5 if running else 15) or
                not all(snapshot.get(k) and snapshot[k] == data.get(k)
                        for k in ("map_id", "map_revision"))):
            return
        if not snapshot.get("base_only", True):
            ready = snapshot.get("ready", False) and snapshot.get("quality_valid", False)
        report.expansion_state = "failed" if running and not ready else data["state"]
        report.expansion_keyframes = data["frames"]
        report.expansion_tracking = "base_only" if snapshot.get("base_only", True) else "local"
        report.expansion_reason = ("base_lost" if running and not ready else
                                   data["reason"][:48].encode("ascii", "ignore").decode())
        report.expansion_candidate = "offline_only"

    def _localization_status_callback(self, message):
        for status in message.status:
            if str(status.name).strip("/") != "super_lio_localization":
                continue
            values = {str(item.key): str(item.value) for item in status.values}
            try:
                observation = int(values.get("observation_ns", 0))
                good_frames = int(values.get("good_frames", 0))
            except (TypeError, ValueError):
                observation = good_frames = 0
            snapshot = {
                "observation_ns": observation,
                "good_frames": good_frames,
                "base_evidence": values.get("base_evidence") == "true",
                "ready": values.get("ready") == "true" and int(status.level) == 0,
                "quality_valid": values.get("quality_valid") == "true",
                "base_only": values.get("base_only", "true") == "true",
                "tracking_segment": values.get("tracking_segment", ""),
                "state": values.get("state", ""),
                "map_id": values.get("map_id", ""),
                "map_revision": values.get("map_revision", ""),
                "reason": values.get("reason", "localization_unavailable"),
            }
            with self._localization_status_lock:
                self._localization_status = snapshot
                self._localization_status_at = time.monotonic()
            self._localization_watchdog_tick(None)
            return

    def _localization_motion_status(self):
        with self._localization_status_lock:
            status = dict(self._localization_status or {})
            age = time.monotonic() - self._localization_status_at
        if getattr(self, "_map_switching", False):
            return False, "map_switching", status
        if getattr(self, "_navigation_refresh_pending", False):
            return False, "navigation_refresh_required", status
        if not status or age > self._localization_heartbeat_timeout_sec:
            return False, "localization_heartbeat_timeout", status
        if not status.get("ready") or status.get("state") != "READY":
            return False, status.get("reason") or "localization_not_ready", status
        if not status.get("base_only", True):
            expansion = getattr(self, "_expansion", None)
            draft = getattr(expansion, "data", None) or {}
            if (not status.get("quality_valid") or age > .5 or not expansion or not expansion.local_tracking
                    or not expansion.occupied or draft.get("state") not in ("recording","sealing")
                    or not status.get("tracking_segment") or draft.get("segment") != status["tracking_segment"]):
                return False, "unbound_local_tracking", status
        expected_map = str(self.task_config.map_id or self._current_map_id()).strip()
        if (not expected_map or expected_map != self._current_map_id()
                or expected_map != status.get("map_id") or not status.get("map_revision")):
            return False, "localization_map_identity_mismatch", status
        record = self._find_recorded_map_by_id(expected_map)
        recorded_revision = str((record or {}).get("map_revision", "") or "").strip()
        if recorded_revision and recorded_revision != status["map_revision"]:
            return False, "localization_map_identity_mismatch", status
        return True, "ready", status

    def _localization_watchdog_tick(self, _event):
        with self._localization_arm_lock:
            arming = self._localization_arm_count > 0
        running = self.state == SchedulerState.RUNNING or self._exec_active
        if not running and not arming:
            return
        ready, reason, _status = self._localization_motion_status()
        if not ready:
            if not running:
                with self._localization_arm_lock:
                    if self._localization_arm_count == 0 or self._localization_arming_cancelled:
                        return
                    self._localization_arming_cancelled = True
                self._motion.invalidate()
                self._set_cmd_vel_forward_runtime_active(False, publish_zero=True, reason="localization_start_cancel")
                self._safe_stop_motion()
                self.disc_enable_pub.publish(Bool(data=False))
                rospy.logerr("Task startup cancelled by localization watchdog: %s", reason)
                return
            self._localization_pause_reason = reason
            self._pause_execution(reason="localization")
            rospy.logerr("Task paused by localization watchdog: %s", reason)

    def _radar_system_status_callback(self, msg):
        status = str(getattr(msg, "status", "") or "")
        timestamp_ns = int(getattr(msg, "timestamp_ns", 0) or 0)
        with self._radar_system_status_lock:
            changed = (
                not self._radar_system_status_available
                or status != self._radar_system_status
            )
            self._radar_system_status_available = True
            self._radar_system_status = status
            self._radar_system_status_timestamp_ns = timestamp_ns
        if changed:
            rospy.loginfo(
                "Radar system status updated: status=%s timestamp_ns=%d",
                status or "<empty>",
                timestamp_ns,
            )

    def _radar_system_status_snapshot(self):
        with self._radar_system_status_lock:
            return {
                "available": bool(self._radar_system_status_available),
                "status": str(self._radar_system_status or ""),
                "timestamp_ns": int(self._radar_system_status_timestamp_ns or 0),
            }

    def _radar_relocalization_status_callback(self, msg):
        raw_status = str(getattr(msg, "status", "") or "").strip()
        timestamp_ns = int(getattr(msg, "timestamp_ns", 0) or 0)
        normalized = raw_status.lower()
        aggregate_status = ""
        if normalized == "relocalizationrunning":
            aggregate_status = "running"
        elif normalized == "relocalizationsucceed":
            aggregate_status = "succeeded"
        elif normalized == "relocalizationfailed":
            aggregate_status = "failed"
        elif normalized == "relocalizationcanceled":
            aggregate_status = "canceled"

        with self._radar_relocalization_status_lock:
            previous = self._radar_relocalization_aggregate_status
            # RelocalizationNone follows one-shot terminal events; preserve the
            # last meaningful raw and aggregate result until another request starts.
            if aggregate_status:
                self._radar_relocalization_raw_available = True
                self._radar_relocalization_raw_status = raw_status
                self._radar_relocalization_raw_timestamp_ns = timestamp_ns
                self._radar_relocalization_aggregate_status = aggregate_status
                self._radar_relocalization_aggregate_timestamp_ns = (
                    timestamp_ns or int(time.time() * 1.0e9)
                )
            elif not self._radar_relocalization_raw_available:
                self._radar_relocalization_raw_available = True
                self._radar_relocalization_raw_status = raw_status
                self._radar_relocalization_raw_timestamp_ns = timestamp_ns
            current = self._radar_relocalization_aggregate_status
        if aggregate_status and current != previous:
            rospy.loginfo(
                "Radar relocalization status updated: raw=%s aggregate=%s timestamp_ns=%d",
                raw_status,
                current,
                timestamp_ns,
            )

    def _cmd_vel_callback(self, msg):
        self._last_cmd_vel_linear = math.hypot(float(msg.linear.x), float(msg.linear.y))
        self._last_cmd_vel_angular = abs(float(msg.angular.z))
        self._last_cmd_vel_time = time.monotonic()

    def _reset_disc_motion_guard(self):
        self._disc_control.reset()
        self._disc_motion_guard_stopped = False

    def _tick_disc_start(self):
        control = self._disc_control
        clock = time.monotonic()
        ready, _, _ = self._localization_motion_status()
        if not ready or self._collision_imminent_snapshot():
            self._pause_execution(reason="collision" if ready else "localization")
            return
        with self._motion.commit():
            result = control.check(self._pillar_feedback(rospy.Time.now().to_sec(), clock), clock)
            if result == "waiting":
                return
            if result == "ready":
                self._nav_watch.progress()
                self._set_cmd_vel_forward_runtime_active(True, reason="disc_speed_verified")
                self._send_active_segment_goal(force=True, reason="disc_speed_verified")
        self._record_field_event("disc_start_result", result=result)
        if result != "ready":
            self._pause_execution(reason="disc_" + result)
            control.failure = result
            self.last_error = "磨盘起转核验失败 " + result

    @motion_action(cancel_result=None, replace=False)
    def _tick_disc_motion_guard(self):
        control = self._disc_control
        if (not self._disc_motion_guard_enabled or control.waiting or self.state != SchedulerState.RUNNING
                or not self._exec_active or not self._disc_auto_cover_desired):
            return
        grinding = self._pillar_grinding
        if grinding is not None and grinding.hold_started is not None:
            return
        now = time.monotonic()
        stale = self._last_cmd_vel_time <= 0 or now - self._last_cmd_vel_time > self._disc_cmd_vel_stale_sec
        linear, angular = self._last_cmd_vel_linear, self._last_cmd_vel_angular
        moving = linear > self._disc_stop_linear_threshold or angular > self._disc_stop_angular_threshold
        wheels = self._wheel_odom_snapshot()
        corner = self._disc_uturn_active(include_full_speed=True)
        stop = control.stationary(now, moving, wheels, self._disc_stop_linear_threshold,
                                  self._disc_stop_angular_threshold, corner, stale, self._disc_stop_hold_sec)
        if now - self._disc_last_switch_time < self._disc_switch_min_interval:
            return
        if stop and not self._disc_motion_guard_stopped:
            self.disc_enable_pub.publish(Bool(data=False))
            self._disc_motion_guard_stopped = True
            self._disc_last_switch_time = now
            self._record_field_event("disc_idle_stop", stale=stale, corner=corner, wheels=wheels)
        elif (self._disc_motion_guard_stopped and control.idle_since is None and not stale
              and (linear > self._disc_resume_linear_threshold or angular > self._disc_resume_angular_threshold)):
            self.disc_enable_pub.publish(Bool(data=True))
            self._disc_motion_guard_stopped = False
            self._disc_last_switch_time = now
            self._record_field_event("disc_motion_resume", wheels=wheels)

    def _sync_task_regions_from_overlay(self, update_task_binding=True):
        if getattr(self, "_snapshot_execution", None):
            return
        overlay_regions = self.map_service.get_overlay_regions() or {}
        crop_region = overlay_regions.get("crop_region")
        if isinstance(crop_region, dict) and bool(crop_region.get("enabled", True)):
            points = crop_region.get("points", []) or []
            if len(points) >= 3:
                self.task_config.crop_region = {
                    "region_id": crop_region.get("region_id", "crop_region_1"),
                    "name": crop_region.get("name", "crop_region"),
                    "points": points,
                    "region_type": 4,
                }
            else:
                self.task_config.crop_region = {}
        else:
            self.task_config.crop_region = {}
        self.task_config.work_regions = []
        for item in overlay_regions.get("work_regions", []):
            points = item.get("points", []) or []
            if len(points) < 3:
                continue
            if not bool(item.get("enabled", True)):
                continue
            region_type = int(item.get("region_type", 1))
            if region_type != 1:
                continue
            self.task_config.work_regions.append(
                {
                    "region_id": item.get("region_id", ""),
                    "name": item.get("name", ""),
                    "points": points,
                    "global_direction": normalize_planning_direction(
                        item.get("global_direction", "x")
                    ),
                    "start_pose": dict(item.get("start_pose", {}) or {}),
                    **({"start_pose_explicit": bool(item["start_pose_explicit"])}
                       if "start_pose_explicit" in item else {}),
                    "end_pose": dict(item.get("end_pose", {}) or {}),
                    "order_index": int(item.get("order_index", 0)),
                    "region_type": region_type,
                }
            )
        self.task_config.obstacle_regions = []
        self.task_config.erase_regions = []
        for item in overlay_regions.get("obstacle_regions", []):
            points = item.get("points", []) or []
            if len(points) < 3:
                continue
            if not bool(item.get("enabled", True)):
                continue
            normalized = {
                "region_id": item.get("region_id", ""),
                "name": item.get("name", ""),
                "points": points,
                "order_index": int(item.get("order_index", 0)),
                "region_type": 2,
            }
            self.task_config.obstacle_regions.append(normalized)
        for item in overlay_regions.get("erase_regions", []):
            points = item.get("points", []) or []
            if len(points) < 3:
                continue
            if not bool(item.get("enabled", True)):
                continue
            self.task_config.erase_regions.append(
                {
                    "region_id": item.get("region_id", ""),
                    "name": item.get("name", ""),
                    "points": points,
                    "order_index": int(item.get("order_index", 0)),
                    "region_type": 3,
                }
            )
        # Drawing vectors are planning inputs only, never MapService patches.
        self.task_config.obstacle_regions.extend(self._drawing_regions())
        valid_region_ids = set()
        for region in self.task_config.work_regions:
            rid = str(region.get("region_id", "")).strip()
            if rid:
                valid_region_ids.add(rid)
        active_id = (self.task_config.active_work_region_id or "").strip()
        if active_id:
            if active_id not in valid_region_ids:
                self.task_config.active_work_region_id = ""
        selected = []
        for rid in list(self.task_config.selected_work_region_ids or []):
            rid_text = str(rid).strip()
            if rid_text and rid_text in valid_region_ids and rid_text not in selected:
                selected.append(rid_text)
        self.task_config.selected_work_region_ids = selected
        repeat_cfg = {}
        for rid, count in dict(self.task_config.region_repeat_config or {}).items():
            rid_text = str(rid).strip()
            if rid_text not in valid_region_ids:
                continue
            try:
                repeat_cfg[rid_text] = max(1, int(count))
            except Exception:
                repeat_cfg[rid_text] = 1
        self.task_config.region_repeat_config = repeat_cfg
        # Enforce single-region planning policy permanently.
        if self._plan_use_all_work_regions:
            self._plan_use_all_work_regions = False
            rospy.logwarn("Forced single-region planning mode: plan_use_all_work_regions=false")
        if update_task_binding:
            self._sync_task_map_binding(update_binding=True)

    @staticmethod
    def _task_obstacle_binding_key(map_id, task_id):
        return "{}::{}".format(
            str(map_id or "").strip(),
            str(task_id or "").strip(),
        )

    def _task_obstacle_regions_for(self, map_id, task_id):
        key = self._task_obstacle_binding_key(map_id, task_id)
        if not str(map_id or "").strip() or not str(task_id or "").strip():
            return []
        with self._task_obstacle_regions_lock:
            return deepcopy(self._task_obstacle_regions.get(key, []) or [])

    def _merge_task_obstacle_regions_for_planning(self, map_id=None, task_id=None):
        effective_map_id = str(map_id or self._current_map_id()).strip()
        effective_task_id = str(task_id or self.task_config.task_id or "").strip()
        task_regions = self._task_obstacle_regions_for(effective_map_id, effective_task_id)
        if not task_regions:
            return 0
        self.task_config.obstacle_regions.extend(task_regions)
        rospy.loginfo(
            "Task obstacle regions merged for planning: map_id=%s task_id=%s map_regions=%d task_regions=%d total=%d",
            effective_map_id,
            effective_task_id,
            len(self.task_config.obstacle_regions) - len(task_regions),
            len(task_regions),
            len(self.task_config.obstacle_regions),
        )
        return len(task_regions)

    def _current_map_id(self):
        return str(self._active_map_id or self._live_map_id).strip() or self._live_map_id

    def _set_active_map_id(self, map_id, reason="", migrate_bindings=False, save_prev_overlay=True):
        next_map_id = str(map_id or "").strip() or self._live_map_id
        prev_map_id = str(self._active_map_id or "").strip() or self._live_map_id
        if next_map_id == prev_map_id:
            self.task_config.map_id = next_map_id
            return

        if save_prev_overlay:
            self._save_map_overlay_state_for_map(prev_map_id)

        if migrate_bindings:
            moved = 0
            prefix = "{}::".format(prev_map_id)
            for key in list(self._task_bindings.keys()):
                key_text = str(key)
                if not key_text.startswith(prefix):
                    continue
                task_id = key_text[len(prefix) :]
                new_key = "{}::{}".format(next_map_id, task_id)
                record = self._task_bindings.pop(key, {})
                if isinstance(record, dict):
                    record["map_id"] = next_map_id
                    self._task_bindings[new_key] = record
                    moved += 1
            if moved > 0:
                rospy.loginfo(
                    "Migrated task-map bindings: count=%d %s -> %s",
                    moved,
                    prev_map_id,
                    next_map_id,
                )

        if hasattr(self, "_map_session") and not self._map_switching and not migrate_bindings:
            new_session(self)
        self._active_map_id = next_map_id
        self.task_config.map_id = next_map_id
        self._load_map_overlay_state_for_map(next_map_id)
        # Force one-shot map switch sync in next tick.
        self._last_seen_map_id = ""
        rospy.loginfo(
            "Active map switched: %s -> %s%s",
            prev_map_id,
            next_map_id,
            (" reason={}".format(reason) if reason else ""),
        )

    def _sync_task_map_binding(self, update_binding=True):
        map_id = self._current_map_id()
        self.task_config.map_id = map_id
        task_id = (self.task_config.task_id or "task").strip() or "task"
        key = "{}::{}".format(map_id, task_id)
        if update_binding:
            old_record = self._task_bindings.get(key, {}) if isinstance(self._task_bindings.get(key, {}), dict) else {}
            # Keep only one task record per map: new task replaces old task on same map.
            for old_key in list(self._task_bindings.keys()):
                if not isinstance(old_key, str):
                    continue
                if old_key.startswith("{}::".format(map_id)) and old_key != key:
                    self._task_bindings.pop(old_key, None)
            self._task_bindings[key] = {
                "task_id": task_id,
                "map_id": map_id,
                "selected_work_region_ids": list(self.task_config.selected_work_region_ids or []),
                "region_repeat_config": dict(self.task_config.region_repeat_config or {}),
                "active_work_region_id": self.task_config.active_work_region_id or "",
                "updated_at": int(time.time()),
                "task_result": dict(old_record.get("task_result", {}) or {}),
            }
            return
        binding = self._task_bindings.get(key)
        if not isinstance(binding, dict):
            return
        selected = []
        for rid in list(binding.get("selected_work_region_ids", []) or []):
            rid_text = str(rid).strip()
            if rid_text and rid_text not in selected:
                selected.append(rid_text)
        repeat_cfg = {}
        for rid, count in dict(binding.get("region_repeat_config", {}) or {}).items():
            rid_text = str(rid).strip()
            if not rid_text:
                continue
            try:
                repeat_cfg[rid_text] = max(1, int(count))
            except Exception:
                repeat_cfg[rid_text] = 1
        self.task_config.selected_work_region_ids = selected
        self.task_config.region_repeat_config = repeat_cfg
        active = str(binding.get("active_work_region_id", "")).strip()
        if active:
            self.task_config.active_work_region_id = active

    def _map_id_for_task_id(self, task_id):
        target_task_id = str(task_id or "").strip()
        if not target_task_id:
            return ""
        best = None
        best_updated_at = -1
        for _key, record in dict(self._task_bindings or {}).items():
            if not isinstance(record, dict):
                continue
            record_task_id = str(record.get("task_id", "") or "").strip()
            if record_task_id != target_task_id:
                continue
            map_id = str(record.get("map_id", "") or "").strip()
            if not map_id:
                continue
            try:
                updated_at = int(record.get("updated_at", 0) or 0)
            except Exception:
                updated_at = 0
            if best is None or updated_at >= best_updated_at:
                best = map_id
                best_updated_at = updated_at
        if best:
            return best
        if target_task_id == str(self.task_config.task_id or "").strip():
            return str(self.task_config.map_id or self._current_map_id()).strip()
        return ""

    def _effective_request_map_id_for_task(self, request):
        requested_map_id = str(getattr(request, "map_id", "") or "").strip()
        if requested_map_id:
            return requested_map_id
        task_id = str(getattr(request, "task_id", "") or "").strip()
        inferred_map_id = self._map_id_for_task_id(task_id)
        if inferred_map_id:
            rospy.loginfo(
                "PathPlanRequest inferred map_id from task binding: task_id=%s map_id=%s",
                task_id or "<empty>",
                inferred_map_id,
            )
            return inferred_map_id
        return ""

    def _validate_requested_map_id(self, requested_map_id, op_name, keep_current_on_empty=False):
        req = str(requested_map_id or "").strip()
        current = self._current_map_id()
        if op_name == "PathPlanRequest":
            return (not req or req == current), current
        if not req:
            if keep_current_on_empty:
                rospy.loginfo(
                    "%s uses current active map because request map_id is empty: current_map_id=%s",
                    op_name,
                    current,
                )
                return True, current
            # Empty map_id defaults to realtime live map for legacy behavior.
            if current != self._live_map_id:
                self._set_active_map_id(
                    self._live_map_id,
                    reason="{}_default_live_map".format(op_name),
                    migrate_bindings=False,
                    save_prev_overlay=False,
                )
            return True, self._live_map_id
        if req == self._live_map_id:
            # Empty map_id or explicit LIVE_MAP always means realtime live map.
            if current != self._live_map_id:
                self._set_active_map_id(
                    self._live_map_id,
                    reason="{}_default_live_map".format(op_name),
                    migrate_bindings=False,
                    save_prev_overlay=False,
                )
            return True, self._live_map_id
        if req != current:
            # If caller provides a recorded map_id, switch active map on-demand
            # instead of hard rejecting due to map mismatch.
            record = self._find_recorded_map_by_id(req)
            if record is None:
                rospy.logwarn(
                    "%s rejected: requested_map_id=%s current_map_id=%s (map_id not found)",
                    op_name,
                    req,
                    current,
                )
                return False, current
            self._set_active_map_id(
                req,
                reason="{}_requested_map_switch".format(op_name),
                migrate_bindings=False,
            )
            rospy.loginfo(
                "%s auto-switched active map: %s -> %s",
                op_name,
                current,
                req,
            )
            return True, req
        return True, current

    def _effective_selected_work_region_ids(self, ordered_regions):
        selected = []
        configured = list(self.task_config.selected_work_region_ids or [])
        valid_ids = []
        for region in ordered_regions:
            rid = str(region.get("region_id", "")).strip()
            if rid:
                valid_ids.append(rid)
        valid_set = set(valid_ids)
        for rid in configured:
            rid_text = str(rid).strip()
            if rid_text and rid_text in valid_set and rid_text not in selected:
                selected.append(rid_text)
        if selected:
            return selected
        active_id = (self.task_config.active_work_region_id or "").strip()
        if active_id and active_id in valid_set:
            return [active_id]
        return valid_ids

    def _resolve_plan_work_regions(self, force_use_all_regions=False):
        regions = list(self.task_config.work_regions or [])
        if not regions:
            return []
        # Base order: order_index (stable sort keeps insertion order for ties).
        regions.sort(key=lambda region: int(region.get("order_index", 0)))
        region_by_id = {}
        for region in regions:
            rid = str(region.get("region_id", "")).strip()
            if rid and rid not in region_by_id:
                region_by_id[rid] = region
        if force_use_all_regions:
            selected_ids = [str(region.get("region_id", "")).strip() for region in regions if str(region.get("region_id", "")).strip()]
        else:
            selected_ids = self._effective_selected_work_region_ids(regions)
        selected_set = set(selected_ids)
        filtered = [region for region in regions if str(region.get("region_id", "")).strip() in selected_set]
        # If task explicitly provides selected_work_region_ids, respect that exact order.
        if (not force_use_all_regions) and selected_ids:
            ordered = []
            seen = set()
            for rid in selected_ids:
                rid_text = str(rid).strip()
                if (not rid_text) or (rid_text in seen):
                    continue
                region = region_by_id.get(rid_text)
                if region is not None:
                    ordered.append(region)
                    seen.add(rid_text)
            if ordered:
                filtered = ordered
        if not filtered:
            return []
        # Keep original region_id here.
        # Repeat expansion is handled centrally in planner_adapter by region_repeat_config.
        # If we rewrite IDs to "__lap_n" here, selected_work_region_ids matching may fail.
        return filtered

    def _sorted_work_region_ids(self):
        regions = list(self.task_config.work_regions or [])
        regions.sort(key=lambda region: int(region.get("order_index", 0)))
        return self._effective_selected_work_region_ids(regions)

    def _effective_crop_region(self, allow_overlay_fallback=True):
        crop = self.task_config.crop_region if isinstance(self.task_config.crop_region, dict) else {}
        points = crop.get("points", []) if isinstance(crop, dict) else []
        if len(points) >= 3 and bool(crop.get("enabled", True)):
            return crop
        if not allow_overlay_fallback:
            return {}
        try:
            overlay = self.map_service.get_overlay_regions() or {}
            overlay_crop = overlay.get("crop_region")
            if isinstance(overlay_crop, dict):
                overlay_points = overlay_crop.get("points", []) or []
                if len(overlay_points) >= 3 and bool(overlay_crop.get("enabled", True)):
                    return overlay_crop
        except Exception:
            pass
        return {}

    def _crop_preview_image_by_region(self, image, map_info):
        if image is None or map_info is None:
            return image
        # Path planning requests call _sync_task_regions_from_overlay() before rendering,
        # so task_config.crop_region is the cheap authoritative source here. Avoid
        # get_overlay_regions() on the hot render path because it deep-copies all regions.
        crop_region = self._effective_crop_region(allow_overlay_fallback=False)
        crop_points = crop_region.get("points", []) if isinstance(crop_region, dict) else []
        if len(crop_points) < 3:
            return image
        preview_h, preview_w = image.shape[:2]
        crop_cache_key = (
            self._region_cache_fingerprint([crop_region]),
            int(map_info.get("width", 0) or 0),
            int(map_info.get("height", 0) or 0),
            self._round_float(map_info.get("resolution", 0.0), 5),
            self._round_float(map_info.get("origin_x", 0.0), 4),
            self._round_float(map_info.get("origin_y", 0.0), 4),
            self._round_float(map_info.get("alignment_yaw", 0.0) or 0.0, 6),
            int(preview_w),
            int(preview_h),
        )
        if crop_cache_key == self._path_preview_crop_cache_key and self._path_preview_crop_cache_bbox is not None:
            x0, y0, x1, y1 = self._path_preview_crop_cache_bbox
        else:
            scale_x = float(preview_w) / float(max(1, map_info["width"]))
            scale_y = float(preview_h) / float(max(1, map_info["height"]))
            polygon = self._map_points_to_preview_pixels(
                crop_points,
                map_info,
                scale_x,
                scale_y,
                preview_w,
                preview_h,
            )
            if len(polygon) < 3:
                return image
            arr = np.array(polygon, dtype=np.int32)
            min_x = int(max(0, np.min(arr[:, 0])))
            max_x = int(min(preview_w - 1, np.max(arr[:, 0])))
            min_y = int(max(0, np.min(arr[:, 1])))
            max_y = int(min(preview_h - 1, np.max(arr[:, 1])))
            if not (max_x > min_x and max_y > min_y):
                return image
            pad = 4
            x0 = max(0, min_x - pad)
            y0 = max(0, min_y - pad)
            x1 = min(preview_w, max_x + 1 + pad)
            y1 = min(preview_h, max_y + 1 + pad)
            self._path_preview_crop_cache_key = crop_cache_key
            self._path_preview_crop_cache_bbox = (x0, y0, x1, y1)
        cropped = image[y0:y1, x0:x1]
        rospy.loginfo_throttle(
            2.0,
            "Path preview crop applied: src=%dx%d dst=%dx%d crop_bbox=(%d,%d)-(%d,%d)",
            preview_w,
            preview_h,
            int(cropped.shape[1]),
            int(cropped.shape[0]),
            x0,
            y0,
            x1,
            y1,
        )
        return cropped

    def _handle_plan_now(self, _req):
        from grinder_scheduler.map_activation import busy
        if not self._map_mode_delete_lock.acquire(False):
            return TriggerResponse(success=False, message="地图操作中，不能重新规划")
        try:
            if busy(self) or self._map_switching or getattr(self, "_map_trial", None):
                return TriggerResponse(success=False, message="设备忙，不能重新规划")
            success = self._plan_current_task()
        finally:
            self._map_mode_delete_lock.release()
        if success and self.current_path is not None:
            return TriggerResponse(
                success=True,
                message="planning_ok path_version={} points={}".format(
                    self.current_path.path_version,
                    len(self.current_path.points),
                ),
            )
        return TriggerResponse(success=False, message=self.last_error or "planning_failed")

    @motion_action(cancel_result=False)
    def _replan_execution(self):
        if getattr(self, "_snapshot_execution", None):
            self.replan_requested = False
            self._snapshot_execution["invalid"] = True
            self._pause_execution(reason="plan_invalid")
            return
        self._set_cmd_vel_forward_runtime_active(False, publish_zero=True, reason="task_replan")
        self.disc_enable_pub.publish(Bool(data=False))
        self._safe_stop_motion()
        if self._plan_current_task():
            with self._motion.commit():
                self.replan_requested = False
                self._exec_active = False
                self.state = SchedulerState.PAUSED
            success, message = self._resume_execution()
            if success:
                try:
                    self._publish_task_path_to_mqtt()
                except Exception as exc:
                    rospy.logwarn("MQTT replanned task path report failed: %s", exc)
            return success, message
        return False

    @motion_action(cancel_result=False)
    def _plan_current_task(self, force_use_all_regions=False, request_start_pose=None, request_end_pose=None, request_global_direction=None):
        if getattr(self, "_snapshot_execution", None):
            return False
        t_plan_total = time.perf_counter()
        self._ensure_offline_map_service_for_current_map("plan_current_task_entry")
        if not self._drawing_preflight():
            return False
        # Always plan against the latest map edit overlay (work/obstacle regions).
        self._sync_task_regions_from_overlay()
        self._merge_task_obstacle_regions_for_planning(
            self._current_map_id(),
            self.task_config.task_id,
        )
        self._sync_task_map_binding(update_binding=True)
        t_plan_sync = time.perf_counter()
        # Offline preview must never replace the active navigation map.
        if self._is_live_map_id(self._current_map_id()):
            raw_map_for_nav = self.ros_data_bridge.get_map()
            if raw_map_for_nav is not None:
                self.map_service.set_raw_map(raw_map_for_nav)
        t_plan_nav_refresh = time.perf_counter()
        selected_work_regions = self._resolve_plan_work_regions(force_use_all_regions=force_use_all_regions)
        has_task_info = bool(list(self.task_config.selected_work_region_ids or [])) or bool(
            dict(self.task_config.region_repeat_config or {})
        )
        rospy.loginfo(
            "Planning input regions: work_total=%d work_selected=%d obstacle=%d active_work_region_id=%s force_use_all=%s has_task_info=%s",
            len(self.task_config.work_regions),
            len(selected_work_regions),
            len(self.task_config.obstacle_regions),
            self.task_config.active_work_region_id or "<auto>",
            str(bool(force_use_all_regions)).lower(),
            str(bool(has_task_info)).lower(),
        )
        if not selected_work_regions:
            self._set_error("Planning failed: no valid work region")
            rospy.logwarn("Planning aborted: no valid work region in overlay")
            return False
        requested_direction = str(request_global_direction or "").strip().lower()
        has_requested_direction = is_planning_direction(requested_direction)
        effective_global_direction = requested_direction if has_requested_direction else str(
            self.task_config.global_direction or "x"
        ).strip().lower()
        effective_global_direction = normalize_planning_direction(effective_global_direction)
        # Keep each work region's own planning direction. PathPlanRequest.global_direction is
        # only a fallback for legacy/empty region direction, not a global override.
        direction_summary = []
        for region in selected_work_regions:
            if not isinstance(region, dict):
                continue
            region_id = str(region.get("region_id", "") or "").strip() or "<empty>"
            region_direction = normalize_planning_direction(
                region.get("global_direction", ""),
                effective_global_direction,
            )
            direction_summary.append("{}:{}".format(region_id, region_direction))
        rospy.loginfo(
            "Planning region directions: fallback=%s regions=%s",
            effective_global_direction,
            ",".join(direction_summary) if direction_summary else "<none>",
        )
        map_info = self.map_service.get_map_info()
        composed_map = self.map_service.compose_map()
        t_plan_map_ready = time.perf_counter()
        if map_info is None or composed_map is None:
            rospy.logwarn("Planning skipped: map_info or composed_map is empty")
            self._set_error("Cannot plan without a map")
            return False
        service_source = str(getattr(self.map_service, "_grinder_map_source", "") or "")
        service_map_id = str(getattr(self.map_service, "_grinder_map_id", "") or "")
        rospy.loginfo(
            "Planning started: task_id=%s map_id=%s map_source=%s service_source=%s service_map_id=%s map_version=%s map_size=%sx%s resolution=%.4f",
            self.task_config.task_id or "task",
            self._current_map_id(),
            "live" if self._is_live_map_id(self._current_map_id()) else "offline_raw_grid",
            service_source or "<unknown>",
            service_map_id or "<empty>",
            map_info.get("map_version", 0),
            map_info.get("width", 0),
            map_info.get("height", 0),
            float(map_info.get("resolution", 0.0)),
        )
        with self._motion.commit():
            self.state = SchedulerState.PLANNING
        try:
            current_pose = self.ros_data_bridge.get_pose()
            t_plan_pose = time.perf_counter()
            rospy.loginfo(
                "Plan request poses: current_pose=(%.3f, %.3f, %.1fdeg) request_start=(%s) request_end=(%s)",
                float(current_pose.get("x", 0.0)),
                float(current_pose.get("y", 0.0)),
                float(current_pose.get("heading_deg", 0.0)),
                (
                    "{:.3f}, {:.3f}, {:.1f}deg".format(
                        float((request_start_pose or {}).get("x", 0.0)),
                        float((request_start_pose or {}).get("y", 0.0)),
                        float((request_start_pose or {}).get("heading_deg", 0.0)),
                    )
                    if request_start_pose
                    else "<empty>"
                ),
                (
                    "{:.3f}, {:.3f}, {:.1f}deg".format(
                        float((request_end_pose or {}).get("x", 0.0)),
                        float((request_end_pose or {}).get("y", 0.0)),
                        float((request_end_pose or {}).get("heading_deg", 0.0)),
                    )
                    if request_end_pose
                    else "<empty>"
                ),
            )
            plan_task_config = TaskConfigModel(
                task_id=self.task_config.task_id,
                map_id=self.task_config.map_id,
                work_regions=selected_work_regions,
                obstacle_regions=self.task_config.obstacle_regions,
                erase_regions=self.task_config.erase_regions,
                crop_region=self.task_config.crop_region,
                active_work_region_id=self.task_config.active_work_region_id,
                selected_work_region_ids=self.task_config.selected_work_region_ids,
                region_repeat_config=self.task_config.region_repeat_config,
                vehicle_width=self.task_config.vehicle_width,
                vehicle_length=self.task_config.vehicle_length,
                default_path_spacing=self.task_config.default_path_spacing,
                global_direction=effective_global_direction,
                planning_angle_deg=(
                    self._alignment_yaw_deg_for_sl_link_report(self._current_map_id())
                    + self._rotation_alignment_delta_deg_for_map_id(self._current_map_id())
                ),
                turn_radius=self.task_config.turn_radius,
                overlap_ratio=self.task_config.overlap_ratio,
                inflation_radius=self.task_config.inflation_radius,
                endpoint_margin=self.task_config.endpoint_margin,
                output_point_spacing=self.task_config.output_point_spacing,
                aligned_obstacle_inflation=self.task_config.aligned_obstacle_inflation,
                aligned_obstacle_max_extent=self.task_config.aligned_obstacle_max_extent,
                obstacle_corner_angle_deg=self.task_config.obstacle_corner_angle_deg,
                obstacle_avoidance_distance=self.task_config.obstacle_avoidance_distance,
                current_pose=current_pose,
                start_pose=request_start_pose or {},
                end_pose=request_end_pose or {},
                continuation=self._planning_continuation(current_pose, request_start_pose, request_end_pose),
            )
            planning_map = composed_map
            planning_map_info = map_info
            planning_task_config = plan_task_config
            planning_map_id = self._current_map_id()
            rospy.loginfo(
                "Planning on source map with mst27 angle: frame_id=%s map_id=%s alignment_yaw_deg=%.3f delta_deg=%.3f direction_angle_deg=%.3f map_size=%sx%s",
                planning_map_info.get("frame_id", self._live_map_source_frame),
                planning_map_id,
                self._alignment_yaw_deg_for_sl_link_report(planning_map_id),
                self._rotation_alignment_delta_deg_for_map_id(planning_map_id),
                float(planning_task_config.planning_angle_deg),
                int(planning_map_info.get("width", 0)),
                int(planning_map_info.get("height", 0)),
            )
            t_plan_align = time.perf_counter()
            planned_path = self.planner.plan(
                self.task_config.task_id or "task",
                planning_map,
                planning_map_info,
                planning_task_config,
            )
            t_plan_algorithm = time.perf_counter()
            t_plan_path_transform = time.perf_counter()
            from grinder_scheduler.navigation_watch import execution_grid
            nav_grid = execution_grid(self.planner, composed_map, map_info, planning_task_config)
            with self._motion.commit():
                if planned_path is not None:
                    planned_path.navigation_identity = self._navigation_map_identity(map_info, nav_grid)
                self.current_path = planned_path
            self._invalidate_path_preview_payload_cache()
            # Disable synthetic prepended start point:
            # if planner injected a first point marked as start_pose/current_pose,
            # drop it so navigation follows only planned region path points.
            try:
                if self.current_path is not None and isinstance(self.current_path.points, list) and len(self.current_path.points) > 1:
                    first = self.current_path.points[0] if isinstance(self.current_path.points[0], dict) else {}
                    first_point_type = str(first.get("point_type", "") or "").strip().lower()
                    first_source = str(first.get("source", "") or "").strip().lower()
                    if first_point_type in ("start_pose", "current_pose", "injected_start") or first_source in (
                        "start_pose",
                        "current_pose",
                        "injected_start",
                    ):
                        self.current_path.points = self.current_path.points[1:]
                        if self.current_path.nav_path is not None and hasattr(self.current_path.nav_path, "poses"):
                            if len(self.current_path.nav_path.poses) > 1:
                                self.current_path.nav_path.poses = self.current_path.nav_path.poses[1:]
                        rospy.loginfo("Removed prepended start point from planned path.")
            except Exception as _exc:
                rospy.logwarn("Failed to remove prepended start point safely: %s", _exc)
            self._current_plan_scope = "all" if len(selected_work_regions) > 1 else "single"
            t_plan_assign = time.perf_counter()
        except MotionCancelled:
            raise
        except Exception as exc:
            self._motion.check()
            rospy.logerr("Planning failed with exception: %s", exc)
            with self._motion.commit():
                self.current_path = None
            self._set_error("Planning failed: {}".format(exc))
            return False

        if self.current_path is None or not self.current_path.points:
            rospy.logwarn("Planning finished but returned empty path")
            self._set_error("Planning failed: empty path")
            return False

        if getattr(self, "_editor_trial", False):
            self.state = SchedulerState.READY
            return True
        if getattr(self, "_pillar_grinding", None) is not None:
            self._build_pillar_grinding(planning_map, planning_map_info, planning_task_config,
                                        skip_first_edge=False)
        self._rebuild_active_segments()
        if plan_task_config.continuation:
            checkpoint = self._continuation_checkpoint
            checkpoint.update(path=self.current_path, progress_s=0.0, segment_index=0,
                              map_stamp=self._continuation_map_stamp(map_info))
        elif self.task_config.task_id:
            self._continuation_checkpoint = None
        t_plan_segments = time.perf_counter()
        self.current_path.nav_path.header.stamp = rospy.Time.now()
        for pose in self.current_path.nav_path.poses:
            pose.header.stamp = self.current_path.nav_path.header.stamp
        self._publish_path_to_navigation(publish_goal=False, reason="plan_success")
        t_plan_publish = time.perf_counter()
        self.current_path_index = 0
        self.last_error = ""
        self._publish_preview_metadata(map_info)
        t_plan_metadata = time.perf_counter()
        if self._planned_path_preview_save_on_plan:
            self._save_planned_path_preview(map_info)
        else:
            rospy.loginfo("Skip planned path preview save inside planning; PathPlanResponse will build/save it.")
        t_plan_preview_save = time.perf_counter()
        self._save_planned_path_debug_json(map_info)
        t_plan_debug = time.perf_counter()
        if self._save_state_on_plan_success:
            self._save_local_state()
        else:
            rospy.loginfo("Skip scheduler state save on plan success; persistent task/map state is unchanged.")
        t_plan_state = time.perf_counter()
        with self._motion.commit():
            self.state = SchedulerState.READY
        rospy.loginfo(
            "Plan current task perf: total=%.1fms sync=%.1fms nav_refresh=%.1fms map_ready=%.1fms pose=%.1fms align=%.1fms algorithm=%.1fms path_transform=%.1fms assign=%.1fms segments=%.1fms publish=%.1fms metadata=%.1fms preview_save=%.1fms debug=%.1fms state_save=%.1fms path_points=%d",
            (t_plan_state - t_plan_total) * 1000.0,
            (t_plan_sync - t_plan_total) * 1000.0,
            (t_plan_nav_refresh - t_plan_sync) * 1000.0,
            (t_plan_map_ready - t_plan_nav_refresh) * 1000.0,
            (t_plan_pose - t_plan_map_ready) * 1000.0,
            (t_plan_align - t_plan_pose) * 1000.0,
            (t_plan_algorithm - t_plan_align) * 1000.0,
            (t_plan_path_transform - t_plan_algorithm) * 1000.0,
            (t_plan_assign - t_plan_path_transform) * 1000.0,
            (t_plan_segments - t_plan_assign) * 1000.0,
            (t_plan_publish - t_plan_segments) * 1000.0,
            (t_plan_metadata - t_plan_publish) * 1000.0,
            (t_plan_preview_save - t_plan_metadata) * 1000.0,
            (t_plan_debug - t_plan_preview_save) * 1000.0,
            (t_plan_state - t_plan_debug) * 1000.0,
            len(self.current_path.points),
        )
        rospy.loginfo(
            "Planning success: path_version=%s points=%s length_m=%.3f",
            self.current_path.path_version,
            len(self.current_path.points),
            float(self.current_path.length_m),
        )
        return True

    def _save_planned_path_preview(self, map_info):
        if self.current_path is None or not self.current_path.points:
            return
        try:
            payload = self._build_path_preview_payload(map_info)
            if payload is None:
                raise RuntimeError("Failed to build path preview payload")
            self._save_path_preview_bytes(payload[0], payload[1], map_info)
        except Exception as exc:
            rospy.logwarn("Failed to save planned path preview: %s", exc)

    def _save_path_preview_bytes(self, image_data, image_format, map_info):
        if self.current_path is None:
            return
        os.makedirs(self._planned_path_preview_dir, exist_ok=True)
        ext = str(image_format or "jpg")
        latest_files = [
            os.path.join(self._planned_path_preview_dir, "aurora_path_preview_latest.{}".format(ext)),
        ]
        for full_path in latest_files:
            with open(full_path, "wb") as handle:
                handle.write(image_data)
        rospy.loginfo(
            "Saved planned path preview latest file: %s",
            latest_files[0],
        )

    @staticmethod
    def _round_float(value, digits=4):
        try:
            return round(float(value), digits)
        except Exception:
            return 0.0

    def _region_cache_fingerprint(self, regions):
        fingerprint = []
        for region in list(regions or []):
            if not isinstance(region, dict):
                continue
            points = []
            for point in list(region.get("points", []) or []):
                if isinstance(point, dict):
                    points.append((
                        self._round_float(point.get("x", 0.0), 4),
                        self._round_float(point.get("y", 0.0), 4),
                    ))
            start_pose = region.get("start_pose", {}) if isinstance(region.get("start_pose", {}), dict) else {}
            end_pose = region.get("end_pose", {}) if isinstance(region.get("end_pose", {}), dict) else {}
            fingerprint.append((
                str(region.get("region_id", "") or ""),
                str(region.get("name", "") or ""),
                int(region.get("order_index", 0) or 0),
                str(region.get("global_direction", "") or "").lower(),
                tuple(points),
                str(region.get("source", "")),
                float(region.get("inflation_m", 0)),
                float(region.get("geometry_error_m", 0)),
                bool(region.get("enabled", True)),
                int(region.get("drawing_action", 0)),
                int(region.get("layer_version", 0)),
                (
                    self._round_float(start_pose.get("x", 0.0), 4),
                    self._round_float(start_pose.get("y", 0.0), 4),
                    self._round_float(start_pose.get("heading_deg", 0.0), 2),
                ),
                (
                    self._round_float(end_pose.get("x", 0.0), 4),
                    self._round_float(end_pose.get("y", 0.0), 4),
                    self._round_float(end_pose.get("heading_deg", 0.0), 2),
                ),
            ))
        return tuple(fingerprint)

    def _current_pose_cache_fingerprint(self):
        pose = self.ros_data_bridge.get_pose() or {}
        heading_deg = self._round_float(pose.get("heading_deg", 0.0), 1)
        return (
            self._round_float(pose.get("x", 0.0), 1),
            self._round_float(pose.get("y", 0.0), 1),
            int(round(float(heading_deg) / 5.0)) * 5,
        )

    def _path_plan_request_cache_fingerprint(
        self,
        map_info,
        selected_ids,
        request_start_pose,
        request_end_pose,
        request_global_direction,
        use_all,
    ):
        map_info = map_info if isinstance(map_info, dict) else {}
        return (
            str(self.task_config.map_id or self._current_map_id() or ""),
            str(self.task_config.task_id or ""),
            int(map_info.get("map_version", 0) or 0),
            int(map_info.get("width", 0) or 0),
            int(map_info.get("height", 0) or 0),
            self._round_float(map_info.get("resolution", 0.0), 5),
            self._round_float(map_info.get("origin_x", 0.0), 4),
            self._round_float(map_info.get("origin_y", 0.0), 4),
            tuple(str(item or "") for item in list(selected_ids or [])),
            tuple(sorted((str(k), int(v)) for k, v in dict(self.task_config.region_repeat_config or {}).items())),
            tuple(getattr(self._drawings().local, "planning", None) or ("", 0)),
            self._region_cache_fingerprint(self.task_config.work_regions),
            self._region_cache_fingerprint(self.task_config.obstacle_regions),
            self._region_cache_fingerprint(self.task_config.erase_regions),
            self._region_cache_fingerprint([self.task_config.crop_region] if self.task_config.crop_region else []),
            tuple(sorted((str(k), self._round_float(v, 3)) for k, v in dict(request_start_pose or {}).items())),
            tuple(sorted((str(k), self._round_float(v, 3)) for k, v in dict(request_end_pose or {}).items())),
            str(request_global_direction or "x"),
            bool(use_all),
            self._current_pose_cache_fingerprint(),
            self._round_float(self._navigation_alignment_yaw() or 0.0, 6),
            self._round_float(
                self._rotation_alignment_delta_deg_for_map_id(self.task_config.map_id),
                6,
            ),
        )

    def _path_preview_payload_cache_fingerprint(self, map_info):
        if self.current_path is None or not self.current_path.points:
            return None
        map_info = map_info if isinstance(map_info, dict) else {}
        return (
            str(self.task_config.map_id or self._current_map_id() or ""),
            str(self.current_path.task_id or ""),
            int(self.current_path.path_version),
            int(len(self.current_path.points)),
            self._round_float(self.current_path.length_m, 3),
            int(map_info.get("map_version", 0) or 0),
            int(map_info.get("width", 0) or 0),
            int(map_info.get("height", 0) or 0),
            self._round_float(map_info.get("resolution", 0.0), 5),
            self._round_float(map_info.get("origin_x", 0.0), 4),
            self._round_float(map_info.get("origin_y", 0.0), 4),
            str(self._current_plan_scope or ""),
            int(self._planned_path_preview_max_edge),
            str(self._planned_path_preview_format or "").lower(),
            bool(self._planned_path_preview_include_overlay),
            bool(self._planned_path_preview_show_direction),
            tuple(getattr(self._drawings().local, "planning", None) or ("", 0)),
            self._region_cache_fingerprint(self.task_config.work_regions),
            self._region_cache_fingerprint(self.task_config.obstacle_regions),
            self._region_cache_fingerprint(self.task_config.erase_regions),
            self._region_cache_fingerprint([self.task_config.crop_region] if self.task_config.crop_region else []),
            self._round_float(self._navigation_alignment_yaw() or 0.0, 6),
        )

    def _invalidate_path_preview_payload_cache(self):
        self._path_preview_payload_cache_key = None
        self._path_preview_payload_cache = None

    def _path_preview_overlay_base_cache_fingerprint(self, render_map_info, preview_w, preview_h):
        map_info = render_map_info if isinstance(render_map_info, dict) else {}
        return (
            str(self.task_config.map_id or self._current_map_id() or ""),
            int(map_info.get("map_version", 0) or 0),
            int(map_info.get("width", 0) or 0),
            int(map_info.get("height", 0) or 0),
            int(preview_w),
            int(preview_h),
            self._round_float(map_info.get("resolution", 0.0), 5),
            self._round_float(map_info.get("origin_x", 0.0), 4),
            self._round_float(map_info.get("origin_y", 0.0), 4),
            self._round_float(map_info.get("alignment_yaw", 0.0) or 0.0, 6),
            self._region_cache_fingerprint(self.task_config.obstacle_regions),
            self._region_cache_fingerprint(self.task_config.erase_regions),
            self._region_cache_fingerprint([self.task_config.crop_region] if self.task_config.crop_region else []),
        )

    def _invalidate_path_preview_overlay_base_cache(self):
        self._path_preview_overlay_base_cache_key = None
        self._path_preview_overlay_base_cache = None

    def _preview_snapshot_cache_token(self, map_info, max_edge, image_format, include_overlay, alignment_kwargs):
        if not isinstance(map_info, dict):
            return None
        alignment_yaw = alignment_kwargs.get("alignment_yaw", None)
        aligned_frame_id = alignment_kwargs.get("aligned_frame_id", "")
        return (
            str(self._current_map_id() or ""),
            int(map_info.get("seq", 0) or 0),
            int(map_info.get("stamp_ns", 0) or 0),
            int(map_info.get("map_version", 0) or 0),
            int(map_info.get("width", 0) or 0),
            int(map_info.get("height", 0) or 0),
            float(map_info.get("resolution", 0.0) or 0.0),
            float(map_info.get("origin_x", 0.0) or 0.0),
            float(map_info.get("origin_y", 0.0) or 0.0),
            int(max_edge),
            str(image_format or "").lower(),
            bool(include_overlay),
            None if alignment_yaw is None else round(float(alignment_yaw), 6),
            str(aligned_frame_id or ""),
        )

    def _get_cached_preview_snapshot(self, max_edge, image_format, include_overlay, alignment_kwargs):
        map_info = self.map_service.get_map_info()
        if map_info is None:
            return None
        cache_key = self._preview_snapshot_cache_token(
            map_info,
            max_edge,
            image_format,
            include_overlay,
            alignment_kwargs,
        )
        if cache_key is not None and cache_key == self._preview_snapshot_cache_key and self._preview_snapshot_cache is not None:
            return self._preview_snapshot_cache
        snapshot = self.map_service.create_preview(
            None,
            max_edge,
            image_format,
            include_overlay,
            **alignment_kwargs
        )
        self._preview_snapshot_cache_key = cache_key
        self._preview_snapshot_cache = snapshot
        return snapshot

    def _save_planned_path_debug_json(self, map_info):
        if not self._planned_path_debug_enabled:
            return
        if self.current_path is None or not self.current_path.points:
            return
        try:
            os.makedirs(self._planned_path_debug_dir, exist_ok=True)
            map_id = str(self.task_config.map_id or self._current_map_id() or "").strip()
            filename = "planned_path_map{}_task{}_latest.json".format(
                self._sanitize_name(map_id or "map"),
                self._sanitize_name(self.current_path.task_id or "task"),
            )
            full_path = os.path.join(self._planned_path_debug_dir, filename)
            payload = {
                "saved_at": int(time.time()),
                "task_id": str(self.current_path.task_id or ""),
                "map_id": map_id,
                "path_version": int(self.current_path.path_version),
                "path_length_m": float(self.current_path.length_m),
                "path_point_count": int(len(self.current_path.points)),
                "estimated_time_s": float(self._estimate_plan_time_s(self.current_path.length_m)),
                "frame_id": str((map_info or {}).get("frame_id", "")),
                "map_info": {
                    "map_version": int((map_info or {}).get("map_version", 0)),
                    "width": int((map_info or {}).get("width", 0)),
                    "height": int((map_info or {}).get("height", 0)),
                    "resolution": float((map_info or {}).get("resolution", 0.0)),
                    "origin_x": float((map_info or {}).get("origin_x", 0.0)),
                    "origin_y": float((map_info or {}).get("origin_y", 0.0)),
                },
                "points": list(self.current_path.points),
            }
            if self.current_path.pillar_grinding is not None:
                payload["pillar_grinding"] = self.current_path.pillar_grinding.to_dict()
            with open(full_path, "w", encoding="utf-8") as handle:
                json.dump(payload, handle, ensure_ascii=False, indent=2)
            rospy.loginfo("Saved planned path debug json to %s", full_path)
        except Exception as exc:
            rospy.logwarn("Failed to save planned path debug json: %s", exc)

    def _remove_planned_path_debug_for_map(self, map_id):
        target_map_id = str(map_id or "").strip()
        if not target_map_id or not self._planned_path_debug_dir:
            return 0
        if not os.path.isdir(self._planned_path_debug_dir):
            return 0
        target_token = "planned_path_map{}_".format(self._sanitize_name(target_map_id))
        removed = 0
        for filename in os.listdir(self._planned_path_debug_dir):
            if not filename.endswith(".json"):
                continue
            full_path = os.path.join(self._planned_path_debug_dir, filename)
            if not os.path.isfile(full_path):
                continue
            should_remove = filename.startswith(target_token)
            if not should_remove:
                try:
                    with open(full_path, "r", encoding="utf-8") as handle:
                        payload = json.load(handle)
                    should_remove = str(payload.get("map_id", "") or "").strip() == target_map_id
                except Exception:
                    should_remove = False
            if not should_remove:
                continue
            try:
                os.remove(full_path)
                removed += 1
            except Exception as exc:
                rospy.logwarn("Failed to remove path debug file for map_id=%s path=%s: %s", target_map_id, full_path, exc)
        if removed > 0:
            rospy.loginfo("Removed planned path debug files: map_id=%s count=%d", target_map_id, removed)
        return removed

    def _build_path_preview_payload(self, map_info):
        if self.current_path is None or not self.current_path.points:
            return None
        cache_key = self._path_preview_payload_cache_fingerprint(map_info)
        if cache_key is not None and cache_key == self._path_preview_payload_cache_key and self._path_preview_payload_cache is not None:
            rospy.loginfo(
                "Path preview cache hit: path_version=%s bytes=%d",
                int(self.current_path.path_version),
                len(self._path_preview_payload_cache[0] or b""),
            )
            return self._path_preview_payload_cache
        t0_all = time.perf_counter()
        if self._current_plan_scope == "all":
            selected_work_regions = self._resolve_plan_work_regions(force_use_all_regions=True)
        else:
            selected_work_regions = self._resolve_plan_work_regions(force_use_all_regions=False)
        t1_regions = time.perf_counter()
        alignment_kwargs = self._path_planning_preview_alignment_kwargs(self._current_map_id())
        alignment_yaw = alignment_kwargs.get("alignment_yaw", None)
        snapshot = self._get_cached_preview_snapshot(
            self._planned_path_preview_max_edge,
            self._planned_path_preview_format,
            False,
            alignment_kwargs,
        )
        if snapshot is None:
            return None
        t2_snapshot = time.perf_counter()
        image = snapshot.preview_image.copy() if snapshot.preview_image is not None else None
        if image is None:
            image = cv2.imdecode(np.frombuffer(snapshot.preview_data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return None
        t3_image = time.perf_counter()
        render_map_info = {
            "width": int(snapshot.width),
            "height": int(snapshot.height),
            "origin_x": float(snapshot.origin_x),
            "origin_y": float(snapshot.origin_y),
            "resolution": float(snapshot.resolution),
            "map_version": int(snapshot.map_version),
            "frame_id": snapshot.frame_id,
            "alignment_yaw": alignment_yaw,
        }
        preview_h, preview_w = image.shape[:2]
        scale_x = float(preview_w) / float(max(1, render_map_info["width"]))
        scale_y = float(preview_h) / float(max(1, render_map_info["height"]))
        overlay_base_cache_key = self._path_preview_overlay_base_cache_fingerprint(
            render_map_info,
            preview_w,
            preview_h,
        )

        def _region_to_preview_polygon(region_points):
            return [list(item) for item in self._map_points_to_preview_pixels(
                region_points,
                render_map_info,
                scale_x,
                scale_y,
                preview_w,
                preview_h,
            )]

        if (
            overlay_base_cache_key is not None
            and overlay_base_cache_key == self._path_preview_overlay_base_cache_key
            and self._path_preview_overlay_base_cache is not None
        ):
            image = self._path_preview_overlay_base_cache.copy()
            rospy.loginfo("Path preview overlay base cache hit: preview=%dx%d", preview_w, preview_h)
        else:
            self._paint_region_overrides_for_path_preview(image, render_map_info, scale_x, scale_y, _region_to_preview_polygon)
            self._path_preview_overlay_base_cache_key = overlay_base_cache_key
            self._path_preview_overlay_base_cache = image.copy()
        t4_overlay = time.perf_counter()

        path_pixels = self._map_points_to_preview_pixels(
            self.current_path.points,
            render_map_info,
            scale_x,
            scale_y,
            preview_w,
            preview_h,
        )
        polyline = []
        for point, pixel in zip(self.current_path.points, path_pixels):
            polyline.append({
                "x": int(pixel[0]),
                "y": int(pixel[1]),
                "path_type": str(point.get("path_type", "") or ""),
            })
        t5_path_pixels = time.perf_counter()
        # Display only selected work regions on path preview.
        for region in selected_work_regions:
            region_points = region.get("points", []) if isinstance(region, dict) else []
            if len(region_points) < 3:
                continue
            polygon = _region_to_preview_polygon(region_points)
            if len(polygon) >= 3:
                polygon_np = np.array(polygon, dtype=np.int32).reshape((-1, 1, 2))
                cv2.polylines(image, [polygon_np], isClosed=True, color=(0, 200, 0), thickness=1)
        t6_region_outline = time.perf_counter()
        if len(polyline) >= 2:
            region_segments = []
            def _draw_segments(type_filter, color):
                segment = []
                for item in polyline:
                    if type_filter(item["path_type"]):
                        segment.append([item["x"], item["y"]])
                    else:
                        if len(segment) >= 2:
                            seg_np = np.array(segment, dtype=np.int32).reshape((-1, 1, 2))
                            cv2.polylines(image, [seg_np], isClosed=False, color=color, thickness=1)
                        segment = []
                if len(segment) >= 2:
                    seg_np = np.array(segment, dtype=np.int32).reshape((-1, 1, 2))
                    cv2.polylines(image, [seg_np], isClosed=False, color=color, thickness=1)

            def _draw_non_connection(color):
                segment = []
                last_type = ""
                last_start = None
                for item in polyline:
                    t = str(item.get("path_type", "") or "")
                    if t == "connection":
                        if len(segment) >= 2:
                            seg_np = np.array(segment, dtype=np.int32).reshape((-1, 1, 2))
                            cv2.polylines(image, [seg_np], isClosed=False, color=color, thickness=1)
                            if last_start is not None:
                                region_segments.append((last_type, tuple(last_start), tuple(segment[-1])))
                        segment = []
                        last_type = ""
                        last_start = None
                        continue
                    # Break line when switching between different region path types
                    # to avoid fake straight links across disconnected regions.
                    if last_type and t != last_type:
                        if len(segment) >= 2:
                            seg_np = np.array(segment, dtype=np.int32).reshape((-1, 1, 2))
                            cv2.polylines(image, [seg_np], isClosed=False, color=color, thickness=1)
                            if last_start is not None:
                                region_segments.append((last_type, tuple(last_start), tuple(segment[-1])))
                        segment = []
                        last_start = None
                    if not segment:
                        last_start = [item["x"], item["y"]]
                    segment.append([item["x"], item["y"]])
                    last_type = t
                if len(segment) >= 2:
                    seg_np = np.array(segment, dtype=np.int32).reshape((-1, 1, 2))
                    cv2.polylines(image, [seg_np], isClosed=False, color=color, thickness=1)
                    if last_start is not None:
                        region_segments.append((last_type, tuple(last_start), tuple(segment[-1])))

            # 覆盖段：红色（按各区域分段）；区域间连接段：青色（更容易区分）
            _draw_non_connection((0, 0, 255))
            _draw_segments(lambda t: t == "connection", (255, 255, 0))
            # Bridge tiny visual gaps at connection/coverage boundaries. The
            # path itself is continuous, but drawing connection and coverage in
            # different passes can leave a one-segment gap in the preview.
            connection_boundary_lines = []
            for idx in range(len(polyline) - 1):
                t0 = str(polyline[idx].get("path_type", "") or "")
                t1 = str(polyline[idx + 1].get("path_type", "") or "")
                if (t0 == "connection") == (t1 == "connection"):
                    continue
                p0 = (int(polyline[idx]["x"]), int(polyline[idx]["y"]))
                p1 = (int(polyline[idx + 1]["x"]), int(polyline[idx + 1]["y"]))
                connection_boundary_lines.append((p0, p1))
                cv2.line(image, p0, p1, (255, 255, 0), thickness=1, lineType=cv2.LINE_AA)
            if self._planned_path_preview_show_direction:
                arrow_step = self._planned_path_preview_arrow_step
                arrow_len_px = float(self._planned_path_preview_arrow_len_px)
                for idx in range(0, len(polyline) - 1, arrow_step):
                    p0 = polyline[idx]
                    p1 = polyline[min(idx + 1, len(polyline) - 1)]
                    dx = float(p1["x"] - p0["x"])
                    dy = float(p1["y"] - p0["y"])
                    norm = math.hypot(dx, dy)
                    if norm < 1.0:
                        continue
                    ux = dx / norm
                    uy = dy / norm
                    ex = int(round(float(p0["x"]) + ux * arrow_len_px))
                    ey = int(round(float(p0["y"]) + uy * arrow_len_px))
                    start_pt = (int(p0["x"]), int(p0["y"]))
                    end_pt = (max(0, min(preview_w - 1, ex)), max(0, min(preview_h - 1, ey)))
                    color = (255, 255, 0) if str(p0.get("path_type", "")) == "connection" else (0, 120, 255)
                    cv2.arrowedLine(
                        image,
                        start_pt,
                        end_pt,
                        color,
                        thickness=1,
                        line_type=cv2.LINE_AA,
                        tipLength=0.45,
                    )
            # Keep only start/end markers; index labels and direction arrows stay disabled by policy.
            cv2.circle(image, (polyline[0]["x"], polyline[0]["y"]), 5, (0, 220, 0), thickness=-1)
            cv2.circle(image, (polyline[-1]["x"], polyline[-1]["y"]), 5, (0, 140, 255), thickness=-1)
            # Mark start/end for each region segment to make region handoff explicit.
            for seg_type, seg_start, seg_end in region_segments:
                if not seg_type or seg_type == "connection":
                    continue
                cv2.circle(image, (int(seg_start[0]), int(seg_start[1])), 4, (0, 220, 0), thickness=-1)
                cv2.circle(image, (int(seg_end[0]), int(seg_end[1])), 4, (0, 140, 255), thickness=-1)
            # Redraw boundary lines after markers, otherwise solid start/end
            # markers can visually hide the connection and look like a gap.
            for p0, p1 in connection_boundary_lines:
                cv2.line(image, p0, p1, (255, 255, 0), thickness=1, lineType=cv2.LINE_AA)
        t7_path_draw = time.perf_counter()
        image = self._crop_preview_image_by_region(image, render_map_info)
        t8_crop = time.perf_counter()
        ext = ".png" if snapshot.preview_format.lower() == "png" else ".jpg"
        ok, buffer = cv2.imencode(ext, image)
        if not ok:
            return None
        t9_encode = time.perf_counter()
        rospy.loginfo(
            "Path preview perf: total=%.1fms resolve_regions=%.1fms snapshot=%.1fms image_ready=%.1fms overlay=%.1fms path_pixels=%.1fms region_outline=%.1fms path_draw=%.1fms crop=%.1fms encode=%.1fms path_points=%d selected_regions=%d preview=%dx%d",
            (t9_encode - t0_all) * 1000.0,
            (t1_regions - t0_all) * 1000.0,
            (t2_snapshot - t1_regions) * 1000.0,
            (t3_image - t2_snapshot) * 1000.0,
            (t4_overlay - t3_image) * 1000.0,
            (t5_path_pixels - t4_overlay) * 1000.0,
            (t6_region_outline - t5_path_pixels) * 1000.0,
            (t7_path_draw - t6_region_outline) * 1000.0,
            (t8_crop - t7_path_draw) * 1000.0,
            (t9_encode - t8_crop) * 1000.0,
            len(self.current_path.points),
            len(selected_work_regions),
            int(image.shape[1]),
            int(image.shape[0]),
        )
        payload = (buffer.tobytes(), snapshot.preview_format, render_map_info, int(image.shape[1]), int(image.shape[0]))
        self._path_preview_payload_cache_key = cache_key
        self._path_preview_payload_cache = payload
        return payload

    def _build_failed_plan_preview_payload(self, error_message):
        try:
            t0_all = time.perf_counter()
            alignment_kwargs = self._path_planning_preview_alignment_kwargs(self._current_map_id())
            alignment_yaw = alignment_kwargs.get("alignment_yaw", None)
            snapshot = self._get_cached_preview_snapshot(
                self._planned_path_preview_max_edge,
                self._planned_path_preview_format,
                self._planned_path_preview_include_overlay,
                alignment_kwargs,
            )
            if snapshot is None:
                return None
            t1_snapshot = time.perf_counter()
            image = snapshot.preview_image.copy() if snapshot.preview_image is not None else None
            if image is None:
                image = cv2.imdecode(np.frombuffer(snapshot.preview_data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                return snapshot.preview_data, snapshot.preview_format, None
            t2_image = time.perf_counter()
            render_map_info = {
                "width": int(snapshot.width),
                "height": int(snapshot.height),
                "origin_x": float(snapshot.origin_x),
                "origin_y": float(snapshot.origin_y),
                "resolution": float(snapshot.resolution),
                "map_version": int(snapshot.map_version),
                "frame_id": snapshot.frame_id,
                "alignment_yaw": alignment_yaw,
            }
            if render_map_info is not None:
                preview_h, preview_w = image.shape[:2]
                scale_x = float(preview_w) / float(max(1, render_map_info["width"]))
                scale_y = float(preview_h) / float(max(1, render_map_info["height"]))

                def _region_to_preview_polygon(region_points):
                    polygon = []
                    for point in region_points:
                        pixel_x, pixel_y = self._map_point_to_preview_pixel(
                            point,
                            render_map_info,
                            scale_x,
                            scale_y,
                            preview_w,
                            preview_h,
                        )
                        polygon.append([pixel_x, pixel_y])
                    return polygon

                self._paint_region_overrides_for_path_preview(image, render_map_info, scale_x, scale_y, _region_to_preview_polygon)
                image = self._crop_preview_image_by_region(image, render_map_info)
            t3_overlay_crop = time.perf_counter()
            text = "Planning failed: {}".format(error_message or "unknown")
            text = text[:120]
            cv2.putText(
                image,
                text,
                (16, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (0, 0, 255),
                2,
                cv2.LINE_AA,
            )
            t4_text = time.perf_counter()
            ext = ".png" if snapshot.preview_format.lower() == "png" else ".jpg"
            ok, buffer = cv2.imencode(ext, image)
            if not ok:
                return snapshot.preview_data, snapshot.preview_format, render_map_info
            t5_encode = time.perf_counter()
            rospy.loginfo(
                "Failed preview perf: total=%.1fms snapshot=%.1fms image_ready=%.1fms overlay_crop=%.1fms text=%.1fms encode=%.1fms preview=%dx%d msg_len=%d",
                (t5_encode - t0_all) * 1000.0,
                (t1_snapshot - t0_all) * 1000.0,
                (t2_image - t1_snapshot) * 1000.0,
                (t3_overlay_crop - t2_image) * 1000.0,
                (t4_text - t3_overlay_crop) * 1000.0,
                (t5_encode - t4_text) * 1000.0,
                int(image.shape[1]),
                int(image.shape[0]),
                len(str(error_message or "")),
            )
            return buffer.tobytes(), snapshot.preview_format, render_map_info
        except Exception:
            return None

    def _paint_region_overrides_for_path_preview(self, image, map_info, scale_x, scale_y, polygon_builder):
        try:
            overlay = self.map_service.get_overlay_regions() or {}
            public_obstacle_regions = overlay.get("obstacle_regions", []) or []
            erase_regions = overlay.get("erase_regions", []) or []
        except Exception:
            public_obstacle_regions = []
            erase_regions = []
        # Path planning synchronizes the public map regions first and then
        # appends the active task's private obstacle regions to task_config.
        # Render that effective list so the preview matches planner input,
        # without writing task-private regions back to the map overlay.
        obstacle_regions = list(self.task_config.obstacle_regions or [])
        if not obstacle_regions:
            obstacle_regions = list(public_obstacle_regions)
        obstacle_count = 0
        erase_count = 0
        obstacle_mask = np.zeros(image.shape[:2], dtype=np.uint8)
        erase_mask = np.zeros(image.shape[:2], dtype=np.uint8)
        for region in obstacle_regions:
            if not isinstance(region, dict):
                continue
            if not bool(region.get("enabled", True)):
                continue
            points = region.get("points", []) or []
            if len(points) < 3:
                continue
            poly = polygon_builder(points)
            if len(poly) < 3:
                continue
            # Obstacle-region visualization follows UNKNOWN tone on preview.
            cv2.fillPoly(obstacle_mask, [np.array(poly, dtype=np.int32)], color=255)
            obstacle_count += 1
        for region in erase_regions:
            if not isinstance(region, dict):
                continue
            if not bool(region.get("enabled", True)):
                continue
            points = region.get("points", []) or []
            if len(points) < 3:
                continue
            poly = polygon_builder(points)
            if len(poly) < 3:
                continue
            cv2.fillPoly(erase_mask, [np.array(poly, dtype=np.int32)], color=255)
            erase_count += 1
        # Cover polygon edge quantization gaps after world->preview projection.
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        obstacle_mask = cv2.dilate(obstacle_mask, kernel, iterations=1)
        erase_mask = cv2.dilate(erase_mask, kernel, iterations=1)
        if int(np.count_nonzero(erase_mask)) > 0:
            image[erase_mask > 0] = (245, 245, 245)
        if int(np.count_nonzero(obstacle_mask)) > 0:
            image[obstacle_mask > 0] = (180, 180, 180)
        rospy.loginfo_throttle(
            2.0,
            "Path preview paint override: obstacle_regions=%d erase_regions=%d",
            obstacle_count,
            erase_count,
        )

    def _sanitize_name(self, text):
        safe = "".join(ch if (ch.isalnum() or ch in ("_", "-")) else "_" for ch in str(text))
        return safe[:64] if safe else "task"

    def _register_saved_map(
        self,
        bundle_path,
        display_name="",
        explicit_map_id="",
        total_work_area_m2=0.0,
        estimated_time_s=-1.0,
        region_metrics=None,
        thumb_format="",
        thumb_b64="",
        thumb_width=0,
        thumb_height=0,
    ):
        try:
            bundle_dir = os.path.abspath(str(bundle_path or "").strip())
            if not bundle_dir or not os.path.isdir(bundle_dir):
                return "", ""
            map_id = str(explicit_map_id or os.path.basename(bundle_dir)).strip()
            name = str(display_name or "").strip() or map_id
            paths = self._super_lio_bundle_paths(map_id)
            required = (
                paths["loc_pcd_path"], paths["plan_pcd_path"],
                paths["yaml_path"], paths["image_path"],
            )
            if os.path.normpath(paths["bundle_dir"]) != os.path.normpath(bundle_dir):
                raise RuntimeError("map bundle path does not match map_id")
            for path in required:
                if not os.path.isfile(path) or os.path.getsize(path) <= 0:
                    raise RuntimeError("map asset missing or empty: {}".format(path))
            size_bytes = sum(int(os.path.getsize(path)) for path in required)
            old_record = self._map_registry.get(map_id, {})
            old_created_at = ""
            if isinstance(old_record, dict):
                old_created_at = str(old_record.get("created_at", "") or "").strip()
                if not old_created_at:
                    old_created_at = _format_ts_s(old_record.get("saved_at", 0))
            created_at = old_created_at or datetime.now().strftime("%Y-%m-%d %H:%M:%S")
            new_record = {
                "map_id": map_id,
                "name": name,
                "path": bundle_dir,
                "bundle_dir": bundle_dir,
                "map_revision": get_or_compute_map_asset_revision(bundle_dir),
                "loc_pcd_path": paths["loc_pcd_path"],
                "plan_pcd_path": paths["plan_pcd_path"],
                "yaml_path": paths["yaml_path"],
                "image_path": paths["image_path"],
                "size_bytes": size_bytes,
                "created_at": str(created_at),
                "saved_at": int(time.time()),
                "total_work_area_m2": float(max(0.0, float(total_work_area_m2 or 0.0))),
                "estimated_time_s": float(estimated_time_s if estimated_time_s is not None else -1.0),
                "region_metrics": list(region_metrics or []),
                "thumb_format": str(thumb_format or "").strip(),
                "thumb_b64": str(thumb_b64 or ""),
                "thumb_width": int(max(0, int(thumb_width or 0))),
                "thumb_height": int(max(0, int(thumb_height or 0))),
            }
            if isinstance(old_record, dict):
                for key in (
                    "alignment_yaw",
                    "alignment_yaw_deg",
                    "raw_grid_alignment_yaw",
                    "raw_grid_alignment_yaw_deg",
                    "app_rotation_deg",
                    "rotation_alignment_delta_deg",
                    "alignment_source_frame_id",
                    "alignment_frame_id",
                ):
                    if key in old_record:
                        new_record[key] = old_record[key]
            self._map_registry[map_id] = new_record
            return name, map_id
        except Exception as exc:
            rospy.logwarn("Failed to register saved map metadata: %s", exc)
            return "", ""

    def _queue_saved_map_upload(self, map_id, map_name):
        if getattr(getattr(self, "_map_publications", None), "enabled", False):
            return False  # Only export after the outer save has committed CAD and drafts.
        target_map_id = str(map_id or "").strip()
        if not target_map_id or self._is_editing_draft(target_map_id) or not self.platform_file_sync.enabled:
            return False
        record = self._find_recorded_map_by_id(target_map_id)
        map_dir = str(record.get("bundle_dir", "") if isinstance(record, dict) else "").strip()
        if not map_dir or not os.path.isdir(map_dir):
            rospy.logwarn("Map upload skipped because bundle is unavailable: map_id=%s", target_map_id)
            return False
        try:
            related_bindings = {}
            for task_id, binding in (self._task_bindings or {}).items():
                if not isinstance(binding, dict):
                    continue
                if str(binding.get("map_id", binding.get("mapId", "")) or "") == target_map_id:
                    related_bindings[str(task_id)] = {
                        key: deepcopy(binding[key]) for key in (
                            "task_id", "map_id", "mapId", "selected_work_region_ids",
                            "region_repeat_config", "active_work_region_id", "updated_at")
                        if key in binding
                    }
            manifest = {
                "schemaVersion": 2,
                "mapId": target_map_id,
                "mapName": str(map_name or ""),
                "map": {key: record[key] for key in (
                    "map_id", "name", "map_revision", "created_at", "saved_at", "size_bytes",
                    "total_work_area_m2", "estimated_time_s", "region_metrics",
                    "loc_pcd_path", "yaml_path", "image_path") if key in record},
                "taskBindings": related_bindings,
                "savedAt": int(time.time()),
            }
            return self.platform_file_sync.enqueue_map(
                target_map_id, map_name, map_dir, export_manifest=manifest,
            )
        except Exception as exc:
            rospy.logwarn("Failed to prepare map upload manifest: map_id=%s error=%s", target_map_id, exc)
            return False

    def _unregister_saved_map(self, target_path):
        target = str(target_path or "").strip()
        if target in self._map_registry:
            self._map_registry.pop(target, None)
            return
        abs_path = os.path.abspath(target) if target else ""
        for map_id, record in list(self._map_registry.items()):
            if isinstance(record, dict) and os.path.abspath(
                str(record.get("bundle_dir", "") or "")
            ) == abs_path:
                self._map_registry.pop(map_id, None)

    def _remove_task_bindings_for_map_aliases(self, aliases, reason=""):
        alias_set = {str(alias or "").strip() for alias in list(aliases or []) if str(alias or "").strip()}
        if not alias_set:
            return 0
        removed = 0
        for key in list(self._task_bindings.keys()):
            key_text = str(key)
            key_map_id = key_text.split("::", 1)[0] if "::" in key_text else ""
            record = self._task_bindings.get(key)
            record_map_id = ""
            if isinstance(record, dict):
                record_map_id = str(record.get("map_id", "") or "").strip()
                record_requested_map_id = str(record.get("requested_map_id", "") or "").strip()
            else:
                record_requested_map_id = ""
            if key_map_id in alias_set or record_map_id in alias_set or record_requested_map_id in alias_set:
                self._task_bindings.pop(key, None)
                removed += 1
        with self._task_obstacle_regions_lock:
            for key in list(self._task_obstacle_regions.keys()):
                key_text = str(key)
                key_map_id = key_text.split("::", 1)[0] if "::" in key_text else ""
                if key_map_id in alias_set:
                    self._task_obstacle_regions.pop(key, None)
        if isinstance(self._last_task_result, dict):
            last_map_id = str(self._last_task_result.get("map_id", "") or "").strip()
            if last_map_id in alias_set:
                self._last_task_result = {}
                rospy.loginfo(
                    "Cleared last task result: map_aliases=%s%s",
                    ",".join(sorted(alias_set)),
                    (" reason={}".format(reason) if reason else ""),
                )
        if removed > 0:
            rospy.loginfo(
                "Removed task bindings: map_aliases=%s count=%d%s",
                ",".join(sorted(alias_set)),
                removed,
                (" reason={}".format(reason) if reason else ""),
            )
        return removed

    def _find_recorded_map_by_id(self, map_id):
        target = str(map_id or "").strip()
        if not target:
            return None
        direct = (self._map_registry or {}).get(target)
        if isinstance(direct, dict):
            return direct
        for record in (self._map_registry or {}).values():
            if not isinstance(record, dict):
                continue
            if str(record.get("map_id", "")).strip() == target:
                return record
        return None

    def _iter_recorded_maps(self, target_dir=""):
        target_dir = os.path.abspath(target_dir) if target_dir else ""
        entries = []
        for record in (self._map_registry or {}).values():
            if isinstance(record, dict) and self._is_editing_draft(record.get("map_id", "")):
                continue
            if not isinstance(record, dict):
                continue
            path = os.path.abspath(str(record.get("bundle_dir", "")).strip())
            if not path or not os.path.isdir(path):
                continue
            if target_dir:
                try:
                    if os.path.commonpath([path, target_dir]) != target_dir:
                        continue
                except Exception:
                    continue
            map_id = str(record.get("map_id", "")).strip()
            name = str(record.get("name", "")).strip() or map_id
            size_bytes = int(record.get("size_bytes", 0) or 0)
            if size_bytes <= 0:
                # Saved maps already persist the size of their four runtime
                # assets. For legacy registry entries, stat only those assets
                # instead of recursively walking large PCD bundles on every
                # catalog request.
                asset_paths = (
                    str(record.get("loc_pcd_path", "")).strip() or os.path.join(path, "loc_map.pcd"),
                    str(record.get("plan_pcd_path", "")).strip() or os.path.join(path, "plan_map.pcd"),
                    str(record.get("yaml_path", "")).strip() or os.path.join(path, "map.yaml"),
                    str(record.get("image_path", "")).strip() or os.path.join(path, "map.pgm"),
                )
                try:
                    size_bytes = sum(
                        os.path.getsize(asset_path)
                        for asset_path in asset_paths
                        if os.path.isfile(asset_path)
                    )
                except Exception:
                    pass
            total_work_area_m2 = float(record.get("total_work_area_m2", 0.0) or 0.0)
            estimated_time_s = float(record.get("estimated_time_s", -1.0) or -1.0)
            entries.append((name, map_id, path, size_bytes, total_work_area_m2, estimated_time_s))
        entries.sort(key=lambda item: item[0].lower())
        return entries

    def _publish_preview_metadata(self, map_info):
        message = MapPreviewMetadata()
        message.header.stamp = rospy.Time.now()
        message.map_version = map_info["map_version"]
        message.width = map_info["width"]
        message.height = map_info["height"]
        message.resolution = map_info["resolution"]
        message.origin.position.x = map_info["origin_x"]
        message.origin.position.y = map_info["origin_y"]
        message.origin.orientation.w = 1.0
        message.frame_id = map_info["frame_id"]
        self.preview_meta_pub.publish(message)

    def _continuation_identity(self):
        config = asdict(self.task_config)
        for key in ("task_id", "current_pose", "start_pose", "end_pose",
                    "active_work_region_id", "continuation", "planning_angle_deg"):
            config.pop(key, None)
        map_id = self._current_map_id()
        record = self._find_recorded_map_by_id(map_id) or {}
        return {
            "config": json.dumps(config, sort_keys=True),
            "map_revision": str(record.get("map_revision") or ""),
            "alignment": (self._alignment_yaw_deg_for_sl_link_report(map_id),
                          self._rotation_alignment_delta_deg_for_map_id(map_id)),
        }

    @staticmethod
    def _continuation_map_stamp(map_info):
        return tuple(map_info.get(key) for key in (
            "map_version", "frame_id", "resolution", "width", "height", "origin_x", "origin_y"))

    def _planning_continuation(self, pose, request_start=None, request_end=None):
        checkpoint = getattr(self, "_continuation_checkpoint", None)
        task_id = self.task_config.task_id
        if not checkpoint or not task_id or checkpoint["identity"] != self._continuation_identity():
            return {}
        # A relocated robot or a newly selected endpoint is a fresh plan. Do
        # not silently join an old execution using only its task ID.
        def near(a, b):
            return math.hypot(float(a.get("x", 0.0)) - float(b.get("x", 0.0)),
                              float(a.get("y", 0.0)) - float(b.get("y", 0.0))) <= 0.5
        if not near(pose, checkpoint["pose"]):
            return {}
        if request_start and not near(request_start, checkpoint["pose"]):
            return {}
        continuation = dict(checkpoint["continuation"])
        if request_end and not near(request_end, continuation["end_pose"]):
            return {}
        if task_id != checkpoint["task_id"]:
            # The tablet creates a new ID when its start dialog is reopened.
            # Only transfer progress on the same recorded map with no explicit
            # endpoints, while the chassis still faces the saved work edge.
            if not checkpoint["identity"]["map_revision"] or request_start or request_end:
                return {}
            x, y, heading = (float(pose.get(key, math.nan)) for key in ("x", "y", "heading_deg"))
            if not all(map(math.isfinite, (x, y, heading))):
                return {}
            max_distance = min(0.2, self.task_config.default_path_spacing * 0.25)
            start = continuation["start_pose"]
            heading_error = (heading - continuation["heading_deg"] + 180.0) % 360.0 - 180.0
            if (math.hypot(x - start["x"], y - start["y"]) > max_distance
                    or abs(heading_error) > 45.0):
                return {}
        map_info = self.map_service.get_map_info() or {}
        if map_info.get("frame_id") != checkpoint["map_stamp"][1]:
            return {}
        return continuation

    def _capture_task_continuation(self):
        if self.current_path is None or not self.current_path.points:
            return
        if not self.task_config.task_id or self.current_path.task_id != self.task_config.task_id:
            self._continuation_checkpoint = None
            return
        pose = self.ros_data_bridge.get_pose()
        projection = self._project_robot_to_active_segment()
        continuation = coverage_continuation(
            self.current_path.points, projection["progress_s"], self.task_config.work_regions,
            self.task_config.global_direction,
            self._alignment_yaw_deg_for_sl_link_report(self._current_map_id())
            + self._rotation_alignment_delta_deg_for_map_id(self._current_map_id()))
        if not continuation:
            self._continuation_checkpoint = None
            return
        self._continuation_checkpoint = {
            "identity": self._continuation_identity(), "task_id": self.task_config.task_id,
            "path": self.current_path,
            "pose": dict(pose), "progress_s": float(projection["progress_s"]),
            "segment_index": int(self._active_segment_index), "continuation": continuation,
            "repeat_done": dict(self._exec_region_repeat_done),
            "map_stamp": self._continuation_map_stamp(self.map_service.get_map_info() or {}),
        }
        grinding = getattr(self, "_pillar_grinding", None)
        if grinding is not None:
            self._continuation_checkpoint["pillar_grinding"] = grinding.checkpoint()
        rospy.loginfo("Task continuation captured: region=%s lap=%d direction=%s progress_s=%.3f",
                      continuation["region_id"], continuation["lap"], continuation["direction"],
                      float(projection["progress_s"]))

    def _prepare_task_continuation_start(self):
        checkpoint = getattr(self, "_continuation_checkpoint", None)
        if not checkpoint:
            return
        pose = self.ros_data_bridge.get_pose()
        if not self._planning_continuation(pose):
            if (checkpoint["task_id"] != self.task_config.task_id
                    and checkpoint["path"].task_id == self.task_config.task_id):
                # The approved preview was a continuation. Require a new
                # preview if its prerequisites changed before START.
                return False
            self._continuation_checkpoint = None
            self.current_path = None
            return
        map_info = self.map_service.get_map_info() or {}
        if checkpoint["map_stamp"] == self._continuation_map_stamp(map_info):
            self.current_path = checkpoint["path"]
            if self.current_path.task_id != self.task_config.task_id:
                self.current_path = copy(self.current_path)
                self.current_path.task_id = self.task_config.task_id
                checkpoint["path"] = self.current_path
                rospy.loginfo("Task continuation transferred from %s to %s, direction=%s",
                              checkpoint["task_id"], self.task_config.task_id,
                              checkpoint["continuation"]["direction"])
            self._rebuild_active_segments()
            rospy.loginfo("Task continuation: reuse saved path and execution cursor")
        else:
            # Keep direction/progress intent, but let the planner validate the
            # remaining coverage against the new occupancy/obstacles.
            self.current_path = None
            rospy.loginfo("Task continuation: map changed, replan remaining coverage")

    @localization_arming
    @motion_action(cancel_result=(False, "Task start cancelled by stop/emergency"), replace=True)
    def _start_execution(self):
        from grinder_scheduler import map_expansion
        if map_expansion.active(self):
            return False, "请先结束补扫"
        if getattr(self, "_exec_active", False) or self.state in (SchedulerState.RUNNING, SchedulerState.PAUSED):
            return False, "Task active; stop or resume the current task"
        if self._is_editing_draft(self._current_map_id()):
            return False, "地图草稿未发布，不能启动任务"
        self._drawing_ensure_map()
        if not self._drawing_preflight():
            return False, self.last_error
        with self._collision_imminent_lock:
            collision_imminent = self._collision_imminent_active
        if collision_imminent:
            return False, "Cannot start while navigation collision is imminent"

        t0_start = time.perf_counter()
        t_prev = t0_start

        def mark(step):
            nonlocal t_prev
            self._motion.check()
            now = time.perf_counter()
            rospy.loginfo(
                "TaskStart perf: step=%s step_ms=%.1f elapsed_ms=%.1f",
                step,
                (now - t_prev) * 1000.0,
                (now - t0_start) * 1000.0,
            )
            t_prev = now

        try:
            heartbeat_ready, heartbeat_reason, heartbeat_status = self._localization_motion_status()
            if not heartbeat_ready:
                raise RuntimeError(heartbeat_reason)
            configured = getattr(self, "_configured_session", None)
            if configured and configured != (self._map_session, heartbeat_status.get("map_revision")):
                raise RuntimeError("map_session_changed")
            self._ensure_super_lio_proxies()
            mode_status = self._super_lio_status_proxy()
            if str(mode_status.state) != "READY":
                raise RuntimeError("Super-LIO localization is not active")
            if not bool(mode_status.localization_ready):
                raise RuntimeError("initial pose has not been received")
            if (str(mode_status.active_map_id) != heartbeat_status["map_id"]
                    or str(mode_status.active_map_revision) != heartbeat_status["map_revision"]):
                raise RuntimeError("localization_map_identity_mismatch")
            if self._tf_buffer is not None:
                self._tf_buffer.lookup_transform(
                    "map", "base_link", rospy.Time(0), rospy.Duration(1.0)
                )
            mark("validate_super_lio_localization")
        except Exception as exc:
            mark("validate_super_lio_localization_failed")
            rospy.logwarn("Task start blocked: Super-LIO localization is not ready: %s", exc)
            return False, "Super-LIO localization is not ready: {}".format(exc)
        self._sync_task_regions_from_overlay()
        if getattr(self, "_continuation_checkpoint", None) and not getattr(self, "_snapshot_execution", None):
            self._merge_task_obstacle_regions_for_planning(self._current_map_id(), self.task_config.task_id)
        if not getattr(self, "_snapshot_execution", None) and self._prepare_task_continuation_start() is False:
            return False, "续跑条件已变化，请重新预览后启动"
        if (self.current_path is None or self.state == SchedulerState.ERROR) and not self._plan_current_task():
            return False, self.last_error or "Failed to plan task"
        mark("ensure_current_path")
        if self.current_path is None or not self.current_path.points:
            mark("validate_path_failed")
            return False, "No planned path to execute"
        self._sync_task_regions_from_overlay()
        self._exec_region_order = self._sorted_work_region_ids()
        active_id = (self.task_config.active_work_region_id or "").strip()
        checkpoint = getattr(self, "_continuation_checkpoint", None)
        if checkpoint:
            continuation = checkpoint["continuation"]
            active_id = continuation["region_id"]
            self.task_config.active_work_region_id = "{}__lap_{}".format(active_id, continuation["lap"])
        if active_id and active_id in self._exec_region_order:
            self._exec_region_index = self._exec_region_order.index(active_id)
        elif self._exec_region_order:
            self._exec_region_index = 0
            self.task_config.active_work_region_id = self._exec_region_order[0]
        else:
            self._exec_region_index = -1
        mark("prepare_region_order")
        if getattr(self, "_nav_watch", None) is not None:
            issue = self._navigation_preflight()
            if issue:
                return False, issue
        self._init_segment_execution_cursor()
        try:
            self._prepare_region_process_execution()
        except Exception as exc:
            self._safe_stop_motion()
            return False, "Cannot load work region process: {}".format(exc)
        if float(self._chassis_settings.get("run_speed", 0.0)) <= 0.0:
            self._safe_stop_motion()
            return False, "Cannot start task while run_speed is zero"
        runtime_parameters = getattr(self, "_task_runtime_parameters", None)
        if runtime_parameters is not None:
            try:
                runtime_parameters.clear(self)
            except Exception as exc:
                return False, "Cannot restore previous task runtime settings: {}".format(exc)
        if not self._apply_execution_speed_limit():
            self._safe_stop_motion()
            return False, "Cannot apply task process speed to navigation"
        heartbeat_ready, heartbeat_reason, _ = self._localization_motion_status()
        if not heartbeat_ready:
            return False, "Super-LIO localization is not ready: {}".format(heartbeat_reason)
        if self._collision_imminent_active:
            return False, "Cannot start while navigation collision is imminent"
        pending = getattr(self, "_starting_snapshot", None)
        if pending:
            task_snapshot.recheck(self, pending, self._motion.generation)
            self._motion.check()
        checkpoint = getattr(self, "_continuation_checkpoint", None)
        if getattr(self, "_pillar_grinding", None) is not None:
            self._begin_pillar_grinding(checkpoint.get("pillar_grinding") if checkpoint else None)
        self._set_chassis_enabled(True)
        self._disc_last_mode = ""
        self.work_mode_pub.publish(UInt16(data=2))
        self._apply_disc_state_for_path_point(self.current_path.points[self.current_path_index], initial=True)
        self.light_pub.publish(Bool(data=True))
        mark("publish_chassis_disc_commands")
        mark("init_segment_cursor")
        with self._motion.commit():
            self._exec_active = True
        self._exec_publish_start_pose_once = False
        self._exec_region_repeat_done = dict(checkpoint["repeat_done"]) if checkpoint else {}
        self._continuation_checkpoint = None
        self._task_stop_reason = ""
        self._set_cmd_vel_forward_runtime_active(True, publish_zero=False, reason="task_start_nav_cmd_vel_forward")
        mark("enable_task_cmd_vel")
        self._exec_last_send_time = 0.0
        self._exec_goal_start_time = time.time()
        self._publish_path_to_navigation(publish_goal=False, reason="task_start")
        mark("publish_global_path")
        self._publish_active_segment_plan(reason="task_start")
        mark("publish_active_segment")
        self._send_active_segment_goal(force=True, reason="task_start")
        mark("send_active_goal")
        with self._motion.commit():
            self.state = SchedulerState.RUNNING
        self._begin_task_execution_record()
        self._indicator_pause_reason = ""
        self._localization_pause_reason = ""
        mark("set_running")
        rospy.loginfo(
            "Task execution started: regions=%s active=%s mode=%s",
            ",".join(self._exec_region_order) if self._exec_region_order else "<none>",
            self.task_config.active_work_region_id or "<none>",
            self._exec_mode,
        )
        return True, "Task started (mode={})".format(self._exec_mode)

    def _publish_task_path_to_mqtt(self):
        reporter = getattr(self, "mqtt_reporter", None)
        if reporter is None or not reporter.path_reporting_ready():
            return False
        path = self.current_path
        if path is None or not path.points:
            return False
        # Snapshot only the fields used for reporting, never read live task state on the worker.
        header = {
            "taskId": str(self.task_config.task_id or ""),
            "mapId": str(self._current_map_id() or ""),
            "frameId": str((self.map_service.get_map_info() or {}).get("frame_id") or "map"),
            "pathVersion": int(path.path_version),
            "pathPointCount": len(path.points),
            "pathLengthM": round(float(path.length_m), 6),
        }
        execution = getattr(self, "_snapshot_execution", None)
        if execution:
            header.update(assetRevision=execution["binding"]["asset_revision"],
                          publicationId=execution["binding"].get("publication_id",""),
                          planningRevision=execution["binding"]["planning_revision"])
            header.update(executionId=execution["execution"],planId=execution["plan"],
                          configRevision=execution["config_revision"])
        points = tuple((p.get("x"), p.get("y"), p.get("path_type"), p.get("point_type"))
                       for p in path.points)
        return reporter.enqueue_path(lambda: self._mqtt_path_report(header, points))

    def _mqtt_path_report(self, header, points):
        source = (dict(x=x, y=y, path_type=kind, point_type=role) for x,y,kind,role in points)
        enriched_points, segments = self._classify_task_path_points(source, compact_points=True)
        within_region_paths = []
        between_region_paths = []
        for segment in segments:
            start_index = int(segment.get("start_point_index", 0) or 0)
            end_index = int(segment.get("end_point_index", start_index) or start_index)
            segment_points = enriched_points[start_index:end_index+1]
            if segment.get("path_scope") == "between_regions":
                between_region_paths.append(
                    {
                        "segmentIndex": int(segment.get("segment_index", 0) or 0),
                        "fromRegionId": str(segment.get("from_region_id", "") or ""),
                        "toRegionId": str(segment.get("to_region_id", "") or ""),
                        "points": segment_points,
                    }
                )
            else:
                within_region_paths.append(
                    {
                        "segmentIndex": int(segment.get("segment_index", 0) or 0),
                        "regionId": str(segment.get("region_id", "") or ""),
                        "lapIndex": int(segment.get("lap_index", 0) or 0),
                        "points": segment_points,
                    }
                )

        return dict(header, withinRegionPaths=within_region_paths, betweenRegionPaths=between_region_paths)

    def _pause_execution(self, reason="manual"):
        self._motion.invalidate()
        # Keep the cause of a collision pause even after RPP reports clear or
        # the operator sends another PAUSE. Only a successful resume/new start
        # or stop ends this pause indication. This does not change stop logic.
        old_reason = getattr(self, "_indicator_pause_reason", "") if self.state == SchedulerState.PAUSED else ""
        pause_reason = ("localization" if "localization" in (reason, old_reason) else
                        "collision" if "collision" in (reason, old_reason) else
                        "navigation" if "navigation" in (reason, old_reason) else "manual")
        self._exec_active = False
        grinding = getattr(self, "_pillar_grinding", None)
        if grinding is not None:
            grinding.suspend()
        self._disc_auto_cover_desired = False
        self._reset_disc_motion_guard()
        self._set_cmd_vel_forward_runtime_active(False, publish_zero=True, reason="task_pause")
        self._safe_stop_motion()
        self.disc_enable_pub.publish(Bool(data=False))
        if getattr(self, "_coverage", None) is not None:
            self._coverage.interrupt()
        self._indicator_pause_reason = pause_reason
        self.state = SchedulerState.STOPPED if self._motion.latched else SchedulerState.PAUSED
        if getattr(self, "_field_log", None) is not None:
            self._record_field_event("task_pause", reason=reason)
        return True, "Task paused"

    @localization_arming
    @motion_action(cancel_result=(False, "Task resume cancelled by stop/emergency"), replace=True)
    def _resume_execution(self):
        from grinder_scheduler import map_expansion
        if map_expansion.active(self):
            return False, "请先结束补扫"
        if self.state != SchedulerState.PAUSED:
            return False, "Only the current paused task can resume"
        if getattr(self, "_snapshot_execution", None):
            try:
                task_snapshot.check_resume(self,self._snapshot_execution)
            except Exception as exc:
                return False, str(exc)
        heartbeat_ready, heartbeat_reason, _ = self._localization_motion_status()
        if not heartbeat_ready:
            return False, "Super-LIO localization is not ready: {}".format(heartbeat_reason)
        if float(self._chassis_settings.get("run_speed", 0.0)) <= 0.0:
            self._safe_stop_motion()
            return False, "Cannot resume task while run_speed is zero"
        with self._collision_imminent_lock:
            collision_imminent = self._collision_imminent_active
        if collision_imminent:
            return False, "Cannot resume while navigation collision is imminent"
        if self.current_path is None or not self.current_path.points:
            return False, "No path to resume"
        heartbeat_ready, heartbeat_reason, _ = self._localization_motion_status()
        if not heartbeat_ready:
            return False, "Super-LIO localization is not ready: {}".format(heartbeat_reason)
        if not self._drawing_preflight():
            return False, self.last_error
        if getattr(self, "_nav_watch", None) is not None:
            issue = self._navigation_preflight()
            if issue:
                return False, issue
            ready, reason, _ = self._localization_motion_status()
            if not ready or self._collision_imminent_active:
                return False, reason or "Navigation collision imminent"
        self._init_segment_execution_cursor()
        if 0 <= self.current_path_index < len(self.current_path.points):
            if not self._apply_region_process_for_path_point(self.current_path.points[self.current_path_index]):
                return False, "Cannot apply current work region process"
        grinding = getattr(self, "_pillar_grinding", None)
        if grinding is not None:
            self._begin_pillar_grinding(grinding.checkpoint())
        self._set_chassis_enabled(True)
        self._disc_last_mode = ""
        self._apply_disc_state_for_path_point(self.current_path.points[self.current_path_index], initial=True)
        if not self._active_segments:
            self._rebuild_active_segments()
        with self._motion.commit():
            self._exec_active = True
        self._exec_publish_start_pose_once = False
        self._set_cmd_vel_forward_runtime_active(True, publish_zero=False, reason="task_resume_nav_cmd_vel_forward")
        self._exec_goal_start_time = time.time()
        self._publish_path_to_navigation(publish_goal=False, reason="task_resume")
        self._publish_active_segment_plan(reason="task_resume")
        self._send_active_segment_goal(force=True, reason="task_resume")
        with self._motion.commit():
            self.state = SchedulerState.RUNNING
        self._indicator_pause_reason = ""
        self._localization_pause_reason = ""
        if getattr(self, "last_error", "").startswith(("导航异常，任务已暂停", "磨盘起转核验失败")):
            self.last_error = ""
        return True, "Task resumed"

    def _stop_execution(self):
        self._motion.invalidate()
        self._drawing_forget_task()
        was_active = self._exec_active or self.state == SchedulerState.PAUSED
        self._exec_active = False
        grinding = getattr(self, "_pillar_grinding", None)
        if grinding is not None:
            grinding.suspend()
        self._disc_auto_cover_desired = False
        self._reset_disc_motion_guard()
        self._set_cmd_vel_forward_runtime_active(False, publish_zero=True, reason="task_stop")
        self._safe_stop_motion()
        self.disc_enable_pub.publish(Bool(data=False))
        self.light_pub.publish(Bool(data=False))
        self._set_chassis_enabled(False)
        self.state = SchedulerState.STOPPED
        self._indicator_pause_reason = ""
        self._localization_pause_reason = ""
        if was_active:
            try:
                self._capture_task_continuation()
                snapshot = getattr(self,"_snapshot_execution",None)
                if snapshot and self._continuation_checkpoint and not snapshot.get("invalid"):
                    self._snapshot_breakpoint = (snapshot,self._continuation_checkpoint)
            except Exception as exc:
                self._continuation_checkpoint = None
                rospy.logwarn("Could not capture task continuation: %s", exc)
        self._exec_region_order = []
        self._exec_region_index = -1
        if was_active:
            self._task_stop_reason = "stopped_by_command"
            self._finalize_task_result(stop_reason=self._task_stop_reason)
        return True, "Task stopped"

    def _safe_stop_motion(self):
        wheel = WheelSpeedCommand()
        wheel.left_wheel_speed = 0
        wheel.right_wheel_speed = 0
        self.wheel_cmd_pub.publish(wheel)
        self._set_chassis_enabled(False)

    def _yaw_to_quaternion(self, yaw):
        half = 0.5 * float(yaw)
        return {
            "x": 0.0,
            "y": 0.0,
            "z": math.sin(half),
            "w": math.cos(half),
        }

    def _resolve_point_orientation(self, point, index, cached_xy):
        ori = point.get("orientation") if isinstance(point, dict) else None
        if isinstance(ori, dict):
            try:
                return {
                    "x": float(ori.get("x", 0.0)),
                    "y": float(ori.get("y", 0.0)),
                    "z": float(ori.get("z", 0.0)),
                    "w": float(ori.get("w", 1.0)),
                }
            except Exception:
                pass

        # For straight-segment endpoints, keep heading aligned with the current segment
        # (previous point -> current point), not the next segment.
        try:
            if self._goal_points:
                for gp in self._goal_points:
                    if int(gp.get("path_index", -1)) == int(index):
                        if index > 0:
                            cx, cy = cached_xy[index]
                            px, py = cached_xy[index - 1]
                            yaw = math.atan2(cy - py, cx - px)
                            return self._yaw_to_quaternion(yaw)
                        break
        except Exception:
            pass

        if index + 1 < len(cached_xy):
            nx, ny = cached_xy[index + 1]
            cx, cy = cached_xy[index]
            yaw = math.atan2(ny - cy, nx - cx)
        elif index > 0:
            cx, cy = cached_xy[index]
            px, py = cached_xy[index - 1]
            yaw = math.atan2(cy - py, cx - px)
        else:
            yaw = 0.0
        return self._yaw_to_quaternion(yaw)

    def _resolve_straight_segment_end_index(self, start_index):
        if self.current_path is None or not self.current_path.points:
            return 0
        points = self.current_path.points
        n = len(points)
        if start_index >= n - 1:
            return n - 1

        threshold_rad = math.radians(float(self._goal_segment_yaw_threshold_deg))
        seg_type = str(points[start_index].get("path_type", "") or "")

        def _dir_angle(i0, i1):
            x0 = float(points[i0].get("x", 0.0))
            y0 = float(points[i0].get("y", 0.0))
            x1 = float(points[i1].get("x", 0.0))
            y1 = float(points[i1].get("y", 0.0))
            return math.atan2(y1 - y0, x1 - x0), math.hypot(x1 - x0, y1 - y0)

        base_angle = None
        end_index = start_index
        for idx in range(start_index, n - 1):
            cur_type = str(points[idx].get("path_type", "") or "")
            # Edge i->i+1 is owned by point i; a type change at its end must
            # not discard that boundary edge.
            if cur_type != seg_type:
                break
            angle, seg_len = _dir_angle(idx, idx + 1)
            if seg_len < 1e-6:
                end_index = idx + 1
                continue
            if base_angle is None:
                base_angle = angle
                end_index = idx + 1
                continue
            diff = math.atan2(math.sin(angle - base_angle), math.cos(angle - base_angle))
            if abs(diff) > threshold_rad:
                break
            end_index = idx + 1
        return max(start_index, min(n - 1, end_index))

    def _segment_length(self, cached_xy, start_idx, end_idx):
        length = 0.0
        for idx in range(max(0, int(start_idx)), max(0, int(end_idx))):
            x0, y0 = cached_xy[idx]
            x1, y1 = cached_xy[idx + 1]
            length += math.hypot(x1 - x0, y1 - y0)
        return length

    def _segment_yaw(self, cached_xy, start_idx, end_idx):
        start_idx = max(0, int(start_idx))
        end_idx = max(start_idx, int(end_idx))
        for idx in range(start_idx, end_idx):
            x0, y0 = cached_xy[idx]
            x1, y1 = cached_xy[idx + 1]
            if math.hypot(x1 - x0, y1 - y0) > 1e-6:
                return math.atan2(y1 - y0, x1 - x0)
        if end_idx > start_idx:
            x0, y0 = cached_xy[start_idx]
            x1, y1 = cached_xy[end_idx]
            return math.atan2(y1 - y0, x1 - x0)
        return None

    def _segment_orientation(self, cached_xy, start_idx, end_idx):
        yaw = self._segment_yaw(cached_xy, start_idx, end_idx)
        if yaw is None:
            yaw = 0.0
        return self._yaw_to_quaternion(yaw)

    def _angle_abs_diff(self, a, b):
        return abs(math.atan2(math.sin(float(a) - float(b)), math.cos(float(a) - float(b))))

    def _segments_parallel_or_opposite(self, a, b):
        diff = self._angle_abs_diff(a, b)
        threshold = math.radians(float(self._corner_mid_parallel_threshold_deg))
        return diff <= threshold or abs(math.pi - diff) <= threshold

    def _segment_is_turn_between_rows(self, cur_yaw, ref_yaw):
        diff = self._angle_abs_diff(cur_yaw, ref_yaw)
        away_from_parallel = min(diff, abs(math.pi - diff))
        return away_from_parallel >= math.radians(float(self._corner_mid_turn_min_angle_deg))

    def _build_disc_uturn_corners(self, runs):
        corners = {}
        points = self.current_path.points
        for before, turn, after in zip(runs, runs[1:], runs[2:]):
            tag = turn["path_type"].strip().lower()
            if (not tag or tag in ("connection", "start_pose", "end_pose")
                    or before["path_type"] != turn["path_type"] or after["path_type"] != turn["path_type"]):
                continue
            if any(run["yaw"] is None for run in (before, turn, after)):
                continue
            if math.pi - self._angle_abs_diff(before["yaw"], after["yaw"]) > math.radians(
                    self._corner_mid_parallel_threshold_deg):
                continue
            if not all(self._segment_is_turn_between_rows(turn["yaw"], lane["yaw"]) for lane in (before, after)):
                continue
            for index, arc in ((turn["start"], turn["start_s"]), (turn["end"], turn["end_s"])):
                point = points[index]
                corners[arc] = (arc, float(point["x"]), float(point["y"]))
        return sorted(corners.values())

    def _should_insert_corner_mid(self, segments, seg_pos):
        if not bool(self._corner_mid_enabled):
            return False
        if seg_pos <= 0 or seg_pos >= len(segments) - 1:
            return False
        prev_seg = segments[seg_pos - 1]
        cur_seg = segments[seg_pos]
        next_seg = segments[seg_pos + 1]
        cur_type = str(cur_seg.get("path_type", "") or "").strip().lower()
        if cur_type == "connection":
            return False
        if str(prev_seg.get("path_type", "") or "").strip().lower() == "connection":
            return False
        if str(next_seg.get("path_type", "") or "").strip().lower() == "connection":
            return False
        if cur_seg["end"] <= cur_seg["start"]:
            return False
        cur_len = float(cur_seg.get("length", 0.0))
        prev_len = float(prev_seg.get("length", 0.0))
        next_len = float(next_seg.get("length", 0.0))
        if cur_len < self._corner_mid_min_length:
            return False
        if cur_len >= min(prev_len, next_len) * self._corner_mid_short_ratio:
            return False
        if cur_seg.get("yaw") is None or prev_seg.get("yaw") is None or next_seg.get("yaw") is None:
            return False
        if not self._segments_parallel_or_opposite(prev_seg["yaw"], next_seg["yaw"]):
            return False
        return (
            self._segment_is_turn_between_rows(cur_seg["yaw"], prev_seg["yaw"])
            and self._segment_is_turn_between_rows(cur_seg["yaw"], next_seg["yaw"])
        )

    def _append_goal_point(self, points, cached_xy, path_index, goal_kind="segment", orientation=None):
        path_index = max(0, min(len(points) - 1, int(path_index)))
        if self._goal_points and int(self._goal_points[-1].get("path_index", -1)) == path_index:
            return False
        point = points[path_index]
        quat = orientation if isinstance(orientation, dict) else self._resolve_point_orientation(point, path_index, cached_xy)
        self._goal_points.append(
            {
                "path_index": int(path_index),
                "x": float(point.get("x", 0.0)),
                "y": float(point.get("y", 0.0)),
                "path_type": str(point.get("path_type", "") or ""),
                "goal_kind": str(goal_kind or "segment"),
                "orientation": quat,
            }
        )
        return True

    def _rebuild_goal_points(self):
        self._goal_points = []
        if self.current_path is None or not self.current_path.points:
            return
        points = self.current_path.points
        cached_xy = [(float(p.get("x", 0.0)), float(p.get("y", 0.0))) for p in points]
        segments = self._build_path_direction_runs()

        for pos, segment in enumerate(segments):
            if self._should_insert_corner_mid(segments, pos):
                mid_idx = int((int(segment["start"]) + int(segment["end"])) // 2)
                self._append_goal_point(
                    points,
                    cached_xy,
                    mid_idx,
                    goal_kind="corner_mid",
                    orientation=self._segment_orientation(cached_xy, segment["start"], segment["end"]),
                )
            if self._append_goal_point(points, cached_xy, segment["goal"], goal_kind="segment"):
                self._goal_points[-1]["path_type"] = segment["path_type"]
        # Sparse keypoints are actual corners; there is no penultimate sample.
        # Retain every run endpoint rather than skipping a whole edge.
        corner_mid_count = sum(1 for item in self._goal_points if item.get("goal_kind") == "corner_mid")
        rospy.loginfo("Precomputed goal points: count=%d corner_mid=%d", len(self._goal_points), corner_mid_count)

    @motion_action(cancel_result=False, replace=False)
    def _dispatch_current_goal(self, force=False):
        if not self._exec_active or self.current_path is None or not self.current_path.points:
            return
        if not self._goal_points:
            self._rebuild_goal_points()
        if not self._goal_points:
            return

        if force and bool(self._exec_publish_start_pose_once):
            self._publish_current_position_goal_once()
            self._exec_publish_start_pose_once = False

        # Before publishing, skip goals that are already reached.
        # This prevents publishing a near/initial point first.
        try:
            pose = self.ros_data_bridge.get_pose()
            while 0 <= self._exec_goal_index < (len(self._goal_points) - 1):
                goal_probe = self._goal_points[self._exec_goal_index]
                dist_probe = math.hypot(
                    float(goal_probe.get("x", 0.0)) - float(pose.get("x", 0.0)),
                    float(goal_probe.get("y", 0.0)) - float(pose.get("y", 0.0)),
                )
                if dist_probe > float(self._exec_goal_reach_dist):
                    break
                self._exec_goal_index += 1
                self._exec_goal_start_time = time.time()
        except Exception:
            pass

        now = time.time()
        if (not force) and (now - self._exec_last_send_time < self._exec_goal_interval):
            return
        self._exec_last_send_time = now
        if force:
            self._publish_execution_goal_by_index(self._exec_goal_index, reason="exec_goal_step")
        goal = self._goal_points[self._exec_goal_index]
        rospy.loginfo_throttle(
            2.0,
            "Execution cursor update: idx=%d x=%.3f y=%.3f force=%s",
            int(goal.get("path_index", self._exec_goal_index)),
            float(goal.get("x", 0.0)),
            float(goal.get("y", 0.0)),
            str(bool(force)),
        )

    def _publish_execution_goal_by_index(self, target_index, reason=""):
        if self.current_path is None or not self.current_path.points:
            return
        if not self._goal_points:
            self._rebuild_goal_points()
        if not self._goal_points:
            return
        if target_index < 0 or target_index >= len(self._goal_points):
            return
        goal = self._goal_points[int(target_index)]
        path_index = int(goal.get("path_index", 0))
        if path_index < 0 or path_index >= len(self.current_path.points):
            return
        endpoint = self.current_path.points[path_index]
        self._apply_disc_state_for_path_point(goal)
        quat = goal.get("orientation") if isinstance(goal, dict) else None
        if not isinstance(quat, dict):
            cached_xy = [(float(p.get("x", 0.0)), float(p.get("y", 0.0))) for p in self.current_path.points]
            quat = self._resolve_point_orientation(endpoint, path_index, cached_xy)
        self.goal_pub.publish(self._build_navigation_goal_msg(endpoint, path_index, quat))

    @motion_action(cancel_result=None, replace=False)
    def _apply_disc_state_for_path_point(self, path_point, *, initial=False):
        if not self._disc_follow_path_type and not initial:
            return
        if not isinstance(path_point, dict):
            return
        path_type = str(path_point.get("path_type", "") or "").strip().lower()
        if self._disc_follow_path_type and path_type == "connection":
            target_mode = "transition"
        else:
            target_mode = "uturn" if self._disc_follow_path_type and self._disc_uturn_active() else "cover"
        previous_mode = self._disc_last_mode
        control = getattr(self, "_disc_control", None)
        grinding = getattr(self, "_pillar_grinding", None)
        if (grinding is not None and self._pillar_control_enabled and grinding.row is not None):
            # Only the repeat interval may issue its matching restoration command.
            return
        if target_mode == previous_mode:
            return
        rpm = None
        with self._motion.commit():
            if target_mode == "transition":
                self._disc_auto_cover_desired = False
                self._reset_disc_motion_guard()
                rpm = self._publish_disc_travel_state(True, reason="connection_path")
            else:
                rpm = self._task_cover_disc_speed_rpm(uturn=target_mode == "uturn")
                entering = previous_mode not in ("cover", "uturn")
                verify = (entering and control is not None and control.verify and rpm > 0
                          and not (grinding and grinding.hold_started is not None))
                if verify:
                    self._set_cmd_vel_forward_runtime_active(False, publish_zero=True, reason="disc_start_check")
                self.disc_speed_pub.publish(Int16(data=rpm))
                if entering:
                    self._disc_auto_cover_desired = True
                    self._reset_disc_motion_guard()
                    self.disc_enable_pub.publish(Bool(data=True))
                    if verify:
                        control.arm(rpm, rospy.Time.now().to_sec(), time.monotonic())
                        self._record_field_event("disc_start_wait", target_rpm=rpm, timeout=control.timeout)
            self._disc_last_mode = target_mode
        if getattr(self, "_field_log", None) is not None:
            self._record_field_event("disc_mode", mode=target_mode, path_type=path_type,
                                     requested_rpm=rpm, path_index=self.current_path_index)
        else:
            rospy.loginfo("Disc mode: %s path_type=%s", target_mode, path_type)

    def _publish_current_position_goal_once(self):
        if self.current_path is None or not self.current_path.points:
            return
        pose = self.ros_data_bridge.get_pose()
        nearest_index = 0
        nearest_distance = float("inf")
        for index, point in enumerate(self.current_path.points):
            distance = math.hypot(float(point.get("x", 0.0)) - pose["x"], float(point.get("y", 0.0)) - pose["y"])
            if distance < nearest_distance:
                nearest_distance = distance
                nearest_index = index
        self.current_path_index = nearest_index
        endpoint = self.current_path.points[nearest_index]
        cached_xy = [(float(p.get("x", 0.0)), float(p.get("y", 0.0))) for p in self.current_path.points]
        quat = self._resolve_point_orientation(endpoint, int(nearest_index), cached_xy)
        self.goal_pub.publish(self._build_navigation_goal_msg(endpoint, int(nearest_index), quat))

    @motion_action(cancel_result=False)
    def _try_advance_to_next_region(self):
        if self._current_plan_scope == "all":
            return False
        self._sync_task_regions_from_overlay()
        region_order = self._sorted_work_region_ids()
        if not region_order or len(region_order) <= 1:
            return False
        current_id = (self.task_config.active_work_region_id or "").strip()
        if current_id in region_order:
            current_idx = region_order.index(current_id)
        else:
            current_idx = -1
        next_idx = current_idx + 1
        if next_idx >= len(region_order):
            return False
        next_region_id = region_order[next_idx]

        # Stop during replanning; the new path determines the disc mode before departure.
        self._disc_auto_cover_desired = False
        self._reset_disc_motion_guard()
        self._publish_disc_travel_state(False, reason="inter_region_replan")
        self.task_config.active_work_region_id = next_region_id
        rospy.loginfo(
            "Switching to next work region: from=%s to=%s (%d/%d)",
            current_id or "<none>",
            next_region_id,
            next_idx + 1,
            len(region_order),
        )
        if not self._plan_current_task():
            rospy.logerr("Failed to plan next work region: %s", next_region_id)
            if self.state == SchedulerState.RUNNING:
                self._set_error("Planning failed for next work region: {}".format(next_region_id))
            return False
        if self.current_path is None or not self.current_path.points:
            rospy.logerr("Planned path is empty for next work region: %s", next_region_id)
            self._set_error("Empty path for next work region: {}".format(next_region_id))
            return False

        self._init_segment_execution_cursor()
        if getattr(self, "_nav_watch", None) is not None:
            issue = self._navigation_preflight()
            ready, reason, _ = self._localization_motion_status()
            if issue or not ready or self._collision_imminent_active:
                self._set_error(issue or reason or "Navigation collision imminent")
                return False
        # Apply the next region's recipe before enabling its work tool.
        if not self._apply_region_process_for_path_point({"path_type": next_region_id}, restore_motion=False):
            return False
        # Enter next region: enable working tool again.
        if getattr(self, "_pillar_grinding", None) is not None:
            self._begin_pillar_grinding()
        self._set_chassis_enabled(True)
        self._disc_last_mode = ""
        self._apply_disc_state_for_path_point(self.current_path.points[self.current_path_index], initial=True)
        self.light_pub.publish(Bool(data=True))
        self._exec_region_order = region_order
        self._exec_region_index = next_idx
        with self._motion.commit():
            self._exec_active = True
        self._exec_last_send_time = 0.0
        self._exec_goal_start_time = time.time()
        self._publish_active_segment_plan(reason="next_region")
        self._send_active_segment_goal(force=True, reason="next_region")
        self._set_cmd_vel_forward_runtime_active(True)
        with self._motion.commit():
            self.state = SchedulerState.RUNNING
        return True

    @motion_action(cancel_result=None, replace=False)
    def _tick_path_execution(self):
        if self.state != SchedulerState.RUNNING:
            return
        if not self._exec_active:
            return
        control = getattr(self, "_disc_control", None)
        if control is not None and control.waiting:
            self._tick_disc_start()
            return
        watch = getattr(self, "_nav_watch", None)
        if watch is not None and watch.failure:
            self._refresh_active_segment_goal_if_stalled(time.time())
            return
        if self.current_path is None or not self.current_path.points:
            self._pause_execution(reason="navigation_path_missing")
            return
        grinding = getattr(self, "_pillar_grinding", None)
        if grinding is not None and grinding.hold_started is not None:
            if not self._tick_pillar_recovery():
                return
        if not self._active_segments:
            self._rebuild_active_segments()
        if not self._active_segments:
            self._pause_execution(reason="navigation_segment_missing")
            return
        self._active_segment_index = max(
            0, min(int(self._active_segment_index), len(self._active_segments) - 1)
        )
        now = time.time()
        if grinding is not None and grinding.plan and grinding.plan.repeats:
            grinding_pose = self.ros_data_bridge.get_pose()
            projection = self._project_robot_to_active_segment(grinding_pose)
        else:
            grinding_pose = None
            projection = self._project_robot_to_active_segment()
        observed_progress_s = float(projection.get("progress_s", 0.0))
        progress_s = max(float(self._active_segment_last_progress_s), observed_progress_s)
        if progress_s > float(self._active_segment_stall_progress_s) + float(self._active_segment_progress_epsilon_m):
            self._active_segment_stall_progress_s = progress_s
            self._active_segment_last_progress_update_time = now
            if getattr(self, "_nav_watch", None) is not None:
                self._nav_watch.progress()
        self._active_segment_last_progress_s = progress_s
        self.current_path_index = max(self.current_path_index, int(projection.get("index", self.current_path_index)))
        if 0 <= self.current_path_index < len(self.current_path.points):
            if getattr(self,"_snapshot_execution",None):
                task_snapshot.advance_laps(self)
            point = self.current_path.points[self.current_path_index]
            if not self._apply_region_process_for_path_point(point):
                return
            self._apply_disc_state_for_path_point(point)
            if control is not None and control.waiting:
                return
        if grinding_pose is not None and not self._tick_pillar_grinding(projection, grinding_pose):
            return

        path_s = self._ensure_path_arc_lengths()
        final_point = self.current_path.points[-1]
        pose = self.ros_data_bridge.get_pose()
        final_dist = math.hypot(
            float(final_point.get("x", 0.0)) - float(pose.get("x", 0.0)),
            float(final_point.get("y", 0.0)) - float(pose.get("y", 0.0)),
        )
        is_last_segment = self._active_segment_index >= len(self._active_segments) - 1
        if is_last_segment:
            remaining_final_s = float(path_s[-1]) - progress_s if path_s else final_dist
            if final_dist <= self._exec_goal_reach_dist or remaining_final_s <= self._exec_goal_reach_dist:
                self.current_path_index = len(self.current_path.points) - 1
                self._finish_path_execution(stop_reason="completed")
                return
            if self._active_segment_goal_sent_index != self._active_segment_index:
                self._send_active_segment_goal(force=True, reason="last_segment_goal_missing")
            else:
                self._refresh_active_segment_goal_if_stalled(now, reason="last_segment_stalled_refresh")
            return

        segment = self._active_segments[self._active_segment_index]
        segment_start_s = float(segment.get("start_s", 0.0))
        segment_end_s = float(segment.get("end_s", segment_start_s))
        segment_len = max(0.0, segment_end_s - segment_start_s)
        next_segment = self._active_segments[self._active_segment_index + 1]
        next_segment_start_s = float(next_segment.get("start_s", segment_end_s))
        should_switch = False
        if segment_len <= float(self._segment_switch_distance_m):
            ratio = 1.0 if segment_len <= 1e-6 else (progress_s - segment_start_s) / segment_len
            should_switch = (ratio >= float(self._segment_short_progress_ratio) or
                             (segment_end_s - progress_s) <= 0.12)
        else:
            should_switch = (segment_end_s - progress_s) <= float(self._segment_switch_distance_m)
        if progress_s >= segment_end_s - 1e-3:
            should_switch = True
        if progress_s < next_segment_start_s - 0.12:
            # Match the RPP goal_dist_tol (0.12 m) at intermediate handoffs;
            # otherwise RPP can stop before this scheduler permits a switch.
            should_switch = False
        if should_switch:
            self._switch_to_next_active_segment(projection)
            return
        if self._active_segment_goal_sent_index != self._active_segment_index:
            self._send_active_segment_goal(force=True, reason="segment_goal_missing")
        else:
            self._refresh_active_segment_goal_if_stalled(now)

    def _set_chassis_enabled(self, enabled):
        # Requirement update:
        # chassis enable/disable is no longer controlled by task flow.
        # Keep this function as a no-op for backward compatibility.
        # If re-enabled in future, call with field name `enable` (not `enabled`):
        #   self.enable_service(enable=bool(enabled))
        rospy.loginfo_throttle(
            2.0,
            "Skip chassis enable control by scheduler (requested enabled=%s).",
            str(bool(enabled)),
        )

    def _prepare_region_process_execution(self):
        region_ids = list(self._exec_region_order or [])
        region_ids.extend(point_region_id(p) for p in self.current_path.points)
        service = getattr(self, "map_service", None)
        snapshot = getattr(self, "_snapshot_execution", None)
        if snapshot:
            self._execution_region_processes = deepcopy(snapshot["recipes"])
        else:
            self._execution_region_processes = capture_region_recipes(
                service, region_ids, self._max_chassis_run_speed,
                getattr(self, "_task_runtime_max_disc_speed_rpm", 1500)) if service is not None else {}
        self._applied_process_region_id = ""
        index = max(0, int(getattr(self, "current_path_index", 0)))
        # For the initial connector use the first upcoming work region's speed;
        # connector disc rotation remains governed by the travel policy.
        first_region = next((point_region_id(p) for p in self.current_path.points[index:]
                             if point_region_id(p)), base_region_id(self.task_config.active_work_region_id))
        recipe = self._execution_region_processes.get(first_region)
        if recipe is not None:
            self._chassis_settings.update(run_speed=recipe["run_speed"], disc_speed_rpm=recipe["disc_speed_rpm"])
            self._applied_process_region_id = first_region

    @motion_action(cancel_result=False, replace=False)
    def _apply_region_process_for_path_point(self, point, restore_motion=True):
        region_id = point_region_id(point)
        if not region_id or region_id == getattr(self, "_applied_process_region_id", ""):
            return True
        recipes = getattr(self, "_execution_region_processes", {})
        recipe = recipes.get(region_id)
        if recipe is None:
            self._pause_execution(reason="region_process_missing")
            self._safe_stop_motion()
            return False
        grinding = getattr(self, "_pillar_grinding", None)
        if (restore_motion and self.state == SchedulerState.RUNNING and grinding is not None
                and self._pillar_control_enabled and grinding.recovery_needed):
            self._pause_execution(reason="pillar_region_changed_before_recovery")
            return False
        # Hold zero while dynamic_reconfigure changes the process setpoint.
        self._set_cmd_vel_forward_runtime_active(False, publish_zero=True, reason="region_process_change")
        self._chassis_settings.update(run_speed=recipe["run_speed"], disc_speed_rpm=recipe["disc_speed_rpm"])
        runtime = getattr(self, "_task_runtime_parameters", None)
        try:
            applied = runtime.apply_region_base_speed(self) if runtime is not None else self._apply_execution_speed_limit()
            if not applied:
                raise RuntimeError("Cannot apply region process speed")
            control = getattr(self, "_disc_control", None)
            if (restore_motion and control is not None and control.verify and self._disc_follow_path_type
                    and self._disc_last_mode == "transition" and self._task_cover_disc_speed_rpm() > 0):
                # The following path update owns the RPM command and motion release.
                self._applied_process_region_id = region_id
                return True
            self.disc_speed_pub.publish(Int16(data=self._task_cover_disc_speed_rpm()))
            self._applied_process_region_id = region_id
            if restore_motion and self.state == SchedulerState.RUNNING and self._exec_active:
                self._set_cmd_vel_forward_runtime_active(True)
            return True
        except MotionCancelled:
            raise
        except Exception as exc:
            rospy.logerr("Region process switch failed: region=%s error=%s", region_id, exc)
            self._pause_execution(reason="region_process_apply_failed")
            self._safe_stop_motion()
            return False

    def _configured_disc_speed_rpm(self):
        runtime_parameters = getattr(self, "_task_runtime_parameters", None)
        if runtime_parameters is not None and self.state in (SchedulerState.RUNNING, SchedulerState.PAUSED):
            # The runtime request can hold its settings lock while publishing.
            rpm, _ = runtime_parameters.grinding_profile(
                self.task_config.task_id, int(self._chassis_settings.get("disc_speed_rpm", 1200))
            )
            return rpm
        return max(
            0,
            min(32767, int(self._chassis_settings.get("disc_speed_rpm", 1200))),
        )

    def _task_disc_adjustments(self, default_pillar_rpm=None):
        runtime = getattr(self, "_task_runtime_parameters", None)
        if runtime is not None:
            return runtime.disc_adjustments(
                self.task_config.task_id, self._disc_uturn_speed_ratio, default_pillar_rpm)
        return self._disc_uturn_speed_ratio, default_pillar_rpm

    def _disc_uturn_active(self, include_full_speed=False):
        corners = self._disc_uturn_corners
        activity = self._rpp_line_corner
        if (not self._disc_follow_path_type or (not include_full_speed and self._task_disc_adjustments()[0] == 1.0)
                or not corners or activity is None):
            return False
        grinding = self._pillar_grinding
        if grinding is not None and self._pillar_control_enabled and grinding.recovery_needed:
            return False
        path = self.current_path
        if path is None:
            return False
        frame = (path.nav_path.header.frame_id if path.nav_path is not None else "") or self._live_map_source_frame
        if (not 0 <= time.monotonic() - getattr(self, "_rpp_line_corner_at", 0.0) <= 0.4
                or activity.header.frame_id != frame
                or not 0 <= (rospy.Time.now() - activity.header.stamp).to_sec() <= 0.4):
            return False
        # Match the reported vertex on the current pass, including the short
        # approach and departure.
        progress = self._active_segment_last_progress_s
        first = bisect.bisect_left(corners, (progress - 0.35,))
        for index in range(first, len(corners)):
            arc, x, y = corners[index]
            if arc > progress + 0.35:
                break
            if math.hypot(x - activity.point.x, y - activity.point.y) <= 0.02:
                return True
        return False

    def _task_cover_disc_speed_rpm(self, rpm=None, *, uturn=None):
        if rpm is None:
            rpm = self._configured_disc_speed_rpm()
        if uturn is None:
            uturn = self._disc_uturn_active()
        return int(rpm * self._task_disc_adjustments()[0] + 0.5) if uturn else rpm

    @motion_action(cancel_result=None, replace=False)
    def _publish_disc_travel_state(self, moving, reason=""):
        enabled = bool(moving) and bool(self._disc_travel_spin_enabled)
        rpm = int(self._disc_travel_speed_rpm) if enabled else None
        if enabled:
            self.disc_speed_pub.publish(Int16(data=rpm))
        self.disc_enable_pub.publish(Bool(data=enabled))
        rospy.loginfo(
            "Disc travel state: enabled=%s speed_rpm=%d reason=%s",
            enabled,
            rpm if enabled else 0,
            reason or "unspecified",
        )

        return rpm

    def _update_progress(self):
        if self.current_path is None or not self.current_path.points:
            return
        if self.state == SchedulerState.READY:
            self.current_path_index = 0
            return
        pose = self.ros_data_bridge.get_pose()
        if self.state == SchedulerState.RUNNING and self._active_segments:
            projection = self._project_robot_to_active_segment()
            self.current_path_index = max(self.current_path_index, int(projection.get("index", self.current_path_index)))
            final_point = self.current_path.points[-1]
            final_dist = math.hypot(
                float(final_point.get("x", 0.0)) - float(pose.get("x", 0.0)),
                float(final_point.get("y", 0.0)) - float(pose.get("y", 0.0)),
            )
            if (
                self._active_segment_index >= len(self._active_segments) - 1
                and final_dist <= self._exec_goal_reach_dist
            ):
                self.current_path_index = len(self.current_path.points) - 1
                self._finish_path_execution(stop_reason="completed_progress")
            return
        projection = self._project_pose_to_path_progress(float(pose["x"]), float(pose["y"]))
        self.current_path_index = int(projection["index"])
        self._active_segment_last_progress_s = float(projection["progress_s"])
        final_point = self.current_path.points[-1]
        final_dist = math.hypot(float(final_point["x"]) - float(pose["x"]),
                                float(final_point["y"]) - float(pose["y"]))
        remaining_s = float(self._ensure_path_arc_lengths()[-1]) - float(projection["progress_s"])
        if (self.state == SchedulerState.RUNNING and final_dist <= self._exec_goal_reach_dist
                and remaining_s <= self._exec_goal_reach_dist):
            self._finish_path_execution(stop_reason="completed_progress")

    def _publish_status(self):
        pose = self.ros_data_bridge.get_pose()
        message = SchedulerStatus()
        message.header.stamp = rospy.Time.now()
        message.task_id = self.task_config.task_id
        message.state = self.state.value
        message.progress = self._task_progress()
        map_info = self.map_service.get_map_info()
        message.map_version = map_info["map_version"] if map_info else 0
        message.map_available = map_info is not None
        message.stream_online = self.media_streamer.get_state().online
        message.replan_requested = self.replan_requested
        message.last_error = self.last_error
        message.pose.x = pose["x"]
        message.pose.y = pose["y"]
        message.pose.theta = math.radians(pose["heading_deg"])
        message.path_point_count = len(self.current_path.points) if self.current_path else 0
        self.status_pub.publish(message)
        # work_mode=2 is also used during automatic navigation; publish the
        # actual command source instead of inferring manual mode from it.
        manual_age = time.monotonic() - self._manual_last_command_monotonic
        self.control_activity_pub.publish(String(data=json.dumps({
            "automatic_active": bool(self._exec_active and self.state == SchedulerState.RUNNING),
            "manual_active": bool(self._manual_command_active and 0 <= manual_age <= self._manual_command_timeout_sec),
            "disc_request": getattr(self, "_disc_request", {}),
            "pause_reason": self._indicator_pause_reason if self.state == SchedulerState.PAUSED else "",
        })))

    def _mqtt_status_snapshot(self):
        current_path = self.current_path
        pose = self.ros_data_bridge.get_pose()
        map_info = self.map_service.get_map_info() or {}
        progress = max(0.0, min(1.0, float(self._task_progress())))
        total_area = float(self._selected_task_work_area_m2())
        chassis = self.last_chassis_status
        current_map_id = self._current_map_id()
        map_record = self._find_recorded_map_by_id(current_map_id)
        map_name = str(map_record.get("name", "") or "") if isinstance(map_record, dict) else ""
        wheel_odom = self._wheel_odom_snapshot()
        linear_speed = float(wheel_odom["linear_mps"])
        angular_speed = float(wheel_odom["angular_radps"])
        collision_imminent = self._collision_imminent_snapshot()
        radar_status = self._radar_system_status_snapshot()
        version = {}
        store = getattr(self,"_map_publications",None)
        if store and store.enabled and map_record and not self._is_editing_draft(current_map_id):
            try:
                head = store._index(current_map_id)["head"]
                if head and not head.get("deleted") and head["assetRevision"] == map_record.get("map_revision"):
                    status = store.status(current_map_id,head)
                    ready, _, actual = self._localization_motion_status()
                    version.update(publishSeq=head["publishSeq"], publicationId=head["publicationId"],
                                   assetRevision=head["assetRevision"], planningRevision=head["planningRevision"],
                                   cloudAckSeq=status.get("ackSeq",0), cloudPublicationId=status.get("ackId",""),
                                   mapSyncState=status["state"], localizationMapId=actual.get("map_id",""),
                                   localizationMapRevision=actual.get("map_revision",""), localizationReady=ready,
                                   executionId=str(getattr(self,"_active_task_execution_id","") or ""))
            except (OSError,KeyError,ValueError,TypeError):
                version["mapSyncState"] = "unknown"
        return {
            **version,
            "projectId": self.platform_file_sync.get_project_id(),
            "taskId": str(self.task_config.task_id or ""),
            "taskState": str(self.state.value),
            "taskProgress": round(progress * 100.0, 2),
            "taskMessage": str(self.last_error or self.state.value),
            "mapId": str(current_map_id or ""),
            "mapName": map_name,
            "mapVersion": int(map_info.get("map_version", 0) or 0),
            "poseX": float(pose.get("x", 0.0) or 0.0),
            "poseY": float(pose.get("y", 0.0) or 0.0),
            "poseHeading": float(pose.get("heading_deg", 0.0) or 0.0),
            "poseAvailable": bool(pose.get("odom_available", False)),
            "localizationQualityAvailable": bool(
                pose.get("localization_quality_available", False)
            ),
            "localizationQuality": int(pose.get("localization_quality", 0) or 0),
            "collisionImminent": collision_imminent,
            "radarSystemStatusAvailable": bool(radar_status["available"]),
            "radarSystemStatus": str(radar_status["status"]),
            "wheelOdomAvailable": bool(wheel_odom["available"]),
            "linearSpeed": linear_speed,
            "angularSpeed": angular_speed,
            "vehicleState": "moving"
            if abs(linear_speed) > 0.01 or abs(angular_speed) > 0.01
            else "stopped",
            "chassisConnected": bool(chassis.connected) if chassis is not None else False,
            "chassisEnabled": bool(chassis.enabled) if chassis is not None else False,
            "chassisWorkMode": int(chassis.work_mode) if chassis is not None else 0,
            "discEnabled": bool(chassis.disc_enabled) if chassis is not None else False,
            "discSpeed": int(chassis.disc_speed_feedback) if chassis is not None else 0,
            "discLiftState": int(chassis.disc_lift_state) if chassis is not None else 0,
            "lightEnabled": bool(chassis.light_enabled) if chassis is not None else False,
            "totalWorkArea": total_area,
            "finishedWorkArea": self._coverage_snapshot()[0],
            "remainingWorkArea": max(0.0, total_area * (1.0 - progress)),
            "remainingTime": float(self._estimate_remaining_time_s(progress)),
            "pathVersion": int(current_path.path_version) if current_path else 0,
            "pathPointCount": len(current_path.points) if current_path else 0,
            "currentPathPointIndex": int(self.current_path_index),
            "lastError": str(self.last_error or ""),
        }

    def _publish_diagnostics(self):
        video_state = self.media_streamer.get_state()
        local_stream_state = self.local_stream_server.get_state()
        local_stream_urls = self.local_stream_server.get_stream_urls()
        status = DiagnosticStatus()
        status.name = "grinder_scheduler"
        status.hardware_id = "scheduler"
        rtsp_available = self.local_stream_server.ffmpeg_available()
        mediamtx_available = self.local_stream_server.mediamtx_available()
        if self.last_error == "" and rtsp_available and mediamtx_available:
            status.level = DiagnosticStatus.OK
            status.message = "ok"
        elif self.last_error == "" and (not rtsp_available or not mediamtx_available):
            status.level = DiagnosticStatus.WARN
            if not rtsp_available:
                status.message = "ffmpeg_not_installed"
            else:
                status.message = "mediamtx_not_installed"
        else:
            status.level = DiagnosticStatus.WARN
            status.message = self.last_error
        status.values = [
            KeyValue(key="state", value=self.state.value),
            KeyValue(key="task_id", value=self.task_config.task_id),
            KeyValue(key="map_available", value=str(self.map_service.has_map())),
            KeyValue(key="stream_online", value=str(video_state.online)),
            KeyValue(key="stream_url", value=video_state.stream_url),
            KeyValue(key="local_stream_online", value=str(local_stream_state.online)),
            KeyValue(key="local_stream_url", value=local_stream_state.stream_url),
            KeyValue(key="local_rtsp_left", value=local_stream_urls["left"]),
            KeyValue(key="local_rtsp_right", value=local_stream_urls["right"]),
            KeyValue(key="local_rtsp_ffmpeg_available", value=str(rtsp_available)),
            KeyValue(key="local_rtsp_mediamtx_available", value=str(mediamtx_available)),
            KeyValue(key="local_rtsp_server_running", value=str(self.local_stream_server.server_running())),
        ]
        if getattr(self, "_pillar_grinding", None) is not None:
            status.values.extend(KeyValue(key=key, value=value) for key, value in self._pillar_diagnostics().items())
        array = DiagnosticArray()
        array.header.stamp = rospy.Time.now()
        array.status = [status]
        self.diagnostics_pub.publish(array)

    def _task_progress(self):
        if self.current_path is None or not self.current_path.points:
            return 0.0
        path_s = self._ensure_path_arc_lengths()
        if not path_s or path_s[-1] <= 1e-9:
            return 0.0
        index = max(0, min(len(path_s) - 1, int(self.current_path_index)))
        if index == len(path_s) - 1:
            return 1.0
        progress_s = max(float(path_s[index]), float(getattr(self, "_active_segment_last_progress_s", 0.0)))
        return max(0.0, min(1.0, progress_s / float(path_s[-1])))

    def _polygon_area_m2(self, points):
        if not points or len(points) < 3:
            return 0.0
        area2 = 0.0
        count = len(points)
        for i in range(count):
            p1 = points[i]
            p2 = points[(i + 1) % count]
            x1 = float(p1.get("x", 0.0))
            y1 = float(p1.get("y", 0.0))
            x2 = float(p2.get("x", 0.0))
            y2 = float(p2.get("y", 0.0))
            area2 += (x1 * y2 - x2 * y1)
        return abs(area2) * 0.5

    def _total_work_area_m2(self):
        total = 0.0
        for region in list(self.task_config.work_regions or []):
            if not isinstance(region, dict):
                continue
            points = region.get("points", []) or []
            if len(points) < 3:
                continue
            total += self._polygon_area_m2(points)
        return max(0.0, total)

    def _record_progress_sample(self, progress):
        now = time.time()
        p = max(0.0, min(1.0, float(progress)))
        self._progress_history.append((now, p))
        cutoff = now - 120.0
        while len(self._progress_history) >= 2 and self._progress_history[0][0] < cutoff:
            self._progress_history.popleft()

    def _estimate_remaining_time_s(self, progress):
        p = max(0.0, min(1.0, float(progress)))
        if p >= 0.999:
            return 0.0
        if len(self._progress_history) < 2:
            return -1.0
        t0, p0 = self._progress_history[0]
        t1, p1 = self._progress_history[-1]
        dt = max(0.0, float(t1 - t0))
        dp = float(p1 - p0)
        if dt < 3.0 or dp <= 1e-4:
            return -1.0
        rate = dp / dt
        if rate <= 1e-6:
            return -1.0
        remaining = max(0.0, 1.0 - p)
        return remaining / rate

    def _estimate_plan_time_s(self, path_length_m):
        try:
            length = max(0.0, float(path_length_m))
            configured_speed_limit = max(
                0.0,
                float(self._chassis_settings.get("run_speed", 0.0)),
            )
            if configured_speed_limit <= 0.0:
                return -1.0
            # Use ~70% of the persisted SettingsWrite run-speed limit to
            # account for turns and slowdown during coverage execution.
            effective_speed = configured_speed_limit * 0.7
            return length / effective_speed
        except Exception:
            return -1.0

    def _compute_saved_map_metrics(self):
        """Compute map-level task metadata persisted with saved map records."""
        total_area_m2 = float(self._total_work_area_m2())
        estimated_time_s = -1.0
        if self.current_path is not None:
            try:
                estimated_time_s = float(self._estimate_plan_time_s(self.current_path.length_m))
            except Exception:
                estimated_time_s = -1.0
        return total_area_m2, estimated_time_s

    def _compute_saved_region_metrics(self, total_estimated_time_s):
        metrics = []
        regions = list(self.task_config.work_regions or [])
        if not regions:
            return metrics
        per_region_area = []
        total_area_m2 = 0.0
        for region in regions:
            if not isinstance(region, dict):
                continue
            rid = str(region.get("region_id", "") or "").strip()
            name = str(region.get("name", "") or rid)
            points = list(region.get("points", []) or [])
            area = float(self._polygon_area_m2(points))
            repeat = 1
            if rid:
                try:
                    repeat = max(1, int((self.task_config.region_repeat_config or {}).get(rid, 1)))
                except Exception:
                    repeat = 1
            effective_area = max(0.0, area) * float(repeat)
            if effective_area <= 0.0:
                continue
            per_region_area.append((rid, name, repeat, effective_area))
            total_area_m2 += effective_area
        if total_area_m2 <= 0.0:
            return metrics

        for rid, name, repeat, area_m2 in per_region_area:
            if total_estimated_time_s is not None and float(total_estimated_time_s) >= 0.0:
                est_h = (float(total_estimated_time_s) * (area_m2 / total_area_m2)) / 3600.0
            else:
                est_h = -1.0
            metrics.append(
                {
                    "region_id": rid,
                    "region_name": name,
                    "repeat": int(repeat),
                    "area_m2": float(area_m2),
                    "estimated_time_h": float(est_h),
                }
            )
        return metrics

    def _build_saved_map_thumbnail(self):
        """Return (image_format, image_b64, width, height) for saved-map metadata."""
        try:
            snapshot = self.map_service.create_preview(
                self.ros_data_bridge.get_pose(),
                int(self._saved_map_thumb_max_edge),
                "jpg",
                True,
                **self._map_preview_alignment_kwargs(self._current_map_id())
            )
            raw = bytes(snapshot.preview_data or b"")
            if not raw:
                return ("", "", 0, 0)
            arr = np.frombuffer(raw, dtype=np.uint8)
            image = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if image is None:
                return ("", "", 0, 0)
            ok, enc = cv2.imencode(
                ".jpg",
                image,
                [int(cv2.IMWRITE_JPEG_QUALITY), int(self._saved_map_thumb_jpeg_quality)],
            )
            if not ok:
                return ("", "", 0, 0)
            encoded = bytes(enc.tobytes())
            return (
                "jpg",
                base64.b64encode(encoded).decode("ascii"),
                int(image.shape[1]),
                int(image.shape[0]),
            )
        except Exception as exc:
            rospy.logwarn("Failed to build saved-map thumbnail: %s", exc)
            return ("", "", 0, 0)

    def _set_error(self, message):
        if getattr(self, "_editor_trial", False):
            self.last_error = str(message)
            self.state = SchedulerState.ERROR
            return
        self._motion.invalidate()
        self._exec_active = False
        self._disc_auto_cover_desired = False
        self._safe_stop_motion()
        self.disc_enable_pub.publish(Bool(data=False))
        self.last_error = message
        if not getattr(self,"_snapshot_execution",None):
            self._mark_current_region_repeat_done()
        self._set_cmd_vel_forward_runtime_active(False, publish_zero=True, reason="scheduler_error")
        self.state = SchedulerState.ERROR
        self._task_stop_reason = str(message or "error")
        self._finalize_task_result(stop_reason=self._task_stop_reason)
        rospy.logerr("Scheduler entered ERROR: %s", message)

    def _task_state_to_pb(self):
        pb = self.sl_link_server.pb
        mapping = {
            SchedulerState.IDLE: pb.TASK_STATE_IDLE,
            SchedulerState.READY: pb.TASK_STATE_READY,
            SchedulerState.PLANNING: pb.TASK_STATE_PLANNING,
            SchedulerState.RUNNING: pb.TASK_STATE_RUNNING,
            SchedulerState.PAUSED: pb.TASK_STATE_PAUSED,
            SchedulerState.COMPLETED: pb.TASK_STATE_COMPLETED,
            SchedulerState.STOPPED: pb.TASK_STATE_STOPPED,
            SchedulerState.ERROR: pb.TASK_STATE_ERROR,
        }
        return mapping[self.state]

    def _fill_disc_telemetry(self, report, connected):
        active = self.state == SchedulerState.RUNNING and self._exec_active
        report.disc_setpoint_rpm = self._configured_disc_speed_rpm()
        report.disc_feedback_valid = bool(connected)
        if connected:
            report.disc_target_rpm = abs(int(self.last_chassis_status.disc_speed_target))
            feedback = self._pillar_feedback(rospy.Time.now().to_sec(), time.monotonic())
            if feedback is not None:
                report.disc_measured_rpm = int(round(feedback.rpm))
        report.disc_control_mode = self._disc_control.mode(
            active, self.state == SchedulerState.PAUSED, self._disc_motion_guard_stopped,
            self._disc_last_mode, self._pillar_grinding if self._pillar_control_enabled else None,
            connected and report.disc_enabled)

    def build_device_status_report(self):
        pb = self.sl_link_server.pb
        report = pb.DeviceStatusReport()
        if hasattr(report, "emergency_stop_latched"):
            report.emergency_stop_latched = bool(self._motion.latched)
        if hasattr(report, "localization_ready"):
            session = getattr(self, "_map_session", 0)
            ready, reason, snapshot = self._localization_motion_status()
            trial = getattr(self, "_map_trial", None)
            if not snapshot.get("base_only", True):
                ready, reason = False, "expansion_local"
            if trial:
                ready = False
                if trial.reason or snapshot.get("state") == "READY":
                    reason = "rollback_pending" if trial.reason else "trial_verifying"
            if hasattr(report, "map_session") and session == getattr(self, "_map_session", 0):
                report.map_session = session
                self._report_expansion(report, snapshot, ready)
                evidence = getattr(self, "_disc_evidence", None)
                if (isinstance(evidence, map_expansion.DiscEvidence) and hasattr(report, "expansion_reason")
                        and (trial or getattr(self, "_hot_pending", False) or
                             (getattr(self, "_expansion", None) and not report.expansion_state
                              and not self._exec_active and not evidence.source))):
                    guard = evidence.reason(time.monotonic())
                    if guard:
                        report.expansion_reason = guard
                if hasattr(report, "expansion_candidate") and (
                        map_expansion.active(self) or getattr(self, "_map_switching", False)):
                    report.expansion_candidate = "motion_locked"
                saved = getattr(self,"_snapshot_breakpoint",None)
                if (saved and hasattr(report,"stopped_execution_id") and
                        getattr(self,"_task_snapshots_enabled",False) and ready and
                        saved[0]["binding"]["session"] == session and self.state == SchedulerState.STOPPED):
                    previous, checkpoint = saved
                    edge = checkpoint["continuation"]
                    report.stopped_execution_id = previous["execution"]
                    report.stopped_task_id = previous["task"]
                    report.stopped_region_id = edge["region_id"]
                    report.stopped_lap = edge["lap"]
                    report.stopped_direction = edge["direction"]
                    report.stopped_pose.x = edge["start_pose"]["x"]
                    report.stopped_pose.y = edge["start_pose"]["y"]
                    report.stopped_pose.heading_deg = edge["heading_deg"]
                report.last_activation_id = getattr(self, "_last_activation_id", "")
                report.localization_map_id = snapshot.get("map_id", "")
                report.localization_map_revision = snapshot.get("map_revision", "")
                report.localization_lifecycle = ("READY" if ready else reason if reason in (
                    "map_switching", "navigation_refresh_required", "localization_heartbeat_timeout",
                    "rollback_pending", "trial_verifying", "expansion_local",
                    "localization_map_identity_mismatch") else snapshot.get("state", "UNKNOWN"))
            report.localization_ready = ready
            report.localization_pause_latched = (
                self.state == SchedulerState.PAUSED and self._indicator_pause_reason == "localization"
            )
            report.localization_status_reason = (
                self._localization_pause_reason if report.localization_pause_latched else reason
            )
        report.utc_time = int(time.time())
        report.system_status = pb.SYS_STATUS_ERROR if self.last_error else pb.SYS_STATUS_NORMAL
        report.wifi_status = pb.WIFI_SUCCESS
        report.work_mode = pb.WORK_MODE_AUTO if self.state in (SchedulerState.RUNNING, SchedulerState.READY) else pb.WORK_MODE_MANUAL
        chassis_connected = self._chassis_connection_for_report()
        health = getattr(self, "_system_health", None)
        if hasattr(report, "system_health"):
            fill_system_status(report, self.last_chassis_status, chassis_connected,
                               health.snapshot() if health is not None else {})
        if hasattr(report, "chassis_connected") and chassis_connected is not None:
            report.chassis_connected = chassis_connected
        chassis = self.last_chassis_status
        if chassis_connected and chassis is not None:
            report.disc_speed_rpm = abs(int(chassis.disc_speed_feedback))
        if chassis is not None:
            report.disc_enabled = self.last_chassis_status.disc_enabled
            report.light_enabled = self.last_chassis_status.light_enabled
            report.chassis_enabled = self.last_chassis_status.enabled
        if hasattr(report, "disc_control_mode") and getattr(self, "_disc_control", None) is not None:
            self._fill_disc_telemetry(report, chassis_connected)
        wheel_feedback = self._wheel_speed_feedback_snapshot()
        report.left_wheel_speed = float(wheel_feedback["left_mps"])
        report.right_wheel_speed = float(wheel_feedback["right_mps"])
        pose = self._pose_for_sl_link_report()
        report.position.x = pose["x"]
        report.position.y = pose["y"]
        report.position.heading_deg = pose["heading_deg"]
        if hasattr(report, "alignment_yaw_deg"):
            report.alignment_yaw_deg = float(self._alignment_yaw_deg_for_sl_link_report())
        self._apply_localization_covariance(report, pose)
        report.localization_quality_available = bool(
            pose.get("localization_quality_available", False)
        )
        report.localization_quality = int(pose.get("localization_quality", 0) or 0)
        if hasattr(report, "collision_imminent"):
            report.collision_imminent = self._collision_imminent_snapshot()
        if hasattr(report, "radar_system_status_available") or hasattr(report, "radar_system_status"):
            radar_status = self._radar_system_status_snapshot()
            if hasattr(report, "radar_system_status_available"):
                report.radar_system_status_available = bool(radar_status["available"])
            if hasattr(report, "radar_system_status"):
                report.radar_system_status = str(radar_status["status"])
        if hasattr(report, "vehicle_speed"):
            report.vehicle_speed = float(self._wheel_odom_snapshot()["linear_mps"])
        return report.SerializeToString(), pb.MSG_ID_DEVICE_STATUS_REPORT, pb.COMP_SYSTEM

    def build_task_status_report(self):
        pb = self.sl_link_server.pb
        report = pb.TaskStatusReport()
        report.task_id = self.task_config.task_id
        report.state = self._task_state_to_pb()
        progress = self._task_progress()
        self._record_progress_sample(progress)
        report.progress = progress
        map_info = self.map_service.get_map_info()
        report.map_version = map_info["map_version"] if map_info else 0
        report.message = self.last_error or self.state.value
        if self._collision_imminent_snapshot():
            detail = getattr(self, "_rpp_collision_detail", "")
            age = time.monotonic() - getattr(self, "_rpp_collision_detail_at", 0.0)
            report.message += "; " + (detail if detail and age <= 2.0 else "rpp: reason=diagnostic_stale")
        pose = self._pose_for_sl_link_report()
        report.position.x = pose["x"]
        report.position.y = pose["y"]
        report.position.heading_deg = pose["heading_deg"]
        if hasattr(report, "alignment_yaw_deg"):
            report.alignment_yaw_deg = float(self._alignment_yaw_deg_for_sl_link_report())
        self._apply_localization_covariance(report, pose)
        report.replan_requested = self.replan_requested
        report.path_point_count = len(self.current_path.points) if self.current_path else 0
        report.path_version = self.current_path.path_version if self.current_path else 0
        total_area = self._selected_task_work_area_m2()
        remaining_area = max(0.0, total_area * (1.0 - progress))
        report.total_work_area_m2 = float(total_area)
        report.remaining_work_area_m2 = float(remaining_area)
        if hasattr(report, "covered_area_m2"):
            (report.covered_area_m2, report.coverage_segment, report.coverage_started_at_ms,
             report.coverage_partial) = self._coverage_snapshot()
        report.remaining_time_s = float(self._estimate_remaining_time_s(progress))
        region_id, repeat_index, repeat_total = self._current_region_repeat_progress()
        report.current_region_id = region_id
        report.current_region_repeat_index = int(repeat_index)
        report.current_region_repeat_total = int(repeat_total)
        return report.SerializeToString(), pb.MSG_ID_TASK_STATUS_REPORT, pb.COMP_SCHEDULER

    def _current_region_repeat_progress(self):
        active_id = str(self.task_config.active_work_region_id or "").strip()
        if not active_id:
            return "", 0, 0
        base_id = active_id
        repeat_index = 1
        if "__lap_" in active_id:
            prefix, _, suffix = active_id.rpartition("__lap_")
            if prefix:
                base_id = prefix
            try:
                repeat_index = max(1, int(suffix))
            except Exception:
                repeat_index = 1
        repeat_total = 1
        try:
            repeat_total = max(1, int((self.task_config.region_repeat_config or {}).get(base_id, 1)))
        except Exception:
            repeat_total = 1
        if repeat_index > repeat_total:
            repeat_index = repeat_total
        return base_id, repeat_index, repeat_total

    def _split_region_repeat(self, region_id_text):
        raw = str(region_id_text or "").strip()
        if not raw:
            return "", 1
        if "__lap_" not in raw:
            return raw, 1
        prefix, _, suffix = raw.rpartition("__lap_")
        base = prefix.strip() or raw
        try:
            lap = max(1, int(suffix))
        except Exception:
            lap = 1
        return base, lap

    def _mark_current_region_repeat_done(self):
        base_id, repeat_index, _ = self._current_region_repeat_progress()
        if not base_id:
            return
        old = int(self._exec_region_repeat_done.get(base_id, 0) or 0)
        if repeat_index > old:
            self._exec_region_repeat_done[base_id] = int(repeat_index)

    def _build_task_result_image(self):
        if self.current_path is None or not self.current_path.points:
            return "", b"", 0, 0
        try:
            alignment_kwargs = self._map_preview_alignment_kwargs()
            alignment_yaw = alignment_kwargs.get("alignment_yaw", None)
            snapshot = self._get_cached_preview_snapshot(
                self._planned_path_preview_max_edge,
                self._planned_path_preview_format,
                False,
                alignment_kwargs,
            )
            if snapshot is None:
                return "", b"", 0, 0
            image = snapshot.preview_image.copy() if snapshot.preview_image is not None else None
            if image is None:
                image = cv2.imdecode(np.frombuffer(snapshot.preview_data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                return "", b"", 0, 0
            render_map_info = {
                "width": int(snapshot.width),
                "height": int(snapshot.height),
                "origin_x": float(snapshot.origin_x),
                "origin_y": float(snapshot.origin_y),
                "resolution": float(snapshot.resolution),
                "alignment_yaw": alignment_yaw,
            }
            preview_h, preview_w = image.shape[:2]
            scale_x = float(preview_w) / float(max(1, render_map_info["width"]))
            scale_y = float(preview_h) / float(max(1, render_map_info["height"]))

            # Draw all work-region boundaries in task-result image for clearer context.
            for region in list(self.task_config.work_regions or []):
                if not isinstance(region, dict):
                    continue
                pts = list(region.get("points", []) or [])
                if len(pts) < 3:
                    continue
                poly = np.array(
                    self._map_points_to_preview_pixels(
                        pts,
                        render_map_info,
                        scale_x,
                        scale_y,
                        preview_w,
                        preview_h,
                    ),
                    dtype=np.int32,
                ).reshape((-1, 1, 2))
                cv2.polylines(image, [poly], True, (0, 200, 0), thickness=2, lineType=cv2.LINE_AA)

            # A sparse edge may be tens of metres long. Clip the travelled
            # prefix at actual arc progress, not the nearest keypoint index.
            travelled_s = self._task_progress() * float(self._ensure_path_arc_lengths()[-1])
            path_points = self._slice_path_points_by_arc(0.0, travelled_s)
            if len(path_points) < 2:
                return "", b"", 0, 0
            path_pixels = self._map_points_to_preview_pixels(
                path_points,
                render_map_info,
                scale_x,
                scale_y,
                preview_w,
                preview_h,
            )
            visited_end = len(path_points) - 1
            for i in range(1, visited_end + 1):
                p1 = path_points[i - 1]
                seg_type = str(p1.get("path_type", "") or "")
                if seg_type == "connection":
                    # 区域间两点连接路径：固定青色
                    color = (255, 255, 0)
                else:
                    # 区域覆盖路径：按遍数配色
                    _, lap = self._split_region_repeat(seg_type)
                    color = self._task_result_palette_bgr[(max(1, lap) - 1) % len(self._task_result_palette_bgr)]
                cv2.line(image, path_pixels[i - 1], path_pixels[i], color, thickness=2, lineType=cv2.LINE_AA)

            ext = ".png" if snapshot.preview_format.lower() == "png" else ".jpg"
            ok, buffer = cv2.imencode(ext, image)
            if not ok:
                return "", b"", 0, 0
            return str(snapshot.preview_format or "jpg"), bytes(buffer.tobytes()), int(preview_w), int(preview_h)
        except Exception as exc:
            rospy.logwarn("Failed to build task result image: %s", exc)
            return "", b"", 0, 0

    def _build_raw_map_snapshot(self, map_id, max_edge=None, image_format="jpg"):
        target_map_id = str(map_id or "").strip()
        if not target_map_id:
            raise RuntimeError("task map_id is empty")
        image_format = str(image_format or "jpg").strip().lower()
        if image_format == "jpeg":
            image_format = "jpg"
        if image_format not in ("jpg", "png"):
            image_format = "jpg"
        max_edge = self._sanitize_preview_edge(
            int(max_edge or self._preview_max_edge_cap),
            cap_edge=self._preview_max_edge_cap,
        )
        live_map = self._is_live_map_id(target_map_id)
        source = self._map_grid_source(target_map_id)
        if source is None:
            raise RuntimeError("raw occupancy grid is unavailable")
        source_width, source_height = source.width, source.height
        data, image_width, image_height, _, _ = self._get_map_payload_builder().encode(
            source, max_edge, image_format, getattr(self, "_map_preview_grayscale", False))
        if live_map:
            map_version = int(self.map_service.get_map_version())
        else:
            saved_map_service = MapService()
            saved_map_service.load_local_state(self._map_state_dir(target_map_id))
            map_version = int(saved_map_service.get_map_version())
        return {
            "available": True,
            "message": "ok_live_raw_map" if live_map else "ok_saved_raw_map",
            "map_id": target_map_id,
            "version": map_version,
            "source_width": source_width,
            "source_height": source_height,
            "resolution": source.resolution,
            "origin_x": source.origin_x,
            "origin_y": source.origin_y,
            "frame_id": source.frame_id,
            "image_format": image_format,
            "image_width": int(image_width),
            "image_height": int(image_height),
            "preview_scale_x": float(image_width) / float(max(1, source_width)),
            "preview_scale_y": float(image_height) / float(max(1, source_height)),
            "alignment_yaw_deg": float(self._alignment_yaw_deg_for_sl_link_report(target_map_id)),
            "app_rotation_deg": float(self._app_rotation_deg_for_map_id(target_map_id)),
            "rotation_alignment_delta_deg": float(
                self._rotation_alignment_delta_deg_for_map_id(target_map_id)
            ),
            "captured_at_ms": int(time.time() * 1000.0),
            "image_data": data,
        }

    def _save_task_execution_raw_map_snapshot(self, execution_id, map_id):
        safe_execution_id = re.sub(
            r"[^A-Za-z0-9_.-]+",
            "_",
            str(execution_id or "").strip(),
        )
        if not safe_execution_id:
            return {"available": False, "message": "execution_id is empty"}
        try:
            snapshot = self._build_raw_map_snapshot(map_id)
            extension = str(snapshot.get("image_format", "jpg") or "jpg")
            relative_dir = os.path.join("task_executions", safe_execution_id)
            image_relative_path = os.path.join(relative_dir, "raw_map.{}".format(extension))
            metadata_relative_path = os.path.join(relative_dir, "raw_map_metadata.json")
            image_path = os.path.join(self._persist_state_dir, image_relative_path)
            metadata_path = os.path.join(self._persist_state_dir, metadata_relative_path)
            os.makedirs(os.path.dirname(image_path), exist_ok=True)
            image_data = bytes(snapshot.pop("image_data", b"") or b"")
            image_tmp_path = image_path + ".tmp"
            with open(image_tmp_path, "wb") as handle:
                handle.write(image_data)
            os.replace(image_tmp_path, image_path)
            snapshot["image_path"] = image_relative_path
            snapshot["metadata_path"] = metadata_relative_path
            metadata_tmp_path = metadata_path + ".tmp"
            with open(metadata_tmp_path, "w", encoding="utf-8") as handle:
                json.dump(snapshot, handle, ensure_ascii=False, indent=2)
            os.replace(metadata_tmp_path, metadata_path)
            rospy.loginfo(
                "Task execution raw map saved: execution_id=%s map_id=%s image=%s metadata=%s size=%dx%d bytes=%d",
                execution_id,
                map_id,
                image_path,
                metadata_path,
                int(snapshot.get("image_width", 0) or 0),
                int(snapshot.get("image_height", 0) or 0),
                len(image_data),
            )
            return snapshot
        except Exception as exc:
            rospy.logwarn(
                "Failed to save task execution raw map: execution_id=%s map_id=%s err=%s",
                execution_id,
                map_id or "<empty>",
                exc,
            )
            return {
                "available": False,
                "message": "task raw map save failed: {}".format(exc),
                "map_id": str(map_id or ""),
            }

    def _load_task_execution_raw_map_snapshot(self, record):
        metadata = dict(record.get("raw_map_snapshot", {}) or {}) if isinstance(record, dict) else {}
        if not metadata:
            return {
                "available": False,
                "message": "task raw map snapshot was not recorded",
                "image_data": b"",
            }
        image_relative_path = str(metadata.get("image_path", "") or "").strip()
        if not image_relative_path:
            metadata["available"] = False
            metadata["message"] = "task raw map snapshot image path is empty"
            metadata["image_data"] = b""
            return metadata
        image_path = image_relative_path
        if not os.path.isabs(image_path):
            image_path = os.path.join(self._persist_state_dir, image_path)
        try:
            with open(image_path, "rb") as handle:
                metadata["image_data"] = handle.read()
            metadata["available"] = bool(metadata["image_data"])
            return metadata
        except Exception as exc:
            metadata["available"] = False
            metadata["message"] = "task raw map snapshot read failed: {}".format(exc)
            metadata["image_data"] = b""
            return metadata

    def _save_task_execution_preview(self, execution_id, image_format, image_data):
        execution_id = str(execution_id or "").strip()
        if not execution_id or not image_data:
            return ""
        safe_execution_id = re.sub(r"[^A-Za-z0-9_.-]+", "_", execution_id)
        extension = "png" if str(image_format or "").strip().lower() == "png" else "jpg"
        relative_path = os.path.join(
            "task_executions",
            safe_execution_id,
            "preview.{}".format(extension),
        )
        output_path = os.path.join(self._persist_state_dir, relative_path)
        try:
            os.makedirs(os.path.dirname(output_path), exist_ok=True)
            tmp_path = output_path + ".tmp"
            with open(tmp_path, "wb") as handle:
                handle.write(image_data)
            os.replace(tmp_path, output_path)
            return relative_path
        except Exception as exc:
            rospy.logwarn(
                "Failed to save task execution preview: execution_id=%s err=%s",
                execution_id,
                exc,
            )
            return ""

    def _task_execution_preview_base64(self, record):
        if not isinstance(record, dict):
            return ""
        image_path = str(record.get("image_path", "") or "").strip()
        if not image_path:
            return ""
        resolved_path = image_path
        if not os.path.isabs(resolved_path):
            resolved_path = os.path.join(self._persist_state_dir, resolved_path)
        try:
            with open(resolved_path, "rb") as handle:
                return base64.b64encode(handle.read()).decode("ascii")
        except Exception as exc:
            rospy.logwarn_throttle(
                2.0,
                "Failed to load task execution preview: execution_id=%s path=%s err=%s",
                str(record.get("execution_id", "") or ""),
                resolved_path,
                exc,
            )
            return ""

    def _finalize_task_result(self, stop_reason=""):
        snapshot = getattr(self, "_snapshot_execution", None)
        try:
            return self._finish_task_result(stop_reason)
        finally:
            if snapshot:
                task_snapshot.restore_process(self,snapshot)
                self._snapshot_execution = None
                self._needs_task_configuration = True
                self._continuation_checkpoint = None
                try:
                    self._start_journal.update(snapshot,"finished" if snapshot["state"]=="running" else "interrupted",stop_reason)
                except OSError as exc:
                    rospy.logerr("Cannot finalize task receipt: %s",exc)

    def _finish_task_result(self, stop_reason=""):
        self._drawing_forget_task()
        coverage = self._coverage
        executed_area_m2 = coverage.finish() if coverage is not None else 0.0
        if getattr(self, "_field_log", None) is not None:
            self._record_field_event("task_finish", reason=stop_reason, covered_area_m2=executed_area_m2,
                                     coverage_partial=bool(coverage and coverage.snapshot()[3]))
        statistics = getattr(self, "_work_time_statistics", None)
        if statistics is not None:
            statistics.finish()
        runtime_parameters = getattr(self, "_task_runtime_parameters", None)
        if runtime_parameters is not None:
            try:
                runtime_parameters.clear(self)
            except Exception as exc:
                rospy.logwarn("Task runtime speed restore pending until next start: %s", exc)
        try:
            map_id = str(self._current_map_id() or self.task_config.map_id or "").strip()
            task_id = str(self.task_config.task_id or "task").strip() or "task"
            if not map_id:
                return
            if not getattr(self,"_snapshot_execution",None):
                self._mark_current_region_repeat_done()
            region_results = []
            all_completed = True
            selected = list(self._effective_selected_work_region_ids(list(self.task_config.work_regions or [])) or [])
            name_by_id = {}
            for region in list(self.task_config.work_regions or []):
                if not isinstance(region, dict):
                    continue
                rid = str(region.get("region_id", "")).strip()
                if rid:
                    name_by_id[rid] = str(region.get("name", "") or rid)
            for rid in selected:
                target_repeat = max(1, int((self.task_config.region_repeat_config or {}).get(rid, 1)))
                executed_repeat = max(0, min(target_repeat, int(self._exec_region_repeat_done.get(rid, 0) or 0)))
                completed = bool(executed_repeat >= target_repeat)
                if not completed:
                    all_completed = False
                region_results.append(
                    {
                        "region_id": rid,
                        "region_name": name_by_id.get(rid, rid),
                        "target_repeat": int(target_repeat),
                        "executed_repeat": int(executed_repeat),
                        "completed": bool(completed),
                        "unfinished_reason": "" if completed else str(stop_reason or self.last_error or "not_finished"),
                    }
                )
            try:
                image_format, image_data, image_width, image_height = self._build_task_result_image()
            except Exception as exc:
                rospy.logwarn("Task preview unavailable, preserving execution statistics: %s", exc)
                image_format, image_data, image_width, image_height = "", b"", 0, 0
            finished_at = int(time.time())
            execution_progress = max(0.0, min(1.0, float(self._task_progress())))
            planned_area_m2 = float(self._selected_task_work_area_m2())
            if self.state == SchedulerState.COMPLETED and all_completed:
                execution_progress = 1.0
            # Completion is path progress, never a substitute for measured geometry.
            execution_record = self._finalize_active_task_execution_record(
                final_state=str(self.state.value),
                stop_reason=str(stop_reason or self.last_error or ""),
                finished_at=finished_at,
                planned_area_m2=planned_area_m2,
                executed_area_m2=executed_area_m2,
                progress=execution_progress,
                path_version=int(self.current_path.path_version if self.current_path is not None else 0),
                all_completed=bool(all_completed),
            )
            if execution_record:
                execution_record.update(
                    {
                        "image_format": str(image_format or ""),
                        "image_width": int(image_width),
                        "image_height": int(image_height),
                        "image_path": self._save_task_execution_preview(
                            execution_record.get("execution_id", ""),
                            image_format,
                            image_data,
                        ),
                    }
                )
            key = "{}::{}".format(map_id, task_id)
            record = {} if getattr(self,"_snapshot_execution",None) else dict(self._task_bindings.get(key) or {})
            record.update(
                {
                    "task_id": task_id,
                    "map_id": map_id,
                    "selected_work_region_ids": list(self.task_config.selected_work_region_ids or selected),
                    "region_repeat_config": dict(self.task_config.region_repeat_config or {}),
                    "active_work_region_id": self.task_config.active_work_region_id or "",
                    "updated_at": int(time.time()),
                    "task_result": {
                        "map_id": map_id,
                        "task_id": task_id,
                        "final_state": str(self.state.value),
                        "all_completed": bool(all_completed),
                        "stop_reason": str(stop_reason or self.last_error or ""),
                        "path_version": int(self.current_path.path_version if self.current_path is not None else 0),
                        "execution_id": str(execution_record.get("execution_id", "") or ""),
                        "started_at": int(execution_record.get("started_at", 0) or 0),
                        "finished_at": finished_at,
                        "planned_area_m2": planned_area_m2,
                        "executed_area_m2": executed_area_m2,
                        "execution_progress": execution_progress,
                        "selected_work_region_ids": list(self.task_config.selected_work_region_ids or selected),
                        "region_results": region_results,
                        "image_format": str(image_format or ""),
                        "image_b64": base64.b64encode(image_data).decode("ascii") if image_data else "",
                        "image_width": int(image_width),
                        "image_height": int(image_height),
                    },
                }
            )
            if not getattr(self,"_snapshot_execution",None):
                self._task_bindings[key] = record
            self._last_task_result = dict(record.get("task_result", {}) or {})
            if getattr(self,"_snapshot_execution",None):
                self._save_task_registry_state()
            else:
                self._save_local_state()
        except Exception as exc:
            rospy.logwarn("Failed to finalize task result: %s", exc)
            # A preview or binding failure must not lose an execution's area.
            if coverage is not None and coverage.record.get("execution_id") == self._active_task_execution_id:
                coverage.record.update(final_state=str(self.state.value), finished_at=int(time.time()),
                                       stop_reason=stop_reason or "result_unavailable")
                self._active_task_execution_id = ""
            self._save_task_registry_state()

    def _selected_task_work_area_m2(self):
        regions = [item for item in list(self.task_config.work_regions or []) if isinstance(item, dict)]
        selected_ids = set(self._effective_selected_work_region_ids(regions))
        total = 0.0
        for region in regions:
            region_id = str(region.get("region_id", "") or "").strip()
            if selected_ids and region_id not in selected_ids:
                continue
            total += float(self._polygon_area_m2(region.get("points", []) or []))
        return max(0.0, total)

    @staticmethod
    def _task_trajectory_relative_path(execution_id):
        safe_execution_id = re.sub(
            r"[^A-Za-z0-9_.-]+",
            "_",
            str(execution_id or "").strip(),
        )
        return os.path.join("task_executions", safe_execution_id, "trajectory.pbstream")

    def _coverage_snapshot(self):
        coverage = self._coverage
        if (coverage is None or coverage.record["task_id"] != self.task_config.task_id
                or self.state in (SchedulerState.IDLE, SchedulerState.PLANNING, SchedulerState.READY)):
            return 0.0, 0, 0, False
        return coverage.snapshot()

    def _sample_disc_coverage(self):
        coverage = self._coverage
        if coverage is None or self._active_task_execution_id != coverage.record["execution_id"]:
            return
        try:
            command = self._disc_request
            if (self.state != SchedulerState.RUNNING or not self._exec_active
                    or not self._disc_auto_cover_desired or not self._task_enable_runtime_active
                    or self._disc_motion_guard_stopped or not command.get("requested_enable")
                    or not command.get("requested_rpm") or self._motion.latched):
                coverage.interrupt()
                return
            if not self._localization_motion_status()[0]:
                coverage.interrupt(partial=True)
                return
            coverage.sample(self._pose_for_sl_link_report(), time.monotonic())
        except Exception as exc:
            coverage.interrupt(partial=True)
            rospy.logwarn_throttle(5.0, "Disc coverage sample skipped: %s", exc)

    def _record_task_trajectory_sample(self):
        execution_id = str(self._active_task_execution_id or "").strip()
        if not execution_id or self.state not in (SchedulerState.RUNNING, SchedulerState.PAUSED):
            return
        now_monotonic = time.monotonic()
        if now_monotonic < self._task_trajectory_next_sample_monotonic:
            return
        self._task_trajectory_next_sample_monotonic = (
            now_monotonic + self._task_trajectory_sample_interval_sec
        )
        try:
            record = next(
                (
                    item
                    for item in reversed(self._task_execution_records)
                    if str(item.get("execution_id", "") or "").strip() == execution_id
                ),
                None,
            )
            if not isinstance(record, dict):
                return
            relative_path = str(record.get("trajectory_path", "") or "").strip()
            if not relative_path:
                relative_path = self._task_trajectory_relative_path(execution_id)
                record["trajectory_path"] = relative_path
            output_path = os.path.join(self._persist_state_dir, relative_path)
            pose = self._pose_for_sl_link_report()
            wheel_odom = self._wheel_odom_snapshot()
            disc_enabled = bool(
                self.last_chassis_status is not None
                and bool(getattr(self.last_chassis_status, "disc_enabled", False))
            )
            point_index = int(record.get("trajectory_point_count", 0) or 0)
            if point_index >= self._task_trajectory_max_samples:
                return
            now_ms = int(time.time() * 1000.0)
            started_at_ms = int(record.get("started_at_ms", 0) or 0)
            if started_at_ms <= 0:
                started_at_ms = int(record.get("started_at", 0) or 0) * 1000
            point = self.sl_link_server.pb.TaskTrajectoryPoint()
            point.index = point_index
            point.offset_ms = max(0, min(0xFFFFFFFF, now_ms - started_at_ms))
            point.x_mm = int(round(float(pose.get("x", 0.0)) * 1000.0))
            point.y_mm = int(round(float(pose.get("y", 0.0)) * 1000.0))
            point.heading_mdeg = int(round(float(pose.get("heading_deg", 0.0)) * 1000.0))
            point.linear_speed_mmps = int(
                round(float(wheel_odom.get("linear_mps", 0.0)) * 1000.0)
            )
            point.angular_speed_mradps = int(
                round(float(wheel_odom.get("angular_radps", 0.0)) * 1000.0)
            )
            point.disc_speed_rpm = max(0, int(self._configured_disc_speed_rpm()))
            point.speed_available = bool(wheel_odom.get("available", False))
            point.disc_enabled = disc_enabled
            point.task_state = self._task_state_to_pb()
            encoded = point.SerializeToString()
            os.makedirs(os.path.dirname(output_path), exist_ok=True)
            with self._task_trajectory_lock:
                with open(output_path, "ab") as handle:
                    handle.write(struct.pack("<H", len(encoded)))
                    handle.write(encoded)
            record["trajectory_point_count"] = point_index + 1
        except Exception as exc:
            rospy.logwarn_throttle(
                2.0,
                "Failed to record task trajectory sample: execution_id=%s err=%s",
                execution_id,
                exc,
            )

    def _begin_task_execution_record(self):
        task_id = str(self.task_config.task_id or "task").strip() or "task"
        map_id = str(self._current_map_id() or self.task_config.map_id or "").strip()
        started_at_ms = int(time.time() * 1000.0)
        started_at = started_at_ms // 1000
        snapshot = getattr(self, "_snapshot_execution", None)
        execution_id = snapshot["execution"] if snapshot else "{}_{}".format(task_id, started_at_ms)
        if getattr(self, "_field_log", None) is not None:
            self._record_field_event("task_start", map_id=map_id, execution_id=execution_id)
        statistics = getattr(self, "_work_time_statistics", None)
        if statistics is not None:
            statistics.start(execution_id)
        trajectory_path = self._task_trajectory_relative_path(execution_id)
        record = {
            "execution_id": execution_id,
            "project_id": "",
            "map_id": map_id,
            "task_id": task_id,
            "final_state": "RUNNING",
            "stop_reason": "",
            "started_at": started_at,
            "started_at_ms": started_at_ms,
            "finished_at": 0,
            "planned_area_m2": float(self._selected_task_work_area_m2()),
            "executed_area_m2": 0.0,
            "progress": 0.0,
            "path_version": int(self.current_path.path_version if self.current_path is not None else 0),
            "all_completed": False,
            "trajectory_path": trajectory_path,
            "trajectory_point_count": 0,
        }
        if snapshot:
            record.update(plan_id=snapshot["plan"],config_revision=snapshot["config_revision"],
                          task_name=snapshot["name"],task_binding=snapshot["binding"],
                          parent_execution_id=snapshot.get("parent_execution_id",""))
        publications = getattr(self,"_map_publications",None)
        if publications and publications.enabled:
            head = publications._index(map_id)["head"]
            if head and not head.get("deleted"):
                record.update(publication_id=head["publicationId"],publish_seq=head["publishSeq"],
                              asset_revision=head["assetRevision"],planning_revision=head["planningRevision"])
        record["raw_map_snapshot"] = self._save_task_execution_raw_map_snapshot(
            execution_id,
            map_id,
        )
        try:
            absolute_trajectory_path = os.path.join(self._persist_state_dir, trajectory_path)
            os.makedirs(os.path.dirname(absolute_trajectory_path), exist_ok=True)
            with open(absolute_trajectory_path, "wb"):
                pass
        except Exception as exc:
            rospy.logwarn(
                "Failed to initialize task trajectory file: execution_id=%s err=%s",
                execution_id,
                exc,
            )
        self._coverage = DiscCoverage(record, self._robot_footprint)
        self._task_execution_records.append(record)
        self._active_task_execution_id = execution_id
        self._task_trajectory_next_sample_monotonic = 0.0
        self._save_task_registry_state()
        rospy.loginfo(
            "Task execution record started: execution_id=%s task_id=%s map_id=%s started_at=%d planned_area_m2=%.3f",
            execution_id,
            task_id,
            map_id or "<empty>",
            started_at,
            float(record["planned_area_m2"]),
        )
        return record

    def _finalize_active_task_execution_record(
        self,
        final_state,
        stop_reason,
        finished_at,
        planned_area_m2,
        executed_area_m2,
        progress,
        path_version,
        all_completed,
    ):
        execution_id = str(self._active_task_execution_id or "").strip()
        record = {}
        if execution_id:
            for item in reversed(self._task_execution_records):
                if str(item.get("execution_id", "") or "").strip() == execution_id:
                    record = item
                    break
        if not record:
            return record
        record.update(
            {
                "final_state": str(final_state or "ERROR"),
                "stop_reason": str(stop_reason or ""),
                "finished_at": int(finished_at),
                "planned_area_m2": float(max(0.0, planned_area_m2)),
                "executed_area_m2": float(max(0.0, executed_area_m2)),
                "progress": float(max(0.0, min(1.0, progress))),
                "path_version": int(path_version),
                "all_completed": bool(all_completed),
            }
        )
        self._active_task_execution_id = ""
        rospy.loginfo(
            "Task execution record finalized: execution_id=%s task_id=%s state=%s started_at=%d finished_at=%d executed_area_m2=%.3f",
            execution_id,
            str(record.get("task_id", "") or ""),
            str(record.get("final_state", "") or ""),
            int(record.get("started_at", 0) or 0),
            int(record.get("finished_at", 0) or 0),
            float(record.get("executed_area_m2", 0.0) or 0.0),
        )
        return record

    def handle_settings_read_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.SettingsReadRequest()
        request.ParseFromString(payload)
        response = pb.SettingsReadResponse()
        response.result = pb.RESULT_SUCCESS
        response.message = "Settings read success"
        if request.read_chassis:
            status = self.last_chassis_status
            response.chassis.run_speed = float(self._chassis_settings.get("run_speed", 0.4))
            response.chassis.disc_speed_rpm = max(0, int(self._chassis_settings.get("disc_speed_rpm", 1200)))
            saved_mode = int(self._chassis_settings.get("work_mode", 1))
            response.chassis.work_mode = pb.WORK_MODE_MANUAL if saved_mode == 2 else pb.WORK_MODE_AUTO
            response.chassis.disc_enabled = bool(status.disc_enabled) if status is not None else False
            response.chassis.max_turn_speed_ratio = float(
                self._chassis_settings.get("max_turn_speed_ratio", 1.0)
            )
        if request.read_map:
            try:
                self._reload_robot_config_from_yaml()
            except Exception as exc:
                rospy.logwarn("Failed to realtime-load robot config from yaml %s: %s", self._robot_config_yaml_path, exc)
            response.map.vehicle_width = float(self.task_config.vehicle_width)
            response.map.vehicle_length = float(self.task_config.vehicle_length)
            response.map.default_path_spacing = self.task_config.default_path_spacing
            response.map.turn_radius = self.task_config.turn_radius
            response.map.overlap_ratio = self.task_config.overlap_ratio
            response.map.inflation_radius = self.task_config.inflation_radius
            response.map.endpoint_margin = self.task_config.endpoint_margin
            response.map.output_point_spacing = self.task_config.output_point_spacing
            response.map.aligned_obstacle_inflation = self.task_config.aligned_obstacle_inflation
            response.map.aligned_obstacle_max_extent = self.task_config.aligned_obstacle_max_extent
            response.map.obstacle_corner_angle_deg = self.task_config.obstacle_corner_angle_deg
            response.map.obstacle_avoidance_distance = self.task_config.obstacle_avoidance_distance
            for point in self._robot_footprint:
                pb_point = response.map.footprint.add()
                pb_point.x = float(point[0])
                pb_point.y = float(point[1])
            response.map.base_laser_x = float(self._base_laser_tf["base_laser_x"])
            response.map.base_laser_y = float(self._base_laser_tf["base_laser_y"])
            response.map.base_laser_z = float(self._base_laser_tf["base_laser_z"])
            response.map.base_laser_roll_deg = float(self._base_laser_tf["base_laser_roll_deg"])
            response.map.base_laser_pitch_deg = float(self._base_laser_tf["base_laser_pitch_deg"])
            response.map.base_laser_yaw_deg = float(self._base_laser_tf["base_laser_yaw_deg"])
            for region in self.map_service.get_overlay_regions()["obstacle_regions"]:
                pb_region = response.map.obstacle_regions.add()
                pb_region.name = region["name"]
                pb_region.region_id = region.get("region_id", "")
                pb_region.priority = int(region.get("order_index", region.get("priority", 0)))
                pb_region.enabled = bool(region.get("enabled", True))
                pb_region.color_argb = int(region.get("color_argb", 0))
                pb_region.closed = bool(region.get("closed", True))
                pb_region.region_type = int(region.get("region_type", pb.REGION_TYPE_OBSTACLE))
                for point in region["points"]:
                    pb_point = pb_region.points.add()
                    pb_point.x = point["x"]
                    pb_point.y = point["y"]
            for region in self.map_service.get_overlay_regions()["work_regions"]:
                pb_region = response.map.work_regions.add()
                pb_region.name = region["name"]
                pb_region.region_id = region.get("region_id", "")
                pb_region.priority = int(region.get("order_index", region.get("priority", 0)))
                pb_region.enabled = bool(region.get("enabled", True))
                pb_region.color_argb = int(region.get("color_argb", 0))
                pb_region.closed = bool(region.get("closed", True))
                pb_region.region_type = int(region.get("region_type", pb.REGION_TYPE_WORK))
                for point in region["points"]:
                    pb_point = pb_region.points.add()
                    pb_point.x = point["x"]
                    pb_point.y = point["y"]
        if request.read_rpp:
            self._fill_rpp_message(response.rpp, self._read_rpp_settings())
        return response.SerializeToString(), pb.MSG_ID_SETTINGS_READ_RESPONSE, pb.COMP_SETTINGS

    def _handle_settings_write_without_draft(self, payload):
        pb = self.sl_link_server.pb
        request = pb.SettingsWriteRequest()
        request.ParseFromString(payload)
        response = pb.SettingsWriteResponse()
        response.result = pb.RESULT_SUCCESS
        response.message = "Settings applied"
        response.geometry_requires_restart = False
        try:
            if (request.HasField("chassis") or request.HasField("process") or request.HasField("rpp")) and (
                getattr(self, "_exec_active", False) or self.state in (SchedulerState.RUNNING, SchedulerState.PAUSED)
            ):
                response.result = pb.RESULT_BUSY
                response.message = "Task active; use task runtime settings to adjust the current job"
                return response.SerializeToString(), pb.MSG_ID_SETTINGS_WRITE_RESPONSE, pb.COMP_SETTINGS
            if request.HasField("process"):
                if request.HasField("chassis") or request.HasField("map") or request.HasField("rpp"):
                    raise ValueError("Process edits must be sent separately")
                target = str(request.process_map_id or self._current_map_id())
                if target != str(self._current_map_id()) and self._find_recorded_map_by_id(target) is None:
                    raise ValueError("Process map_id not found")
                recipe = request.process
                speed, pressure = float(recipe.run_speed), float(recipe.pressure)
                if (not math.isfinite(speed) or not 0.0 <= speed <= self._max_chassis_run_speed
                        or not math.isfinite(pressure) or not 0.0 <= pressure <= 477.0
                        or not 0 <= int(recipe.disc_speed_rpm) <= self._task_runtime_max_disc_speed_rpm):
                    raise ValueError("Invalid map process speed, disc RPM or pressure")
                process = dict(run_speed=speed, disc_speed_rpm=int(recipe.disc_speed_rpm),
                               pressure=pressure, process_type=str(recipe.process_type),
                               grinding_parameter=str(recipe.grinding_parameter),
                               concrete_strength=str(recipe.concrete_strength))
                if target == str(self._current_map_id()):
                    self._ensure_offline_map_service_for_current_map("process_settings")
                    process_service = self.map_service
                else:
                    process_service = MapService()
                    process_service.load_local_state(self._map_state_dir(target))
                region_id = str(request.process_region_id or "").strip()
                if not region_id:
                    raise ValueError("process_region_id is required")
                previous = process_service.get_process_settings(region_id)
                process_service.set_process_settings(region_id, process)
                # Persist independently of live/manual chassis preferences.
                try:
                    if self._persist_state_enabled:
                        process_service.save_local_state(self._map_state_dir(target))
                except Exception:
                    process_service.set_process_settings(region_id, previous)
                    raise
                response.process.CopyFrom(recipe)
                response.process_map_id = target
                response.process_region_id = region_id
                response.message = "Work region process saved; applied when entering this region"
            if request.HasField("chassis"):
                work_mode = int(request.chassis.work_mode)
                if work_mode == int(pb.WORK_MODE_AUTO):
                    self.work_mode_pub.publish(UInt16(data=1))
                    self._chassis_settings["work_mode"] = 1
                elif work_mode == int(pb.WORK_MODE_MANUAL):
                    self.work_mode_pub.publish(UInt16(data=2))
                    self._chassis_settings["work_mode"] = 2
                disc_speed = int(request.chassis.disc_speed_rpm)
                disc_speed = max(-32768, min(32767, disc_speed))
                self.disc_speed_pub.publish(Int16(data=disc_speed))
                self._chassis_settings["disc_speed_rpm"] = int(max(0, disc_speed))
                disc_enabled = bool(request.chassis.disc_enabled)
                self.disc_enable_pub.publish(Bool(data=disc_enabled))
                rospy.loginfo(
                    "Disc settings applied: speed=%drpm enabled=%s topics=(/chassis/disc_speed_cmd,/chassis/disc_enable_cmd)",
                    disc_speed,
                    str(disc_enabled),
                )
                requested_run_speed = float(request.chassis.run_speed)
                applied_run_speed = max(
                    0.0,
                    min(self._max_chassis_run_speed, requested_run_speed),
                )
                self._chassis_settings["run_speed"] = applied_run_speed
                self._update_navigation_speed_limit(applied_run_speed, log=True)
                if applied_run_speed <= 0.0:
                    if self.state == SchedulerState.RUNNING:
                        self._pause_execution()
                    rospy.logwarn("Run speed set to zero; task/navigation motion is disabled")
                if abs(applied_run_speed - requested_run_speed) > 1e-6:
                    rospy.logwarn(
                        "Requested run speed clamped: requested=%.3fm/s applied=%.3fm/s max=%.3fm/s",
                        requested_run_speed,
                        applied_run_speed,
                        self._max_chassis_run_speed,
                    )
                if float(request.chassis.max_turn_speed_ratio) > 0.0:
                    requested_turn_ratio = float(request.chassis.max_turn_speed_ratio)
                    applied_turn_ratio = max(0.01, min(1.0, requested_turn_ratio))
                    self._chassis_settings["max_turn_speed_ratio"] = applied_turn_ratio
                    rospy.loginfo(
                        "Manual turn speed ratio updated: requested=%.3f applied=%.3f",
                        requested_turn_ratio,
                        applied_turn_ratio,
                    )
                    if abs(applied_turn_ratio - requested_turn_ratio) > 1e-6:
                        rospy.logwarn(
                            "Requested turn speed ratio clamped: requested=%.3f applied=%.3f",
                            requested_turn_ratio,
                            applied_turn_ratio,
                        )
                self._save_local_state()
                response.chassis.CopyFrom(request.chassis)

            if request.HasField("map"):
                if request.map.vehicle_width > 0.0:
                    self.task_config.vehicle_width = float(request.map.vehicle_width)
                if request.map.vehicle_length > 0.0:
                    self.task_config.vehicle_length = float(request.map.vehicle_length)
                self.task_config.default_path_spacing = request.map.default_path_spacing or self.task_config.default_path_spacing
                self.task_config.turn_radius = request.map.turn_radius or self.task_config.turn_radius
                # MapSettings 的路径规划页只携带自己负责的字段；未填写的旧字段
                # 不能因为 proto3 默认值 0.0 被覆盖。
                self.task_config.overlap_ratio = request.map.overlap_ratio or self.task_config.overlap_ratio
                self.task_config.inflation_radius = request.map.inflation_radius or self.task_config.inflation_radius
                if request.map.HasField("endpoint_margin"):
                    self.task_config.endpoint_margin = max(0.0, float(request.map.endpoint_margin))
                if request.map.HasField("output_point_spacing"):
                    self.task_config.output_point_spacing = max(0.0, float(request.map.output_point_spacing))
                if request.map.HasField("aligned_obstacle_inflation"):
                    self.task_config.aligned_obstacle_inflation = max(
                        0.0, float(request.map.aligned_obstacle_inflation)
                    )
                if request.map.HasField("aligned_obstacle_max_extent"):
                    self.task_config.aligned_obstacle_max_extent = max(
                        0.01, float(request.map.aligned_obstacle_max_extent)
                    )
                if request.map.HasField("obstacle_corner_angle_deg"):
                    self.task_config.obstacle_corner_angle_deg = min(
                        89.99, max(0.01, float(request.map.obstacle_corner_angle_deg))
                    )
                if request.map.HasField("obstacle_avoidance_distance"):
                    self.task_config.obstacle_avoidance_distance = max(
                        0.0, float(request.map.obstacle_avoidance_distance)
                    )

                geometry_changed = False
                footprint_runtime_applied = True
                if len(request.map.footprint) > 0:
                    if len(request.map.footprint) < 3:
                        raise ValueError("footprint must contain at least three points")
                    self._robot_footprint = self._normalize_footprint(
                        [(point.x, point.y) for point in request.map.footprint]
                    )
                    geometry_changed = True
                    footprint_runtime_applied = self._apply_robot_footprint()
                base_laser_fields = (
                    "base_laser_x", "base_laser_y", "base_laser_z",
                    "base_laser_roll_deg", "base_laser_pitch_deg", "base_laser_yaw_deg",
                )
                requested_base_laser = {
                    key: float(getattr(request.map, key))
                    for key in base_laser_fields
                }
                if any(abs(value) > 1e-9 for value in requested_base_laser.values()):
                    self._base_laser_tf.update(requested_base_laser)
                    self._apply_base_laser_tf_params()
                    geometry_changed = True
                    response.geometry_requires_restart = True
                if geometry_changed and not footprint_runtime_applied:
                    response.geometry_requires_restart = True

                for region in request.map.work_regions:
                    self.map_service.apply_edit(
                        {
                            "operation": "UPSERT_WORK_REGION",
                            "region": {
                                "name": region.name,
                                "points": [{"x": p.x, "y": p.y} for p in region.points],
                                "region_id": region.region_id,
                                "priority": int(region.priority),
                                "enabled": bool(region.enabled),
                                "color_argb": int(region.color_argb),
                                "closed": bool(region.closed),
                                "region_type": int(region.region_type) if int(region.region_type) != 0 else int(pb.REGION_TYPE_WORK),
                            },
                        }
                    )
                for region in request.map.obstacle_regions:
                    self.map_service.apply_edit(
                        {
                            "operation": "UPSERT_OBSTACLE_REGION",
                            "region": {
                                "name": region.name,
                                "points": [{"x": p.x, "y": p.y} for p in region.points],
                                "region_id": region.region_id,
                                "priority": int(region.priority),
                                "enabled": bool(region.enabled),
                                "color_argb": int(region.color_argb),
                                "closed": bool(region.closed),
                                "region_type": int(region.region_type) if int(region.region_type) != 0 else int(pb.REGION_TYPE_OBSTACLE),
                            },
                        }
                )
                try:
                    self._sync_robot_config_to_yaml()
                except Exception as exc:
                    rospy.logwarn("Failed to sync robot geometry config to yaml %s: %s", self._robot_config_yaml_path, exc)
                if geometry_changed:
                    try:
                        self._sync_footprint_to_costmap_yaml()
                    except Exception as exc:
                        response.geometry_requires_restart = True
                        rospy.logwarn("Failed to persist footprint to costmap yaml: %s", exc)
                response.map.CopyFrom(request.map)
                response.map.vehicle_width = float(self.task_config.vehicle_width)
                response.map.vehicle_length = float(self.task_config.vehicle_length)
                response.map.default_path_spacing = float(self.task_config.default_path_spacing)
                response.map.turn_radius = float(self.task_config.turn_radius)
                response.map.overlap_ratio = float(self.task_config.overlap_ratio)
                response.map.inflation_radius = float(self.task_config.inflation_radius)
                response.map.endpoint_margin = float(self.task_config.endpoint_margin)
                response.map.output_point_spacing = float(self.task_config.output_point_spacing)
                response.map.aligned_obstacle_inflation = float(self.task_config.aligned_obstacle_inflation)
                response.map.aligned_obstacle_max_extent = float(self.task_config.aligned_obstacle_max_extent)
                response.map.obstacle_corner_angle_deg = float(self.task_config.obstacle_corner_angle_deg)
                response.map.obstacle_avoidance_distance = float(self.task_config.obstacle_avoidance_distance)
                response.map.ClearField("footprint")
                for point in self._robot_footprint:
                    pb_point = response.map.footprint.add()
                    pb_point.x = float(point[0])
                    pb_point.y = float(point[1])
                response.map.base_laser_x = self._base_laser_tf["base_laser_x"]
                response.map.base_laser_y = self._base_laser_tf["base_laser_y"]
                response.map.base_laser_z = self._base_laser_tf["base_laser_z"]
                response.map.base_laser_roll_deg = self._base_laser_tf["base_laser_roll_deg"]
                response.map.base_laser_pitch_deg = self._base_laser_tf["base_laser_pitch_deg"]
                response.map.base_laser_yaw_deg = self._base_laser_tf["base_laser_yaw_deg"]
                self._save_local_state()

            if request.HasField("rpp"):
                rpp_field_mask = int(request.rpp_field_mask)
                current_rpp = self._read_rpp_settings() if rpp_field_mask else {}
                requested_rpp = self._rpp_values_from_message(request.rpp, field_mask=rpp_field_mask)
                if not requested_rpp:
                    raise ValueError("RPP field mask does not select a supported field")
                effective_rpp = requested_rpp
                if request.apply_rpp_temporarily or not request.save_rpp_default:
                    effective_rpp = self._apply_rpp_settings(requested_rpp)
                    response.rpp_applied = True
                if request.save_rpp_default:
                    self._save_rpp_settings_to_yaml(effective_rpp)
                    response.rpp_saved = True
                current_rpp.update(effective_rpp)
                self._fill_rpp_message(response.rpp, current_rpp)

            message_parts = []
            if response.geometry_requires_restart:
                message_parts.append("geometry saved; restart or reload localization/costmaps to apply all geometry")
            if response.rpp_applied:
                message_parts.append("RPP applied temporarily")
            if response.rpp_saved:
                message_parts.append("RPP default saved")
            if message_parts:
                response.message = "; ".join(message_parts)
        except Exception as exc:
            response.result = pb.RESULT_FAILED
            response.message = str(exc)
            rospy.logwarn("Settings write failed: %s", exc)
        return response.SerializeToString(), pb.MSG_ID_SETTINGS_WRITE_RESPONSE, pb.COMP_SETTINGS

    def capture_control_generation(self):
        with self._motion.lock:
            return self._motion.generation

    def capture_stop_generation(self, session):
        """Short safety phase on receipt; task history/service cleanup runs later."""
        generation = self._motion.invalidate()
        self.cancel_manual_session(session)
        self._set_cmd_vel_forward_runtime_active(False, publish_zero=True, reason="control_channel_stop")
        self.task_enable_pub.publish(Bool(data=False))
        self._safe_stop_motion()
        self.disc_enable_pub.publish(Bool(data=False))
        return generation

    def begin_manual_session(self, session):
        self.cancel_manual_session()
        self._manual_delivery.begin(session)

    def capture_manual_ticket(self, session, request, received_at):
        from grinder_scheduler.manual_delivery import is_manual_stop
        stop = is_manual_stop(request.manual_drive, self.sl_link_server.pb)
        return self._manual_delivery.capture(session, received_at,
            self._manual_command_timeout_sec, stop), stop

    def is_control_session_current(self, session):
        with self._manual_delivery.lock:
            return self._manual_delivery.session is session

    def cancel_manual_session(self, session=None):
        from grinder_scheduler import map_expansion
        delivery = getattr(self, "_manual_delivery", None)
        if delivery is None or not delivery.invalidate(session):
            return
        map_expansion.cancel(self)
        with self._motion.lock:
            if self._manual_command_active:
                wheel = WheelSpeedCommand()
                wheel.left_wheel_speed = wheel.right_wheel_speed = 0
                self.wheel_cmd_pub.publish(wheel)
                self._manual_command_active = False
                self._manual_last_left_cmd = self._manual_last_right_cmd = 0

    def handle_control_command(self, payload, parsed_request=None, control_generation=None, manual_ticket=None,
                               connection_valid=None):
        pb = self.sl_link_server.pb
        request = parsed_request
        if request is None:
            request = pb.ControlCommand()
            request.ParseFromString(payload)
        if (connection_valid is not None and not connection_valid()
                and not (request.HasField("emergency_stop") and request.emergency_stop.enabled)):
            handled, error_message = False, "Control connection closed or replaced"
        elif (request.HasField("emergency_stop") and not request.emergency_stop.enabled
              and control_generation is not None and control_generation != self._motion.generation):
            handled, error_message = False, "Emergency reset cancelled by a newer stop/emergency"
        elif request.HasField("emergency_stop"):
            handled, error_message = self._apply_emergency_stop(bool(request.emergency_stop.enabled))
        else:
            try:
                previous = getattr(self._motion.local, "delivery_validator", None)
                try:
                    if manual_ticket is not None or connection_valid is not None:
                        self._motion.local.delivery_validator = lambda: (
                            (connection_valid is None or connection_valid())
                            and (manual_ticket is None or self._manual_delivery.valid(manual_ticket)))
                    with self._motion.action(generation=control_generation):
                        handled, error_message = self._apply_control_outputs(request)
                finally:
                    self._motion.local.delivery_validator = previous
            except MotionCancelled:
                handled, error_message = False, "Control cancelled by stop/emergency or execution replacement"
        response = pb.ControlCommandResponse()
        response.result = pb.RESULT_SUCCESS if handled else pb.RESULT_FAILED
        response.message = error_message or ("Control applied" if handled else "Control rejected")
        response.applied_command.CopyFrom(request)
        return response.SerializeToString(), pb.MSG_ID_CONTROL_COMMAND_RESPONSE, pb.COMP_CONTROL

    @motion_action(cancel_result=(False, "Motion rejected: emergency latched or execution cancelled"))
    def _apply_control_outputs(self, request):
        from grinder_scheduler import map_expansion
        pb = self.sl_link_server.pb
        control_fields = set(getattr(request, "DESCRIPTOR").fields_by_name.keys())
        has_disc_control = "disc_control" in control_fields
        has_emergency_stop = "emergency_stop" in control_fields
        handled = False
        error_message = ""
        if request.HasField("disc_lift"):
            if map_expansion.active(self) or getattr(self, "_map_switching", False):
                return False, "地图操作中禁止磨盘升降"
            if not self._disc_lift_supported:
                error_message = "Disc lift is not supported by this machine"
            else:
                self.disc_lift_pub.publish(
                    UInt16(data=2 if request.disc_lift.command == pb.DISC_LIFT_CMD_UP else 1)
                )
                handled = True
        elif has_disc_control and request.HasField("disc_control"):
            if bool(request.disc_control.enabled):
                if map_expansion.active(self) or getattr(self, "_map_switching", False):
                    return False, "地图操作中禁止启动磨盘"
                # Disc outputs are ignored by chassis driver when disabled.
                # Enable chassis first to make sure disc command reaches RS485 writes.
                self._set_chassis_enabled(True)
            disc_speed = int(request.disc_control.speed_rpm)
            disc_speed = max(-32768, min(32767, disc_speed))
            self.disc_speed_pub.publish(Int16(data=disc_speed))
            self.disc_enable_pub.publish(Bool(data=bool(request.disc_control.enabled)))
            handled = True
        elif request.HasField("lighting"):
            self.light_pub.publish(Bool(data=request.lighting.enabled))
            handled = True
        elif request.HasField("manual_drive"):
            segment = getattr(request.manual_drive, "expansion_segment_id", "")
            if not map_expansion.permit(self, segment):
                if map_expansion.active(self):
                    self._stop_expansion_drive()
                return False, "补扫遥控会话无效"
            if segment:
                previous = getattr(self._motion.local, "delivery_validator", None)
                self._motion.local.delivery_validator = lambda: (
                    (previous is None or previous()) and map_expansion.permit(self, segment))
            applied = self._handle_manual_drive(
                request.manual_drive.motion,
                request.manual_drive.speed_ratio,
                request.manual_drive.remote_x,
                request.manual_drive.remote_y,
                (map_expansion.speed_limit(request.manual_drive.max_speed_mps)
                 if segment else request.manual_drive.max_speed_mps),
                request.manual_drive.max_turn_speed_ratio,
            )
            self._motion.check()
            handled = applied is not False
        elif request.HasField("chassis_power"):
            if request.chassis_power.enabled and (map_expansion.active(self) or getattr(self, "_map_switching", False)):
                return False, "新图核验中，禁止使能"
            self._set_chassis_enabled(request.chassis_power.enabled)
            handled = True
        else:
            error_message = "Unsupported or empty ControlCommand"
        return handled, error_message

    def _driver_motion_safety(self, msg):
        try:
            latched = bool(json.loads(msg.data)["emergency_latched"])
        except (ValueError, KeyError, TypeError):
            return
        previous = self._driver_emergency_latched
        self._driver_emergency_latched = latched
        if not latched:
            self._driver_emergency_deferred = False
        elif not previous:
            self._driver_emergency_deferred = True
        self._sync_deferred_driver_emergency()

    def _sync_deferred_driver_emergency(self):
        if not getattr(self, "_driver_emergency_deferred", False):
            return
        bench = rospy.get_param("/grinder_status_indicator/ignore_chassis_status", False) is True
        chassis = getattr(self, "last_chassis_status", None)
        if bench and (chassis is None or not chassis.connected):
            # Preserve a persisted scheduler test reset across restart, without
            # clearing the driver's independent latch. Recheck on connection.
            return
        self._driver_emergency_deferred = False
        if not self._motion.latched:
            self._apply_emergency_stop(True)

    def _restore_indicator_reset(self):
        # A durable FALSE motion record proves a prior explicit reset. Replay
        # its display reset after restart: a still-latched disconnected driver
        # reasserts its display record on boot, and USB power may retain the
        # controller's emergency latch. A missing record grants no clear.
        with self._motion.lock:
            if not self._motion.latched and os.path.isfile(self._motion.record.path):
                self._request_indicator_clear(self._motion.generation)

    def _request_indicator_clear(self, expected_generation=None):
        with self._motion.lock:
            if expected_generation is not None and expected_generation != self._motion.generation:
                return False
            self._indicator_clear_generation = self._motion.generation
            return True

    def _emergency_status_tick(self, _event):
        self._sync_deferred_driver_emergency()
        self.motion_safety_pub.publish(String(data=json.dumps({
            "emergency_latched": self._motion.latched,
            "generation": self._motion.generation,
            "reset_message": self._emergency_reset_message or self._motion.error,
            "indicator_clear_pending": self._indicator_clear_generation is not None,
        })))
        generation = self._indicator_clear_generation
        if generation is None or generation != self._motion.generation:
            return
        try:
            rospy.wait_for_service("/indicator/clear_emergency", timeout=0.1)
            result = rospy.ServiceProxy("/indicator/clear_emergency", Trigger)()
            with self._motion.lock:
                if generation != self._motion.generation and self._motion.latched:
                    # The old RPC may already have cleared a source record.
                    # Reassert the new event; never let its final indication be cleared.
                    self._indicator_emergency.observe()
                elif result.success:
                    if generation == self._motion.generation:
                        self._indicator_clear_generation = None
        except (rospy.ROSException, rospy.ServiceException):
            # A lost RPC response does not prove that its source clears failed.
            with self._motion.lock:
                if generation != self._motion.generation and self._motion.latched:
                    self._indicator_emergency.observe()
            # Retry when the optional indicator node becomes available.

    def _reset_emergency_stop(self, _request):
        if not self._emergency_reset_lock.acquire(False):
            return TriggerResponse(success=False, message="emergency reset already in progress")
        try:
            if getattr(self, "_restore_pending", False):
                return TriggerResponse(success=False, message="等待恢复地图，请重启板端服务")
            # Keep the scheduler inhibited throughout all blocking verification.
            if not self._motion.latched:
                self._motion.invalidate(emergency=True)
                self._motion.persist()
            self._stop_execution()
            generation = self._motion.generation
            bench_reset = False
            try:
                rospy.wait_for_service("/chassis/reset_emergency_stop", timeout=0.5)
            except rospy.ROSException:
                bench = rospy.get_param("/grinder_status_indicator/ignore_chassis_status", False) is True
                chassis = getattr(self, "last_chassis_status", None)
                if bench and (chassis is None or not chassis.connected):
                    bench_reset = True
                else:
                    self._emergency_reset_message = "Chassis reset service unavailable; emergency remains latched"
                    return TriggerResponse(success=False, message=self._emergency_reset_message)
            if bench_reset:
                result = TriggerResponse(success=True, message="no chassis service in bench mode")
            else:
                try:
                    result = rospy.ServiceProxy("/chassis/reset_emergency_stop", Trigger)()
                except rospy.ServiceException as exc:
                    result = TriggerResponse(success=False, message=str(exc))
            if not result.success:
                bench = rospy.get_param("/grinder_status_indicator/ignore_chassis_status", False) is True
                chassis = getattr(self, "last_chassis_status", None)
                if bench and (chassis is None or not chassis.connected):
                    bench_reset = True
                else:
                    self._emergency_reset_message = result.message
                    return TriggerResponse(success=False, message=result.message)
            if not self._motion.reset(generation):
                self.chassis_emergency_stop_pub.publish(Bool(data=True))
                self._emergency_reset_message = self._motion.error or "new emergency interrupted reset"
                return TriggerResponse(success=False, message=self._emergency_reset_message)
            with self._motion.lock:
                if self._motion.latched:
                    self._emergency_reset_message = "new emergency interrupted reset"
                    return TriggerResponse(success=False, message=self._emergency_reset_message)
                self._exec_active = False
                self._disc_auto_cover_desired = False
                self._manual_command_active = False
                self._manual_last_left_cmd = self._manual_last_right_cmd = 0
                self._manual_reverse_until = 0.0
                self.state = SchedulerState.STOPPED
                if not bench_reset:
                    self._driver_emergency_deferred = False
                self._request_indicator_clear()
            self._emergency_reset_message = "Software emergency released; stopped; indicator clear queued; send a new start command to move"
            if bench_reset:
                self._emergency_reset_message = "Test mode: scheduler emergency released; stopped; indicator clear queued; chassis NOT confirmed; reconnect chassis and perform normal reset before hardware operation"
            return TriggerResponse(success=True, message=self._emergency_reset_message)
        finally:
            self._emergency_reset_lock.release()

    def _apply_emergency_stop(self, enabled):
        from grinder_scheduler import map_expansion
        if not bool(enabled):
            result = self._reset_emergency_stop(None)
            return result.success, result.message
        map_expansion.cancel(self)
        self._motion.invalidate(emergency=True)
        transition = getattr(self, "_manual_drive_transition", None)
        if transition is not None:
            transition.reset()
        self._indicator_clear_generation = None
        self._indicator_emergency.observe()
        # Emergency stop sequence:
        # 1) disable task cmd_vel forwarding before any zero-speed command
        # 2) trigger chassis-driver-level safe stop, bypassing wheel_speed/cmd_vel arbitration
        # 3) publish zero wheel speeds and disable disc as a compatibility fallback
        self._exec_active = False
        self._disc_auto_cover_desired = False
        self._set_cmd_vel_forward_runtime_active(False, publish_zero=True, reason="emergency_stop")
        self.chassis_emergency_stop_pub.publish(Bool(data=True))
        wheel = WheelSpeedCommand()
        wheel.left_wheel_speed = 0
        wheel.right_wheel_speed = 0
        self.wheel_cmd_pub.publish(wheel)
        self.move_base_cancel_pub.publish(GoalID())
        self._reset_disc_motion_guard()
        self.disc_enable_pub.publish(Bool(data=False))
        self.light_pub.publish(Bool(data=False))
        self.state = SchedulerState.STOPPED
        self._indicator_pause_reason = ""
        self._task_stop_reason = "emergency_stop"
        self._manual_command_active = False
        self._manual_last_left_cmd = self._manual_last_right_cmd = 0
        persisted = self._motion.persist()
        if getattr(self, "_field_log", None) is not None:
            self._record_field_event("emergency_stop", persisted=persisted)
        snapshot = getattr(self, "_snapshot_execution", None)
        if snapshot:
            self._start_journal.update(snapshot, "interrupted", "emergency_stop")
            try:
                self._finalize_task_result(stop_reason="emergency_stop")
            except Exception:
                rospy.logerr("Emergency task history finalization failed", exc_info=True)
        rospy.logwarn("Emergency stop latched; safety outputs requested, persistence=%s", persisted)
        return persisted, "Emergency latched; safe stop requested" if persisted else self._motion.error

    @motion_action(cancel_result=False, replace=False)
    def _handle_manual_drive(
        self,
        motion,
        speed_ratio,
        remote_x=0.0,
        remote_y=0.0,
        max_speed_mps=0.0,
        max_turn_speed_ratio=0.0,
    ):
        self._handle_manual_drive_locked(
            motion, speed_ratio, remote_x, remote_y, max_speed_mps, max_turn_speed_ratio)

    def _handle_manual_drive_locked(
        self,
        motion,
        speed_ratio,
        remote_x=0.0,
        remote_y=0.0,
        max_speed_mps=0.0,
        max_turn_speed_ratio=0.0,
    ):
        if not all(math.isfinite(float(value)) for value in (
                speed_ratio, remote_x, remote_y, max_speed_mps, max_turn_speed_ratio)):
            rospy.logwarn_throttle(2.0, "Non-finite manual drive rejected; stopping wheels")
            # Use the normal zero-command path to clear pending transitions and
            # manual activity, including the non-task travel disc state.
            speed_ratio = remote_x = remote_y = max_speed_mps = max_turn_speed_ratio = 0.0
        saved_run_speed = max(0.0, float(self._chassis_settings.get("run_speed", 0.0)))
        requested_max_speed = float(max_speed_mps)
        manual_speed_limit = (
            requested_max_speed
            if requested_max_speed > 0.0
            else saved_run_speed
        )
        applied_speed_ratio = max(0.0, min(1.0, float(speed_ratio)))
        base_max = self._manual_speed_mps_to_rpm(manual_speed_limit)
        base = int(applied_speed_ratio * base_max)
        rospy.loginfo_throttle(
            1.0,
            "Manual drive speed: source=%s requested_max=%.3fm/s saved_run_speed=%.3fm/s "
            "applied_limit=%.3fm/s speed_ratio=%.3f target_speed=%.3fm/s",
            "command" if requested_max_speed > 0.0 else "saved_run_speed",
            requested_max_speed,
            saved_run_speed,
            manual_speed_limit,
            applied_speed_ratio,
            manual_speed_limit * applied_speed_ratio,
        )
        configured_turn_ratio = float(self._chassis_settings.get("max_turn_speed_ratio", 1.0))
        requested_turn_ratio = float(max_turn_speed_ratio) if float(max_turn_speed_ratio) > 0.0 else configured_turn_ratio
        turn_ratio = max(0.01, min(1.0, requested_turn_ratio))
        turn_base = int(round(base * turn_ratio))
        wheel = WheelSpeedCommand()
        use_remote = abs(float(remote_x)) > 1e-3 or abs(float(remote_y)) > 1e-3
        if use_remote:
            x = max(-1.0, min(1.0, float(remote_x)))
            y = max(-1.0, min(1.0, float(remote_y)))
            # Use joystick Cartesian quadrant direction directly:
            # positive y means forward, negative y means backward.
            linear = y * float(base)
            angular = x * float(turn_base)
            left = int(round(linear - angular))
            right = int(round(linear + angular))
            wheel.left_wheel_speed = int(max(-base_max, min(base_max, left)))
            wheel.right_wheel_speed = int(max(-base_max, min(base_max, right)))
        elif motion == self.sl_link_server.pb.MANUAL_MOTION_FORWARD:
            wheel.left_wheel_speed = base
            wheel.right_wheel_speed = base
        elif motion == self.sl_link_server.pb.MANUAL_MOTION_BACKWARD:
            wheel.left_wheel_speed = -base
            wheel.right_wheel_speed = -base
        elif motion == self.sl_link_server.pb.MANUAL_MOTION_FORWARD_LEFT:
            delta = int(round(base * 0.5 * turn_ratio))
            wheel.left_wheel_speed = max(0, base - delta)
            wheel.right_wheel_speed = base
        elif motion == self.sl_link_server.pb.MANUAL_MOTION_FORWARD_RIGHT:
            wheel.left_wheel_speed = base
            delta = int(round(base * 0.5 * turn_ratio))
            wheel.right_wheel_speed = max(0, base - delta)
        elif motion == self.sl_link_server.pb.MANUAL_MOTION_BACKWARD_LEFT:
            delta = int(round(base * 0.5 * turn_ratio))
            wheel.left_wheel_speed = min(0, -base + delta)
            wheel.right_wheel_speed = -base
        elif motion == self.sl_link_server.pb.MANUAL_MOTION_BACKWARD_RIGHT:
            wheel.left_wheel_speed = -base
            delta = int(round(base * 0.5 * turn_ratio))
            wheel.right_wheel_speed = min(0, -base + delta)
        else:
            wheel.left_wheel_speed = 0
            wheel.right_wheel_speed = 0
        now = time.time()
        next_left = int(wheel.left_wheel_speed)
        next_right = int(wheel.right_wheel_speed)
        # Per-wheel zero crossing: a steering reversal must not impose a
        # fixed whole-vehicle stop. The coordinator preserves the requested
        # longitudinal bound while only the reversing wheel brakes/holds.
        from grinder_scheduler.manual_wheel_transition import ManualWheelTransition
        transition = getattr(self, "_manual_drive_transition", None)
        if transition is None:
            transition = ManualWheelTransition(self._manual_reverse_guard_sec,
                getattr(self, "_manual_command_timeout_sec", 1.0),
                ramp_sec=getattr(self, "_manual_reverse_ramp_sec", None))
            self._manual_drive_transition = transition
        with self._manual_drive_lock:
            self._motion.check()
            if getattr(self, "_map_switching", False):
                next_left = next_right = 0
            wheel.left_wheel_speed, wheel.right_wheel_speed = transition.apply(
                next_left, next_right, time.monotonic(), float(rospy.Time.now().to_sec()), base_max)
        # If manual drive sends non-zero motion while chassis is disabled,
        # try to re-enable chassis automatically to avoid "no RS485 output" confusion.
        moving = abs(int(wheel.left_wheel_speed)) > 0 or abs(int(wheel.right_wheel_speed)) > 0
        chassis_enabled = bool(self.last_chassis_status.enabled) if self.last_chassis_status is not None else False
        if moving and not chassis_enabled:
            if now - self._last_manual_enable_try > 1.0:
                self._last_manual_enable_try = now
                self._set_chassis_enabled(True)
        with self._manual_drive_lock:
            self._motion.check()
            with self._motion.commit():
                # Publish and activity bookkeeping form one short commit: a
                # disconnect cannot miss a command published just before its flag.
                if getattr(self, "_map_switching", False):
                    wheel.left_wheel_speed = wheel.right_wheel_speed = 0
                    moving = False
                self.wheel_cmd_pub.publish(wheel)
                self._manual_last_left_cmd = int(wheel.left_wheel_speed)
                self._manual_last_right_cmd = int(wheel.right_wheel_speed)
                self._manual_last_command_monotonic = time.monotonic()
                self._manual_command_active = bool(moving)

    def _manual_drive_watchdog_tick(self, _event):
        with self._manual_drive_lock:
            if not self._manual_command_active:
                return
            now = time.monotonic()
            age_sec = now - float(self._manual_last_command_monotonic)
            if age_sec <= self._manual_command_timeout_sec:
                return
            delivery = getattr(self, "_manual_delivery", None)
            if delivery is not None:
                delivery.invalidate()
            wheel = WheelSpeedCommand()
            wheel.left_wheel_speed = 0
            wheel.right_wheel_speed = 0
            self.wheel_cmd_pub.publish(wheel)
            self._manual_last_left_cmd = 0
            self._manual_last_right_cmd = 0
            self._manual_reverse_until = 0.0
            transition = getattr(self, "_manual_drive_transition", None)
            if transition is not None:
                transition.reset()
            self._manual_command_active = False
        rospy.logwarn(
            "Manual drive watchdog stopped stale motion: age_ms=%.1f timeout_ms=%.1f",
            age_sec * 1000.0,
            self._manual_command_timeout_sec * 1000.0,
        )

    @exclusive("TaskConfig", "TaskConfig")
    def handle_task_config(self, payload):
        pb = self.sl_link_server.pb
        request = pb.TaskConfig()
        request.ParseFromString(payload)
        task_id = str(request.task_id or "").strip()
        if getattr(self, "_exec_active", False) or self.state in (SchedulerState.RUNNING, SchedulerState.PAUSED):
            response = pb.TaskConfigResponse(result=pb.RESULT_BUSY, message="Task active", task_id=task_id)
            return response.SerializeToString(), pb.MSG_ID_TASK_CONFIG_RESPONSE, pb.COMP_SCHEDULER
        if not task_id:
            response = pb.TaskConfigResponse()
            response.result = pb.RESULT_INVALID_PARAM
            response.message = "task_id is required"
            return response.SerializeToString(), pb.MSG_ID_TASK_CONFIG_RESPONSE, pb.COMP_SCHEDULER
        expected = getattr(request, "expected_map_revision", "")
        session = getattr(request, "expected_map_session", 0)
        if expected or session:
            ready, reason, snapshot = self._localization_motion_status()
            if (not ready or not session or session != self._map_session or
                    request.map_id != self._current_map_id() or snapshot.get("map_revision") != expected):
                response = pb.TaskConfigResponse(result=pb.RESULT_FAILED, task_id=task_id,
                    message="地图会话或定位已变化，请重新确认")
                return response.SerializeToString(), pb.MSG_ID_TASK_CONFIG_RESPONSE, pb.COMP_SCHEDULER
        self._candidate_task = None
        self._snapshot_breakpoint = None
        previous_plan_identity = self._continuation_identity() if self.current_path is not None else None
        map_id_ok, current_map_id = self._validate_requested_map_id(getattr(request, "map_id", ""), "TaskConfig")
        if not map_id_ok:
            response = pb.TaskConfigResponse()
            response.result = pb.RESULT_INVALID_PARAM
            response.message = "map_id mismatch with current map"
            response.task_id = task_id
            return response.SerializeToString(), pb.MSG_ID_TASK_CONFIG_RESPONSE, pb.COMP_SCHEDULER
        try:
            self._drawing_ensure_map()
            self._drawings().authorize(current_map_id, task_id,
                bool(getattr(request, "skip_stale_drawing_layer", False)),
                int(getattr(request, "expected_drawing_layer_version", 0)),
                self._drawing_binding(current_map_id))
        except ValueError as exc:
            response = pb.TaskConfigResponse(result=pb.RESULT_INVALID_PARAM,
                message=str(exc), task_id=task_id)
            return response.SerializeToString(), pb.MSG_ID_TASK_CONFIG_RESPONSE, pb.COMP_SCHEDULER
        task_obstacle_regions = []
        seen_task_obstacle_ids = set()
        for region in request.obstacle_regions:
            region_id = str(region.region_id or "").strip()
            points = [{"x": float(point.x), "y": float(point.y)} for point in region.points]
            if not region_id:
                response = pb.TaskConfigResponse()
                response.result = pb.RESULT_INVALID_PARAM
                response.message = "task obstacle region_id is required"
                response.task_id = task_id
                return response.SerializeToString(), pb.MSG_ID_TASK_CONFIG_RESPONSE, pb.COMP_SCHEDULER
            if region_id in seen_task_obstacle_ids:
                response = pb.TaskConfigResponse()
                response.result = pb.RESULT_INVALID_PARAM
                response.message = "duplicate task obstacle region_id: {}".format(region_id)
                response.task_id = task_id
                return response.SerializeToString(), pb.MSG_ID_TASK_CONFIG_RESPONSE, pb.COMP_SCHEDULER
            if len(points) < 3:
                response = pb.TaskConfigResponse()
                response.result = pb.RESULT_INVALID_PARAM
                response.message = "task obstacle region {} requires at least 3 points".format(region_id)
                response.task_id = task_id
                return response.SerializeToString(), pb.MSG_ID_TASK_CONFIG_RESPONSE, pb.COMP_SCHEDULER
            if any(
                not math.isfinite(point["x"]) or not math.isfinite(point["y"])
                for point in points
            ):
                response = pb.TaskConfigResponse()
                response.result = pb.RESULT_INVALID_PARAM
                response.message = "task obstacle region {} contains non-finite points".format(region_id)
                response.task_id = task_id
                return response.SerializeToString(), pb.MSG_ID_TASK_CONFIG_RESPONSE, pb.COMP_SCHEDULER
            seen_task_obstacle_ids.add(region_id)
            task_obstacle_regions.append(
                {
                    "region_id": region_id,
                    "name": str(region.name or ""),
                    "points": points,
                    "order_index": int(region.priority),
                    "priority": int(region.priority),
                    "enabled": True,
                    "color_argb": int(region.color_argb),
                    "closed": True,
                    "region_type": 2,
                }
            )
        self.task_config = TaskConfigModel(
            task_id=task_id,
            map_id=current_map_id,
            work_regions=[
                {
                    "region_id": region.region_id,
                    "name": region.name,
                    "points": [{"x": p.x, "y": p.y} for p in region.points],
                }
                for region in request.work_regions
            ],
            obstacle_regions=[],
            erase_regions=[],
            active_work_region_id=(request.work_regions[0].region_id if len(request.work_regions) > 0 else ""),
            selected_work_region_ids=[
                str(rid).strip()
                for rid in list(getattr(request, "selected_work_region_ids", []) or [])
                if str(rid).strip()
            ]
            or [region.region_id for region in request.work_regions if str(region.region_id).strip()],
            region_repeat_config={
                str(item.region_id).strip(): max(1, int(item.repeat))
                for item in list(getattr(request, "region_repeats", []) or [])
                if str(getattr(item, "region_id", "")).strip()
            },
            vehicle_width=self.task_config.vehicle_width,
            vehicle_length=self.task_config.vehicle_length,
            default_path_spacing=request.default_path_spacing or self.task_config.default_path_spacing,
            global_direction=self.task_config.global_direction or "x",
            turn_radius=request.turn_radius or self.task_config.turn_radius,
            overlap_ratio=request.overlap_ratio or self.task_config.overlap_ratio,
            inflation_radius=request.inflation_radius or self.task_config.inflation_radius,
            endpoint_margin=self.task_config.endpoint_margin,
            output_point_spacing=self.task_config.output_point_spacing,
            aligned_obstacle_inflation=self.task_config.aligned_obstacle_inflation,
            aligned_obstacle_max_extent=self.task_config.aligned_obstacle_max_extent,
            obstacle_corner_angle_deg=self.task_config.obstacle_corner_angle_deg,
            obstacle_avoidance_distance=self.task_config.obstacle_avoidance_distance,
        )
        self._needs_task_configuration = True
        self._configured_session = (session, expected) if session else None
        task_obstacle_key = self._task_obstacle_binding_key(current_map_id, task_id)
        with self._task_obstacle_regions_lock:
            if task_obstacle_regions:
                self._task_obstacle_regions[task_obstacle_key] = task_obstacle_regions
            else:
                self._task_obstacle_regions.pop(task_obstacle_key, None)
        for region in self.task_config.work_regions:
            self.map_service.apply_edit({"operation": "UPSERT_WORK_REGION", "region": region})
        self._sync_task_regions_from_overlay()
        self._merge_task_obstacle_regions_for_planning(current_map_id, task_id)
        self._sync_task_map_binding(update_binding=True)
        # The APP resends the task configuration after preview, just before START.
        if self.current_path is not None and (
                self.current_path.task_id != task_id or previous_plan_identity != self._continuation_identity()):
            self.current_path = None
        self._path_plan_request_cache_key = None
        self._path_plan_request_cache_path_version = 0
        self._invalidate_path_preview_payload_cache()
        self._invalidate_path_preview_overlay_base_cache()
        self._save_local_state()
        rospy.loginfo(
            "TaskConfig task obstacle regions replaced: map_id=%s task_id=%s count=%d",
            current_map_id,
            task_id,
            len(task_obstacle_regions),
        )
        response = pb.TaskConfigResponse(result=pb.RESULT_SUCCESS, message="Task config accepted",
                                         task_id=self.task_config.task_id)
        if self._task_config_auto_plan_enabled:
            rospy.loginfo("TaskConfig auto planning enabled, start planning immediately.")
            if not self._plan_current_task():
                response.result = pb.RESULT_FAILED
                response.message = self.last_error or "Failed to plan task"
        else:
            rospy.loginfo(
                "TaskConfig accepted without auto planning; waiting for PathPlanRequest to avoid duplicate planning."
            )
        self._needs_task_configuration = response.result != pb.RESULT_SUCCESS
        return response.SerializeToString(), pb.MSG_ID_TASK_CONFIG_RESPONSE, pb.COMP_SCHEDULER

    @motion_action(cancel_result=None, replace=False)
    def _publish_task_runtime_disc_speed(self, rpm):
        with self._motion.commit():
            grinding = self._pillar_grinding
            if grinding is not None and self._pillar_control_enabled and grinding.recovery_needed:
                return
            if self.state == SchedulerState.RUNNING and self._disc_auto_cover_desired:
                target = self._task_cover_disc_speed_rpm(rpm)
                self.disc_speed_pub.publish(Int16(data=target))
                control = getattr(self, "_disc_control", None)
                if control is not None and control.waiting:
                    control.wait_target = target
                    control.command_stamp = rospy.Time.now().to_sec()
                    control.first_match = None
                if getattr(self, "_field_log", None) is not None:
                    self._record_field_event("disc_runtime_command", requested_rpm=target)

    def handle_task_runtime_settings(self, payload, request_seq=None):
        pb = self.sl_link_server.pb
        request = pb.TaskRuntimeSettingsRequest()
        request.ParseFromString(payload)
        response = pb.TaskRuntimeSettingsResponse(task_id=request.task_id, temporary=True)
        try:
            values = self._task_runtime_parameters.execute(
                self, request.task_id,
                float(request.run_speed) if request.HasField("run_speed") else None,
                int(request.disc_speed_rpm) if request.HasField("disc_speed_rpm") else None,
                disc_uturn_speed_ratio=(request.disc_uturn_speed_ratio
                                       if request.HasField("disc_uturn_speed_ratio") else None),
                pillar_low_speed_rpm=(request.pillar_low_speed_rpm
                                      if request.HasField("pillar_low_speed_rpm") else None),
            )
            for name, value in values.items():
                setattr(response, name, value)
            response.result = pb.RESULT_SUCCESS
            response.message = "Task runtime settings confirmed (temporary)"
        except ValueError as exc:
            response.result = pb.RESULT_INVALID_PARAM
            response.message = str(exc)
        except Exception as exc:
            response.result = pb.RESULT_FAILED
            response.message = str(exc)
        changes = {field: getattr(request, field) for field in (
            "run_speed", "disc_speed_rpm", "disc_uturn_speed_ratio", "pillar_low_speed_rpm"
        ) if request.HasField(field)}
        if changes or response.result != pb.RESULT_SUCCESS:
            if getattr(self, "_field_log", None) is not None:
                requested = {key: (str(value) if isinstance(value, float) and not math.isfinite(value) else value)
                             for key, value in changes.items()}
                applied = {key: getattr(response, key) for key in changes if response.HasField(key)}
                self._record_field_event("task_runtime_settings", request_seq=request_seq,
                                         requested_task_id=request.task_id, requested=requested, applied=applied,
                                         result=response.result, message=response.message)
            else:
                rospy.loginfo("Task runtime settings: task=%s result=%s", request.task_id, response.result)
        return response.SerializeToString(), pb.MSG_ID_TASK_RUNTIME_SETTINGS_RESPONSE, pb.COMP_SCHEDULER

    @exclusive("TaskCommand", "TaskCommand")
    def handle_task_command(self, payload, connection_valid=None, control_generation=None):
        from grinder_scheduler import map_expansion
        pb = self.sl_link_server.pb
        request = pb.TaskCommand()
        request.ParseFromString(payload)
        response = pb.TaskCommandResponse()
        response.task_id = request.task_id or self.task_config.task_id
        if ((connection_valid is not None and not connection_valid())
                or (control_generation is not None and control_generation != self._motion.generation)):
            response.result = pb.RESULT_FAILED
            response.message = "Task command session expired or superseded"
            return response.SerializeToString(), pb.MSG_ID_TASK_COMMAND_RESPONSE, pb.COMP_SCHEDULER
        if request.command == pb.TASK_CMD_STOP:
            map_expansion.cancel(self)
        if request.command in (pb.TASK_CMD_QUERY_START, pb.TASK_CMD_RESOLVE_START) or (request.command == pb.TASK_CMD_START and
                (request.confirmed_plan_id or request.start_operation_id)):
            local = self._motion.local
            prior = getattr(local, "delivery_validator", None)
            try:
                if connection_valid is not None:
                    local.delivery_validator = lambda: connection_valid() and (prior is None or prior())
                if request.command == pb.TASK_CMD_RESOLVE_START:
                    ok, message = task_snapshot.resolve_unknown(self, request)
                else:
                    ok, message = task_snapshot.start(self, request, request.command == pb.TASK_CMD_QUERY_START, control_generation)
                response.result = pb.RESULT_SUCCESS if ok else pb.RESULT_FAILED
                response.message = message
            except Exception as exc:
                response.result, response.message = pb.RESULT_FAILED, str(exc)
            finally:
                local.delivery_validator = prior
            task_snapshot.fill_start_receipt(self, request, response, pb)
            return response.SerializeToString(), pb.MSG_ID_TASK_COMMAND_RESPONSE, pb.COMP_SCHEDULER
        rejection = None
        active = getattr(self, "_exec_active", False) or self.state in (SchedulerState.RUNNING, SchedulerState.PAUSED)
        if not payload or request.command not in (pb.TASK_CMD_START, pb.TASK_CMD_PAUSE, pb.TASK_CMD_RESUME, pb.TASK_CMD_STOP):
            rejection = pb.RESULT_INVALID_PARAM, "Invalid task command"
        elif request.command == pb.TASK_CMD_START and active:
            rejection = pb.RESULT_BUSY, "Task active; stop or resume the current task"
        elif request.command == pb.TASK_CMD_START and getattr(self, "_needs_task_configuration", False):
            rejection = pb.RESULT_INVALID_PARAM, "地图会话已变化，请重新配置任务"
        elif request.command == pb.TASK_CMD_START and (not request.task_id or request.task_id != self.task_config.task_id):
            rejection = pb.RESULT_INVALID_PARAM, "Start command does not match the configured task"
        elif request.command in (pb.TASK_CMD_PAUSE, pb.TASK_CMD_RESUME):
            allowed_state = (self.state == SchedulerState.PAUSED
                             or (request.command == pb.TASK_CMD_PAUSE and active))
            if not allowed_state or (request.task_id and request.task_id != self.task_config.task_id):
                rejection = pb.RESULT_INVALID_PARAM, "Command does not match the active or paused task"
        if rejection is not None:
            response.result, response.message = rejection
            return response.SerializeToString(), pb.MSG_ID_TASK_COMMAND_RESPONSE, pb.COMP_SCHEDULER
        previous_validator = getattr(self._motion.local, 'delivery_validator', None)
        if connection_valid is not None:
            self._motion.local.delivery_validator = lambda: (
                connection_valid() and (previous_validator is None or previous_validator()))
        try:
            if request.command == pb.TASK_CMD_START:
                with self._motion.action(replace=True, generation=control_generation):
                    success, message = self._start_execution()
                if not success and self.state == SchedulerState.ERROR:
                    message = self.last_error or message
                if success:
                    try:
                        self._publish_task_path_to_mqtt()
                    except Exception as exc:
                        rospy.logwarn(
                            "MQTT task path report failed without blocking task start response: %s",
                            exc,
                        )
            elif request.command == pb.TASK_CMD_PAUSE:
                success, message = self._pause_execution()
            elif request.command == pb.TASK_CMD_RESUME:
                with self._motion.action(replace=True, generation=control_generation):
                    success, message = self._resume_execution()
            else:
                success, message = self._stop_execution()
        except MotionCancelled:
            success, message = False, 'Task command cancelled by disconnect/stop/emergency'
        finally:
            self._motion.local.delivery_validator = previous_validator
        response.result = pb.RESULT_SUCCESS if success else pb.RESULT_FAILED
        response.message = message
        return response.SerializeToString(), pb.MSG_ID_TASK_COMMAND_RESPONSE, pb.COMP_SCHEDULER

    def _serialize_path_point_plan_chunks(
        self,
        task_id,
        request_id,
        map_id,
        max_chunk_size,
        planned,
        result,
        message,
    ):
        pb = self.sl_link_server.pb
        response_task_id = str(task_id or self.task_config.task_id or "").strip()
        response_request_id = str(request_id or "").strip()
        response_map_id = str(map_id or self.task_config.map_id or self._current_map_id() or "").strip()

        response_points, response_frame_id, response_alignment_yaw = self._path_points_for_external_map_frame(
            self.current_path.points if planned and self.current_path else []
        )
        response_points, response_segments = self._classify_task_path_points(
            response_points,
            compact_points=True,
        )
        total_work_area_m2 = float(self._total_work_area_m2())
        estimated_time_s = (
            float(self._estimate_plan_time_s(self.current_path.length_m))
            if planned and self.current_path
            else -1.0
        )
        path_json = json.dumps(
            {
                "result": result,
                "message": message,
                "planned": bool(planned),
                "request_id": response_request_id,
                "map_id": response_map_id,
                "task_id": response_task_id,
                "path_version": self.current_path.path_version if planned and self.current_path else 0,
                "frame_id": response_frame_id,
                "alignment_yaw": response_alignment_yaw,
                "path_point_count": len(response_points),
                "path_length_m": float(self.current_path.length_m) if planned and self.current_path else 0.0,
                "total_work_area_m2": total_work_area_m2,
                "estimated_time_s": estimated_time_s,
                "segments": response_segments,
                "points": response_points,
            },
            ensure_ascii=False,
            separators=(",", ":"),
        ).encode("utf-8")
        chunk_size = max(256, min(4096, int(max_chunk_size or 2048)))
        total = max(1, int(math.ceil(len(path_json) / float(chunk_size))))
        chunks = []
        map_info = self.map_service.get_map_info() or {}
        map_version = max(0, int(map_info.get("map_version", 0) or 0))
        for index in range(total):
            chunk = pb.PathPointPlanResponse()
            chunk.task_id = response_task_id
            chunk.chunk_index = index
            chunk.total_chunks = total
            chunk.path_version = self.current_path.path_version if planned and self.current_path else 0
            chunk.data = path_json[index * chunk_size : (index + 1) * chunk_size]
            chunk.request_id = response_request_id
            chunk.map_id = response_map_id
            chunk.result = pb.RESULT_SUCCESS if planned else pb.RESULT_FAILED
            chunk.message = str(message or "")
            chunk.planned = bool(planned)
            chunk.map_version = map_version
            chunk.path_point_count = len(response_points)
            chunk.path_length_m = (
                float(self.current_path.length_m)
                if planned and self.current_path
                else 0.0
            )
            chunk.total_work_area_m2 = float(total_work_area_m2)
            chunk.estimated_time_s = float(estimated_time_s)
            chunk.frame_id = str(response_frame_id or "")
            chunks.append(
                (
                    chunk.SerializeToString(),
                    pb.MSG_ID_PATH_POINT_PLAN_RESPONSE,
                    pb.COMP_SCHEDULER,
                )
            )
        rospy.loginfo(
            "PathPointPlanRequest completed: task_id=%s planned=%s path_version=%d points=%d segments=%d chunks=%d bytes=%d point_format=index_xy preview_generated=false",
            response_task_id or "<empty>",
            str(bool(planned)).lower(),
            int(self.current_path.path_version) if planned and self.current_path else 0,
            len(response_points),
            len(response_segments),
            len(chunks),
            len(path_json),
        )
        return chunks

    def _current_task_path_chunks(self, request):
        # Copy display inputs under the motion lock, then serialize outside it.
        # This endpoint does not enter a motion action or change task/map state.
        lock = getattr(getattr(self, "_motion", None), "lock", None)
        with lock if lock is not None else contextlib.nullcontext():
            snapshot = copy(self)
            snapshot.task_config = deepcopy(self.task_config)
            snapshot.current_path = copy(self.current_path) if self.current_path is not None else None
            if snapshot.current_path is not None:
                snapshot.current_path.points = list(self.current_path.points)
        task_id = str(snapshot.task_config.task_id or "")
        map_id = snapshot._current_map_id()
        requested_map = str(request.map_id or "")
        message = ""
        if request.task_id and request.task_id != task_id:
            message = "Requested task does not match current task"
        elif requested_map and not snapshot._is_live_map_id(requested_map) and requested_map != map_id:
            message = "Requested map does not match current task map"
        elif (snapshot.current_path is None or not snapshot.current_path.points
              or snapshot.current_path.task_id != task_id):
            message = "Current task has no stored path"
        return snapshot._serialize_path_point_plan_chunks(
            task_id=task_id, request_id=request.request_id, map_id=map_id,
            max_chunk_size=request.max_chunk_size, planned=not bool(message),
            result="failed" if message else "success", message=message or "Current task path snapshot")

    def build_path_point_plan_chunks(self, payload):
        pb = self.sl_link_server.pb
        request = pb.PathPointPlanRequest()
        request.ParseFromString(payload)
        if request.read_only:
            return self._current_task_path_chunks(request)
        if request.HasField("snapshot"):
            return task_snapshot.preview_chunks(self, request)

        plan_request = pb.PathPlanRequest()
        plan_request.request_id = str(request.request_id or "")
        plan_request.task_id = str(request.task_id or "")
        plan_request.force_replan = bool(request.force_replan)
        plan_request.return_path_chunks = True
        plan_request.max_chunk_size = int(request.max_chunk_size or 2048)
        plan_request.global_direction = str(request.global_direction or "")
        plan_request.map_id = str(request.map_id or "")
        plan_request.drawing_draft_id = str(getattr(request, "drawing_draft_id", ""))
        plan_request.drawing_draft_version = int(getattr(request, "drawing_draft_version", 0))
        if request.HasField("edit_binding"):
            plan_request.edit_binding.CopyFrom(request.edit_binding)
        if request.HasField("start_pose"):
            plan_request.start_pose.CopyFrom(request.start_pose)
        if request.HasField("end_pose"):
            plan_request.end_pose.CopyFrom(request.end_pose)

        responses = self.handle_path_plan_request(
            plan_request.SerializeToString(),
            include_preview=False,
        )
        if isinstance(responses, tuple):
            responses = [responses]
        chunks = [
            item
            for item in responses
            if int(item[1]) == int(pb.MSG_ID_PATH_POINT_PLAN_RESPONSE)
        ]
        if chunks:
            return chunks

        plan_response = pb.PathPlanResponse()
        for response_payload, response_msg_id, _ in responses:
            if int(response_msg_id) == int(pb.MSG_ID_PATH_PLAN_RESPONSE):
                plan_response.ParseFromString(response_payload)
                break
        failure_chunks = self._serialize_path_point_plan_chunks(
            task_id=str(request.task_id or ""),
            request_id=str(request.request_id or ""),
            map_id=str(request.map_id or ""),
            max_chunk_size=int(request.max_chunk_size or 2048),
            planned=False,
            result="failed",
            message=str(plan_response.message or "path point planning failed"),
        )
        # Preserve the validated drawing context even when the planner produced
        # no point chunks. Default version zero otherwise hides the real error.
        updated = []
        for data, msg_id, component in failure_chunks:
            chunk = pb.PathPointPlanResponse.FromString(data)
            chunk.drawing_layer_version = plan_response.drawing_layer_version
            chunk.drawing_draft_version = plan_response.drawing_draft_version
            updated.append((chunk.SerializeToString(), msg_id, component))
        return updated

    @staticmethod
    def _task_path_point_classification(point):
        raw_path_type = str((point or {}).get("path_type", "") or "").strip()
        point_type = str((point or {}).get("point_type", "") or "").strip().lower()
        if raw_path_type == "connection" or point_type in ("start", "start_pose", "current_pose"):
            return {
                "path_scope": "between_regions",
                "path_category": "connection",
                "region_id": "",
                "lap_index": 0,
            }

        region_id = raw_path_type
        lap_index = 0
        match = re.match(r"^(.*)__lap_([0-9]+)$", raw_path_type)
        if match is not None:
            region_id = str(match.group(1) or "").strip()
            lap_index = int(match.group(2))
        return {
            "path_scope": "within_region",
            "path_category": "coverage",
            "region_id": region_id,
            "lap_index": lap_index,
        }

    def _classify_task_path_points(self, points, compact_points=False):
        enriched = []
        segments = []
        for index, source_point in enumerate(points or []):
            source_point = source_point if isinstance(source_point, dict) else {}
            classification = self._task_path_point_classification(source_point)
            if compact_points:
                point = {
                    "index": int(index),
                    "x": round(float(source_point.get("x", 0.0) or 0.0), 6),
                    "y": round(float(source_point.get("y", 0.0) or 0.0), 6),
                }
            else:
                point = deepcopy(source_point)
                point.update(classification)
                point["index"] = int(index)
            enriched.append(point)

            segment_key = (
                classification["path_scope"],
                classification["region_id"],
                int(classification["lap_index"]),
            )
            previous_key = None
            if segments:
                previous = segments[-1]
                previous_key = (
                    previous["path_scope"],
                    previous["region_id"],
                    int(previous["lap_index"]),
                )
            if segment_key != previous_key:
                segments.append(
                    {
                        "segment_index": len(segments),
                        "path_scope": classification["path_scope"],
                        "path_category": classification["path_category"],
                        "region_id": classification["region_id"],
                        "lap_index": int(classification["lap_index"]),
                        "from_region_id": "",
                        "to_region_id": "",
                        "start_point_index": int(index),
                        "end_point_index": int(index),
                        "point_count": 1,
                    }
                )
            else:
                segments[-1]["end_point_index"] = int(index)
                segments[-1]["point_count"] = int(segments[-1]["point_count"]) + 1

        previous_region = ""
        for segment in segments:
            if segment["path_scope"] == "between_regions":
                segment["from_region_id"] = previous_region
            elif segment["region_id"]:
                previous_region = segment["region_id"]
        next_region = ""
        for segment in reversed(segments):
            if segment["path_scope"] == "between_regions":
                segment["to_region_id"] = next_region
            elif segment["region_id"]:
                next_region = segment["region_id"]
        return enriched, segments

    def build_camera_frame_chunks(self, payload):
        pb = self.sl_link_server.pb
        request = pb.CameraFrameRequest()
        request.ParseFromString(payload)
        chunk_size = max(256, min(4096, int(request.max_chunk_size or 1024)))
        left, right, _, _ = self.ros_data_bridge.get_latest_frames()
        frames = [("left", left), ("right", right)]
        outputs = []
        now_utc = int(time.time())
        for side, frame in frames:
            if frame is None:
                continue
            ok, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
            if not ok:
                continue
            data = encoded.tobytes()
            total = max(1, int(math.ceil(len(data) / float(chunk_size))))
            side_frame_id = 1 if side == "left" else 2
            for index in range(total):
                chunk = pb.CameraFrameChunk()
                chunk.frame_id = side_frame_id
                chunk.utc_time = now_utc
                chunk.width = int(frame.shape[1])
                chunk.height = int(frame.shape[0])
                chunk.codec = pb.CAMERA_CODEC_JPEG
                chunk.chunk_index = index
                chunk.total_chunks = total
                chunk.data = data[index * chunk_size : (index + 1) * chunk_size]
                outputs.append((chunk.SerializeToString(), pb.MSG_ID_CAMERA_FRAME_CHUNK, pb.COMP_MEDIA))
        return outputs

    @metrics.timed("map_build_ms")
    def build_map_chunks(self, payload):
        # 计时覆盖整个地图构建流程，包含读取、缩放、PNG 编码和分片序列化。
        pb = self.sl_link_server.pb
        request = pb.MapRequest()
        request.ParseFromString(payload)
        requested_map_id = str(getattr(request, "map_id", "") or "").strip()
        result = pb.MapRequestResult()
        result.request_id = int(request.request_id)
        result.map_id = requested_map_id or DEFAULT_LIVE_MAP_ID
        live_map = self._is_live_map_id(requested_map_id)
        raw_map_source = "live" if live_map else "saved"
        try:
            with metrics.timer("map_load_ms"):
                source = self._map_grid_source(requested_map_id)
        except Exception as exc:
            rospy.logwarn("MapRequest failed to load raw map: map_id=%s error=%s", requested_map_id, exc)
            result.status = (pb.MAP_REQUEST_STATUS_NOT_FOUND if isinstance(exc, FileNotFoundError)
                             else pb.MAP_REQUEST_STATUS_ERROR)
            result.message = "saved map was not found" if isinstance(exc, FileNotFoundError) else "map could not be loaded"
            return result.SerializeToString(), []
        if source is None:
            result.status = pb.MAP_REQUEST_STATUS_NOT_READY
            result.retry_after_ms = 500
            result.message = "live map is not ready"
            return result.SerializeToString(), []
        chunk_size = max(256, min(4096, int(request.max_chunk_size or 4096)))
        width, height = source.width, source.height
        resolution, origin_x, origin_y = source.resolution, source.origin_x, source.origin_y
        frame_id = source.frame_id
        builder = self._get_map_payload_builder()
        grid_encoding = self._map_request_encoding in ("grid", "occupancy", "occupancy_grid")
        encoding = pb.MAP_ENCODING_OCCUPANCY_GRID if grid_encoding else pb.MAP_ENCODING_PNG
        max_edge = max(64, int(self._preview_max_edge_cap))
        try:
            data, output_width, output_height, preview_scale_x, preview_scale_y = builder.encode(
                source, max_edge, "grid" if grid_encoding else "png",
                getattr(self, "_map_preview_grayscale", False))
        except IOError:
            if grid_encoding:
                raise
            rospy.logwarn("MapRequest PNG encode failed, fallback to OccupancyGrid bytes")
            encoding = pb.MAP_ENCODING_OCCUPANCY_GRID
            data, output_width, output_height, preview_scale_x, preview_scale_y = builder.encode(source, max_edge, "grid")
        rospy.loginfo(
            "MapRequest payload prepared: source=%s map_id=%s source_size=%dx%d output_size=%dx%d bytes=%d",
            raw_map_source, requested_map_id or self._live_map_id, width, height, output_width, output_height, len(data))
        total = max(1, int(math.ceil(len(data) / float(chunk_size))))
        snapshot_id = secrets.randbits(64) or 1
        result.status = pb.MAP_REQUEST_STATUS_READY
        result.snapshot_id = snapshot_id
        result.total_chunks = total
        result.payload_size = len(data)
        result.payload_crc32 = zlib.crc32(data) & 0xFFFFFFFF
        if raw_map_source == "live":
            map_version = self.map_service.get_map_version()
        else:
            saved_map_service = MapService()
            saved_map_service.load_local_state(self._map_state_dir(requested_map_id))
            map_version = saved_map_service.get_map_version()
        if map_version > 0:
            base_map_id = map_version
        else:
            # map_version is often 0 when only raw map is used.
            # Fallback to a stable non-zero id generated from stamp or map data.
            stamp_ms = source.stamp_ms
            if stamp_ms > 0:
                base_map_id = stamp_ms & 0xFFFFFFFF
            else:
                base_map_id = zlib.crc32(data) & 0xFFFFFFFF
        identity = "{}|{}|{}|{:.9f}|{:.9f}|{:.9f}".format(
            frame_id,
            int(width),
            int(height),
            float(resolution),
            float(origin_x),
            float(origin_y),
        )
        map_id = zlib.crc32("{}|{}".format(int(base_map_id), identity).encode("utf-8")) & 0xFFFFFFFF
        if map_id == 0:
            map_id = 1
        now_utc = int(time.time())

        outputs = []
        with metrics.timer("map_chunk_serialize_ms"):
            for index in range(total):
                chunk = pb.MapChunk()
                chunk.map_id = map_id
                chunk.utc_time = now_utc
                chunk.encoding = encoding
                chunk.width = int(width)
                chunk.height = int(height)
                chunk.resolution = float(resolution)
                chunk.origin.x = float(origin_x)
                chunk.origin.y = float(origin_y)
                chunk.origin.heading_deg = 0.0
                chunk.frame_id = frame_id
                chunk.preview_scale_x = float(preview_scale_x)
                chunk.preview_scale_y = float(preview_scale_y)
                chunk.map_version = max(0, int(map_version))
                chunk.request_id = int(request.request_id)
                chunk.snapshot_id = snapshot_id
                if (requested_map_id or self._live_map_id) == self._current_map_id():
                    self._apply_localization_covariance(chunk)
                self._apply_alignment_yaw_to_response(
                    chunk,
                    requested_map_id or self._live_map_id,
                )
                chunk.chunk_index = index
                chunk.total_chunks = total
                chunk.data = data[index * chunk_size : (index + 1) * chunk_size]
                outputs.append((chunk.SerializeToString(), pb.MSG_ID_MAP_CHUNK, pb.COMP_MEDIA))
        metrics.counter("map_chunks_built").inc(len(outputs))
        return result.SerializeToString(), outputs

    @exclusive("MapSync")
    def handle_map_sync_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.MapSyncRequest()
        request.ParseFromString(payload)
        response = pb.MapSyncResponse()
        op_download = int(getattr(pb, "MAP_SYNC_OP_DOWNLOAD_FROM_AURORA", 1))
        op_upload = int(getattr(pb, "MAP_SYNC_OP_UPLOAD_TO_AURORA", 2))
        req_op = int(request.operation)
        response.operation = req_op
        response.navigation_map_reloaded = False
        requested_map_id = str(getattr(request, "map_id", "")).strip()
        bundle_dir = ""
        saved_name = ""
        saved_map_id = ""

        try:
            if req_op == op_download:
                raise RuntimeError(
                    "download_from_aurora is unsupported by the Super-LIO backend; use MapSaveRequest"
                )
            elif req_op == op_upload:
                import_result = self._start_saved_map_localization(requested_map_id, reason="map_sync_upload")
                bundle_dir = import_result["bundle_dir"]
                saved_name = import_result["map_name"]
                saved_map_id = import_result["map_id"]
                response.message = (
                    "map_already_active_import_skipped"
                    if bool(import_result.get("import_skipped", False))
                    else "super_lio_localization_started"
                )
            else:
                raise RuntimeError("unsupported map sync operation")

            record = self._find_recorded_map_by_id(saved_map_id or requested_map_id)
            if isinstance(record, dict):
                response.map_yaml_path = str(record.get("yaml_path", "") or "")
                response.map_image_path = str(record.get("image_path", "") or "")
                if hasattr(response, "map_revision"):
                    response.map_revision = str(
                        import_result.get("map_revision", "")
                        or record.get("map_revision", "")
                        or ""
                    )
            if not import_result.get("import_skipped"):
                self._save_local_state()
            response.result = pb.RESULT_SUCCESS
            if hasattr(response, "map_id"):
                response.map_id = str(saved_map_id or requested_map_id or "")
            if hasattr(response, "map_name"):
                response.map_name = str(saved_name or "")
            if hasattr(response, "map_revision"):
                response.map_revision = str(import_result.get("map_revision", "") or "")
            self._fill_super_lio_lifecycle_fields(response, include_identity=False)
            if not response.message:
                response.message = "ok"
        except Exception as exc:
            response.result = pb.RESULT_FAILED
            response.message = str(exc)
            if hasattr(response, "map_id"):
                response.map_id = str(requested_map_id or "")

        self._fill_super_lio_lifecycle_fields(response, include_identity=False)

        return response.SerializeToString(), pb.MSG_ID_MAP_SYNC_RESPONSE, pb.COMP_SCHEDULER

    def _start_saved_map_localization(self, map_id, reason="map_localization_start"):
        return activate(self, str(map_id or "").strip(), reason)

    @exclusive("MapImportToRadar")
    def handle_map_import_to_radar_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.MapImportToRadarRequest()
        request.ParseFromString(payload)
        response = pb.MapImportToRadarResponse()
        requested_map_id = str(getattr(request, "map_id", "") or "").strip()
        response.map_id = requested_map_id
        response.imported = False
        try:
            import_result = self._start_saved_map_localization(requested_map_id, reason="map_import_to_radar")
            response.result = pb.RESULT_SUCCESS
            import_skipped = bool(import_result.get("import_skipped", False))
            response.message = (
                "map_already_active_import_skipped"
                if import_skipped
                else "super_lio_map_selected_and_localization_on"
            )
            response.map_id = str(import_result.get("map_id", requested_map_id))
            response.map_name = str(import_result.get("map_name", ""))
            response.map_revision = str(import_result.get("map_revision", ""))
            response.imported = not import_skipped
            self._fill_super_lio_lifecycle_fields(response, include_identity=False)
            if not import_skipped:
                self._save_local_state()
        except Exception as exc:
            response.result = pb.RESULT_FAILED
            response.message = str(exc)
        return response.SerializeToString(), pb.MSG_ID_MAP_IMPORT_TO_RADAR_RESPONSE, pb.COMP_SCHEDULER

    def _handle_map_save_without_drawing(self, payload):
        pb = self.sl_link_server.pb
        request = pb.MapSaveRequest()
        request.ParseFromString(payload)
        response = pb.MapSaveResponse()
        response.navigation_map_reloaded = False
        requested_name = (request.map_name or "").strip()
        requested_map_id = str(getattr(request, "map_id", "") or "").strip()

        try:
            is_live_request = self._is_live_map_id(requested_map_id)
            existing_record = (
                self._find_recorded_map_by_id(requested_map_id)
                if requested_map_id and not is_live_request
                else None
            )
            if requested_map_id and not is_live_request and isinstance(existing_record, dict):
                map_id_ok, current_map_id = self._validate_requested_map_id(
                    requested_map_id,
                    "MapSaveRequest",
                    keep_current_on_empty=False,
                )
                if not map_id_ok:
                    raise RuntimeError("map_id mismatch with current map")
                # An overlay save is not an asset import. Never silently adopt
                # replaced files, including old bundles without a manifest.
                bundle = str(existing_record.get("bundle_dir") or "")
                revision = get_or_compute_map_asset_revision(bundle)
                if existing_record.get("map_revision") and existing_record["map_revision"] != revision:
                    raise RuntimeError("底图资产已变化，不能通过保存图层替换正式底图")
                self._ensure_offline_map_service_for_current_map("map_save_existing")
                self._sync_task_regions_from_overlay()
                self._sync_task_map_binding(update_binding=True)
                total_work_area_m2, estimated_time_s = self._compute_saved_map_metrics()
                region_metrics = self._compute_saved_region_metrics(estimated_time_s)
                thumb_format, thumb_b64, thumb_width, thumb_height = self._build_saved_map_thumbnail()
                self._save_map_overlay_state_for_map(current_map_id, allow_empty_overwrite=True)
                saved_alignment_yaw = self._alignment_yaw_from_map_save_request(request, current_map_id)
                saved_app_rotation_deg = self._app_rotation_deg_from_map_save_request(
                    request,
                    current_map_id,
                )
                if requested_name:
                    existing_record["name"] = requested_name
                existing_record["saved_at"] = int(time.time())
                existing_record["total_work_area_m2"] = float(max(0.0, total_work_area_m2))
                existing_record["estimated_time_s"] = float(estimated_time_s if estimated_time_s is not None else -1.0)
                existing_record["region_metrics"] = list(region_metrics or [])
                existing_record["thumb_format"] = str(thumb_format or "").strip()
                existing_record["thumb_b64"] = str(thumb_b64 or "")
                existing_record["thumb_width"] = int(max(0, int(thumb_width or 0)))
                existing_record["thumb_height"] = int(max(0, int(thumb_height or 0)))
                if get_or_compute_map_asset_revision(bundle) != revision:
                    raise RuntimeError("保存期间底图已改变，请重新核对")
                existing_record["map_revision"] = revision
                if saved_alignment_yaw is not None:
                    self._write_alignment_yaw_to_record(
                        current_map_id,
                        saved_alignment_yaw,
                    )
                self._write_app_rotation_to_record(current_map_id, saved_app_rotation_deg)
                self._save_map_registry_state()
                self._save_local_state()
                response.map_yaml_path = str(existing_record.get("yaml_path", "") or "")
                response.map_image_path = str(existing_record.get("image_path", "") or "")
                response.result = pb.RESULT_SUCCESS
                response.message = "map_saved_offline"
                if hasattr(response, "map_id"):
                    response.map_id = requested_map_id
                if hasattr(response, "map_revision"):
                    response.map_revision = str(existing_record.get("map_revision", "") or "")
                if hasattr(response, "mapping_stopped"):
                    response.mapping_stopped = False
                if hasattr(response, "localization_started"):
                    response.localization_started = False
                self._fill_super_lio_lifecycle_fields(response, include_identity=False)
                if hasattr(response, "map_name"):
                    response.map_name = str(existing_record.get("name", "") or requested_name or "")
                if hasattr(response, "total_work_area_m2"):
                    response.total_work_area_m2 = float(max(0.0, total_work_area_m2))
                if hasattr(response, "estimated_time_s"):
                    response.estimated_time_s = float(estimated_time_s)
                if hasattr(response, "created_at"):
                    created_at = str(existing_record.get("created_at", "") or "").strip()
                    if not created_at:
                        created_at = _format_ts_s(existing_record.get("saved_at", 0))
                    response.created_at = str(created_at or "")
                rospy.loginfo(
                    "Saved existing map metadata only: map_id=%s map_name=%s bundle=%s regions=%d raw_grid_unchanged=true",
                    requested_map_id,
                    str(existing_record.get("name", "") or ""),
                    str(existing_record.get("bundle_dir", "") or "<empty>"),
                    len(self.task_config.work_regions or []),
                )
                self._queue_saved_map_upload(
                    requested_map_id,
                    str(existing_record.get("name", "") or requested_name or ""),
                )
                return response.SerializeToString(), pb.MSG_ID_MAP_SAVE_RESPONSE, pb.COMP_SCHEDULER

            target_map_id = self._saved_map_id_for_request(requested_map_id)
            if is_live_request:
                rospy.loginfo(
                    "MapSaveRequest resolved live source to new saved map id: requested_map_id=%s target_map_id=%s",
                    requested_map_id or "<empty>",
                    target_map_id,
                )
            target_map_name = requested_name or "地图"
            if not self._is_live_map_id(self._current_map_id()):
                self._set_active_map_id(
                    self._live_map_id,
                    reason="map_save_new_map_source_live",
                    migrate_bindings=False,
                    save_prev_overlay=True,
                )
            live_raw_map = self.ros_data_bridge.get_map()
            if live_raw_map is not None:
                self.map_service._grinder_map_source = "live"
                self.map_service._grinder_map_id = self._live_map_id
                self.map_service.set_raw_map(live_raw_map)
            else:
                rospy.logwarn("MapSaveRequest new map source has no live OccupancyGrid")
            self._sync_task_regions_from_overlay()
            self._sync_task_map_binding(update_binding=True)
            total_work_area_m2, estimated_time_s = self._compute_saved_map_metrics()
            region_metrics = self._compute_saved_region_metrics(estimated_time_s)
            thumb_format, thumb_b64, thumb_width, thumb_height = self._build_saved_map_thumbnail()
            self._prepare_for_map_mode_switch("map_save")
            self._ensure_super_lio_proxies()
            save_result = self._super_lio_save_map_proxy(
                map_id=target_map_id,
                map_name=target_map_name,
            )
            if not bool(save_result.success):
                raise RuntimeError(save_result.message or "Super-LIO map save failed")
            bundle_dir = os.path.abspath(str(save_result.bundle_dir or "").strip())
            _saved_name, saved_map_id = self._register_saved_map(
                bundle_dir,
                target_map_name,
                explicit_map_id=target_map_id,
                total_work_area_m2=total_work_area_m2,
                estimated_time_s=estimated_time_s,
                region_metrics=region_metrics,
                thumb_format=thumb_format,
                thumb_b64=thumb_b64,
                thumb_width=thumb_width,
                thumb_height=thumb_height,
            )
            if not saved_map_id:
                raise RuntimeError("Super-LIO assets saved but registry update failed")
            if saved_map_id:
                prev_map_id = self._current_map_id()
                saved_alignment_yaw = self._alignment_yaw_from_map_save_request(request, prev_map_id)
                saved_app_rotation_deg = self._app_rotation_deg_from_map_save_request(
                    request,
                    prev_map_id,
                )
                if bool(getattr(request, "has_rotation_deg", False)) and self._is_live_map_id(prev_map_id):
                    self._live_map_app_rotation_deg = float(saved_app_rotation_deg)
                    self._live_map_rotation_alignment_delta_deg = (
                        float(saved_app_rotation_deg)
                        - self._alignment_yaw_deg_for_sl_link_report(prev_map_id)
                    )
                # Carry current overlay regions into newly saved map state.
                self._save_map_overlay_state_for_map(prev_map_id)
                copied = self._copy_map_overlay_state(prev_map_id, saved_map_id, overwrite=True)
                if self._persist_state_enabled and not copied:
                    raise RuntimeError("Map assets saved but regions/process settings could not be copied")
                self._set_active_map_id(saved_map_id, reason="map_save", migrate_bindings=True)
                if saved_alignment_yaw is not None:
                    self._write_alignment_yaw_to_record(
                        saved_map_id,
                        saved_alignment_yaw,
                    )
                self._write_app_rotation_to_record(saved_map_id, saved_app_rotation_deg)
                # After saving from LIVE_MAP, clear LIVE_MAP overlay regions.
                # This ensures next time LIVE_MAP is entered, it starts with empty regions.
                if prev_map_id == self._live_map_id:
                    self._remove_map_overlay_state_for_map(prev_map_id)
                # Save raw OccupancyGrid after overlay-state copy because copy may
                # replace the map state directory when overwriting the same map_id.
                raw_map_snapshot = self.ros_data_bridge.get_map()
                if raw_map_snapshot is not None:
                    self._save_raw_grid_snapshot_for_map(saved_map_id, raw_map_snapshot, saved_alignment_yaw)
                else:
                    rospy.logwarn(
                        "Map saved without raw grid snapshot because current OccupancyGrid is unavailable: map_id=%s",
                        saved_map_id,
                    )
            record = self._find_recorded_map_by_id(saved_map_id)
            response.map_yaml_path = str(record.get("yaml_path", "") if isinstance(record, dict) else "")
            response.map_image_path = str(record.get("image_path", "") if isinstance(record, dict) else "")
            localization_switched = bool(save_result.localization_started)
            # Saving a map intentionally stops mapping and leaves localization
            # off.  Localization is started lazily by _start_execution when a
            # task is actually requested, so a successful save without an
            # active localization session is not an error.
            localization_err = ""
            if localization_switched:
                self._clear_navigation_costmaps()
            self._save_local_state()
            self._queue_saved_map_upload(
                saved_map_id or requested_map_id,
                _saved_name or requested_name,
            )
            response.result = pb.RESULT_SUCCESS
            mapping_stopped = bool(getattr(save_result, "mapping_stopped", True))
            response.message = "map_saved_mapping_stop_timeout" if not mapping_stopped else (
                "map_saved_and_localization_on"
                if localization_switched
                else "map_saved_localization_pending"
            )
            if localization_err:
                response.message = "{} ({})".format(response.message, localization_err)
            if hasattr(response, "map_id"):
                response.map_id = str(saved_map_id or requested_map_id or "")
            if hasattr(response, "map_revision"):
                response.map_revision = str(
                    getattr(save_result, "asset_revision", "")
                    or (record.get("map_revision", "") if isinstance(record, dict) else "")
                    or ""
                )
            if hasattr(response, "mapping_stopped"):
                response.mapping_stopped = mapping_stopped
            if hasattr(response, "localization_started"):
                response.localization_started = localization_switched
            if hasattr(response, "map_name"):
                response.map_name = str(_saved_name or requested_name or "")
            if hasattr(response, "total_work_area_m2"):
                response.total_work_area_m2 = float(max(0.0, total_work_area_m2))
            if hasattr(response, "estimated_time_s"):
                response.estimated_time_s = float(estimated_time_s)
            if hasattr(response, "created_at"):
                record = self._find_recorded_map_by_id(saved_map_id or requested_map_id or "")
                created_at = ""
                if isinstance(record, dict):
                    created_at = str(record.get("created_at", "") or "").strip()
                    if not created_at:
                        created_at = _format_ts_s(record.get("saved_at", 0))
                response.created_at = str(created_at or "")
            self._fill_super_lio_lifecycle_fields(response, include_identity=False)
        except Exception as exc:
            response.result = pb.RESULT_FAILED
            response.message = str(exc)
            self._fill_super_lio_lifecycle_fields(response, include_identity=False)

        return response.SerializeToString(), pb.MSG_ID_MAP_SAVE_RESPONSE, pb.COMP_SCHEDULER

    def handle_map_metrics_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.MapMetricsRequest()
        request.ParseFromString(payload)
        response = pb.MapMetricsResponse()
        requested_map_id = str(getattr(request, "map_id", "") or "").strip()
        response.map_id = requested_map_id
        try:
            if not requested_map_id:
                raise RuntimeError("map_id is empty")
            current_map_id = self._current_map_id()
            record = self._find_recorded_map_by_id(requested_map_id)
            if record is None:
                raise RuntimeError("map_id not found: {}".format(requested_map_id))
            map_name = str(record.get("name", "") or "").strip()
            rospy.loginfo(
                "MapMetricsRequest loaded map overlay: requested_map_id=%s active_map_id=%s",
                requested_map_id,
                current_map_id,
            )

            response.result = pb.RESULT_SUCCESS
            response.message = "ok"
            response.map_id = requested_map_id
            response.map_name = map_name
            for item in list(record.get("region_metrics", []) or []):
                if not isinstance(item, dict):
                    continue
                region_item = response.region_metrics.add()
                region_item.region_id = str(item.get("region_id", "") or "")
                region_item.region_name = str(item.get("region_name", "") or "")
                region_item.repeat = int(max(1, int(item.get("repeat", 1) or 1)))
                region_item.area_m2 = float(max(0.0, float(item.get("area_m2", 0.0) or 0.0)))
                region_item.estimated_time_h = float(item.get("estimated_time_h", -1.0) or -1.0)
        except Exception as exc:
            response.result = pb.RESULT_FAILED
            response.message = str(exc)
            response.map_name = ""

        return response.SerializeToString(), pb.MSG_ID_MAP_METRICS_RESPONSE, pb.COMP_SCHEDULER

    def handle_task_result_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.TaskResultRequest()
        request.ParseFromString(payload)
        response = pb.TaskResultResponse()
        self._apply_localization_covariance(response)
        requested_map_id = str(getattr(request, "map_id", "") or "").strip()
        requested_task_id = str(getattr(request, "task_id", "") or "").strip()
        self._apply_alignment_yaw_to_response(
            response,
            requested_map_id or self._current_map_id(),
        )

        def _fill_live_preview_fallback(map_id, message):
            target_map_id = str(map_id or "").strip() or self._current_map_id()
            current_map_id = str(self._current_map_id() or "").strip()
            is_live_request = target_map_id in ("", self._live_map_id, DEFAULT_LIVE_MAP_ID)
            if (not is_live_request) and target_map_id != current_map_id:
                rospy.logwarn(
                    "TaskResult fallback live preview skipped: requested_map_id=%s current_map_id=%s",
                    target_map_id,
                    current_map_id,
                )
                return False
            try:
                snapshot = self.map_service.create_preview(
                    self.ros_data_bridge.get_pose(),
                    int(self._saved_map_thumb_max_edge),
                    "jpg",
                    True,
                    **self._map_preview_alignment_kwargs()
                )
                image_data = bytes(snapshot.preview_data or b"")
                if not image_data:
                    rospy.logwarn("TaskResult fallback live preview failed: preview data is empty")
                    return False
                response.result = pb.RESULT_SUCCESS
                response.message = str(message or "fallback_to_live_map_preview")
                response.map_id = target_map_id or current_map_id or self._live_map_id
                self._apply_alignment_yaw_to_response(response, response.map_id)
                response.task_id = requested_task_id
                response.final_state = pb.TASK_STATE_UNKNOWN if hasattr(pb, "TASK_STATE_UNKNOWN") else pb.TASK_STATE_IDLE
                response.all_completed = False
                response.stop_reason = "no_task_result"
                response.path_version = 0
                response.finished_at = 0
                response.image_format = "jpg"
                response.image_width = int(getattr(snapshot, "width", 0) or 0)
                response.image_height = int(getattr(snapshot, "height", 0) or 0)
                response.image_data = image_data
                rospy.loginfo(
                    "TaskResult fallback live preview: map_id=%s bytes=%d size=%dx%d",
                    response.map_id,
                    len(response.image_data),
                    response.image_width,
                    response.image_height,
                )
                return True
            except Exception as exc:
                rospy.logwarn("TaskResult fallback live preview failed: %s", exc)
                return False

        def _fill_map_thumbnail_fallback(map_id, message):
            target_map_id = str(map_id or "").strip()
            if not target_map_id:
                return False
            record = self._find_recorded_map_by_id(target_map_id)
            if not isinstance(record, dict):
                rospy.logwarn("TaskResult fallback thumbnail failed: map_id not found: %s", target_map_id)
                return _fill_live_preview_fallback(target_map_id, "fallback_to_live_map_preview: map record not found")
            thumb_b64 = str(record.get("thumb_b64", "") or "")
            if not thumb_b64:
                rospy.logwarn("TaskResult fallback thumbnail failed: thumbnail is empty for map_id=%s", target_map_id)
                if _fill_live_preview_fallback(target_map_id, "fallback_to_live_map_preview: map thumbnail is empty"):
                    return True
                return False
            response.result = pb.RESULT_SUCCESS
            response.message = str(message or "fallback_to_map_thumbnail")
            response.map_id = target_map_id
            self._apply_alignment_yaw_to_response(response, target_map_id)
            response.task_id = requested_task_id
            response.final_state = pb.TASK_STATE_UNKNOWN if hasattr(pb, "TASK_STATE_UNKNOWN") else pb.TASK_STATE_IDLE
            response.all_completed = False
            response.stop_reason = "no_task_result"
            response.path_version = 0
            response.finished_at = 0
            response.image_format = str(record.get("thumb_format", "") or "jpg")
            response.image_width = int(record.get("thumb_width", 0) or 0)
            response.image_height = int(record.get("thumb_height", 0) or 0)
            try:
                response.image_data = base64.b64decode(thumb_b64.encode("ascii"), validate=False)
            except Exception:
                response.image_data = b""
            if not response.image_data:
                rospy.logwarn("TaskResult fallback thumbnail failed: decode produced empty image for map_id=%s", target_map_id)
                return _fill_live_preview_fallback(target_map_id, "fallback_to_live_map_preview: thumbnail decode failed")
            rospy.loginfo(
                "TaskResult fallback thumbnail: map_id=%s bytes=%d size=%dx%d",
                response.map_id,
                len(response.image_data),
                response.image_width,
                response.image_height,
            )
            return bool(response.image_data)

        try:
            record = None
            if requested_map_id and requested_task_id:
                key = "{}::{}".format(requested_map_id, requested_task_id)
                found = self._task_bindings.get(key)
                if isinstance(found, dict):
                    record = found
            elif requested_map_id:
                for _key, item in dict(self._task_bindings or {}).items():
                    if not isinstance(item, dict):
                        continue
                    if str(item.get("map_id", "")).strip() == requested_map_id:
                        record = item
                        break
            elif requested_task_id:
                latest_ts = -1
                for _key, item in dict(self._task_bindings or {}).items():
                    if not isinstance(item, dict):
                        continue
                    if str(item.get("task_id", "")).strip() != requested_task_id:
                        continue
                    task_result = item.get("task_result", {}) if isinstance(item.get("task_result", {}), dict) else {}
                    ts = int(task_result.get("finished_at", item.get("updated_at", 0)) or 0)
                    if ts >= latest_ts:
                        latest_ts = ts
                        record = item
            else:
                latest_ts = -1
                for _key, item in dict(self._task_bindings or {}).items():
                    if not isinstance(item, dict):
                        continue
                    task_result = item.get("task_result", {}) if isinstance(item.get("task_result", {}), dict) else {}
                    ts = int(task_result.get("finished_at", item.get("updated_at", 0)) or 0)
                    if ts >= latest_ts:
                        latest_ts = ts
                        record = item
            if not isinstance(record, dict):
                if _fill_map_thumbnail_fallback(requested_map_id, "fallback_to_map_thumbnail: task result not found"):
                    return response.SerializeToString(), pb.MSG_ID_TASK_RESULT_RESPONSE, pb.COMP_SCHEDULER
                if _fill_live_preview_fallback(requested_map_id, "fallback_to_live_map_preview: task result not found"):
                    return response.SerializeToString(), pb.MSG_ID_TASK_RESULT_RESPONSE, pb.COMP_SCHEDULER
                raise RuntimeError("task result not found")
            task_result = record.get("task_result", {}) if isinstance(record.get("task_result", {}), dict) else {}
            if not task_result:
                fallback_map_id = requested_map_id or str(record.get("map_id", "") or "").strip()
                if _fill_map_thumbnail_fallback(fallback_map_id, "fallback_to_map_thumbnail: task result is empty"):
                    return response.SerializeToString(), pb.MSG_ID_TASK_RESULT_RESPONSE, pb.COMP_SCHEDULER
                raise RuntimeError("task result is empty")

            response.result = pb.RESULT_SUCCESS
            response.message = "ok"
            response.map_id = str(task_result.get("map_id", record.get("map_id", "")) or "")
            self._apply_alignment_yaw_to_response(response, response.map_id)
            response.task_id = str(task_result.get("task_id", record.get("task_id", "")) or "")
            final_state_text = str(task_result.get("final_state", "") or "").strip().upper()
            state_map = {
                "IDLE": pb.TASK_STATE_IDLE,
                "READY": pb.TASK_STATE_READY,
                "PLANNING": pb.TASK_STATE_PLANNING,
                "RUNNING": pb.TASK_STATE_RUNNING,
                "PAUSED": pb.TASK_STATE_PAUSED,
                "COMPLETED": pb.TASK_STATE_COMPLETED,
                "STOPPED": pb.TASK_STATE_STOPPED,
                "ERROR": pb.TASK_STATE_ERROR,
            }
            response.final_state = state_map.get(final_state_text, pb.TASK_STATE_UNKNOWN if hasattr(pb, "TASK_STATE_UNKNOWN") else pb.TASK_STATE_IDLE)
            response.all_completed = bool(task_result.get("all_completed", False))
            response.stop_reason = str(task_result.get("stop_reason", "") or "")
            response.path_version = int(task_result.get("path_version", 0) or 0)
            response.finished_at = int(task_result.get("finished_at", 0) or 0)
            if hasattr(response, "execution_id"):
                response.execution_id = str(task_result.get("execution_id", "") or "")
            if hasattr(response, "started_at"):
                response.started_at = int(task_result.get("started_at", 0) or 0)
            if hasattr(response, "planned_area_m2"):
                response.planned_area_m2 = float(task_result.get("planned_area_m2", 0.0) or 0.0)
            if hasattr(response, "executed_area_m2"):
                response.executed_area_m2 = float(task_result.get("executed_area_m2", 0.0) or 0.0)
            if hasattr(response, "execution_progress"):
                response.execution_progress = float(task_result.get("execution_progress", 0.0) or 0.0)
            response.selected_work_region_ids.extend(list(task_result.get("selected_work_region_ids", []) or []))
            response.image_format = str(task_result.get("image_format", "") or "")
            response.image_width = int(task_result.get("image_width", 0) or 0)
            response.image_height = int(task_result.get("image_height", 0) or 0)
            image_b64 = str(task_result.get("image_b64", "") or "")
            if image_b64:
                try:
                    response.image_data = base64.b64decode(image_b64.encode("ascii"), validate=False)
                except Exception:
                    response.image_data = b""
            for item in list(task_result.get("region_results", []) or []):
                if not isinstance(item, dict):
                    continue
                row = response.region_results.add()
                row.region_id = str(item.get("region_id", "") or "")
                row.region_name = str(item.get("region_name", "") or "")
                row.target_repeat = int(max(1, int(item.get("target_repeat", 1) or 1)))
                row.executed_repeat = int(max(0, int(item.get("executed_repeat", 0) or 0)))
                row.completed = bool(item.get("completed", False))
                row.unfinished_reason = str(item.get("unfinished_reason", "") or "")
            if hasattr(response, "execution_records"):
                max_records = int(getattr(request, "max_execution_records", 0) or 100)
                max_records = max(1, min(500, max_records))
                history = []
                for item in list(self._task_execution_records or []):
                    if not isinstance(item, dict):
                        continue
                    if requested_map_id and str(item.get("map_id", "") or "").strip() != requested_map_id:
                        continue
                    if requested_task_id and str(item.get("task_id", "") or "").strip() != requested_task_id:
                        continue
                    history.append(item)
                history.sort(
                    key=lambda item: (
                        int(item.get("started_at", 0) or 0),
                        str(item.get("execution_id", "") or ""),
                    ),
                    reverse=True,
                )
                for item in history[:max_records]:
                    execution = response.execution_records.add()
                    execution.execution_id = str(item.get("execution_id", "") or "")
                    execution.map_id = str(item.get("map_id", "") or "")
                    execution.task_id = str(item.get("task_id", "") or "")
                    execution.final_state = state_map.get(
                        str(item.get("final_state", "") or "").strip().upper(),
                        pb.TASK_STATE_UNKNOWN if hasattr(pb, "TASK_STATE_UNKNOWN") else pb.TASK_STATE_IDLE,
                    )
                    execution.stop_reason = str(item.get("stop_reason", "") or "")
                    execution.started_at = int(item.get("started_at", 0) or 0)
                    execution.finished_at = int(item.get("finished_at", 0) or 0)
                    execution.planned_area_m2 = float(item.get("planned_area_m2", 0.0) or 0.0)
                    execution.executed_area_m2 = float(item.get("executed_area_m2", 0.0) or 0.0)
                    execution.progress = float(item.get("progress", 0.0) or 0.0)
                    execution.path_version = int(item.get("path_version", 0) or 0)
                    execution.all_completed = bool(item.get("all_completed", False))
        except Exception as exc:
            response.result = pb.RESULT_FAILED
            response.message = str(exc)
            response.map_id = requested_map_id
            response.task_id = requested_task_id

        max_payload_safe = 65000
        response_payload = response.SerializeToString()
        removed_execution_records = 0
        if hasattr(response, "execution_records"):
            while len(response_payload) > max_payload_safe and response.execution_records:
                del response.execution_records[-1]
                removed_execution_records += 1
                response_payload = response.SerializeToString()
        if removed_execution_records > 0:
            suffix = "execution_records_truncated_oversize"
            response.message = "{};{}".format(response.message, suffix) if response.message else suffix
            response_payload = response.SerializeToString()
            rospy.logwarn(
                "TaskResultResponse execution history truncated for SL-Link frame: removed=%d returned=%d payload_bytes=%d",
                removed_execution_records,
                len(response.execution_records),
                len(response_payload),
            )
        if len(response_payload) > max_payload_safe and response.image_data:
            response.image_data = b""
            response.image_format = ""
            response.image_width = 0
            response.image_height = 0
            suffix = "result_image_omitted_oversize"
            response.message = "{};{}".format(response.message, suffix) if response.message else suffix
            response_payload = response.SerializeToString()
            rospy.logwarn(
                "TaskResultResponse image omitted for SL-Link frame safety: payload_bytes=%d",
                len(response_payload),
            )
        if len(response_payload) > max_payload_safe:
            rospy.logerr(
                "TaskResultResponse still exceeds SL-Link safe payload: payload_bytes=%d limit=%d",
                len(response_payload),
                max_payload_safe,
            )
        return response_payload, pb.MSG_ID_TASK_RESULT_RESPONSE, pb.COMP_SCHEDULER

    def build_task_execution_history_chunks(self, payload):
        pb = self.sl_link_server.pb
        request = pb.TaskExecutionHistoryRequest()
        request.ParseFromString(payload)
        requested_map_id = str(request.map_id or "").strip()
        requested_task_id = str(request.task_id or "").strip()
        start_time = int(request.start_time or 0)
        end_time = int(request.end_time or 0)
        chunk_size = max(256, min(4096, int(request.max_chunk_size or 2048)))

        valid_range = not (start_time > 0 and end_time > 0 and start_time > end_time)
        records = []
        if valid_range:
            for source in list(self._task_execution_records or []):
                if not isinstance(source, dict):
                    continue
                map_id = str(source.get("map_id", "") or "").strip()
                task_id = str(source.get("task_id", "") or "").strip()
                started_at = int(source.get("started_at", 0) or 0)
                if requested_map_id and map_id != requested_map_id:
                    continue
                if requested_task_id and task_id != requested_task_id:
                    continue
                if start_time > 0 and started_at < start_time:
                    continue
                if end_time > 0 and started_at > end_time:
                    continue
                records.append(
                    {
                        "execution_id": str(source.get("execution_id", "") or ""),
                        "map_id": map_id,
                        "task_id": task_id,
                        "final_state": str(source.get("final_state", "") or ""),
                        "stop_reason": str(source.get("stop_reason", "") or ""),
                        "started_at": started_at,
                        "finished_at": int(source.get("finished_at", 0) or 0),
                        "planned_area_m2": float(source.get("planned_area_m2", 0.0) or 0.0),
                        "executed_area_m2": float(source.get("executed_area_m2", 0.0) or 0.0),
                        "coverage_partial": bool(source.get("coverage_partial", False)),
                        "progress": float(source.get("progress", 0.0) or 0.0),
                        "path_version": int(source.get("path_version", 0) or 0),
                        "all_completed": bool(source.get("all_completed", False)),
                        "image_format": str(source.get("image_format", "") or ""),
                        "image_width": int(source.get("image_width", 0) or 0),
                        "image_height": int(source.get("image_height", 0) or 0),
                        "image_base64": self._task_execution_preview_base64(source),
                        "trajectory_point_count": int(
                            source.get("trajectory_point_count", 0) or 0
                        ),
                    }
                )
        records.sort(
            key=lambda item: (int(item["started_at"]), str(item["execution_id"])),
            reverse=True,
        )
        result_text = "success" if valid_range else "failed"
        message = (
            "task_execution_history_ready"
            if valid_range
            else "start_time must be less than or equal to end_time"
        )
        history_json = json.dumps(
            {
                "result": result_text,
                "message": message,
                "map_id": requested_map_id,
                "task_id": requested_task_id,
                "start_time": start_time,
                "end_time": end_time,
                "total_record_count": len(records),
                "work_time_statistics": self._work_time_statistics.snapshot(),
                "records": records,
            },
            ensure_ascii=False,
            separators=(",", ":"),
        ).encode("utf-8")
        total_chunks = max(1, int(math.ceil(len(history_json) / float(chunk_size))))
        outputs = []
        for index in range(total_chunks):
            chunk = pb.TaskExecutionHistoryChunk()
            chunk.result = pb.RESULT_SUCCESS if valid_range else pb.RESULT_INVALID_PARAM
            chunk.message = message
            chunk.chunk_index = int(index)
            chunk.total_chunks = int(total_chunks)
            chunk.total_record_count = int(len(records))
            chunk.data = history_json[index * chunk_size : (index + 1) * chunk_size]
            chunk.start_time = int(start_time)
            chunk.end_time = int(end_time)
            outputs.append(
                (
                    chunk.SerializeToString(),
                    pb.MSG_ID_TASK_EXECUTION_HISTORY_CHUNK,
                    pb.COMP_SCHEDULER,
                )
            )
        rospy.loginfo(
            "Task execution history query: map_id=%s task_id=%s start_time=%d end_time=%d records=%d chunks=%d bytes=%d",
            requested_map_id or "<all>",
            requested_task_id or "<all>",
            start_time,
            end_time,
            len(records),
            total_chunks,
            len(history_json),
        )
        return outputs

    def handle_task_execution_delete_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.TaskExecutionDeleteRequest()
        request.ParseFromString(payload)
        response = pb.TaskExecutionDeleteResponse()
        execution_id = str(request.execution_id or "").strip()
        response.execution_id = execution_id

        if not execution_id:
            response.result = pb.RESULT_INVALID_PARAM
            response.message = "execution_id is required"
            return (
                response.SerializeToString(),
                pb.MSG_ID_TASK_EXECUTION_DELETE_RESPONSE,
                pb.COMP_SCHEDULER,
            )

        statistics = getattr(self, "_work_time_statistics", None)
        if statistics is not None and not statistics.snapshot()["available"]:
            response.result = pb.RESULT_FAILED
            response.message = "work time counters unavailable; history deletion blocked"
            return (
                response.SerializeToString(),
                pb.MSG_ID_TASK_EXECUTION_DELETE_RESPONSE,
                pb.COMP_SCHEDULER,
            )

        if execution_id == str(self._active_task_execution_id or "").strip():
            response.result = pb.RESULT_BUSY
            response.message = "task execution is active"
            return (
                response.SerializeToString(),
                pb.MSG_ID_TASK_EXECUTION_DELETE_RESPONSE,
                pb.COMP_SCHEDULER,
            )

        matched_record = None
        remaining_records = []
        original_records = list(self._task_execution_records or [])
        for record in original_records:
            if (
                matched_record is None
                and isinstance(record, dict)
                and str(record.get("execution_id", "") or "").strip() == execution_id
            ):
                matched_record = record
                continue
            remaining_records.append(record)

        if matched_record is None:
            response.result = pb.RESULT_FAILED
            response.message = "execution_id not found"
            return (
                response.SerializeToString(),
                pb.MSG_ID_TASK_EXECUTION_DELETE_RESPONSE,
                pb.COMP_SCHEDULER,
            )

        response.task_id = str(matched_record.get("task_id", "") or "")
        response.map_id = str(matched_record.get("map_id", "") or "")
        safe_execution_id = re.sub(r"[^A-Za-z0-9_.-]+", "_", execution_id)
        execution_root = os.path.abspath(
            os.path.join(self._persist_state_dir, "task_executions")
        )
        execution_dir = os.path.abspath(
            os.path.join(execution_root, safe_execution_id)
        )

        try:
            if os.path.dirname(execution_dir) != execution_root:
                raise ValueError("invalid execution_id")
            if os.path.isdir(execution_dir):
                shutil.rmtree(execution_dir)
                response.execution_files_deleted = True
            self._task_execution_records = remaining_records
            self._save_task_registry_state()
            response.result = pb.RESULT_SUCCESS
            response.message = "task_execution_deleted"
            response.deleted = True
            rospy.loginfo(
                "Task execution deleted: execution_id=%s task_id=%s map_id=%s files_deleted=%s",
                execution_id,
                response.task_id or "<empty>",
                response.map_id or "<empty>",
                str(bool(response.execution_files_deleted)).lower(),
            )
        except Exception as exc:
            self._task_execution_records = original_records
            response.result = pb.RESULT_FAILED
            response.message = "task execution delete failed: {}".format(exc)
            rospy.logwarn(
                "Task execution delete failed: execution_id=%s error=%s",
                execution_id,
                exc,
            )
        return (
            response.SerializeToString(),
            pb.MSG_ID_TASK_EXECUTION_DELETE_RESPONSE,
            pb.COMP_SCHEDULER,
        )

    def build_task_trajectory_chunks(self, payload):
        pb = self.sl_link_server.pb
        request = pb.TaskTrajectoryRequest()
        request.ParseFromString(payload)
        requested_execution_id = str(request.execution_id or "").strip()
        requested_task_id = str(request.task_id or "").strip()
        start_time = int(request.start_time or 0)
        end_time = int(request.end_time or 0)
        start_index = max(0, int(request.start_index or 0))
        max_points = int(request.max_points or self._task_trajectory_default_max_points)
        max_points = max(1, min(self._task_trajectory_max_points, max_points))
        sample_step = max(1, int(request.sample_step or 1))
        chunk_size = max(256, min(4096, int(request.max_chunk_size or 2048)))

        valid_range = not (start_time > 0 and end_time > 0 and start_time > end_time)
        candidates = [
            item
            for item in list(self._task_execution_records or [])
            if isinstance(item, dict)
        ]
        candidates.sort(
            key=lambda item: (
                int(item.get("started_at", 0) or 0),
                str(item.get("execution_id", "") or ""),
            ),
            reverse=True,
        )
        execution_record = None
        if valid_range:
            for item in candidates:
                execution_id = str(item.get("execution_id", "") or "").strip()
                task_id = str(item.get("task_id", "") or "").strip()
                if requested_execution_id and execution_id != requested_execution_id:
                    continue
                if requested_task_id and task_id != requested_task_id:
                    continue
                execution_record = item
                break

        result_code = pb.RESULT_SUCCESS
        message = "task_trajectory_ready"
        if not valid_range:
            result_code = pb.RESULT_INVALID_PARAM
            message = "start_time must be less than or equal to end_time"
        elif execution_record is None:
            result_code = pb.RESULT_FAILED
            message = "task execution record not found"

        points = []
        total_point_count = 0
        selected_execution_id = ""
        selected_task_id = ""
        selected_map_id = ""
        selected_started_at_ms = 0
        if execution_record is not None:
            selected_execution_id = str(execution_record.get("execution_id", "") or "")
            selected_task_id = str(execution_record.get("task_id", "") or "")
            selected_map_id = str(execution_record.get("map_id", "") or "")
            selected_started_at_ms = int(execution_record.get("started_at_ms", 0) or 0)
            if selected_started_at_ms <= 0:
                selected_started_at_ms = int(execution_record.get("started_at", 0) or 0) * 1000
            relative_path = str(execution_record.get("trajectory_path", "") or "").strip()
            trajectory_path = relative_path
            if trajectory_path and not os.path.isabs(trajectory_path):
                trajectory_path = os.path.join(self._persist_state_dir, trajectory_path)
            if not trajectory_path or not os.path.exists(trajectory_path):
                message = "task_trajectory_not_recorded"
            else:
                try:
                    matched_index = 0
                    with self._task_trajectory_lock:
                        with open(trajectory_path, "rb") as handle:
                            while True:
                                header = handle.read(2)
                                if not header:
                                    break
                                if len(header) != 2:
                                    raise RuntimeError("truncated trajectory length prefix")
                                point_size = struct.unpack("<H", header)[0]
                                point_payload = handle.read(point_size)
                                if len(point_payload) != point_size:
                                    raise RuntimeError("truncated trajectory point payload")
                                point = pb.TaskTrajectoryPoint()
                                point.ParseFromString(point_payload)
                                timestamp_ms = selected_started_at_ms + int(point.offset_ms)
                                timestamp_sec = timestamp_ms // 1000
                                if start_time > 0 and timestamp_sec < start_time:
                                    continue
                                if end_time > 0 and timestamp_sec > end_time:
                                    continue
                                current_match = matched_index
                                matched_index += 1
                                if current_match % sample_step != 0:
                                    continue
                                sampled_index = total_point_count
                                total_point_count += 1
                                if sampled_index < start_index or len(points) >= max_points:
                                    continue
                                points.append(point)
                except Exception as exc:
                    result_code = pb.RESULT_FAILED
                    message = "task trajectory read failed: {}".format(exc)
                    points = []
                    total_point_count = 0

        next_index = min(total_point_count, start_index + len(points))
        has_more = next_index < total_point_count

        map_details = {
            "available": False,
            "message": "task map unavailable",
            "version": 0,
            "source_width": 0,
            "source_height": 0,
            "resolution": 0.0,
            "origin_x": 0.0,
            "origin_y": 0.0,
            "frame_id": "",
            "image_format": "",
            "image_width": 0,
            "image_height": 0,
            "preview_scale_x": 0.0,
            "preview_scale_y": 0.0,
            "alignment_yaw_deg": 0.0,
            "app_rotation_deg": 0.0,
            "rotation_alignment_delta_deg": 0.0,
            "image_data": b"",
        }
        if execution_record is not None and not (start_index and request.execution_id and
                                                  getattr(request,"omit_archived_map",False)):
            map_details.update(self._load_task_execution_raw_map_snapshot(execution_record))

        point_groups = []
        point_budget = max(128, chunk_size - 256)
        current_group = []
        current_size = 0
        for point in points:
            estimated_size = int(point.ByteSize()) + 5
            if current_group and current_size + estimated_size > point_budget:
                point_groups.append(current_group)
                current_group = []
                current_size = 0
            current_group.append(point)
            current_size += estimated_size
        if current_group or not point_groups:
            point_groups.append(current_group)
        map_image_data = bytes(map_details["image_data"] or b"")
        map_image_budget = max(128, chunk_size - 512)
        map_image_groups = [
            map_image_data[offset : offset + map_image_budget]
            for offset in range(0, len(map_image_data), map_image_budget)
        ]
        total_chunks = len(point_groups) + len(map_image_groups)
        outputs = []
        total_payload_bytes = 0
        for index in range(total_chunks):
            point_group = point_groups[index] if index < len(point_groups) else []
            image_group_index = index - len(point_groups)
            image_group = (
                map_image_groups[image_group_index]
                if 0 <= image_group_index < len(map_image_groups)
                else b""
            )
            chunk = pb.TaskTrajectoryChunk()
            chunk.result = result_code
            chunk.message = message
            chunk.execution_id = selected_execution_id or requested_execution_id
            chunk.chunk_index = index
            chunk.total_chunks = total_chunks
            chunk.total_point_count = total_point_count
            chunk.returned_point_count = len(points)
            chunk.start_index = start_index
            chunk.next_index = next_index
            chunk.has_more = has_more
            chunk.started_at_ms = selected_started_at_ms
            chunk.task_id = selected_task_id or requested_task_id
            chunk.map_id = selected_map_id
            chunk.start_time = start_time
            chunk.end_time = end_time
            chunk.sample_step = sample_step
            chunk.map_available = bool(map_details["available"])
            chunk.map_message = str(map_details["message"] or "")
            chunk.map_version = max(0, int(map_details["version"]))
            chunk.map_source_width = max(0, int(map_details["source_width"]))
            chunk.map_source_height = max(0, int(map_details["source_height"]))
            chunk.map_resolution = float(map_details["resolution"])
            chunk.map_origin.x = float(map_details["origin_x"])
            chunk.map_origin.y = float(map_details["origin_y"])
            chunk.map_origin.heading_deg = 0.0
            chunk.map_frame_id = str(map_details["frame_id"] or "")
            chunk.map_image_format = str(map_details["image_format"] or "")
            chunk.map_image_width = max(0, int(map_details["image_width"]))
            chunk.map_image_height = max(0, int(map_details["image_height"]))
            chunk.map_preview_scale_x = float(map_details["preview_scale_x"])
            chunk.map_preview_scale_y = float(map_details["preview_scale_y"])
            chunk.map_image_data = image_group
            chunk.map_image_chunk_index = max(0, image_group_index)
            chunk.map_image_total_chunks = len(map_image_groups)
            chunk.alignment_yaw_deg = float(map_details["alignment_yaw_deg"])
            chunk.app_rotation_deg = float(map_details["app_rotation_deg"])
            chunk.rotation_alignment_delta_deg = float(
                map_details["rotation_alignment_delta_deg"]
            )
            for point in point_group:
                chunk.points.add().CopyFrom(point)
            serialized_chunk = chunk.SerializeToString()
            total_payload_bytes += len(serialized_chunk)
            outputs.append(
                (
                    serialized_chunk,
                    pb.MSG_ID_TASK_TRAJECTORY_CHUNK,
                    pb.COMP_SCHEDULER,
                )
            )
        rospy.loginfo(
            "Task trajectory query: execution_id=%s task_id=%s start_time=%d end_time=%d total_points=%d returned_points=%d start_index=%d next_index=%d sample_step=%d chunks=%d bytes=%d map_available=%s map_id=%s map_image_bytes=%d map_image_chunks=%d",
            selected_execution_id or requested_execution_id or "<latest>",
            selected_task_id or requested_task_id or "<any>",
            start_time,
            end_time,
            total_point_count,
            len(points),
            start_index,
            next_index,
            sample_step,
            total_chunks,
            total_payload_bytes,
            str(bool(map_details["available"])),
            selected_map_id or "<empty>",
            len(map_image_data),
            len(map_image_groups),
        )
        return outputs

    @exclusive("MapMode")
    def handle_map_mode_request(self, payload):
        return self._handle_map_mode_request_locked(payload)

    def _handle_map_mode_request_locked(self, payload):
        pb = self.sl_link_server.pb
        request = pb.MapModeRequest()
        request.ParseFromString(payload)
        response = pb.MapModeResponse()
        response.mode = request.mode
        response.enabled = bool(request.enabled)
        response.map_kind = int(request.map_kind)

        try:
            if request.mode == pb.MAP_MODE_MAPPING:
                if bool(request.enabled):
                    active_draft = self._edit_drafts().data.get("active", "")
                    if active_draft:
                        raise RuntimeError("存在未完成地图草稿，请继续编辑或明确重新扫描")
                    self._prepare_for_map_mode_switch("super_lio_mapping_start")
                    self._ensure_super_lio_proxies()
                    result = self._super_lio_start_mapping_proxy()
                    if not result.success:
                        raise RuntimeError(result.message or "failed to start Super-LIO mapping")
                    self._set_active_map_id(
                        self._live_map_id,
                        reason="map_mode_mapping_on",
                        migrate_bindings=False,
                        save_prev_overlay=False,
                    )
                    response.result = pb.RESULT_SUCCESS
                    self.ros_data_bridge.reset_map()
                    self.map_service.reset_overlay_regions()
                    self._save_local_state(allow_empty_saved_map_overlay=True)
                    response.message = "super_lio_mapping_started"
                else:
                    self._prepare_for_map_mode_switch("super_lio_mapping_stop")
                    self._ensure_super_lio_proxies()
                    result = self._super_lio_stop_proxy()
                    if not result.success:
                        raise RuntimeError(result.message or "failed to stop Super-LIO mapping")
                    response.result = pb.RESULT_SUCCESS
                    response.message = "super_lio_mapping_stopped"
            elif request.mode == pb.MAP_MODE_LOCALIZATION:
                if bool(request.enabled):
                    target = getattr(request, "target_map_id", "").strip()
                    expected = getattr(request, "expected_map_revision", "").strip()
                    operation = getattr(request, "activation_id", "").strip()
                    session = getattr(request, "expected_map_session", 0)
                    if target and not getattr(self, "_map_activation_enabled", True):
                        raise ValueError("显式地图激活已关闭")
                    if any((target, expected, operation, session)) and not (
                            target and expected and operation and len(operation) <= 128 and session):
                        raise ValueError("地图激活参数不完整")
                    result = activate(self, target or self._current_map_id(), "super_lio_localization_start",
                                      expected, operation, session)
                    response.message = "map_already_active" if result["import_skipped"] else "map_activated"
                else:
                    self._prepare_for_map_mode_switch("super_lio_localization_stop")
                    self._ensure_super_lio_proxies()
                    result = self._super_lio_stop_proxy()
                    if not result.success:
                        raise RuntimeError(result.message or "failed to stop Super-LIO localization")
                    response.message = "super_lio_localization_stopped"
                response.result = pb.RESULT_SUCCESS
            else:
                response.result = pb.RESULT_INVALID_PARAM
                response.message = "unsupported map mode"
        except Exception as exc:
            response.result = pb.RESULT_FAILED
            response.message = str(exc)

        self._fill_super_lio_lifecycle_fields(response)
        return response.SerializeToString(), pb.MSG_ID_MAP_MODE_RESPONSE, pb.COMP_SCHEDULER

    @exclusive("MapAlignment")
    def handle_map_alignment_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.MapAlignmentRequest()
        request.ParseFromString(payload)
        response = pb.MapAlignmentResponse()
        requested_map_id = str(getattr(request, "map_id", "") or "").strip()
        target_map_id = requested_map_id or self._current_map_id()
        try:
            self._check_edit_binding(request)
            rotation_deg = float(getattr(request, "rotation_deg", 0.0))
            if not math.isfinite(rotation_deg):
                raise RuntimeError("invalid rotation_deg")
            # APP rotation is persisted independently and must not modify the
            # startup alignment yaw captured from the radar pose.
            saved_map_id, saved_deg, saved_rad = self._set_app_rotation_for_map_id(
                target_map_id,
                rotation_deg,
            )
            from grinder_scheduler.map_publications import publish_saved
            publish_saved(self, saved_map_id)
            response.result = pb.RESULT_SUCCESS
            response.message = "ok"
            response.map_id = str(saved_map_id)
            response.rotation_deg = float(saved_deg)
            response.rotation_rad = float(saved_rad)
            response.alignment_yaw_deg = float(
                self._alignment_yaw_deg_for_sl_link_report(saved_map_id)
            )
            response.rotation_alignment_delta_deg = float(
                self._rotation_alignment_delta_deg_for_map_id(saved_map_id)
            )
        except Exception as exc:
            response.result = pb.RESULT_FAILED
            response.message = str(exc)
            response.map_id = str(target_map_id or "")
            response.rotation_deg = float(getattr(request, "rotation_deg", 0.0) or 0.0)
            response.rotation_rad = math.radians(float(response.rotation_deg))
            response.alignment_yaw_deg = float(
                self._alignment_yaw_deg_for_sl_link_report(target_map_id)
            )
            response.rotation_alignment_delta_deg = float(
                self._rotation_alignment_delta_deg_for_map_id(target_map_id)
            )

        return response.SerializeToString(), pb.MSG_ID_MAP_ALIGNMENT_RESPONSE, pb.COMP_SCHEDULER

    def handle_map_catalog_request(self, payload, paged=False):
        pb = self.sl_link_server.pb
        request = pb.MapCatalogRequest()
        request.ParseFromString(payload)
        response = pb.MapCatalogResponse()
        target_dir = os.path.abspath(self._super_lio_map_root)
        try:
            if getattr(request,"retry_publication_id",""):
                if request.map_contract_version != 1 or not self._map_publications.enabled:
                    raise ValueError("版本同步未开启")
                store = self._map_publications
                if (request.expected_device or request.expected_project or request.expected_head) and (
                        request.expected_device != store.device or request.expected_project != store.project
                        or request.expected_head != request.retry_publication_id):
                    raise ValueError("设备、项目或发布版本已变化，请刷新后重试")
                store.retry(request.retry_map_id,request.retry_publication_id)
            # Query should return recorded map metadata, not raw folder filenames.
            entries = self._iter_recorded_maps(target_dir=target_dir)
            response.total_count = int(len(entries))
            bounded_count, thumbs_attached, thumbs_dropped = fill_map_catalog_response(
                response=response,
                entries=entries,
                find_record_by_id=self._find_recorded_map_by_id,
                include_thumbnails=self._map_catalog_include_thumbnails,
                max_items=len(entries) if paged else self._map_catalog_max_items,
                max_thumb_b64_total=self._map_catalog_max_thumbnail_b64_total,
            )
            response.result = pb.RESULT_SUCCESS
            response.message = "ok"
            self._drawing_catalog_status(response)
            if getattr(request, "map_contract_version", 0) == 1:
                self._map_publications.describe(response, self._find_recorded_map_by_id, self)
            if paged:
                return response.SerializeToString(), pb.MSG_ID_MAP_CATALOG_RESPONSE, pb.COMP_SCHEDULER
            max_payload_safe = 65000
            response_payload = response.SerializeToString()
            if len(response_payload) > max_payload_safe:
                for item in reversed(response.items):
                    if not str(item.thumbnail_image_b64 or ""):
                        continue
                    item.thumbnail_image_b64 = ""
                    thumbs_attached = max(0, int(thumbs_attached) - 1)
                    thumbs_dropped = int(thumbs_dropped) + 1
                    response_payload = response.SerializeToString()
                    if len(response_payload) <= max_payload_safe:
                        break
            if len(response_payload) > max_payload_safe:
                if getattr(response, "map_contract_version", 0):
                    self._map_publications.strip(response)
                    response_payload = response.SerializeToString()
            if len(response_payload) > max_payload_safe:
                raise RuntimeError(
                    "map catalog metadata exceeds SL-Link payload limit: {} > {}".format(
                        len(response_payload),
                        max_payload_safe,
                    )
                )
            if bounded_count < len(entries):
                rospy.logwarn(
                    "MapCatalog trimmed: total=%d returned=%d (max_items=%d)",
                    len(entries),
                    bounded_count,
                    self._map_catalog_max_items,
                )
            if thumbs_dropped > 0:
                rospy.loginfo(
                    "MapCatalog thumbnail budget applied: attached=%d dropped=%d include=%s budget_b64=%d",
                    thumbs_attached,
                    thumbs_dropped,
                    str(self._map_catalog_include_thumbnails).lower(),
                    self._map_catalog_max_thumbnail_b64_total,
                )
            else:
                rospy.loginfo(
                    "MapCatalog thumbnails attached: count=%d include=%s budget_b64=%d",
                    thumbs_attached,
                    str(self._map_catalog_include_thumbnails).lower(),
                    self._map_catalog_max_thumbnail_b64_total,
                )
            rospy.loginfo(
                "MapCatalog response prepared: total=%d returned=%d thumbnails=%d dropped=%d payload_bytes=%d limit=%d",
                len(entries),
                bounded_count,
                thumbs_attached,
                thumbs_dropped,
                len(response_payload),
                max_payload_safe,
            )
        except Exception as exc:
            response.result = pb.RESULT_FAILED
            response.message = str(exc)
            response.ClearField("items")
            response.total_count = 0
        return response.SerializeToString(), pb.MSG_ID_MAP_CATALOG_RESPONSE, pb.COMP_SCHEDULER

    @exclusive("MapDelete")
    def handle_map_delete_request(self, payload):
        return self._handle_map_delete_request_locked(payload)

    def _handle_map_delete_request_locked(self, payload):
        pb = self.sl_link_server.pb
        request = pb.MapDeleteRequest()
        request.ParseFromString(payload)
        response = pb.MapDeleteResponse()
        requested_map_id = str(getattr(request, "map_id", "")).strip()
        requested = requested_map_id
        if hasattr(response, "map_id"):
            response.map_id = requested_map_id
        response.deleted = False
        if hasattr(response, "local_deleted"):
            response.local_deleted = False
        if hasattr(response, "remote_deleted"):
            response.remote_deleted = False
        if hasattr(response, "remote_delete_pending"):
            response.remote_delete_pending = False
        try:
            if not requested:
                raise RuntimeError("map_id is empty")
            record = self._find_recorded_map_by_id(requested_map_id)
            if record is None:
                # The APP can retry while a previous delete response is
                # delayed. Make repeated DELETE requests safe after the
                # first request has already removed the bundle and registry.
                candidate_path = os.path.abspath(
                    os.path.join(self._super_lio_map_root, requested_map_id)
                )
                try:
                    candidate_is_safe = (
                        os.path.basename(requested_map_id) == requested_map_id
                        and candidate_path != self._super_lio_map_root
                        and os.path.commonpath(
                            [candidate_path, self._super_lio_map_root]
                        ) == self._super_lio_map_root
                    )
                except Exception:
                    candidate_is_safe = False
                if candidate_is_safe and not os.path.exists(candidate_path):
                    response.map_id = requested_map_id
                    response.deleted = True
                    response.result = pb.RESULT_SUCCESS
                    response.message = "map already deleted locally"
                    if hasattr(response, "local_deleted"):
                        response.local_deleted = True
                    rospy.loginfo(
                        "Map delete is already complete locally: map_id=%s",
                        requested_map_id,
                    )
                    return response.SerializeToString(), pb.MSG_ID_MAP_DELETE_RESPONSE, pb.COMP_SCHEDULER
                raise RuntimeError("map_id not found: {}".format(requested_map_id))
            target_path_value = str(record.get("bundle_dir", "") or "").strip()
            if not target_path_value:
                raise RuntimeError("map_id found but bundle_dir is empty: {}".format(requested_map_id))
            target_path = os.path.abspath(target_path_value)
            target_exists = os.path.exists(target_path)
            if target_exists and not os.path.isdir(target_path):
                raise RuntimeError("map bundle is not a directory: {}".format(target_path))
            if (
                target_path == self._super_lio_map_root
                or os.path.commonpath([target_path, self._super_lio_map_root]) != self._super_lio_map_root
            ):
                raise RuntimeError("refuse to delete map bundle outside configured map root")
            record_name = str(record.get("name", "") or requested_map_id)
            record_id = str(record.get("map_id", "") or requested_map_id)
            response.map_id = record_id
            response.map_name = record_name
            store = getattr(self, "_map_publications", None)
            if store and store.enabled:
                store.require_writable(record_id)
            if self._current_map_id() == record_id:
                self._prepare_for_map_mode_switch("delete_active_map")
                self._ensure_super_lio_proxies()
                stop_result = self._super_lio_stop_proxy()
                if not stop_result.success:
                    raise RuntimeError(stop_result.message or "failed to stop active localization")
            publications = getattr(self,"_map_publications",None)
            versioned = publications and publications.enabled
            if versioned:
                from grinder_scheduler.map_publications import publish_saved
                latest = publications._index(record_id)["head"]
                if not latest:
                    publish_saved(self,record_id)
                    latest = publications._index(record_id)["head"]
                if not latest["deleted"]:
                    publications.restore(record_id,latest["publicationId"],"delete-"+latest["publicationId"],
                                         latest["publishSeq"],delete=True)
            # Local deletion is the authoritative result for the APP. Do not
            # make it depend on a platform HTTP request that may time out.
            if target_exists:
                shutil.rmtree(target_path)
            else:
                rospy.logwarn(
                    "Map bundle already absent; cleaning registry and remote delete state: map_id=%s path=%s",
                    record_id,
                    target_path,
                )
            self._invalidate_raw_map_caches()
            self._unregister_saved_map(record_id)
            target_map_id = str(record_id or requested_map_id or "").strip()
            deleted_aliases = {
                str(requested_map_id or "").strip(),
                str(record_id or "").strip(),
                str(record_name or "").strip(),
            }
            if self._current_map_id() in deleted_aliases:
                self._set_active_map_id(
                    self._live_map_id,
                    reason="map_delete_active_fallback",
                    migrate_bindings=False,
                    save_prev_overlay=False,
                )
            overlay_aliases = {
                requested_map_id,
                record_id,
                record_name,
            }
            self._remove_map_overlay_states_for_aliases(overlay_aliases)
            # Also remove task bindings associated with this map_id.
            self._remove_planned_path_debug_for_map(target_map_id)
            self._remove_task_bindings_for_map_aliases(deleted_aliases, reason="map_delete")
            if hasattr(response, "local_deleted"):
                response.local_deleted = True

            remote_deleted = False
            remote_pending = False
            remote_message = ""
            if versioned:
                self._save_local_state()
                remote_message = "local deletion recorded, remote deletion unconfirmed"
            elif self._map_delete_require_remote_success:
                # Preserve the local deletion before entering the legacy
                # synchronous remote path as well.
                self._save_local_state()
                remote_deleted, remote_message = self.platform_file_sync.delete_map(requested_map_id)
                if not remote_deleted:
                    if hasattr(response, "remote_delete_pending"):
                        response.remote_delete_pending = False
                    response.deleted = True
                    response.result = pb.RESULT_FAILED
                    response.map_id = record_id
                    response.map_name = record_name
                    response.message = (
                        "local map deleted; remote map delete failed: {}"
                    ).format(remote_message)
                    if hasattr(response, "remote_deleted"):
                        response.remote_deleted = False
                    rospy.logwarn(
                        "Map delete completed locally but remote delete failed: map_id=%s error=%s",
                        record_id,
                        remote_message,
                    )
                    return response.SerializeToString(), pb.MSG_ID_MAP_DELETE_RESPONSE, pb.COMP_SCHEDULER
            else:
                remote_pending, remote_message = self.platform_file_sync.enqueue_map_delete(
                    requested_map_id
                )
                # Persist registry/overlay removal after the remote job has
                # been durably queued, minimizing the crash window where a
                # local delete could lose its remote cleanup intent.
                self._save_local_state()
                if not remote_pending:
                    rospy.logwarn(
                        "Local map deleted but remote map delete was not queued: map_id=%s reason=%s",
                        requested_map_id,
                        remote_message,
                    )
            if hasattr(response, "remote_deleted"):
                response.remote_deleted = bool(remote_deleted)
            if hasattr(response, "remote_delete_pending"):
                response.remote_delete_pending = bool(remote_pending)
            if hasattr(response, "map_id"):
                response.map_id = record_id
            if hasattr(response, "map_name"):
                response.map_name = record_name
            response.deleted = True
            response.result = pb.RESULT_SUCCESS
            if remote_deleted:
                response.message = "deleted locally and from server"
            elif remote_pending:
                response.message = "deleted locally; remote delete queued for retry"
            else:
                response.message = "deleted locally; remote delete unavailable"
        except Exception as exc:
            response.result = pb.RESULT_FAILED
            response.message = str(exc)
            rospy.logerr(
                "Map delete failed: map_id=%s error=%s",
                requested_map_id or "<empty>",
                exc,
            )
        else:
            rospy.loginfo(
                "Map delete completed: map_id=%s local_deleted=%s remote_deleted=%s remote_pending=%s",
                response.map_id,
                bool(getattr(response, "local_deleted", response.deleted)),
                bool(getattr(response, "remote_deleted", False)),
                bool(getattr(response, "remote_delete_pending", False)),
            )
        return response.SerializeToString(), pb.MSG_ID_MAP_DELETE_RESPONSE, pb.COMP_SCHEDULER

    @exclusive("LiveMapCacheClear")
    def handle_live_map_cache_clear_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.LiveMapCacheClearRequest()
        request.ParseFromString(payload)
        response = pb.LiveMapCacheClearResponse()
        response.result = pb.RESULT_SUCCESS
        response.message = "cleared"
        try:
            # Request has no parameters by design.
            # Cleanup scope is decided by scheduler local policy.
            if self._live_map_cache_clear_mode == "memory_only":
                self.map_service.reset_overlay_regions()
                self._sync_task_regions_from_overlay()
                self._save_local_state()
            else:
                self._remove_map_overlay_state_for_map(self._live_map_id)
                # Also clear in-memory overlay immediately.
                self.map_service.reset_overlay_regions()
                self._sync_task_regions_from_overlay()
                self._save_local_state()
                self._clear_live_map_files()

            self._set_active_map_id(self._live_map_id, reason="live_map_cache_clear", migrate_bindings=False)
            response.message = "cleared(mode={})".format(self._live_map_cache_clear_mode)
        except Exception as exc:
            response.result = pb.RESULT_FAILED
            response.message = str(exc)
        return response.SerializeToString(), pb.MSG_ID_LIVE_MAP_CACHE_CLEAR_RESPONSE, pb.COMP_SCHEDULER

    @staticmethod
    def _path_is_within(path, root):
        try:
            return os.path.commonpath(
                [os.path.abspath(path), os.path.abspath(root)]
            ) == os.path.abspath(root)
        except (TypeError, ValueError):
            return False

    @staticmethod
    def _remove_cache_path(path):
        """Remove one cache path and return its file count and apparent size."""
        target = os.path.abspath(str(path or ""))
        if not os.path.lexists(target):
            return 0, 0
        if os.path.isfile(target) or os.path.islink(target):
            size = int(os.lstat(target).st_size)
            os.unlink(target)
            return 1, size

        file_count = 0
        byte_count = 0
        for root, dirs, files in os.walk(target, topdown=False):
            for filename in files:
                full_path = os.path.join(root, filename)
                try:
                    byte_count += int(os.lstat(full_path).st_size)
                except OSError:
                    pass
                file_count += 1
            for dirname in dirs:
                full_path = os.path.join(root, dirname)
                if os.path.islink(full_path):
                    try:
                        byte_count += int(os.lstat(full_path).st_size)
                    except OSError:
                        pass
                    file_count += 1
        shutil.rmtree(target)
        return file_count, byte_count

    def _clear_temporary_cache_files(self):
        temp_files = set()
        temp_root = os.path.abspath(os.path.join(self._runtime_base_dir, "temp"))
        temp_dirs = {
            os.path.abspath(os.path.join(temp_root, "sl_linka_debugger")),
        }
        if self._planned_path_debug_dir:
            temp_dirs.add(os.path.abspath(self._planned_path_debug_dir))

        for directory, pattern in (
            (self._initial_map_preview_dir, re.compile(r"^aurora_map_preview.*\.(jpg|jpeg|png)$", re.I)),
            (self._planned_path_preview_dir, re.compile(r"^aurora_path_preview.*\.(jpg|jpeg|png)$", re.I)),
        ):
            if not directory or not os.path.isdir(directory):
                continue
            for filename in os.listdir(directory):
                if pattern.match(filename):
                    temp_files.add(os.path.abspath(os.path.join(directory, filename)))

        if self._live_preview_file:
            temp_files.add(os.path.abspath(self._live_preview_file))

        # Remove abandoned atomic-write files, but never scan persistent state
        # or LIVE_MAP because both contain data needed by normal operation.
        protected_roots = {
            os.path.abspath(self._persist_state_dir),
            os.path.abspath(self._live_map_dir),
        }
        if os.path.isdir(temp_root):
            for root, dirs, files in os.walk(temp_root):
                dirs[:] = [
                    name
                    for name in dirs
                    if not any(
                        self._path_is_within(os.path.join(root, name), protected)
                        for protected in protected_roots
                    )
                ]
                for filename in files:
                    if not filename.endswith(".tmp"):
                        continue
                    full_path = os.path.abspath(os.path.join(root, filename))
                    try:
                        # Atomic writers may currently be using a .tmp file.
                        # Only remove leftovers that have clearly gone stale.
                        if time.time() - os.path.getmtime(full_path) < 60.0:
                            continue
                    except OSError:
                        continue
                    temp_files.add(full_path)

        cleared_files = 0
        released_bytes = 0
        failed_items = 0
        for path in sorted(temp_dirs | temp_files):
            if not self._path_is_within(path, temp_root):
                rospy.logwarn("Skip temporary cache path outside temp root: %s", path)
                continue
            if any(self._path_is_within(path, protected) for protected in protected_roots):
                continue
            try:
                count, size = self._remove_cache_path(path)
                cleared_files += count
                released_bytes += size
            except Exception as exc:
                failed_items += 1
                rospy.logwarn("Temporary cache clear failed: path=%s error=%s", path, exc)
        self._initial_map_preview_saved = False
        return cleared_files, released_bytes, failed_items

    @staticmethod
    def _clear_log_tree(root_dir, active_dir="", excluded=()):
        root_dir = os.path.abspath(os.path.expanduser(str(root_dir or "")))
        active_dir = os.path.abspath(os.path.expanduser(str(active_dir or ""))) if active_dir else ""
        if root_dir in (os.path.abspath(os.sep), os.path.abspath(os.path.expanduser("~"))):
            return 0, 0, 1
        if not os.path.isdir(root_dir):
            return 0, 0, 0

        cleared_files = 0
        released_bytes = 0
        failed_items = 0
        if any(SchedulerNode._path_is_within(root_dir, path) for path in excluded):
            return 0, 0, 0
        directories = []
        for root, dirs, files in os.walk(root_dir):
            dirs[:] = [name for name in dirs
                       if not any(SchedulerNode._path_is_within(os.path.join(root, name), path)
                                  for path in excluded)]
            directories.append((root, dirs, files))
        for root, dirs, files in reversed(directories):
            for filename in files:
                full_path = os.path.join(root, filename)
                if full_path in excluded:
                    continue
                try:
                    size = int(os.lstat(full_path).st_size)
                    if active_dir and SchedulerNode._path_is_within(full_path, active_dir):
                        if os.path.islink(full_path):
                            continue
                        with open(full_path, "wb"):
                            pass
                    else:
                        os.unlink(full_path)
                    cleared_files += 1
                    released_bytes += size
                except Exception as exc:
                    failed_items += 1
                    rospy.logwarn("Log clear failed: path=%s error=%s", full_path, exc)
            for dirname in dirs:
                full_path = os.path.join(root, dirname)
                if active_dir and (
                    SchedulerNode._path_is_within(active_dir, full_path)
                    or SchedulerNode._path_is_within(full_path, active_dir)
                ):
                    continue
                try:
                    if os.path.islink(full_path):
                        os.unlink(full_path)
                    else:
                        os.rmdir(full_path)
                except OSError:
                    # A concurrent logger may recreate a file while cleanup runs.
                    pass
        return cleared_files, released_bytes, failed_items

    def handle_log_archive_request(self, payload):
        return self._log_archives.respond(self.sl_link_server.pb, payload)

    def handle_system_cache_clear_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.SystemCacheClearRequest()
        request.ParseFromString(payload)
        response = pb.SystemCacheClearResponse()

        clear_memory = bool(request.clear_memory_cache)
        clear_temporary = bool(request.clear_temporary_files)
        clear_logs = bool(request.clear_logs)
        if not (clear_memory or clear_temporary or clear_logs):
            response.result = pb.RESULT_INVALID_PARAM
            response.message = "at least one cache category must be selected"
            return (
                response.SerializeToString(),
                pb.MSG_ID_SYSTEM_CACHE_CLEAR_RESPONSE,
                pb.COMP_SYSTEM,
            )

        if clear_memory:
            self._invalidate_preview_caches()
            self._path_plan_request_cache_key = None
            self._path_plan_request_cache_path_version = 0
            self._path_preview_crop_cache_key = None
            self._path_preview_crop_cache_bbox = None
            self._live_map_last_rotated_version = None
            self._live_map_last_rotated_yaw = None
            self._live_map_last_rotated_grid = None
            self._live_map_last_rotated_origin = None
            response.memory_cache_cleared = True

        temp_failed = 0
        if clear_temporary:
            temp_count, temp_bytes, temp_failed = self._clear_temporary_cache_files()
            response.temporary_files_cleared = int(temp_count)
            response.temporary_bytes_released = int(temp_bytes)

        log_failed = 0
        if clear_logs:
            startup_logs = os.path.join(self._runtime_base_dir, "catkin_ws", "logs")
            startup_active = os.path.join(startup_logs, "startup_latest")
            archive_service = getattr(self, "_log_archives", None)
            excluded = ()
            log_count, log_bytes = 0, 0
            if archive_service is not None:
                log_count, log_bytes, log_failed, excluded = archive_service.clear_managed()
            count, size, failed = self._clear_log_tree(
                startup_logs,
                startup_active,
                excluded,
            )
            log_count += count
            log_bytes += size
            log_failed += failed

            ros_log_root = os.path.expanduser(os.environ.get("ROS_LOG_DIR", "~/.ros/log"))
            run_id = str(rospy.get_param("/run_id", "") or "").strip()
            ros_active = os.path.join(ros_log_root, run_id) if run_id else ""
            count, size, failed = self._clear_log_tree(ros_log_root, ros_active, excluded)
            log_count += count
            log_bytes += size
            log_failed += failed
            response.log_files_cleared = int(log_count)
            response.log_bytes_released = int(log_bytes)
        response.failed_items = int(temp_failed + log_failed)

        if response.failed_items:
            response.result = pb.RESULT_FAILED
            response.message = "cache_clear_partially_failed"
        else:
            response.result = pb.RESULT_SUCCESS
            response.message = "cache_cleared"
        rospy.loginfo(
            "System cache clear completed without LIVE_MAP/business data: memory=%s temporary=%s logs=%s temp_files=%d temp_bytes=%d log_files=%d log_bytes=%d failed=%d",
            str(clear_memory).lower(),
            str(clear_temporary).lower(),
            str(clear_logs).lower(),
            response.temporary_files_cleared,
            response.temporary_bytes_released,
            response.log_files_cleared,
            response.log_bytes_released,
            response.failed_items,
        )
        return (
            response.SerializeToString(),
            pb.MSG_ID_SYSTEM_CACHE_CLEAR_RESPONSE,
            pb.COMP_SYSTEM,
        )

    @exclusive("RadarMapCacheClear")
    def handle_radar_map_cache_clear_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.RadarMapCacheClearRequest()
        request.ParseFromString(payload)
        response = pb.RadarMapCacheClearResponse()
        response.result = pb.RESULT_SUCCESS
        response.message = "super_lio_live_map_reset"
        try:
            self._ensure_super_lio_proxies()
            status = self._super_lio_status_proxy()
            if str(status.state) != "MAPPING":
                raise RuntimeError("live map reset requires active MAPPING state")
            rospy.wait_for_service("/cloud_to_occupancy_grid/reset_map", timeout=3.0)
            reset_map = rospy.ServiceProxy("/cloud_to_occupancy_grid/reset_map", Trigger)
            result = reset_map()
            if not result.success:
                raise RuntimeError(result.message or "Super-LIO 2D map reset failed")
            self._clear_live_map_files()
        except Exception as exc:
            response.result = pb.RESULT_FAILED
            response.message = str(exc)
        return response.SerializeToString(), pb.MSG_ID_RADAR_MAP_CACHE_CLEAR_RESPONSE, pb.COMP_SCHEDULER

    def handle_radar_system_status_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.RadarSystemStatusRequest()
        request.ParseFromString(payload)
        response = pb.RadarSystemStatusResponse()
        with self._radar_system_status_lock:
            response.available = bool(self._radar_system_status_available)
            response.status = str(self._radar_system_status)
            response.timestamp_ns = int(self._radar_system_status_timestamp_ns)
        if response.available:
            response.result = pb.RESULT_SUCCESS
            response.message = "ok"
        else:
            response.result = pb.RESULT_FAILED
            response.message = "radar_system_status_unavailable"
        rospy.loginfo(
            "SL-LinkA radar system status response: available=%s status=%s timestamp_ns=%d",
            str(response.available),
            response.status or "<empty>",
            int(response.timestamp_ns),
        )
        return (
            response.SerializeToString(),
            pb.MSG_ID_RADAR_SYSTEM_STATUS_RESPONSE,
            pb.COMP_SYSTEM,
        )

    def handle_radar_map_sync_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.RadarMapSyncRequest()
        request.ParseFromString(payload)
        response = pb.RadarMapSyncResponse()
        response.sent = False
        response.result = pb.RESULT_FAILED
        response.message = "radar_map_sync is unsupported by the Super-LIO backend"
        rospy.loginfo(
            "SL-LinkA radar map sync response: sent=%s result=%s message=%s",
            str(response.sent),
            str(response.result),
            response.message,
        )
        return (
            response.SerializeToString(),
            pb.MSG_ID_RADAR_MAP_SYNC_RESPONSE,
            pb.COMP_SYSTEM,
        )

    @exclusive("RadarRelocalization")
    def handle_radar_relocalization_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.RadarRelocalizationRequest()
        request.ParseFromString(payload)
        response = pb.RadarRelocalizationResponse()
        response.accepted = False
        response.result = pb.RESULT_FAILED
        requested_map_id = str(getattr(request, "map_id", "") or "").strip()
        requested_map_revision = str(getattr(request, "map_revision", "") or "").strip().lower()
        if hasattr(response, "map_id"):
            response.map_id = requested_map_id
        if hasattr(response, "map_revision"):
            response.map_revision = requested_map_revision

        if (
            not bool(request.initial_pose_available)
            or not request.HasField("initial_pose")
            or not requested_map_id
            or not requested_map_revision
        ):
            response.result = pb.RESULT_INVALID_PARAM
            response.message = "initial_pose_and_map_identity_required"
            response.status = "rejected"
            if hasattr(response, "lifecycle_state"):
                response.lifecycle_state = "REJECTED"
            return (
                response.SerializeToString(),
                pb.MSG_ID_RADAR_RELOCALIZATION_RESPONSE,
                pb.COMP_SYSTEM,
            )

        pose = request.initial_pose
        pose_values = (float(pose.x), float(pose.y), float(pose.heading_deg))
        if not all(math.isfinite(value) for value in pose_values):
            response.result = pb.RESULT_INVALID_PARAM
            response.message = "initial_pose_contains_non_finite_value"
            response.status = "rejected"
            return (
                response.SerializeToString(),
                pb.MSG_ID_RADAR_RELOCALIZATION_RESPONSE,
                pb.COMP_SYSTEM,
            )

        try:
            if getattr(self, "_exec_active", False) or getattr(self, "state", None) in (
                SchedulerState.PLANNING,
                SchedulerState.RUNNING,
                SchedulerState.PAUSED,
            ):
                response.result = pb.RESULT_BUSY
                raise RuntimeError("task must be stopped before relocalization")
            self._ensure_super_lio_proxies()
            mode_status = self._super_lio_status_proxy()
            if str(mode_status.state) not in ("LOCALIZING", "RELOCALIZING", "READY"):
                raise RuntimeError("Super-LIO localization is not active")
            if (
                requested_map_id != str(mode_status.active_map_id or "")
                or requested_map_revision != str(mode_status.active_map_revision or "").lower()
            ):
                response.result = pb.RESULT_INVALID_PARAM
                raise ValueError("initial_pose_map_identity_mismatch")

            covariance = request.initial_pose_covariance
            x_variance = self._initial_pose_position_variance
            y_variance = self._initial_pose_position_variance
            yaw_variance = self._initial_pose_yaw_variance
            xy_covariance = 0.0
            x_yaw_covariance = 0.0
            y_yaw_covariance = 0.0
            if bool(covariance.valid):
                covariance_values = (
                    float(covariance.x_variance),
                    float(covariance.y_variance),
                    float(covariance.yaw_variance),
                    float(covariance.xy_covariance),
                    float(covariance.x_yaw_covariance),
                    float(covariance.y_yaw_covariance),
                )
                if not all(math.isfinite(value) for value in covariance_values):
                    raise ValueError("initial_pose_covariance_contains_non_finite_value")
                if covariance_values[0] < 0.0 or covariance_values[1] < 0.0 or covariance_values[2] < 0.0:
                    raise ValueError("initial_pose_covariance_variance_must_be_non_negative")
                (
                    x_variance,
                    y_variance,
                    yaw_variance,
                    xy_covariance,
                    x_yaw_covariance,
                    y_yaw_covariance,
                ) = covariance_values

            heading_rad = math.radians(pose_values[2])
            heading_rad = math.atan2(math.sin(heading_rad), math.cos(heading_rad))
            message = PoseWithCovarianceStamped()
            message.header.stamp = rospy.Time.now()
            message.header.frame_id = "map"
            message.pose.pose.position.x = pose_values[0]
            message.pose.pose.position.y = pose_values[1]
            message.pose.pose.position.z = 0.0
            message.pose.pose.orientation.z = math.sin(0.5 * heading_rad)
            message.pose.pose.orientation.w = math.cos(0.5 * heading_rad)
            message.pose.covariance[0] = x_variance
            message.pose.covariance[1] = xy_covariance
            message.pose.covariance[5] = x_yaw_covariance
            message.pose.covariance[6] = xy_covariance
            message.pose.covariance[7] = y_variance
            message.pose.covariance[11] = y_yaw_covariance
            # The Android request supplies a planar pose only.
            message.pose.covariance[14] = 1.0e6
            message.pose.covariance[21] = 1.0e6
            message.pose.covariance[28] = 1.0e6
            message.pose.covariance[30] = x_yaw_covariance
            message.pose.covariance[31] = y_yaw_covariance
            message.pose.covariance[35] = yaw_variance
            accepted = self._super_lio_set_initial_pose_proxy(
                map_id=requested_map_id,
                map_revision=requested_map_revision,
                pose=message,
            )
            if not bool(accepted.success):
                response.result = pb.RESULT_INVALID_PARAM if "identity" in str(accepted.message) else pb.RESULT_BUSY
                raise RuntimeError(accepted.message or "Super-LIO rejected initial pose")

            if hasattr(self, "_map_session"):
                new_session(self)
                # Do not allow the last pre-pose READY heartbeat to re-arm a task.
                with self._localization_status_lock:
                    self._localization_status = {}
                    self._localization_status_at = 0.0
            response.accepted = True
            response.result = pb.RESULT_SUCCESS
            response.message = "initial_pose_accepted"
            response.status = "running"
            if hasattr(response, "lifecycle_state"):
                response.lifecycle_state = str(accepted.state or "RELOCALIZING")
            if hasattr(response, "map_id"):
                response.map_id = str(accepted.active_map_id or requested_map_id)
            if hasattr(response, "map_revision"):
                response.map_revision = str(accepted.active_map_revision or requested_map_revision)
        except ValueError as exc:
            if response.result != pb.RESULT_INVALID_PARAM:
                response.result = pb.RESULT_INVALID_PARAM
            response.message = str(exc) or "invalid_initial_pose"
            response.status = "rejected"
            rospy.logwarn("SL-LinkA initial pose rejected: %s", exc)
        except RuntimeError as exc:
            if response.result not in (pb.RESULT_BUSY, pb.RESULT_INVALID_PARAM):
                response.result = pb.RESULT_BUSY
            response.message = str(exc) or "relocalization_busy"
            response.status = "rejected"
            rospy.logwarn("SL-LinkA initial pose rejected: %s", exc)
        except Exception as exc:
            response.message = str(exc) or "initial_pose_acceptance_failed"
            response.status = "rejected"
            rospy.logwarn("SL-LinkA initial pose rejected: %s", exc)

        if hasattr(response, "lifecycle_state") and not response.lifecycle_state:
            self._fill_super_lio_lifecycle_fields(response)

        rospy.loginfo(
            "SL-LinkA Super-LIO relocalization response: accepted=%s status=%s result=%s message=%s",
            str(response.accepted),
            response.status,
            str(response.result),
            response.message,
        )
        return (
            response.SerializeToString(),
            pb.MSG_ID_RADAR_RELOCALIZATION_RESPONSE,
            pb.COMP_SYSTEM,
        )

    def handle_radar_relocalization_status_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.RadarRelocalizationStatusRequest()
        request.ParseFromString(payload)
        response = pb.RadarRelocalizationStatusResponse()
        response.timestamp_ns = int(time.time() * 1.0e9)
        try:
            self._ensure_super_lio_proxies()
            status = self._super_lio_status_proxy()
            lifecycle_state = str(status.state or "")
            if lifecycle_state == "READY":
                ready, reason, heartbeat = self._localization_motion_status()
                if (not ready or not status.localization_ready or heartbeat.get("map_id") != status.active_map_id
                        or heartbeat.get("map_revision") != status.active_map_revision):
                    lifecycle_state = "RELOCALIZING" if reason == "localization_heartbeat_timeout" else "UNAVAILABLE"
            if lifecycle_state == "READY" and bool(status.localization_ready):
                response.raw_status = "RelocalizationSuccess"
            elif lifecycle_state in ("LOCALIZING", "RELOCALIZING"):
                response.raw_status = "RelocalizationRunning"
            elif lifecycle_state in ("ERROR", "TIMEOUT"):
                response.raw_status = "RelocalizationFailed"
            else:
                response.raw_status = "Idle"
            response.lifecycle_state = lifecycle_state
            response.detail = str(status.message or "")
            response.map_id = str(status.active_map_id or "")
            response.map_revision = str(status.active_map_revision or "")
            response.good_frames = int(status.localization_good_frames)
            response.required_frames = int(status.localization_required_frames)
            response.registration_quality_valid = bool(status.registration_quality_valid)
            response.registration_fitness = float(status.registration_fitness)
            response.registration_inlier_ratio = float(status.registration_inlier_ratio)
            response.residual_nodes.extend(list(status.residual_nodes or []))
        except Exception:
            response.raw_status = "Unavailable"
            response.lifecycle_state = "UNAVAILABLE"
            response.detail = "Super-LIO status service unavailable"
        rospy.loginfo(
            "SL-LinkA radar relocalization status response: raw_status=%s timestamp_ns=%d",
            response.raw_status or "<empty>",
            response.timestamp_ns,
        )
        return (
            response.SerializeToString(),
            pb.MSG_ID_RADAR_RELOCALIZATION_STATUS_RESPONSE,
            pb.COMP_SYSTEM,
        )

    def handle_map_preview_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.MapPreviewRequest()
        request.ParseFromString(payload)
        response = pb.MapPreviewResponse()
        try:
            requested_map_id = str(getattr(request, "map_id", "") or "").strip()
            has_saved_maps = any(isinstance(item, dict) for item in (self._map_registry or {}).values())
            # If there is no saved map at all, always fallback to LIVE_MAP preview.
            # This avoids UI preview failure when APP still carries an old/non-live map_id.
            if not has_saved_maps or self._is_live_map_id(requested_map_id):
                requested_map_id = self._live_map_id
            elif self._find_recorded_map_by_id(requested_map_id) is None:
                raise RuntimeError("map_id not found: {}".format(requested_map_id))
            requested_edge = request.max_edge if request.max_edge > 0 else PREVIEW_MAX_EDGE_CAP
            max_edge = self._sanitize_preview_edge(requested_edge, cap_edge=self._preview_max_edge_cap)
            preview_service, offline_preview = self._map_service_for_preview(requested_map_id)
            show_pose = requested_map_id == self._current_map_id()
            snapshot = preview_service.create_preview(
                self.ros_data_bridge.get_pose() if show_pose else {},
                max_edge,
                request.image_format or "jpg",
                request.include_overlay,
            )
            rospy.loginfo(
                "MapPreviewRequest raw map preview without rotation: source=%s map_id=%s frame_id=%s preview=%sx%s",
                "saved" if offline_preview else "live",
                requested_map_id or self._live_map_id,
                snapshot.frame_id or self._live_map_source_frame,
                int(snapshot.width),
                int(snapshot.height),
            )
            response.result = pb.RESULT_SUCCESS
            response.message = "ok_offline_map" if offline_preview else "ok"
            response.map_version = snapshot.map_version
            response.width = snapshot.width
            response.height = snapshot.height
            response.resolution = snapshot.resolution
            response.origin.x = snapshot.origin_x
            response.origin.y = snapshot.origin_y
            response.frame_id = snapshot.frame_id
            response.image_data = snapshot.preview_data
            response.overlay_json = snapshot.overlay_json
            preview_w, preview_h, _ = self._preview_meta(snapshot.width, snapshot.height, max_edge)
            response.preview_scale_x = float(preview_w) / float(max(1, snapshot.width))
            response.preview_scale_y = float(preview_h) / float(max(1, snapshot.height))
            if show_pose:
                self._apply_localization_covariance(response)
            response_map_id = requested_map_id
            if hasattr(response, "map_id"):
                response.map_id = str(response_map_id or "")
            if hasattr(response, "map_revision"):
                map_record = self._find_recorded_map_by_id(response_map_id)
                if isinstance(map_record, dict):
                    response.map_revision = str(
                        map_record.get("map_revision", "")
                        or get_or_compute_map_asset_revision(
                            str(map_record.get("bundle_dir", "") or "")
                        )
                    )
            self._apply_alignment_yaw_to_response(response, response_map_id)
        except Exception as exc:
            response.result = pb.RESULT_FAILED
            response.message = str(exc)
            if hasattr(response, "map_id"):
                response.map_id = str(requested_map_id or self._current_map_id() or "")
            rospy.logwarn(
                "MapPreviewRequest failed: map_id=%s error=%s",
                requested_map_id or self._live_map_id,
                exc,
            )
            self._apply_alignment_yaw_to_response(
                response,
                requested_map_id or self._current_map_id(),
            )
        return response.SerializeToString(), pb.MSG_ID_MAP_PREVIEW_RESPONSE, pb.COMP_SCHEDULER

    @staticmethod
    def _fill_polygon_region_message(pb_region, region, default_region_type):
        pb_region.name = str(region.get("name", "") or "")
        pb_region.region_id = str(region.get("region_id", "") or "")
        pb_region.priority = max(
            0,
            int(region.get("order_index", region.get("priority", 0)) or 0),
        )
        pb_region.enabled = bool(region.get("enabled", True))
        pb_region.color_argb = max(0, int(region.get("color_argb", 0) or 0))
        pb_region.closed = bool(region.get("closed", True))
        pb_region.region_type = int(region.get("region_type", default_region_type))
        pb_region.global_direction = str(region.get("global_direction", "") or "")
        if region.get("source") == "drawing":
            for key in ("source", "subtype", "inflation_m", "drawing_ref", "layer_version", "drawing_action", "geometry_error_m"):
                if key in region and hasattr(pb_region, key):
                    setattr(pb_region, key, region[key])
        for key, value in dict(region.get("process_settings", {}) or {}).items():
            setattr(pb_region.process, key, value)
        for point in list(region.get("points", []) or []):
            if not isinstance(point, dict):
                continue
            pb_point = pb_region.points.add()
            pb_point.x = float(point.get("x", 0.0) or 0.0)
            pb_point.y = float(point.get("y", 0.0) or 0.0)

    @staticmethod
    def _fill_pose2d_message(pb_pose, pose):
        pb_pose.x = float(pose.get("x", 0.0) or 0.0)
        pb_pose.y = float(pose.get("y", 0.0) or 0.0)
        pb_pose.heading_deg = float(pose.get("heading_deg", 0.0) or 0.0)

    def handle_map_region_point_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.MapRegionPointRequest()
        request.ParseFromString(payload)
        response = pb.MapRegionPointResponse()
        requested_map_id = str(request.map_id or "").strip()
        effective_map_id = requested_map_id or self._current_map_id() or self._live_map_id

        try:
            if self._is_live_map_id(effective_map_id) or effective_map_id == self._current_map_id():
                region_service = self.map_service
            else:
                if self._find_recorded_map_by_id(effective_map_id) is None:
                    raise RuntimeError("map_id not found: {}".format(effective_map_id))
                region_service = MapService()
                region_service.load_local_state(self._map_state_dir(effective_map_id))

            regions = region_service.get_overlay_regions() or {}
            response.result = pb.RESULT_SUCCESS
            response.message = "region_point_info_ready"
            response.map_id = effective_map_id
            response.map_version = region_service.get_map_version()

            for region in list(regions.get("work_regions", []) or []):
                item = response.work_regions.add()
                self._fill_polygon_region_message(item.region, region, pb.REGION_TYPE_WORK)
                snapshot_templates = getattr(self,"_task_snapshots_enabled",False)
                start_pose = explicit_region_start(region) if snapshot_templates else region.get("start_pose",{})
                if isinstance(start_pose, dict) and start_pose:
                    item.start_pose_available = True
                    self._fill_pose2d_message(item.start_pose, start_pose)
                end_pose = explicit_region_end(region) if snapshot_templates else region.get("end_pose", {})
                if isinstance(end_pose, dict) and end_pose:
                    item.end_pose_available = True
                    self._fill_pose2d_message(item.end_pose, end_pose)

            for region in list(regions.get("obstacle_regions", []) or []):
                self._fill_polygon_region_message(
                    response.obstacle_regions.add(),
                    region,
                    pb.REGION_TYPE_OBSTACLE,
                )
            if hasattr(response, "drawing_layer"):
                binding = self._drawing_binding(effective_map_id) if effective_map_id == self._current_map_id() else None
                drawing = self._drawings().inspect_layer(effective_map_id, binding)
                info = drawing.get("info", {})
                if drawing.get("pending"):
                    info = dict(info, status=2, stale_reason="图纸层提交未完成，请重试保存")
                ParseDict(info, response.drawing_layer)
                for region in drawing.get("foundations", []):
                    self._fill_polygon_region_message(response.obstacle_regions.add(), region, pb.REGION_TYPE_OBSTACLE)
            for region in list(regions.get("erase_regions", []) or []):
                self._fill_polygon_region_message(
                    response.erase_regions.add(),
                    region,
                    pb.REGION_TYPE_ERASE,
                )
            crop_region = regions.get("crop_region")
            if isinstance(crop_region, dict) and crop_region:
                response.crop_region_available = True
                self._fill_polygon_region_message(
                    response.crop_region,
                    crop_region,
                    pb.REGION_TYPE_CROP,
                )
            rospy.loginfo(
                "SL-LinkA map region/point response: map_id=%s map_version=%d "
                "work=%d obstacle=%d erase=%d crop=%s",
                response.map_id,
                response.map_version,
                len(response.work_regions),
                len(response.obstacle_regions),
                len(response.erase_regions),
                str(response.crop_region_available),
            )
        except Exception as exc:
            response.result = pb.RESULT_FAILED
            response.message = str(exc)
            response.map_id = effective_map_id
            rospy.logwarn(
                "SL-LinkA map region/point query failed: map_id=%s error=%s",
                effective_map_id,
                exc,
            )
        return region_response_frames(response, pb)

    def _handle_map_edit_without_drawing(self, payload):
        pb = self.sl_link_server.pb
        request = pb.MapEditCommand()
        request.ParseFromString(payload)
        # Legacy APP versions omit map_id from MapEditCommand. In that case
        # the edit belongs to the map currently opened by the APP. Switching
        # back to LIVE_MAP here would separate regions from the saved rotation.
        map_id_ok, edit_map_id = self._validate_requested_map_id(
            getattr(request, "map_id", ""),
            "MapEditCommand",
            keep_current_on_empty=True,
        )
        if not map_id_ok:
            response = pb.MapEditResponse()
            response.result = pb.RESULT_INVALID_PARAM
            response.message = "map_id mismatch with current map"
            map_info = self.map_service.get_map_info()
            response.map_version = int(map_info.get("map_version", 0)) if map_info else 0
            return response.SerializeToString(), pb.MSG_ID_MAP_EDIT_RESPONSE, pb.COMP_SCHEDULER
        region_points = [{"x": p.x, "y": p.y} for p in request.region.points]
        polygon_points = [{"x": p.x, "y": p.y} for p in request.polygon]
        operation_map = {
            pb.MAP_EDIT_OP_UPSERT_WORK_REGION: "UPSERT_WORK_REGION",
            pb.MAP_EDIT_OP_UPSERT_OBSTACLE_REGION: "UPSERT_OBSTACLE_REGION",
            pb.MAP_EDIT_OP_UPSERT_ERASE_REGION: "UPSERT_ERASE_REGION",
            pb.MAP_EDIT_OP_UPSERT_CROP_REGION: "UPSERT_CROP_REGION",
            pb.MAP_EDIT_OP_DELETE_REGION: "DELETE_REGION",
            pb.MAP_EDIT_OP_PAINT_FREE: "PAINT_FREE",
            pb.MAP_EDIT_OP_PAINT_OCCUPIED: "PAINT_OCCUPIED",
            pb.MAP_EDIT_OP_PAINT_UNKNOWN: "PAINT_UNKNOWN",
            pb.MAP_EDIT_OP_CLEAR_OVERLAY_PATCH: "CLEAR_OVERLAY_PATCH",
        }
        operation_name = operation_map.get(request.operation, "UNKNOWN")
        request_start_pose = {}
        request_end_pose = {}
        if request.HasField("start_pose"):
            request_start_pose = {
                "x": float(request.start_pose.x),
                "y": float(request.start_pose.y),
                "heading_deg": float(request.start_pose.heading_deg),
            }
        if request.HasField("end_pose"):
            request_end_pose = {
                "x": float(request.end_pose.x),
                "y": float(request.end_pose.y),
                "heading_deg": float(request.end_pose.heading_deg),
            }
        region_id_text = (request.region.region_id or "").strip()
        region_name_text = (request.region.name or request.region_name or "").strip().lower()
        target_region_id_text = (request.target_region_id or "").strip()
        region_type_value = int(request.region.region_type)
        target_region_type_value = int(request.target_region_type)
        crop_region_type = int(getattr(pb, "REGION_TYPE_CROP", 4))
        # Robust crop detection across proto/version mismatches:
        # if id/name clearly indicates crop, force type=4.
        if region_id_text == "crop_region_1" or region_name_text.startswith("crop"):
            region_type_value = crop_region_type
        if target_region_id_text == "crop_region_1":
            target_region_type_value = crop_region_type
        edit_alignment_yaw = (
            self._alignment_yaw_for_map_id(self._current_map_id())
            if self._live_map_align_to_initial_yaw and self._sl_link_input_points_frame == self._live_map_aligned_frame
            else None
        )
        if edit_alignment_yaw is not None:
            region_points = self._points_from_aligned_to_source_map(region_points, edit_alignment_yaw)
            polygon_points = self._points_from_aligned_to_source_map(polygon_points, edit_alignment_yaw)
            request_start_pose = self._pose_from_aligned_to_source_map(request_start_pose, edit_alignment_yaw)
            request_end_pose = self._pose_from_aligned_to_source_map(request_end_pose, edit_alignment_yaw)
            rospy.loginfo(
                "MapEdit coordinates converted: input_frame=%s output_frame=%s alignment_yaw=%.6f",
                self._live_map_aligned_frame,
                self._live_map_source_frame,
                float(edit_alignment_yaw),
            )
        else:
            rospy.loginfo(
                "MapEdit coordinates kept: input_frame=%s output_frame=%s",
                self._sl_link_input_points_frame,
                self._live_map_source_frame,
            )

        def _format_points(points, max_points=64):
            if not points:
                return "[]"
            shown = points[:max_points]
            body = ", ".join("({:.3f},{:.3f})".format(float(item["x"]), float(item["y"])) for item in shown)
            if len(points) > max_points:
                body += ", ... ({} more)".format(len(points) - max_points)
            return "[" + body + "]"

        rospy.loginfo(
            "MapEdit request: op=%s edit_id=%s map_id=%s region_id=%s region_name=%s region_type=%d region_points=%d polygon_points=%d target_region_id=%s target_region_type=%d brush_radius=%.3f",
            operation_name,
            (request.edit_id or "").strip(),
            str(getattr(request, "map_id", "")).strip() or "<empty>",
            region_id_text or "<empty>",
            (request.region.name or request.region_name or "").strip() or "<empty>",
            region_type_value,
            len(region_points),
            len(polygon_points),
            target_region_id_text or "<empty>",
            target_region_type_value,
            float(request.brush_radius),
        )
        rospy.loginfo(
            "MapEdit planning rotation binding: map_id=%s app_rotation_deg=%.3f alignment_yaw_deg=%.3f delta_deg=%.3f effective_planning_angle_deg=%.3f",
            edit_map_id or self._live_map_id,
            self._app_rotation_deg_for_map_id(edit_map_id),
            self._alignment_yaw_deg_for_sl_link_report(edit_map_id),
            self._rotation_alignment_delta_deg_for_map_id(edit_map_id),
            (
                self._alignment_yaw_deg_for_sl_link_report(edit_map_id)
                + self._rotation_alignment_delta_deg_for_map_id(edit_map_id)
            ),
        )
        if operation_name in ("UPSERT_WORK_REGION", "UPSERT_OBSTACLE_REGION", "UPSERT_ERASE_REGION", "UPSERT_CROP_REGION"):
            rospy.loginfo(
                "MapEdit region points: op=%s region_id=%s points=%s",
                operation_name,
                region_id_text or "<empty>",
                _format_points(region_points),
            )
        if request.operation == pb.MAP_EDIT_OP_UPSERT_WORK_REGION:
            if request_start_pose:
                rospy.loginfo(
                    "MapEdit work_region start_pose: x=%.3f y=%.3f heading=%.1f",
                    float(request_start_pose.get("x", 0.0)),
                    float(request_start_pose.get("y", 0.0)),
                    float(request_start_pose.get("heading_deg", 0.0)),
                )
            else:
                rospy.loginfo("MapEdit work_region start_pose: <empty>")
            if request_end_pose:
                rospy.loginfo(
                    "MapEdit work_region end_pose: x=%.3f y=%.3f heading=%.1f",
                    float(request_end_pose.get("x", 0.0)),
                    float(request_end_pose.get("y", 0.0)),
                    float(request_end_pose.get("heading_deg", 0.0)),
                )
            else:
                rospy.loginfo("MapEdit work_region end_pose: <empty>")
        if request.operation == pb.MAP_EDIT_OP_UPSERT_WORK_REGION and region_points:
            if not request_end_pose:
                xs = [float(item.get("x", 0.0)) for item in region_points]
                ys = [float(item.get("y", 0.0)) for item in region_points]
                request_end_pose = {"x": max(xs), "y": min(ys), "heading_deg": 0.0}
                rospy.loginfo(
                    "MapEdit UPSERT_WORK auto-fill end: end=(%.3f,%.3f); omitted start uses robot pose",
                    float(request_end_pose.get("x", 0.0)),
                    float(request_end_pose.get("y", 0.0)),
                )
        # Region-level planning direction:
        # do not auto-infer; consume direction from request if protocol provides it.
        # If absent, keep existing region direction (MapService upsert fallback), or default x for new region.
        region_global_direction = ""
        try:
            candidate = str(getattr(request.region, "global_direction", "") or "").strip().lower()
            if is_planning_direction(candidate):
                region_global_direction = candidate
        except Exception:
            region_global_direction = ""

        region_payload = {
            "name": request.region.name or request.region_name,
            "points": region_points,
            "region_id": request.region.region_id,
            "priority": int(request.region.priority),
            "enabled": bool(request.region.enabled),
            "color_argb": int(request.region.color_argb),
            "closed": bool(request.region.closed),
            "region_type": region_type_value,
            "start_pose": request_start_pose,
            "end_pose": request_end_pose,
        }
        if region_global_direction:
            region_payload["global_direction"] = region_global_direction

        success, message, map_version = self.map_service.apply_edit(
            {
                "operation": operation_name,
                "region_name": request.region_name,
                "region": region_payload,
                "polygon": polygon_points,
                "brush_radius": request.brush_radius,
                "paint_value": request.paint_value,
                "target_region_id": request.target_region_id,
                "target_region_type": target_region_type_value,
            }
        )
        if success:
            if request.operation == pb.MAP_EDIT_OP_UPSERT_WORK_REGION:
                selected_id = (request.region.region_id or "").strip()
                if selected_id:
                    self.task_config.active_work_region_id = selected_id
            elif request.operation == pb.MAP_EDIT_OP_DELETE_REGION:
                target_type = int(request.target_region_type)
                target_id = (request.target_region_id or "").strip()
                if target_id and target_type in (0, int(pb.REGION_TYPE_WORK)):
                    if self.task_config.active_work_region_id == target_id:
                        self.task_config.active_work_region_id = ""
            # Keep task_config cache consistent with overlay source-of-truth immediately.
            self._sync_task_regions_from_overlay()
        if success and self.state in (SchedulerState.READY, SchedulerState.PLANNING):
            self._plan_current_task()
        elif success and self.state == SchedulerState.RUNNING:
            self.replan_requested = True
        if success:
            self._save_local_state(allow_empty_saved_map_overlay=True)
            rospy.loginfo(
                "MapEdit applied: op=%s success=true map_version=%d replan_requested=%s active_work_region_id=%s",
                operation_name,
                int(map_version),
                str(self.replan_requested).lower(),
                self.task_config.active_work_region_id or "<empty>",
            )
        else:
            rospy.logwarn(
                "MapEdit applied: op=%s success=false map_version=%d reason=%s",
                operation_name,
                int(map_version),
                message,
            )

        response = pb.MapEditResponse()
        response.result = pb.RESULT_SUCCESS if success else pb.RESULT_FAILED
        response.message = message
        response.map_version = map_version

        status = pb.MapEditStatusReport()
        status.map_version = map_version
        status.applied_to_planner = success
        status.message = "planner_refresh_requested" if self.replan_requested else message

        return [
            (response.SerializeToString(), pb.MSG_ID_MAP_EDIT_RESPONSE, pb.COMP_SCHEDULER),
            (status.SerializeToString(), pb.MSG_ID_MAP_EDIT_STATUS_REPORT, pb.COMP_SCHEDULER),
        ]

    def handle_video_stream_request(self, payload):
        pb = self.sl_link_server.pb
        request = pb.VideoStreamInfoRequest()
        request.ParseFromString(payload)
        state = self.media_streamer.get_state()
        local_state = self.local_stream_server.get_state()
        response = pb.VideoStreamInfoResponse()
        response.result = pb.RESULT_SUCCESS
        if state.online:
            response.message = "ok"
        elif not self.local_stream_server.ffmpeg_available():
            response.message = "ffmpeg_not_installed"
        elif not self.local_stream_server.mediamtx_available():
            response.message = "mediamtx_not_installed"
        else:
            response.message = "ok"
        if state.online:
            response.stream_url = state.stream_url
            response.codec = state.codec
            response.width = state.width
            response.height = state.height
            response.online = state.online
            response.utc_time = state.last_update_utc
        else:
            response.stream_url = local_state.stream_url or state.stream_url
            response.codec = local_state.codec
            response.width = local_state.width
            response.height = local_state.height
            response.online = local_state.online
            response.utc_time = local_state.last_update_utc
        return response.SerializeToString(), pb.MSG_ID_VIDEO_STREAM_INFO_RESPONSE, pb.COMP_SCHEDULER

    @exclusive("PathPlan")
    def handle_path_plan_request(self, payload, include_preview=True):
        pb = self.sl_link_server.pb
        request = pb.PathPlanRequest()
        if getattr(self, "_exec_active", False) or self.state in (SchedulerState.RUNNING, SchedulerState.PAUSED):
            # Even an old APP's replay planner must not replace an active task.
            request.ParseFromString(payload)
            response = pb.PathPlanResponse(
                request_id=request.request_id, task_id=request.task_id,
                result=pb.RESULT_BUSY, message="Task active; planning is not a read-only history query",
                planned=False,
            )
            return response.SerializeToString(), pb.MSG_ID_PATH_PLAN_RESPONSE, pb.COMP_SCHEDULER
        try:
            request.ParseFromString(payload)
        except Exception:
            return self._handle_path_plan_request_impl(payload, include_preview=include_preview)

        effective_map_id = self._effective_request_map_id_for_task(request)
        map_id_ok, current_map_id = self._validate_requested_map_id(
            effective_map_id,
            "PathPlanRequest",
            keep_current_on_empty=False,
        )
        if not map_id_ok:
            response = pb.PathPlanResponse(request_id=request.request_id, task_id=request.task_id,
                result=pb.RESULT_INVALID_PARAM, message="请先使用目标地图或恢复对应编辑草稿")
            return response.SerializeToString(), pb.MSG_ID_PATH_PLAN_RESPONSE, pb.COMP_SCHEDULER
        if request.task_id.strip() and (
                getattr(self, "_needs_task_configuration", False) or
                (getattr(self, "_configured_session", None) and request.task_id != self.task_config.task_id)):
            response = pb.PathPlanResponse(request_id=request.request_id, task_id=request.task_id,
                result=pb.RESULT_INVALID_PARAM, message="任务配置与当前地图会话不匹配")
            return response.SerializeToString(), pb.MSG_ID_PATH_PLAN_RESPONSE, pb.COMP_SCHEDULER
        if not request.task_id.strip():
            # Keep the editor's service, path, caches and bindings off the live node.
            trial = copy(self)
            trial._editor_trial = True
            trial._task_bindings = {}
            trial._task_obstacle_regions = {}
            trial._continuation_checkpoint = None
            trial._path_plan_request_cache_key = None
            trial._planned_path_preview_save_response_file = False
            trial.current_path = None
            if not self._is_live_map_id(current_map_id):
                trial.map_service = self._build_offline_map_service_for_map(current_map_id)
                trial._preview_snapshot_cache_key = None
                trial._preview_snapshot_cache = None
            return trial._handle_path_plan_request_impl(payload, include_preview=include_preview)
        if self._is_live_map_id(current_map_id):
            return self._handle_path_plan_request_impl(payload, include_preview=include_preview)

        original_service = self.map_service
        original_cache_key = self._preview_snapshot_cache_key
        original_cache = self._preview_snapshot_cache
        try:
            self.map_service = self._build_offline_map_service_for_map(current_map_id)
            self._preview_snapshot_cache_key = None
            self._preview_snapshot_cache = None
            map_info = self.map_service.get_map_info() or {}
            raw_grid_yaml, raw_grid_image = self._saved_raw_grid_paths_for_map(current_map_id)
            rospy.loginfo(
                "PathPlanRequest map source: source=offline_raw_grid map_id=%s raw_grid_yaml=%s raw_grid_image=%s map_size=%sx%s resolution=%.4f",
                current_map_id,
                raw_grid_yaml or "<empty>",
                raw_grid_image or "<empty>",
                int(map_info.get("width", 0) or 0),
                int(map_info.get("height", 0) or 0),
                float(map_info.get("resolution", 0.0) or 0.0),
            )
            return self._handle_path_plan_request_impl(payload, include_preview=include_preview)
        finally:
            self.map_service = original_service
            self._preview_snapshot_cache_key = original_cache_key
            self._preview_snapshot_cache = original_cache

    def _handle_path_plan_request_impl(self, payload, include_preview=True):
        pb = self.sl_link_server.pb
        request = pb.PathPlanRequest()
        request.ParseFromString(payload)
        if str(request.task_id or "").strip():
            return self._handle_path_plan_request_impl_core(
                payload,
                task_scoped=True,
                include_preview=include_preview,
            )

        original_task_config = self.task_config
        self.task_config = deepcopy(original_task_config)
        self.task_config.task_id = ""
        self.task_config.selected_work_region_ids = []
        self.task_config.region_repeat_config = {}
        self.task_config.active_work_region_id = ""
        self.task_config.start_pose = {}
        self.task_config.end_pose = {}
        try:
            rospy.loginfo(
                "PathPlanRequest without task_id: plan from current map regions only; "
                "task selection, repeats and temporary obstacles are excluded"
            )
            return self._handle_path_plan_request_impl_core(
                payload,
                task_scoped=False,
                include_preview=include_preview,
            )
        finally:
            self.task_config = original_task_config

    def _handle_path_plan_without_drawing(
        self,
        payload,
        task_scoped=True,
        include_preview=True,
    ):
        t0_all = time.perf_counter()
        pb = self.sl_link_server.pb
        request = pb.PathPlanRequest()
        request.ParseFromString(payload)
        t1_parse = time.perf_counter()

        effective_map_id = self._effective_request_map_id_for_task(request)
        map_id_ok, current_map_id = self._validate_requested_map_id(
            effective_map_id,
            "PathPlanRequest",
            keep_current_on_empty=False,
        )
        if not map_id_ok:
            response = pb.PathPlanResponse()
            response.request_id = request.request_id
            response.task_id = self.task_config.task_id
            response.result = pb.RESULT_FAILED
            response.message = "map_id mismatch with current map"
            response.planned = False
            return response.SerializeToString(), pb.MSG_ID_PATH_PLAN_RESPONSE, pb.COMP_SCHEDULER

        if request.task_id:
            self.task_config.task_id = request.task_id
        self.task_config.map_id = current_map_id

        # PathPlanRequest planning scope:
        # True  -> plan all configured/selected regions in order
        # False -> plan by current selected/active policy
        self._sync_task_regions_from_overlay(update_task_binding=task_scoped)
        if task_scoped:
            self._merge_task_obstacle_regions_for_planning(
                current_map_id,
                self.task_config.task_id,
            )
            self._sync_task_map_binding(update_binding=False)
        total_regions = len(self.task_config.work_regions or [])
        selected_ids = self._effective_selected_work_region_ids(
            sorted(
                list(self.task_config.work_regions or []),
                key=lambda region: int(region.get("order_index", 0)),
            ),
        )
        # PathPlanRequest has no region-repeat fields. If the APP is doing a
        # task plan and every selected region is repeat=1, older clients may
        # omit TaskConfig/region_repeats entirely. In that case the planner
        # used to treat the request as a plain preview and skipped the first
        # robot->region connector. Preserve the selected order and mark it as a
        # task plan when task_id is present.
        if request.task_id and selected_ids and not list(self.task_config.selected_work_region_ids or []):
            self.task_config.selected_work_region_ids = list(selected_ids)
            repeat_cfg = dict(self.task_config.region_repeat_config or {})
            for rid in selected_ids:
                rid_text = str(rid).strip()
                if rid_text and rid_text not in repeat_cfg:
                    repeat_cfg[rid_text] = 1
            self.task_config.region_repeat_config = repeat_cfg
            rospy.loginfo(
                "PathPlanRequest task selection fallback: task_id=%s selected_regions=%s repeat_default=1",
                request.task_id or "<empty>",
                ",".join(selected_ids),
            )
        use_all = bool(self._path_plan_request_use_all_regions)
        request_start_pose = {}
        request_end_pose = {}
        request_global_direction = str(getattr(request, "global_direction", "") or "").strip().lower()
        request_global_direction = normalize_planning_direction(request_global_direction)
        self.task_config.global_direction = request_global_direction
        if request.HasField("start_pose"):
            request_start_pose = {
                "x": float(request.start_pose.x),
                "y": float(request.start_pose.y),
                "heading_deg": float(request.start_pose.heading_deg),
            }
        if request.HasField("end_pose"):
            request_end_pose = {
                "x": float(request.end_pose.x),
                "y": float(request.end_pose.y),
                "heading_deg": float(request.end_pose.heading_deg),
            }
        plan_alignment_yaw = (
            self._alignment_yaw_for_map_id(current_map_id)
            if self._live_map_align_to_initial_yaw and self._sl_link_input_points_frame == self._live_map_aligned_frame
            else None
        )
        if plan_alignment_yaw is not None:
            request_start_pose = self._pose_from_aligned_to_source_map(request_start_pose, plan_alignment_yaw)
            request_end_pose = self._pose_from_aligned_to_source_map(request_end_pose, plan_alignment_yaw)
            rospy.loginfo(
                "PathPlanRequest poses converted: input_frame=%s output_frame=%s alignment_yaw=%.6f",
                self._live_map_aligned_frame,
                self._live_map_source_frame,
                float(plan_alignment_yaw),
            )
        else:
            rospy.loginfo(
                "PathPlanRequest poses kept: input_frame=%s output_frame=%s",
                self._sl_link_input_points_frame,
                self._live_map_source_frame,
            )
        rospy.loginfo(
            "PathPlanRequest: request_id=%s active_work_region_id=%s force_replan=%s use_all_regions=%s work_region_count=%d has_start=%s has_end=%s global_direction=%s",
            request.request_id or "<empty>",
            self.task_config.active_work_region_id or "<empty>",
            str(bool(request.force_replan)).lower(),
            str(bool(use_all)).lower(),
            int(total_regions),
            str(bool(request_start_pose)).lower(),
            str(bool(request_end_pose)).lower(),
            request_global_direction,
        )
        rospy.loginfo(
            "PathPlanRequest selection: requested_map_id=%s effective_map_id=%s map_id=%s task_id=%s selected_regions=%s region_repeat_config=%s",
            str(getattr(request, "map_id", "")).strip() or "<empty>",
            effective_map_id or "<empty>",
            self.task_config.map_id or "<empty>",
            self.task_config.task_id or "<empty>",
            ",".join(selected_ids) if selected_ids else "<all_valid_regions>",
            json.dumps(self.task_config.region_repeat_config or {}, ensure_ascii=False, sort_keys=True),
        )
        if request_start_pose:
            rospy.loginfo(
                "PathPlanRequest start_pose: x=%.3f y=%.3f heading=%.1f",
                float(request_start_pose.get("x", 0.0)),
                float(request_start_pose.get("y", 0.0)),
                float(request_start_pose.get("heading_deg", 0.0)),
            )
        if request_end_pose:
            rospy.loginfo(
                "PathPlanRequest end_pose: x=%.3f y=%.3f heading=%.1f",
                float(request_end_pose.get("x", 0.0)),
                float(request_end_pose.get("y", 0.0)),
                float(request_end_pose.get("heading_deg", 0.0)),
            )
        pre_plan_map_info = self.map_service.get_map_info()
        plan_cache_key = self._path_plan_request_cache_fingerprint(
            pre_plan_map_info,
            selected_ids,
            request_start_pose,
            request_end_pose,
            request_global_direction,
            use_all,
        )
        planned = False
        if (
            not bool(request.force_replan)
            and self.current_path is not None
            and self.current_path.points
            and plan_cache_key == self._path_plan_request_cache_key
            and int(self.current_path.path_version or 0) == int(self._path_plan_request_cache_path_version or 0)
        ):
            planned = True
            self.state = SchedulerState.READY
            self.last_error = ""
            rospy.loginfo(
                "PathPlanRequest cache hit: skip replanning path_version=%s points=%s",
                int(self.current_path.path_version),
                len(self.current_path.points),
            )
        else:
            planned = self._plan_current_task(
                force_use_all_regions=use_all,
                request_start_pose=request_start_pose,
                request_end_pose=request_end_pose,
                request_global_direction=request_global_direction,
            )
            if planned and self.current_path is not None and self.current_path.points:
                self._path_plan_request_cache_key = plan_cache_key
                self._path_plan_request_cache_path_version = int(self.current_path.path_version or 0)
        t2_plan = time.perf_counter()

        response = pb.PathPlanResponse()
        response.request_id = request.request_id
        response.task_id = self.task_config.task_id
        map_info = self.map_service.get_map_info()
        response.map_version = map_info["map_version"] if map_info else 0
        if map_info:
            self._apply_response_map_info(response, map_info)
        else:
            response.width = 0
            response.height = 0
            response.resolution = 0.0
            response.origin.x = 0.0
            response.origin.y = 0.0
            response.origin.heading_deg = 0.0
            response.frame_id = ""
        response.preview_scale_x = 0.0
        response.preview_scale_y = 0.0
        total_area = self._total_work_area_m2()
        response.total_work_area_m2 = float(total_area)
        response.estimated_time_s = -1.0
        response.planned = planned
        self._apply_localization_covariance(response)
        self._apply_alignment_yaw_to_response(response, current_map_id)
        t3_response_base = time.perf_counter()

        if planned and self.current_path is not None:
            response.result = pb.RESULT_SUCCESS
            response.message = "planning_ok"
            response.path_version = self.current_path.path_version
            response.path_point_count = len(self.current_path.points)
            response.path_length_m = float(self.current_path.length_m)
            response.estimated_time_s = float(self._estimate_plan_time_s(self.current_path.length_m))
            t4_fields = time.perf_counter()
            try:
                preview_payload = (
                    self._build_path_preview_payload(map_info)
                    if include_preview
                    else None
                )
                t5_preview = time.perf_counter()
                if preview_payload is not None:
                    response.preview_image = preview_payload[0]
                    response.preview_format = preview_payload[1]
                    if len(preview_payload) > 2:
                        self._apply_response_map_info(response, preview_payload[2])
                    if response.width > 0 and response.height > 0 and response.preview_image:
                        if len(preview_payload) > 4:
                            response.preview_scale_x = float(preview_payload[3]) / float(max(1, response.width))
                            response.preview_scale_y = float(preview_payload[4]) / float(max(1, response.height))
                        else:
                            try:
                                decoded = cv2.imdecode(np.frombuffer(response.preview_image, dtype=np.uint8), cv2.IMREAD_COLOR)
                                if decoded is not None:
                                    ph, pw = decoded.shape[:2]
                                    response.preview_scale_x = float(pw) / float(max(1, response.width))
                                    response.preview_scale_y = float(ph) / float(max(1, response.height))
                            except Exception:
                                pass
                    t6_scale = time.perf_counter()
                    if self._planned_path_preview_save_response_file:
                        self._save_path_preview_bytes(preview_payload[0], preview_payload[1], map_info)
                    else:
                        rospy.loginfo("Skip PathPlanResponse preview file save; preview is returned in response.")
                    t7_save = time.perf_counter()
                else:
                    t6_scale = time.perf_counter()
                    t7_save = t6_scale
            except Exception as exc:
                rospy.logwarn("Failed to build/save path preview in PathPlanResponse: %s", exc)
                t5_preview = time.perf_counter()
                t6_scale = t5_preview
                t7_save = t5_preview
        else:
            response.result = pb.RESULT_FAILED
            response.message = self.last_error or "planning_failed"
            response.path_version = 0
            response.path_point_count = 0
            response.path_length_m = 0.0
            response.estimated_time_s = -1.0
            response.preview_image = b""
            response.preview_format = ""
            t4_fields = time.perf_counter()
            # Even if planning fails, return current map preview for UI continuity.
            try:
                failed_preview = (
                    self._build_failed_plan_preview_payload(response.message)
                    if include_preview
                    else None
                )
                t5_preview = time.perf_counter()
                if failed_preview is not None:
                    response.preview_image = failed_preview[0]
                    response.preview_format = failed_preview[1]
                    if len(failed_preview) > 2:
                        self._apply_response_map_info(response, failed_preview[2])
                    if response.width > 0 and response.height > 0 and response.preview_image:
                        try:
                            decoded = cv2.imdecode(np.frombuffer(response.preview_image, dtype=np.uint8), cv2.IMREAD_COLOR)
                            if decoded is not None:
                                ph, pw = decoded.shape[:2]
                                response.preview_scale_x = float(pw) / float(max(1, response.width))
                                response.preview_scale_y = float(ph) / float(max(1, response.height))
                        except Exception:
                            pass
                    t6_scale = time.perf_counter()
                else:
                    t6_scale = time.perf_counter()
            except Exception as exc:
                rospy.logwarn("Failed to build fallback preview for failed PathPlanResponse: %s", exc)
                t5_preview = time.perf_counter()
                t6_scale = t5_preview
            t7_save = t6_scale

        response_payload = response.SerializeToString()
        t8_serialize = time.perf_counter()
        # SL-Link frame payload_len is uint16, keep a safety margin for robustness.
        max_payload_safe = 65000
        if len(response_payload) > max_payload_safe:
            rospy.logwarn(
                "PathPlanResponse payload too large (%d bytes), strip preview image for transport safety",
                len(response_payload),
            )
            response.preview_image = b""
            response.preview_format = ""
            response.preview_scale_x = 0.0
            response.preview_scale_y = 0.0
            if response.message:
                response.message = "{};preview_omitted_oversize".format(response.message)
            else:
                response.message = "preview_omitted_oversize"
            response_payload = response.SerializeToString()
        t9_oversize = time.perf_counter()

        outputs = [
            (response_payload, pb.MSG_ID_PATH_PLAN_RESPONSE, pb.COMP_SCHEDULER),
        ]

        if planned and request.return_path_chunks and self.current_path is not None:
            chunks = self._serialize_path_point_plan_chunks(
                task_id=self.task_config.task_id,
                request_id=request.request_id,
                map_id=current_map_id,
                max_chunk_size=request.max_chunk_size,
                planned=True,
                result="success",
                message="path_point_plan_ready",
            )
            outputs.extend(chunks)
            response.path_chunked = True
            response_payload = response.SerializeToString()
            if len(response_payload) > max_payload_safe:
                rospy.logwarn(
                    "PathPlanResponse payload too large after chunk-flag update (%d bytes), strip preview image",
                    len(response_payload),
                )
                response.preview_image = b""
                response.preview_format = ""
                response.preview_scale_x = 0.0
                response.preview_scale_y = 0.0
                if response.message:
                    response.message = "{};preview_omitted_oversize".format(response.message)
                else:
                    response.message = "preview_omitted_oversize"
                response_payload = response.SerializeToString()
            outputs[0] = (response_payload, pb.MSG_ID_PATH_PLAN_RESPONSE, pb.COMP_SCHEDULER)

        t10_chunks = time.perf_counter()
        rospy.loginfo(
            "PathPlanRequest total perf: total=%.1fms parse=%.1fms plan=%.1fms response_base=%.1fms fields=%.1fms preview=%.1fms scale=%.1fms save=%.1fms serialize=%.1fms oversize=%.1fms chunks=%.1fms planned=%s preview_bytes=%d payload_bytes=%d path_points=%d",
            (t10_chunks - t0_all) * 1000.0,
            (t1_parse - t0_all) * 1000.0,
            (t2_plan - t1_parse) * 1000.0,
            (t3_response_base - t2_plan) * 1000.0,
            (t4_fields - t3_response_base) * 1000.0,
            (t5_preview - t4_fields) * 1000.0,
            (t6_scale - t5_preview) * 1000.0,
            (t7_save - t6_scale) * 1000.0,
            (t8_serialize - t7_save) * 1000.0,
            (t9_oversize - t8_serialize) * 1000.0,
            (t10_chunks - t9_oversize) * 1000.0,
            str(bool(planned)).lower(),
            len(response.preview_image or b""),
            len(response_payload or b""),
            len(self.current_path.points) if (self.current_path is not None and self.current_path.points) else 0,
        )
        return outputs


def main():
    rospy.init_node("grinder_scheduler", log_level=rospy.WARN)
    node = SchedulerNode()
    rospy.on_shutdown(node.shutdown)
    rospy.spin()
