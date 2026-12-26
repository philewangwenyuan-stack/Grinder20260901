"""ROS adapter for the plan-scoped grinding scheduler."""

import math
import time

import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Int16

from grinder_scheduler.drawing_obstacles import planning_foundations
from grinder_scheduler.pillar_grinding import (
    DiscFeedback, FEEDBACK_AGE_S, GrindingExecution, GrindingSettings, POSE_AGE_S,
    ProgressSample, plan_grinding, work_scope,
)


class PillarGrindingMixin:
    def _init_pillar_grinding(self):
        self._pillar_grinding = None
        self._pillar_status = None
        self._pillar_actual_speed = None
        self._pillar_speed_source = ""
        self._pillar_control_enabled = False
        self._last_pillar_reason = None
        params = rospy.get_param("~pillar_grinding", {})
        try:
            settings = GrindingSettings.from_params(params)
            source = str(params.get("actual_speed_source", "joint_state")).strip()
            topic = str(params.get("actual_speed_topic", "") or "").strip()
            joint = str(params.get("actual_speed_joint", "grinding_disc") or "").strip()
            if source not in ("joint_state", "verified_chassis_status"):
                raise ValueError("Invalid actual_speed_source")
        except (AttributeError, TypeError, ValueError, OverflowError) as exc:
            if self._disc_control.verify:
                raise ValueError("Invalid configured disc feedback") from exc
            rospy.logwarn("Pillar grinding disabled: %s", exc)
            return
        if settings.mode != "off":
            self._pillar_grinding = GrindingExecution(settings)
        self._pillar_speed_source = source
        self._pillar_speed_joint = joint
        source_ready = source == "verified_chassis_status" or bool(topic and joint)
        if hasattr(self, "_disc_evidence"):
            self._disc_evidence.configure(source if source_ready else "")
        self._pillar_control_enabled = settings.mode == "active" and settings.control_ready and source_ready
        if source == "joint_state" and topic and joint:
            self._pillar_speed_sub = rospy.Subscriber(
                topic, JointState, self._pillar_actual_speed_callback, queue_size=10)
        if self._disc_control.verify and not source_ready:
            raise ValueError("disc_control.verify_start requires a configured RPM source")
        if settings.mode == "active" and not self._pillar_control_enabled:
            rospy.logwarn("Pillar grinding running in observation only: missing calibration or verified RPM source")

    def _pillar_actual_speed_callback(self, msg):
        try:
            index = msg.name.index(self._pillar_speed_joint)
            stamp = msg.header.stamp.to_sec()
            rpm = abs(msg.velocity[index]) * (60.0 / math.tau)
        except (IndexError, ValueError, TypeError, AttributeError, OverflowError):
            stamp, rpm = 0., float("nan")
        now = time.monotonic()
        self._pillar_actual_speed = (stamp, now, rpm) if stamp > 0 and math.isfinite(rpm) else None
        if hasattr(self, "_disc_evidence"):
            self._disc_evidence.joint(stamp, now, rospy.Time.now().to_sec(), rpm)

    def _build_pillar_grinding(self, grid, info, task, skip_first_edge):
        runtime = self._pillar_grinding
        if not runtime.settings.geometry_ready:
            self._record_field_event("pillar_plan", reason="missing_disc_geometry")
            return
        try:
            speed_limit = float(self._max_chassis_run_speed)
            if not math.isfinite(speed_limit) or speed_limit <= 0:
                raise ValueError("Invalid task speed limit")
            plan = plan_grinding(
                self.current_path.points, grid, info, runtime.settings,
                max(task.inflation_radius, task.aligned_obstacle_inflation) + task.obstacle_avoidance_distance,
                task.aligned_obstacle_max_extent, speed_limit, skip_first_edge,
                work_axis_deg_by_region=self.current_path.work_axis_deg_by_region,
                drawing_foundations=planning_foundations(task.obstacle_regions))
            self.current_path.pillar_grinding = plan
            self._record_field_event("pillar_plan", reason=plan.reason, pillars=len(plan.pillars),
                                     candidate_m=plan.candidate_m, low_m=plan.low_m,
                                     gap_limit_m=runtime.settings.max_track_gap_m,
                                     control_enabled=self._pillar_control_enabled)
            rospy.loginfo("Pillar grinding: mode=%s pillars=%d candidate=%.3fm low=%.3fm",
                          runtime.settings.mode, len(plan.pillars), plan.candidate_m, plan.low_m)
        except Exception as exc:
            self._record_field_event("pillar_plan", reason="plan_error", error=str(exc))
            rospy.logwarn("Pillar grinding table unavailable; using normal process: %s", exc)

    def _begin_pillar_grinding(self, checkpoint=None):
        runtime = self._pillar_grinding
        with self._motion.commit():
            runtime.begin(self.current_path.pillar_grinding, checkpoint)
            if self._pillar_control_enabled and runtime.recovery_needed:
                self._set_cmd_vel_forward_runtime_active(False, publish_zero=True, reason="disc_rpm_recovery")
                runtime.hold(rospy.Time.now().to_sec(), time.monotonic())

    def _pillar_feedback(self, now, clock):
        status = self._pillar_status
        if not status:
            return None
        status_stamp, status_received, connected, target, readback = status
        # The existing cover/idle policy owns enable. Field firmware can report
        # an active-low enable readback, so use fresh target and measured RPM here.
        if (not connected or not 0 <= clock - status_received <= FEEDBACK_AGE_S
                or not 0 < status_stamp <= now or now - status_stamp > FEEDBACK_AGE_S):
            return None
        if self._pillar_speed_source == "verified_chassis_status":
            return DiscFeedback(status_stamp, abs(readback), target, status_stamp)
        actual = self._pillar_actual_speed
        if not actual:
            return None
        stamp, received, rpm = actual
        if not 0 <= clock - received <= FEEDBACK_AGE_S or not 0 <= now - stamp <= FEEDBACK_AGE_S:
            return None
        return DiscFeedback(stamp, rpm, target, status_stamp)

    def _tick_pillar_recovery(self):
        clock = time.monotonic()
        now = rospy.Time.now().to_sec()
        ready, _, _ = self._localization_motion_status()
        feedback = self._pillar_feedback(now, clock) if ready else None
        with self._motion.commit():
            rpm, _ = self._pillar_process_profile()
            action = self._pillar_grinding.check_hold(clock, feedback, rpm)
            if action.release_motion:
                self._set_cmd_vel_forward_runtime_active(True, reason="disc_rpm_recovered")
        if action.pause:
            self._pause_for_pillar_grinding()
            return False
        return action.release_motion

    def _pause_for_pillar_grinding(self):
        reason = self._pillar_grinding.reason
        rospy.logerr("Pillar grinding safety pause: %s", reason)
        self._pause_execution(reason="pillar_grinding_rpm")

    def _pillar_process_profile(self):
        return self._task_runtime_parameters.grinding_profile(
            self.task_config.task_id, int(self._chassis_settings["disc_speed_rpm"]))

    def _tick_pillar_grinding(self, projection, pose):
        runtime = self._pillar_grinding
        if not runtime.plan or not runtime.plan.repeats:
            return True
        clock = time.monotonic()
        now = rospy.Time.now().to_sec()
        stamp = float(pose.get("odom_timestamp_ns", 0)) * 1e-9
        ready, _, localization = self._localization_motion_status()
        sample = None
        if (ready and self._disc_auto_cover_desired and not self._disc_motion_guard_stopped
                and self._disc_last_mode != "uturn"
                and pose.get("odom_available") and 0 <= now - stamp <= POSE_AGE_S
                and 0 <= clock - pose.get("odom_received_monotonic", 0.0) <= POSE_AGE_S):
            s, heading, distance = projection["progress_s"], pose["heading_deg"], projection["distance"]
            if all(math.isfinite(value) for value in (s, heading, distance)):
                sample = ProgressSample(s, stamp, heading, distance)
        point = self.current_path.points[projection["index"]]
        scope = work_scope(point)
        region = scope[0] if scope else self._applied_process_region_id
        recipe = self._execution_region_processes.get(region)
        with self._motion.commit():
            rpm, epoch = self._pillar_process_profile()
            profile = (rpm, float(self._chassis_settings["run_speed"]), epoch, localization.get("map_revision"), recipe)
            _, low_rpm = self._task_disc_adjustments(runtime.settings.low_rpm)
            action = runtime.step(now, clock, sample, self._pillar_feedback(now, clock), profile, scope, low_rpm=low_rpm)
            if runtime.reason != self._last_pillar_reason:
                self._last_pillar_reason = runtime.reason
                self._record_field_event("pillar_state", reason=runtime.reason, scope=scope,
                                         progress_m=projection["progress_s"], confirmed=len(runtime.completed),
                                         control_enabled=self._pillar_control_enabled)
            if self._pillar_control_enabled and action.rpm is not None:
                self.disc_speed_pub.publish(Int16(data=action.rpm))
                if getattr(self, "_field_log", None) is not None:
                    self._record_field_event("pillar_disc_command", requested_rpm=action.rpm,
                                             reason=runtime.reason)
        if self._pillar_control_enabled and action.pause:
            self._pause_for_pillar_grinding()
            return False
        if action.pause:
            # Shadow execution can report a failure without touching hardware.
            runtime.suspend()
            runtime.recovery_needed = False
        return True

    def _pillar_diagnostics(self):
        runtime = self._pillar_grinding
        plan = self.current_path.pillar_grinding if self.current_path else None
        reason = runtime.reason if runtime.plan is plan and plan else (
            "normal" if plan else "waiting_for_geometry_or_plan")
        return {
            "pillar_grinding_mode": "active" if self._pillar_control_enabled else "observe",
            "pillar_grinding_speed_source": self._pillar_speed_source,
            "pillar_grinding_reason": reason,
            "pillar_grinding_max_track_gap_m": "{:.3f}".format(runtime.settings.max_track_gap_m),
            "pillar_grinding_low_rpm": str(self._task_disc_adjustments(runtime.settings.low_rpm)[1]),
            "pillar_grinding_candidate_m": "{:.3f}".format(plan.candidate_m if plan else 0),
            "pillar_grinding_low_m": "{:.3f}".format(plan.low_m if plan else 0),
            "pillar_grinding_confirmed_intervals": str(len(runtime.completed)),
        }
