"""Task-scoped setpoints. Never write persisted settings or publish enable commands."""

import math
import threading

from grinder_scheduler.models import SchedulerState


class TaskRuntimeParameters:
    def __init__(self):
        self._lock = threading.RLock()
        self._task_id = None
        self._disc_speed = None
        self._restore_speed = None
        # The motion timer must be able to notice a process change during a
        # dynamic_reconfigure wait, even while this object's settings lock is held.
        self._grinding_profile = (None, None, 0)
        self._disc_adjustments = (None, None, None)

    def disc_adjustments(self, task_id, default_ratio, default_pillar_rpm):
        owner, ratio, pillar_rpm = self._disc_adjustments
        if owner != task_id:
            return default_ratio, default_pillar_rpm
        return (default_ratio if ratio is None else ratio,
                default_pillar_rpm if pillar_rpm is None else pillar_rpm)

    def grinding_profile(self, task_id, default_rpm):
        owner, rpm, epoch = self._grinding_profile
        return (rpm if owner == task_id and rpm is not None else default_rpm), epoch

    @staticmethod
    def _require_task(node, task_id):
        if not task_id or task_id != node.task_config.task_id:
            raise ValueError("Task changed; refresh runtime settings")
        if node.state not in (SchedulerState.RUNNING, SchedulerState.PAUSED):
            raise ValueError("Runtime settings require a running or paused task")

    def disc_speed(self, task_id, default):
        with self._lock:
            return self._disc_speed if self._task_id == task_id and self._disc_speed is not None else default

    def execute(self, node, task_id, run_speed=None, disc_speed=None, *,
                disc_uturn_speed_ratio=None, pillar_low_speed_rpm=None):
        with self._lock:
            self._require_task(node, task_id)
            if node._navigation_speed_reconfigure_parameter != "desired_linear_vel":
                raise ValueError("Task runtime speed currently requires the RPP controller")
            rpp = node._read_rpp_settings()
            speed_limit = min(float(node._max_chassis_run_speed), float(rpp["max_linear_vel"]))
            rpm_limit = int(node._task_runtime_max_disc_speed_rpm)
            if not math.isfinite(speed_limit) or speed_limit <= 0:
                raise ValueError("Navigation speed limit unavailable")
            if run_speed is not None and (not math.isfinite(run_speed) or not 0 < run_speed <= speed_limit):
                raise ValueError("Run speed must be positive and within the navigation limit")
            if disc_speed is not None and not 0 <= disc_speed <= rpm_limit:
                raise ValueError("Disc speed is outside the configured limit")
            control = getattr(node, "_disc_control", None)
            if control is not None and control.waiting and disc_speed == 0:
                raise ValueError("起转核验中，请先暂停任务再将转速设为零")
            default_ratio = node._disc_uturn_speed_ratio
            pillar = getattr(node, "_pillar_grinding", None)
            pillar_settings = pillar.settings if getattr(node, "_pillar_control_enabled", False) else None
            min_pillar_rpm = pillar_settings.rpm_tolerance + 1 if pillar_settings is not None else None
            if disc_uturn_speed_ratio is not None and not 0 < disc_uturn_speed_ratio <= 1:
                raise ValueError("U-turn disc speed ratio must be greater than 0 and no greater than 1")
            if pillar_low_speed_rpm is not None:
                if min_pillar_rpm is None:
                    raise ValueError("Pillar low-speed control is disabled")
                if not min_pillar_rpm <= pillar_low_speed_rpm <= rpm_limit:
                    raise ValueError("Pillar low speed is outside the configured limit")
            previous_speed = float(rpp["desired_linear_vel"])
            previous_rpm = self.disc_speed(task_id, node._chassis_settings["disc_speed_rpm"])
            epoch = self._grinding_profile[2]
            if ((run_speed is not None and run_speed != previous_speed)
                    or (disc_speed is not None and int(disc_speed) != previous_rpm)):
                epoch += 1
                self._grinding_profile = (self._task_id, self._disc_speed, epoch)
            if run_speed is not None:
                original = float(rpp["desired_linear_vel"])
                previous_restore = self._restore_speed
                # Record rollback before dynamic_reconfigure: timeout may follow partial application.
                if self._restore_speed is None:
                    self._restore_speed = original
                try:
                    applied = node._apply_rpp_settings({"desired_linear_vel": float(run_speed)})
                    effective = float(applied["desired_linear_vel"])
                    if not math.isfinite(effective) or not 0 < effective <= speed_limit:
                        raise RuntimeError("Controller returned an invalid effective speed")
                    self._require_task(node, task_id)
                except Exception:
                    if node.state in (SchedulerState.RUNNING, SchedulerState.PAUSED) and node.task_config.task_id == task_id:
                        node._apply_rpp_settings({"desired_linear_vel": original})
                        self._restore_speed = previous_restore
                    else:
                        self.clear(node)
                    raise
                rpp["desired_linear_vel"] = effective
            self._require_task(node, task_id)
            if run_speed is not None or disc_speed is not None:
                self._task_id = task_id
            if disc_speed is not None:
                self._disc_speed = int(disc_speed)
            self._grinding_profile = (self._task_id, self._disc_speed, epoch)
            owner, ratio, pillar_rpm = self._disc_adjustments
            if disc_uturn_speed_ratio is not None or pillar_low_speed_rpm is not None:
                if owner != task_id:
                    ratio = pillar_rpm = None
                self._disc_adjustments = (
                    task_id, ratio if disc_uturn_speed_ratio is None else disc_uturn_speed_ratio,
                    pillar_rpm if pillar_low_speed_rpm is None else pillar_low_speed_rpm,
                )
            effective_rpm = self.disc_speed(task_id, node._chassis_settings["disc_speed_rpm"])
            if disc_speed is not None or disc_uturn_speed_ratio is not None:
                # Cover setpoint changes must not replace transition-path RPM or re-enable the disc.
                if node.state == SchedulerState.RUNNING and node._disc_auto_cover_desired:
                    node._publish_task_runtime_disc_speed(effective_rpm)
            effective_ratio, effective_pillar_rpm = self.disc_adjustments(
                task_id, default_ratio, pillar_settings.low_rpm if pillar_settings is not None else None)
            result = {
                "run_speed": float(rpp["desired_linear_vel"]),
                "disc_speed_rpm": effective_rpm,
                "disc_uturn_speed_ratio": effective_ratio,
                "max_run_speed": speed_limit,
                "max_disc_speed_rpm": rpm_limit,
            }
            if min_pillar_rpm is not None:
                result.update(pillar_low_speed_rpm=effective_pillar_rpm, min_pillar_low_speed_rpm=min_pillar_rpm)
            return result

    def clear(self, node):
        with self._lock:
            changed = self._disc_speed is not None or self._restore_speed is not None
            self._grinding_profile = (None, None, self._grinding_profile[2] + int(changed))
            self._task_id = None
            self._disc_speed = None
            self._disc_adjustments = (None, None, None)
            if self._restore_speed is not None:
                node._apply_rpp_settings({"desired_linear_vel": self._restore_speed})
                self._restore_speed = None

    def apply_region_base_speed(self, node):
        """An explicit task override keeps priority; restore to the new region later."""
        with self._lock:
            if self._task_id == node.task_config.task_id and self._restore_speed is not None:
                self._restore_speed = node._execution_run_speed()
                return True
            return node._apply_execution_speed_limit()
