"""Automatic disc policy. All elapsed durations use the monotonic clock."""
import math


class DiscControl:
    def __init__(self, settings):
        self.verify = settings.get("verify_start", False)
        self.timeout = float(settings.get("start_timeout_sec", 12.0))
        self.corner_limit = float(settings.get("corner_idle_limit_sec", 5.0))
        self.tolerance = int(settings.get("rpm_tolerance", 40))
        if (type(self.verify) is not bool or not 0 < self.timeout <= 60
                or not 0 <= self.corner_limit <= 15 or not 0 <= self.tolerance <= 100):
            raise ValueError("Invalid disc_control parameters")
        self.reset()

    def reset(self):
        self.wait_target = None
        self.first_match = None
        self.idle_since = None
        self.failure = ""

    @property
    def waiting(self):
        return self.wait_target is not None

    def arm(self, rpm, stamp, clock):
        self.reset()
        if self.verify and rpm > 0:
            self.wait_target = rpm
            self.command_stamp = stamp
            self.deadline = clock + self.timeout

    def check(self, feedback, clock):
        if not self.waiting:
            return "ready"
        if clock >= self.deadline:
            self.failure = "rpm_timeout" if feedback is not None else "feedback_missing"
            self.wait_target = None
            return self.failure
        if (feedback is None or feedback.stamp <= self.command_stamp
                or feedback.status_stamp is None or feedback.status_stamp <= self.command_stamp
                or feedback.target != self.wait_target or not math.isfinite(feedback.rpm)
                or feedback.rpm <= 0 or abs(feedback.rpm - self.wait_target) > self.tolerance):
            self.first_match = None
            return "waiting"
        # A cached sample seen on two scheduler ticks is still only one sample.
        if self.first_match is None:
            self.first_match = (feedback.stamp, feedback.status_stamp)
        elif feedback.stamp > self.first_match[0] and feedback.status_stamp > self.first_match[1]:
            self.wait_target = None
            return "ready"
        return "waiting"

    def stationary(self, clock, command_moving, wheels, linear_min, angular_min, corner, stale, hold):
        moving = command_moving and not stale
        if wheels["available"]:
            moving = moving and (abs(wheels["linear_mps"]) > linear_min
                                 or abs(wheels["angular_radps"]) > angular_min)
        if moving:
            self.idle_since = None
            return False
        if self.idle_since is None:
            self.idle_since = clock
        limit = max(hold, self.corner_limit) if corner and not stale else hold
        return clock - self.idle_since >= limit

    def mode(self, active, paused, stopped, path_mode, repeat, enabled):
        if paused:
            return self.failure or "paused"
        if not active:
            return "manual" if enabled else "idle"
        if self.waiting:
            return "starting"
        if stopped:
            return "stationary"
        if repeat is not None and repeat.recovery_needed:
            return "restoring" if repeat.restore_started is not None or repeat.hold_started else "repeat"
        return path_mode or "idle"
