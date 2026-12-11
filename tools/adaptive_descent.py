"""Feedback pacing for the shared arm/torso descent trajectory."""
from dataclasses import dataclass
import math


@dataclass
class AdaptiveDescentClock:
    duration_s: float
    joint_slow_rad: float
    joint_hold_rad: float
    xy_slow_m: float
    xy_hold_m: float
    feedback_timeout_s: float
    max_phase_step_s: float
    rate_rise_per_s: float
    phase_time_s: float = 0.
    rate: float = 0.
    feedback_time: float = float('-inf')
    requested_rate: float = 0.
    paused: bool = False
    settled: bool = False
    last_source_time: float = 0.

    def __post_init__(self):
        if not (0 < self.joint_slow_rad < self.joint_hold_rad
                and 0 < self.xy_slow_m < self.xy_hold_m < .008
                and 0 < self.feedback_timeout_s <= .5
                and all(math.isfinite(x) and x > 0 for x in
                        (self.duration_s, self.max_phase_step_s, self.rate_rise_per_s,
                         self.joint_hold_rad))):
            raise ValueError('Invalid adaptive descent timing limits')

    def observe(self, joint_error_rad, xy_error_m, request_time, target_phase_s):
        if request_time <= self.feedback_time:
            return
        if not all(math.isfinite(x) and x >= 0 for x in (joint_error_rad, xy_error_m)):
            raise ValueError('Invalid descent feedback')
        self.feedback_time = request_time
        joint = (joint_error_rad - self.joint_slow_rad) / (self.joint_hold_rad - self.joint_slow_rad)
        xy = (xy_error_m - self.xy_slow_m) / (self.xy_hold_m - self.xy_slow_m)
        severity = max(joint, xy)
        if severity >= 1.:
            self.paused = True
        elif severity <= 0.:
            self.paused = False
        self.requested_rate = 0. if self.paused else min(1., 1. - severity)
        self.settled = target_phase_s >= self.duration_s and severity <= 0.

    def advance(self, source_elapsed_s, now):
        dt = min(self.max_phase_step_s, max(0., source_elapsed_s - self.last_source_time))
        self.last_source_time = max(self.last_source_time, source_elapsed_s)
        if not 0 <= now - self.feedback_time <= self.feedback_timeout_s:
            self.rate = 0.
            return self.phase_time_s
        self.rate = min(self.requested_rate, self.rate + dt * self.rate_rise_per_s)
        self.phase_time_s = min(self.duration_s, self.phase_time_s + dt * self.rate)
        return self.phase_time_s

    def finished(self, now):
        return (self.phase_time_s >= self.duration_s and self.settled
                and 0 <= now - self.feedback_time <= self.feedback_timeout_s)
