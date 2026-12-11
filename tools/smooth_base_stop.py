"""Feedback speed envelope for terminal base approach."""

from dataclasses import dataclass
import math


@dataclass
class SmoothBaseStop:
    cruise: float = .25
    latency_s: float = .21
    min_deceleration_m_s2: float = .60
    reaction_reserve_s: float = .10
    footprint_reserve_m: float = .01
    stop_tolerance_m: float = .002
    stopped: bool = False

    def __post_init__(self):
        for value in (self.cruise, self.min_deceleration_m_s2, self.stop_tolerance_m):
            if not math.isfinite(value) or value <= 0:
                raise ValueError('Invalid terminal brake setting')
        for value in (self.latency_s, self.reaction_reserve_s, self.footprint_reserve_m):
            if not math.isfinite(value) or value < 0:
                raise ValueError('Invalid terminal brake reserve')

    @staticmethod
    def require_fresh_state(age_s):
        if not math.isfinite(age_s) or not 0 <= age_s <= .5:
            raise RuntimeError('Scene telemetry stale for base braking')

    def stopping_distance(self, speed, state_age_s):
        reaction_time = self.latency_s + self.reaction_reserve_s + state_age_s
        return speed * reaction_time + speed**2 / (2 * self.min_deceleration_m_s2)

    def step(self, remaining, measured_speed, *, state_age_s, footprint_clearance_m=None):
        self.require_fresh_state(state_age_s)
        if not math.isfinite(remaining) or not math.isfinite(measured_speed):
            raise ValueError('Invalid base braking state')
        if footprint_clearance_m is not None and (
                not math.isfinite(footprint_clearance_m) or footprint_clearance_m < 0):
            raise ValueError('Invalid footprint clearance')
        if self.stopped:
            return 0.
        if remaining < -self.stop_tolerance_m:
            raise RuntimeError('Base passed the terminal stop tolerance')
        if remaining <= self.stop_tolerance_m:
            self.stopped = abs(measured_speed) < .01
            return 0.

        distance = remaining
        if footprint_clearance_m is not None:
            distance = min(distance, footprint_clearance_m - self.footprint_reserve_m)
        offset = self.min_deceleration_m_s2 * (self.latency_s + self.reaction_reserve_s + state_age_s)
        limit = min(self.cruise, math.sqrt(offset**2 + 2 * self.min_deceleration_m_s2
                                          * max(0., distance)) - offset)
        # If measured motion already exceeds the envelope, request a lower
        # speed to close the tracking error. The footprint guard still runs.
        return max(0., limit - max(0., measured_speed - limit))
