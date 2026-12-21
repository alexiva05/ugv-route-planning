"""Closed-loop point-and-turn follower, independent of Isaac."""
from __future__ import annotations

import math
from dataclasses import dataclass

from ..drive import DriveProfile, MotionCommand, STAGE3_PROFILE, ZERO_MOTION
from ..geometry import Point, clamp, wrap


@dataclass
class Follower:
    """Point-and-turn controller; produces only nominal body commands.

    The actuator boundary owns ramping, mixing and I/O. Pass its last applied
    command to keep the historic stop-before-next-waypoint behavior.
    """
    waypoints: tuple[Point, ...]
    waypoint_tolerance: float = 0.06
    profile: DriveProfile = STAGE3_PROFILE
    index: int = 1

    @property
    def done(self):
        return self.index >= len(self.waypoints)

    def target(self, x, y, heading, applied: MotionCommand) -> MotionCommand:
        if self.done:
            return ZERO_MOTION
        dx, dy = self.waypoints[self.index][0] - x, self.waypoints[self.index][1] - y
        distance = math.hypot(dx, dy)
        if distance <= self.waypoint_tolerance:
            if applied.stopped:
                self.index += 1
            return ZERO_MOTION
        error = wrap(math.atan2(dy, dx) - heading)
        target_w = clamp(2.0 * error, -self.profile.max_yaw_rad_s,
                         self.profile.max_yaw_rad_s)
        target_v = (min(self.profile.max_forward_mps, max(0.06, 0.8 * distance))
                    if abs(error) < 0.16 else 0.0)
        return MotionCommand(target_v, target_w)
