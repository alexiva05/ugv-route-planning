"""Backend-independent commands, limits, and differential drive mixing.

Positive forward is the robot's local front; positive yaw turns CCW.
Commands use the stage-3 calibrated *command* scale, not actual chassis
velocities. Do not send these numbers directly to a real motor driver.
The module has no dependency on Isaac, ROS, or accelerators.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Protocol


def clamp(value: float, low: float, high: float) -> float:
    return min(high, max(low, value))


def approach(value: float, target: float, step: float) -> float:
    return value + clamp(target - value, -step, step)


@dataclass(frozen=True)
class MotionCommand:
    """Nominal forward/yaw command in m/s and rad/s; actual motion may differ."""

    forward_mps: float = 0.0
    yaw_rad_s: float = 0.0

    def __post_init__(self):
        if not (math.isfinite(self.forward_mps) and math.isfinite(self.yaw_rad_s)):
            raise ValueError("Motion command must contain finite values")

    @property
    def stopped(self) -> bool:
        return abs(self.forward_mps) < 1e-9 and abs(self.yaw_rad_s) < 1e-9


ZERO_MOTION = MotionCommand()


@dataclass(frozen=True)
class TrackCommand:
    """Stage-3 surface velocity commands for the positive/negative X bodies."""

    pos_x_mps: float = 0.0
    neg_x_mps: float = 0.0

    def __post_init__(self):
        if not (math.isfinite(self.pos_x_mps) and math.isfinite(self.neg_x_mps)):
            raise ValueError("Track command must contain finite values")


ZERO_TRACKS = TrackCommand()


@dataclass(frozen=True)
class DriveProfile:
    """Historic calibrated stage-3 settings, not measured real motor limits."""

    track_spacing_m: float = 0.80
    max_forward_mps: float = 0.225
    max_yaw_rad_s: float = 0.375
    forward_slew_mps2: float = 0.25
    yaw_slew_rad_s2: float = 0.50

    def __post_init__(self):
        for value in (self.track_spacing_m, self.max_forward_mps,
                      self.max_yaw_rad_s, self.forward_slew_mps2,
                      self.yaw_slew_rad_s2):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("Drive profile values must be finite and positive")

    def limit(self, command: MotionCommand) -> MotionCommand:
        return MotionCommand(
            clamp(command.forward_mps, -self.max_forward_mps, self.max_forward_mps),
            clamp(command.yaw_rad_s, -self.max_yaw_rad_s, self.max_yaw_rad_s),
        )

    def mix(self, command: MotionCommand) -> TrackCommand:
        """Mix an already limited, ramped body command into both tracks."""
        w = (self.track_spacing_m / 2) * command.yaw_rad_s
        return TrackCommand(command.forward_mps + w, command.forward_mps - w)


STAGE3_PROFILE = DriveProfile()


class TrackBackend(Protocol):
    """Output adapter. Implementations must write both commands or raise."""

    def write(self, command: TrackCommand) -> None: ...


class MemoryTrackBackend:
    """Explicit offline/mock backend: holds the most recent track command."""

    def __init__(self):
        self.last = ZERO_TRACKS

    def write(self, command: TrackCommand) -> None:
        self.last = command


class DifferentialDrive:
    """Single stateful boundary for controller/RL/teleoperation commands.

    step() limits and ramps commands using simulation time. stop() immediately
    writes zero, bypassing slew for an abort. A failed write is latched until
    stop() successfully zeros both tracks; a failure cannot silently advance
    the controller state. No ROS command timeout or real E-stop is implemented.
    """

    def __init__(self, backend: TrackBackend, profile: DriveProfile = STAGE3_PROFILE):
        self.backend = backend
        self.profile = profile
        self._current = ZERO_MOTION
        self._faulted = False

    @property
    def current(self) -> MotionCommand:
        """Last successfully applied nominal body command (not odometry)."""
        return self._current

    @property
    def faulted(self) -> bool:
        return self._faulted

    def step(self, target: MotionCommand, dt: float) -> TrackCommand:
        if self._faulted:
            raise RuntimeError("Drive is faulted; explicitly stop before reuse")
        try:
            if not isinstance(target, MotionCommand):
                raise TypeError("Expected MotionCommand")
            if not math.isfinite(dt) or dt <= 0:
                raise ValueError("Control dt must be finite and positive")
            target = self.profile.limit(target)
            applied = MotionCommand(
                approach(self.current.forward_mps, target.forward_mps,
                         self.profile.forward_slew_mps2 * dt),
                approach(self.current.yaw_rad_s, target.yaw_rad_s,
                         self.profile.yaw_slew_rad_s2 * dt),
            )
            tracks = self.profile.mix(applied)
            self.backend.write(tracks)
        except Exception as exc:
            self._faulted = True
            try:
                self.backend.write(ZERO_TRACKS)
                self._current = ZERO_MOTION
            except Exception as stop_exc:
                raise RuntimeError(
                    f"Drive update failed ({exc}); zero command also failed: {stop_exc}"
                ) from stop_exc
            raise
        self._current = applied
        return tracks

    def stop(self) -> TrackCommand:
        """Immediate zero output; an explicit successful stop clears the latch."""
        try:
            self.backend.write(ZERO_TRACKS)
        except Exception:
            self._faulted = True
            raise
        self._current = ZERO_MOTION
        self._faulted = False
        return ZERO_TRACKS
