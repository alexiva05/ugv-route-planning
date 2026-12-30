"""Causal Stage 3 odometry, shared by simulation and sensor replay."""
import math
from dataclasses import dataclass

from .dead_reckoning import FORWARD_GAIN, Pose2D
from .gyro_bias import stationary_bias

HZ = 60
DT = 1 / HZ
# Simulation-only dispersion guard. Does not detect uniform external rotation.
MAX_STD_RAD_S = math.radians(0.01)


@dataclass(frozen=True)
class Estimate:
    pose: Pose2D
    forward: float
    yaw_rate: float


class CalibratedOdometry:
    def __init__(self, start: Pose2D):
        self._start = start
        self._window = []
        self.bias = None
        self.pose = None

    def step(self, applied, wz):
        """Consume the applied command and raw Z rate for the interval just ended."""
        if not math.isfinite(wz):
            raise ValueError("Invalid gyro sample")
        if self.bias is None:
            if not applied.stopped:
                raise ValueError("Motion during gyro calibration")
            self._window.append((applied, wz))
            if len(self._window) == HZ:
                self.bias = stationary_bias(self._window, max_std_rad_s=MAX_STD_RAD_S)
                # The first command uses the planned start at t=1 s. The first
                # integrated estimate is available one physics step later.
                self.pose = self._start
            return None
        rate = wz - self.bias
        self.pose = self.pose.advance(DT, applied, rate)
        return Estimate(self.pose, FORWARD_GAIN * applied.forward_mps, rate)
