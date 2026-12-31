"""Stage 3 prediction from nominal motion commands, optionally aided by a gyro."""
import math
from dataclasses import dataclass

from ..geometry import wrap

# Same empirical coefficients as the offline kinematic baseline. No fitting on test runs.
FORWARD_GAIN = 0.47
TURN_GAIN = 0.42


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float

    def advance(self, dt, command, gyro_z=None):
        """Integrate one constant twist. Gyro in rad/s, positive around body +Z."""
        omega = TURN_GAIN * command.yaw_rad_s if gyro_z is None else gyro_z
        if not math.isfinite(dt) or dt <= 0 or not math.isfinite(omega):
            raise ValueError("Invalid interval or yaw rate")
        half = omega * dt / 2
        travel = FORWARD_GAIN * command.forward_mps * dt
        if half:
            travel *= math.sin(half) / half
        return Pose2D(self.x + travel * math.cos(self.yaw + half),
                      self.y + travel * math.sin(self.yaw + half),
                      wrap(self.yaw + 2 * half))
