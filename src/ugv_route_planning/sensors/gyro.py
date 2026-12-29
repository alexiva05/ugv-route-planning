"""Ideal simulated gyroscope from successive XYZW rotations. No absolute heading output."""
import math


def body_rates(previous, current, dt):
    """Rotation vector of inverse(previous) * current divided by the sample interval."""
    if not math.isfinite(dt) or dt <= 0:
        raise ValueError("Invalid gyro sample interval")
    for q in (previous, current):
        if not math.isclose(math.hypot(*q), 1.0, abs_tol=1e-5):
            raise ValueError("Gyro requires a unit quaternion")
    x, y, z, w = previous
    a, b, c, d = current
    vx = w*a - x*d - y*c + z*b
    vy = w*b - y*d - z*a + x*c
    vz = w*c - z*d - x*b + y*a
    scalar = w*d + x*a + y*b + z*c
    length = math.hypot(vx, vy, vz)
    if not length:
        return (0.0, 0.0, 0.0)
    angle = 2 * math.atan2(length, abs(scalar))
    scale = math.copysign(angle, scalar) / (length * dt)
    return (vx*scale, vy*scale, vz*scale)
