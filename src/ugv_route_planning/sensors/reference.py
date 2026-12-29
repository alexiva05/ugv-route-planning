"""Planar reference for testing transport without Isaac. Ignores height, tilt and self."""
import csv
import math

from .lidar import PERIOD_NS, acquire
from .recording import ScanWriter


def intersection(obstacle, origin, direction, limit):
    x, y = origin[0]-obstacle.center[0], origin[1]-obstacle.center[1]
    dx, dy = direction[:2]
    if obstacle.kind == "circle":
        # Unit XY direction. Squared distance from the infinite line to the centre.
        delta = obstacle.radius**2 - (x*dy-y*dx)**2
        if delta < 0:
            return None
        along = -(x*dx+y*dy)
        near, far = along-math.sqrt(delta), along+math.sqrt(delta)
    else:
        near, far = 0.0, limit
        for offset, speed, size in zip((x, y), (dx, dy), obstacle.size):
            if abs(speed) < 1e-12:
                if abs(offset) > size/2:
                    return None
                continue
            mid, half = -offset/speed, size/(2*abs(speed))
            near, far = max(near, mid-half), min(far, mid+half)
    return max(0.0, near) if max(0.0, near) <= min(far, limit) else None


def reference_raycast(scenario):
    def cast(origin, direction, limit):
        hits = (intersection(o, origin, direction, limit) for o in scenario.obstacles)
        return min((d for d in hits if d is not None), default=None)
    return cast


def synthesize(scenario, trajectory, stream):
    """Reuse the 10 Hz rows only. A shorter terminal step is not a new scan."""
    writer = ScanWriter(stream, "analytic_xy")
    cast = reference_raycast(scenario)
    last = -1
    for i, row in enumerate(csv.DictReader(trajectory)):
        stamp = round(float(row["sim_s"]) * 1e9)
        if stamp <= last or (i == 0 and stamp != 0) or (i and last % PERIOD_NS):
            raise ValueError("Expected 10 Hz trajectory from t=0 with optional final partial step")
        last = stamp
        if stamp == 0:
            continue
        if stamp % PERIOD_NS:
            if stamp >= (writer.count+1)*PERIOD_NS:
                raise ValueError("Missing trajectory sample")
            continue
        x, y, yaw = (float(row[k]) for k in ("x_m", "y_m", "heading_rad"))
        truth = (x, y, 0.0, 0.0, 0.0, math.sin(yaw/2), math.cos(yaw/2))
        writer.append(acquire(stamp, truth, cast))
    return writer.finish()
