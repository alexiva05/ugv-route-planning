"""Instantaneous planar scan v1. All distances in metres, all times in simulation ns."""
import math
from dataclasses import dataclass

from ..simulation.pose import rotate

SCHEMA = "ugv.planar_scan.v1"
WORLD_FRAME = "sim_world"
BASE_FRAME = "sim_base_link"
SCAN_FRAME = "sim_laser"
RATE_HZ = 10
PERIOD_NS = 1_000_000_000 // RATE_HZ
BEAMS = 360
ANGLE_MIN = -math.pi
ANGLE_STEP = math.tau / BEAMS
RANGE_MIN = 0.1
RANGE_MAX = 40.0
# Virtual section through the beds, NOT a measured MID-360 mounting transform.
MOUNT = (0.0, 0.0, 0.15)
DIRECTIONS = tuple((math.cos(ANGLE_MIN+i*ANGLE_STEP), math.sin(ANGLE_MIN+i*ANGLE_STEP), 0.0)
                   for i in range(BEAMS))


def sample_stride(dt):
    """Require a whole number of steps per scan. Never accumulate float timestamps."""
    if not math.isfinite(dt) or dt <= 0:
        raise ValueError("Invalid physics step")
    stride = round(1 / (RATE_HZ * dt))
    if stride < 1 or not math.isclose(stride * dt, 1/RATE_HZ, rel_tol=1e-6):
        raise ValueError("LiDAR requires an integer number of steps per scan")
    return stride


def ros_base_pose(state):
    """World_T_base in XY + Z + XYZW. ROS forward/left/up = USD +Y/-X/+Z."""
    px, py, pz, x, y, z, w = state
    # Right multiply body quaternion by Rz(+pi/2), preserving roll and pitch.
    q = (x+y, y-x, z+w, w-z)
    norm = math.hypot(*q)
    if not math.isclose(norm, math.sqrt(2), rel_tol=1e-4):
        raise ValueError("Invalid body quaternion")
    return (px, py, pz, *(v/norm for v in q))


@dataclass(frozen=True)
class Scan:
    stamp_ns: int
    truth: tuple[float, ...]
    ranges_m: tuple[float | None, ...]

    def validate(self):
        def finite(x):
            return type(x) in (float, int) and math.isfinite(x)

        if type(self.stamp_ns) is not int or self.stamp_ns <= 0 or self.stamp_ns % PERIOD_NS:
            raise ValueError("Off-grid simulation stamp")
        if (len(self.truth) != 7 or not all(map(finite, self.truth))
                or not math.isclose(math.hypot(*self.truth[3:]), 1.0, abs_tol=1e-6)):
            raise ValueError("Invalid ground truth pose")
        if len(self.ranges_m) != BEAMS or any(
            r is not None and not (finite(r) and RANGE_MIN <= r <= RANGE_MAX)
            for r in self.ranges_m
        ):
            raise ValueError("Invalid scan ranges")


def acquire(stamp_ns, truth, cast):
    """Cast in world coordinates. Missing/out-of-band returns are JSON null."""
    q = truth[3:]
    origin = tuple(v + d for v, d in zip(truth[:3], rotate(q, MOUNT)))
    ranges = []
    for direction in DIRECTIONS:
        r = cast(origin, rotate(q, direction), RANGE_MAX)
        if r is not None and (not math.isfinite(r) or r < 0):
            raise ValueError("Invalid ray distance")
        ranges.append(r if r is not None and RANGE_MIN <= r <= RANGE_MAX else None)
    scan = Scan(stamp_ns, truth, tuple(ranges))
    scan.validate()
    return scan
