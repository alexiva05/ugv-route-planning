"""Prescribed motion for one compact obstacle. Truth stays outside navigation."""
import csv
import json
import math
from dataclasses import asdict, dataclass

from ..localization.odometry import DT
from ..sensors.lidar import DIRECTIONS, MOUNT
from ..sensors.recording import read_scans
from ..simulation.pose import rotate
from .lidar_edges import FIELD, surface_paths
from .obstacles import FIXTURES
from .route_suite import Case, lane_observations


@dataclass(frozen=True)
class Crossing:
    mode: str
    start_s: float = 5.0
    duration_s: float = 8.0
    travel_m: float = 1.28

    def position(self, t):
        x, y = FIXTURES["lane"]
        if self.mode == "crossing":
            y -= self.travel_m * min(1., max(0., (t-self.start_s)/self.duration_s))
        elif self.mode != "fixed":
            raise ValueError("Unknown motion")
        return x, y, .35


CROSSING_CASES = tuple(
    Case(mode, "lane", "lane", "wait", ("detected", "waiting", "obstacle_stop"),
         expected_status="obstacle_stop") for mode in ("fixed", "crossing")
)


def positions(run, mode, steps):
    """Check all rigid-body readings against the imposed trajectory, including both holds."""
    motion = Crossing(mode)
    if json.loads((run/"metadata.json").read_text())["lane_motion"] != asdict(motion):
        raise ValueError("Unexpected crossing parameters")
    data = []
    with (run/"cylinder.csv").open(newline="") as stream:
        for i, row in enumerate(csv.DictReader(stream), 1):
            xyz = [float(row[k]) for k in ("x_m", "y_m", "z_m")]
            if int(row["step"]) != i or not math.dist(xyz, motion.position(i*DT)) < 1e-5:
                raise ValueError(f"Incorrect cylinder position at step {i}")
            data.append(xyz[:2])
    if len(data) != steps or steps*DT <= motion.start_s+motion.duration_s:
        raise ValueError("Incomplete crossing log")
    return data


def radial_errors(scan, paths, center, radius):
    """Cylinder hits should lie on the measured sidewall at the same simulated instant."""
    q = scan.truth[3:]
    offset = rotate(q, MOUNT)
    for i, path in enumerate(paths):
        if path == FIELD+"TestBarrel":
            ray = rotate(q, DIRECTIONS[i])
            point = [scan.truth[k]+offset[k]+scan.ranges_m[i]*ray[k] for k in (0, 1)]
            yield abs(math.dist(point, center)-radius)


def check_crossing(run, case, record):
    record["cylinder_scans"] = lane_observations(run, case)
    data = positions(run, case.name, record["verified_commands"])
    record["start_xy_m"], record["end_xy_m"] = data[0], data[-1]
    radius = record["settings"]["obstacle_response"]["physical_obstacle"]["radius"]
    with (run/"scans.jsonl").open() as stream, (run/"surfaces.jsonl").open() as surfaces:
        for scan in read_scans(stream):
            step = round(scan.stamp_ns*1e-9/DT)
            errors = radial_errors(scan, surface_paths(scan, surfaces), data[step-1], radius)
            if not max(errors, default=math.inf) <= .001:
                raise ValueError(f"Inconsistent cylinder returns at step {step}")
    events = record["navigation_events"]
    if not record["passed"]:
        raise ValueError(f"Unexpected stop sequence in {case.name}")
    detected, waiting, *_, end = events
    if (not 5e9 < detected["stamp_ns"] < waiting["stamp_ns"] < 9e9
            or end["stamp_ns"]-waiting["stamp_ns"] != 10e9):
        raise ValueError("Expected standstill before crossing and ten seconds of waiting")
    with (run/"gyro.csv").open(newline="") as stream:
        for row in csv.DictReader(stream):
            if (int(row["stamp_ns"]) >= waiting["stamp_ns"] and
                    (float(row["forward_command_mps"]) or float(row["yaw_command_rad_s"]))):
                raise ValueError("Unexpected motion command during wait")


def validate_crossing(records):
    if set(records) != {"fixed", "crossing"}:
        raise ValueError("Incomplete crossing pair")
    a, b = records["fixed"], records["crossing"]
    if not (a["passed"] and b["passed"]) or any(a[k] != b[k] for k in
            ("code_sha256", "settings", "initial_plan_sha256", "field_sha256", "start_xy_m")):
        raise ValueError("Inconsistent crossing inputs or outcome")
