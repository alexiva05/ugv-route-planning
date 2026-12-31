"""Prescribed motion for one compact obstacle. Truth stays outside navigation."""
import csv
import json
import math
from dataclasses import asdict, dataclass, replace

from ..localization.odometry import DT
from ..sensors.lidar import DIRECTIONS, MOUNT
from ..sensors.recording import read_scans
from ..simulation.pose import rotate
from .lidar_edges import FIELD, surface_paths
from .obstacles import FIXTURES
from .route_suite import Case, LANE_CASES, lane_observations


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
         expected_status="obstacle_stop", motion=mode) for mode in ("fixed", "crossing")
)


CONTROLS = (*CROSSING_CASES, next(case for case in LANE_CASES if case.temporary))
TRACK_CASES = CONTROLS + tuple(replace(case, name="track-"+case.name, response="track")
                              for case in CONTROLS)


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
    data = positions(run, case.motion, record["verified_commands"])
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
    detected, waiting, *_, end = [e for e in events if e["action"] != "tracked"]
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


def validate_tracking(records, out):
    """Check ID continuity against measured positions, independent of association."""
    from .feedback_audit import audit
    from .provenance import sha
    from ..sensors.lidar import PERIOD_NS

    if (set(records) != {case.name for case in TRACK_CASES}
            or len({r["run"] for r in records.values()}) != len(TRACK_CASES)):
        raise ValueError("Incomplete or repeated tracking trial")
    validate_crossing({case.name: records[case.name] for case in CROSSING_CASES})
    for case in CONTROLS:
        a, b = records[case.name], records["track-"+case.name]
        left, right = (out/r["case"]/r["run"] for r in (a, b))
        settings = b["settings"]
        expected = dict(a["settings"], obstacle_response=dict(a["settings"]["obstacle_response"], mode="track"))
        if (not a["passed"] or not b["passed"] or settings != expected or
                any(a[k] != b[k] for k in ("code_sha256", "initial_plan_sha256", "field_sha256"))):
            raise ValueError(f"Unpaired tracking inputs or outcome for {case.name}")
        files = ["gyro.csv", "odometry.csv", "scans.jsonl", "surfaces.jsonl", "contacts.csv", "trajectory.csv"]
        if case.motion:
            files.append("cylinder.csv")
        for filename in files:
            if sha(left/filename) != sha(right/filename):
                raise ValueError(f"Tracking changed {filename} in {case.name}")
        events = b["navigation_events"]
        replay = audit(left, replay_mode="track")
        if json.loads(json.dumps(replay["navigation_events"])) != events:
            raise ValueError(f"Recorded wait replay and track feedback differ in {case.name}")
        samples = [e for e in events if e["action"] in ("detected", "tracked")]
        last = 12_000_000_000 if case.temporary else int(b["elapsed_s"]*1e9)
        stamps = range(samples[0]["stamp_ns"], last+1, PERIOD_NS)
        if (len(samples) < 2 or [s["stamp_ns"] for s in samples] != list(stamps)
                or len({s["track_id"] for s in samples}) != 1):
            raise ValueError("Expected one continuous track")
        if case.temporary and (events[-1]["stamp_ns"] != 12_300_000_000 or
                               events[-2]["stamp_ns"] != events[-1]["stamp_ns"]):
            raise ValueError("Unexpected restart time")
        physical = settings["obstacle_response"]["physical_obstacle"]
        data = positions(right, case.motion, b["verified_commands"]) if case.motion else None
        errors = []
        for sample in samples:
            step = round(sample["stamp_ns"]*1e-9/DT)
            truth = data[step-1] if data else physical["center"]
            error = math.dist(sample["center_m"], truth)
            if error + physical["radius"] > sample["radius_m"]:
                raise ValueError(f"Estimated disk misses the cylinder at step {step}")
            errors.append(error)
        b["track_samples"] = len(errors)
        b["max_center_error_m"] = max(errors)
        b["center_rmse_m"] = math.sqrt(sum(x*x for x in errors)/len(errors))
        print(b["case"], len(errors), "samples, center RMSE (m)", b["center_rmse_m"])
