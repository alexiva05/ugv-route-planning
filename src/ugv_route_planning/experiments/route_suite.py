"""Paired, deterministic v1 turn tests with independently checked contact coverage."""
import csv
import json
import math
from dataclasses import asdict, dataclass, replace
from itertools import islice
from statistics import fmean, stdev

from ..localization.odometry import DT, HZ
from .contact_audit import audit_rows
from .feedback_audit import audit
from .gyro_conditions import PROFILES, z_offsets
from .provenance import sha


@dataclass(frozen=True)
class Case:
    name: str
    route: str
    fixture: str
    response: str
    actions: tuple[str, ...]
    noise_seed: int | None = None
    temporary: bool = False
    expected_status: str = "goal_reached"
    motion: str | None = None


AVOID = ("detected", "replanned")
CASES = (
    Case("east-clear", "east", "clear", "route", ()),
    Case("east-side", "east", "east-side", "route", ("mapped",)),
    Case("east-always", "east", "east-side", "replan", AVOID),
    Case("east-turn", "east", "headland", "route", AVOID),
    Case("west-clear", "west", "clear", "route", ()),
    Case("west-side", "west", "west-side", "route", ("mapped",)),
    Case("west-turn", "west", "west-turn", "route", AVOID),
)

# The bias-only control has no random draws and is shared within each route.
TURNS = tuple(case for case in CASES if case.name.endswith("-turn"))
NOISE_SEEDS = (42, 43, 44, 45, 46)
NOISE_CASES = TURNS + tuple(
    replace(case, name=f"{case.name}-{seed}", noise_seed=seed)
    for seed in NOISE_SEEDS for case in TURNS
)
LANE_CASES = (
    Case("clear", "lane", "clear", "wait", ()),
    Case("static", "lane", "lane", "wait", ("detected", "waiting", "obstacle_stop"),
         expected_status="obstacle_stop"),
    Case("temporary", "lane", "lane", "wait", ("detected", "waiting", "cleared", "resumed"),
         temporary=True),
)


def scenario_data(base, route):
    if route == "east":
        start, yaw, goal = [-1, -3], 0, [1, 0]
    elif route == "west":
        start, yaw, goal = [1, 0], math.pi, [-1, 3]
    elif route == "lane":
        start, yaw, goal = [-5.6, -3], 0, [-1, -3]
    else:
        raise ValueError(f"Unknown route: {route}")
    return dict(base, spawn_xy_m=start, spawn_yaw_rad=yaw, goal_xy_m=goal)


def measure(run, case, scenario_path):
    meta = json.loads((run/"metadata.json").read_text())
    result = json.loads((run/"result.json").read_text())
    cfg = meta["obstacle_response"]
    gyro = meta["gyro_comparison"]
    profile = "baseline" if case.noise_seed is None else "noise"
    expected = dict(profile=profile, gyro_bias_deg_s=0.1, **asdict(PROFILES[profile]),
                    noise_seed=42 if case.noise_seed is None else case.noise_seed)
    if (cfg["mode"] != case.response or cfg["fixture"] != case.fixture
            or sha(run/"scene_copy/scenario.json") != sha(scenario_path)
            or meta["scenario_sha256"] != sha(scenario_path)
            or result["pose_source"] != "odometry" or meta["device_actual"] != "cpu"
            or meta["seed"] != 42 or result["seed"] != 42
            or any(gyro[key] != value for key, value in expected.items())):
        raise ValueError("Unexpected route, fixture or sensor settings")
    for path, digest in meta["code_sha256"].items():
        if sha(run/"code"/path) != digest:
            raise ValueError(f"Inconsistent source snapshot: {path}")
    with (run/"contacts.csv").open(newline="") as stream:
        contacts = audit_rows(stream, meta, result)
    check = audit(run)
    if contacts["steps"] != check["verified_commands"]:
        raise ValueError("Contact and command counts disagree")
    actual = tuple(event["action"] for event in check["navigation_events"])
    if case.response == "track":
        actual = tuple(a for a in actual if a != "tracked")
    if bool(case.motion) != ("lane_motion" in meta):
        raise ValueError("Missing or unexpected cylinder motion")
    if case.motion:
        # Additional occupied disks can be confirmed or cleared during the hold.
        if case.motion != meta["lane_motion"]["mode"]:
            raise ValueError("Unexpected cylinder motion")
        if case.response == "wait":
            actual = actual[:2] + tuple(a for a in actual[2:] if a not in ("detected", "cleared"))
    expected_status = result["status"] == case.expected_status
    if case.expected_status == "goal_reached":
        expected_status &= result["goal_error_m"] <= meta["goal_radius_m"]
    passed = expected_status and contacts["field_steps"] == 0 and actual == case.actions
    return dict(**check, case=case.name, route=case.route, passed=passed, field_steps=contacts["field_steps"],
                noise_seed=case.noise_seed, estimated_bias_deg_s=result["odometry"]["bias_deg_s"],
                switches_outside=sum(s["physx_m"] > meta["waypoint_tolerance_m"] for s in check["switches"]),
                settings={k: meta[k] for k in ("source_sha256", "scenario_sha256", "drive_profile",
                          "goal_radius_m", "waypoint_tolerance_m", "obstacle_response", "odometry",
                          "lidar", "contacts", "timeout_s")},
                elapsed_s=result["elapsed_sim_s"], travelled_m=result["travelled_m"],
                min_clearance_m=result["min_geometric_body_clearance_m"],
                odometry_rmse_m=result["odometry"]["rmse_xy_m"],
                initial_plan_sha256=sha(run/"plan.json"), odometry_sha256=sha(run/"odometry.csv"),
                field_sha256=meta["field_sha256"], code_sha256=meta["code_sha256"])


def validate_pairs(records):
    if set(records) != {case.name for case in CASES}:
        raise ValueError("Incomplete route suite")
    first = records[CASES[0].name]
    for case in CASES:
        record = records[case.name]
        control = records[case.route+"-clear"]
        if (record["initial_plan_sha256"] != control["initial_plan_sha256"]
                or record["field_sha256"] != first["field_sha256"]
                or record["code_sha256"] != first["code_sha256"]):
            raise ValueError(f"Initial plan, field or code differs in {case.name}")
        if case.name.endswith("-side") and record["odometry_sha256"] != control["odometry_sha256"]:
            raise ValueError(f"Path or odometry changed with a side obstacle in {case.name}")
        if not record["passed"]:
            raise ValueError(f"Unexpected navigation outcome in {case.name}")


def calibration_window(run):
    with (run/"gyro.csv").open(newline="") as stream:
        return [float(row["wz_rad_s"]) for row in islice(csv.DictReader(stream), HZ)]


def check_noise(control, measured, seed):
    """During the first second commands are zero, so only sensor noise should differ."""
    offsets = z_offsets(PROFILES["noise"], DT, seed)
    if (len(control) != HZ or len(measured) != HZ or
            any(base + next(offsets) != value for base, value in zip(control, measured))):
        raise ValueError(f"Unexpected gyro calibration samples for seed {seed}")


def noise_summary(records):
    """Keep unsuccessful trials in the denominator and compute within-route differences."""
    if set(records) != {case.name for case in NOISE_CASES}:
        raise ValueError("Incomplete noise sweep")
    first = records[TURNS[0].name]
    for case in NOISE_CASES:
        record = records[case.name]
        control = records[case.route+"-turn"]
        if (record["noise_seed"] != case.noise_seed or record["route"] != case.route
                or record["settings"] != control["settings"]
                or record["initial_plan_sha256"] != control["initial_plan_sha256"]
                or record["field_sha256"] != first["field_sha256"]
                or record["code_sha256"] != first["code_sha256"]):
            raise ValueError(f"Changed inputs in {case.name}")
    if len({r["run"] for r in records.values()}) != len(records):
        raise ValueError("Repeated run ID")
    summary = {}
    for case in TURNS:
        control = records[case.name]
        trials = [records[f"{case.name}-{seed}"] for seed in NOISE_SEEDS]
        metrics = {}
        for key in ("goal_error_m", "odometry_rmse_m", "min_clearance_m", "travelled_m",
                    "elapsed_s", "estimated_bias_deg_s"):
            values = [trial[key] for trial in trials]
            metrics[key] = dict(control=control[key], mean=fmean(values), sample_sd=stdev(values),
                                min=min(values), max=max(values), mean_delta=fmean(values)-control[key])
        summary[case.route] = dict(control=control["run"], control_passed=control["passed"],
                                   seeds=list(NOISE_SEEDS), passed=sum(t["passed"] for t in trials),
                                   field_steps=sum(t["field_steps"] for t in trials),
                                   switches=sum(len(t["switches"]) for t in trials),
                                   switches_outside=sum(t["switches_outside"] for t in trials),
                                   metrics=metrics)
    return summary


def lane_observations(run, case):
    """Check actual first-hit colliders separately from the controller's range-only input."""
    from ..sensors.recording import read_scans
    from .lidar_edges import FIELD, surface_paths

    result = json.loads((run/"result.json").read_text())
    settings = json.loads((run/"metadata.json").read_text())["obstacle_response"]
    removal = 12*HZ if case.temporary else None
    if (settings["remove_after_step"] != removal or result.get("fixture_removed_after_step") != removal
            or settings["max_wait_ns"] != 10_000_000_000):
        raise ValueError("Unexpected lane schedule")
    visible = 0
    with (run/"scans.jsonl").open() as stream, (run/"surfaces.jsonl").open() as surfaces:
        for scan in read_scans(stream):
            seen = FIELD+"TestBarrel" in surface_paths(scan, surfaces)
            if seen:
                visible += 1
            if case.fixture == "clear":
                expected = False
            else:
                expected = not case.temporary or scan.stamp_ns <= 12_000_000_000
            if seen != expected:
                raise ValueError(f"Unexpected cylinder visibility at {scan.stamp_ns}")
        if next(surfaces, None) is not None:
            raise ValueError("Extra surface records")
    return visible


def validate_lane(records):
    if set(records) != {case.name for case in LANE_CASES}:
        raise ValueError("Incomplete lane suite")
    for record in records.values():
        for key in ("initial_plan_sha256", "field_sha256", "code_sha256"):
            if record[key] != records["clear"][key]:
                raise ValueError(f"Changed {key} in lane experiment")
        if not record["passed"]:
            raise ValueError(f"Unexpected outcome in {record['case']}")
    fixed = records["static"]["navigation_events"]
    temporary = records["temporary"]["navigation_events"]
    if (fixed[:2] != temporary[:2] or fixed[1]["stamp_ns"] >= 12_000_000_000
            or fixed[2]["stamp_ns"] - fixed[1]["stamp_ns"] != 10_000_000_000
            or temporary[2]["stamp_ns"] != 12_300_000_000
            or temporary[3]["stamp_ns"] != temporary[2]["stamp_ns"]):
        raise ValueError("Unexpected stop, clearance or restart timing")
