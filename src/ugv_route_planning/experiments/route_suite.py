"""Paired, deterministic v1 turn tests with independently checked contact coverage."""
import json
import math
from dataclasses import dataclass

from .contact_audit import audit_rows
from .feedback_audit import audit
from .provenance import sha


@dataclass(frozen=True)
class Case:
    name: str
    route: str
    fixture: str
    response: str
    actions: tuple[str, ...]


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


def scenario_data(base, route):
    if route == "east":
        start, yaw, goal = [-1, -3], 0, [1, 0]
    elif route == "west":
        start, yaw, goal = [1, 0], math.pi, [-1, 3]
    else:
        raise ValueError(f"Unknown route: {route}")
    return dict(base, spawn_xy_m=start, spawn_yaw_rad=yaw, goal_xy_m=goal)


def measure(run, case, scenario_path):
    meta = json.loads((run/"metadata.json").read_text())
    result = json.loads((run/"result.json").read_text())
    cfg = meta["obstacle_response"]
    if (cfg["mode"] != case.response or cfg["fixture"] != case.fixture
            or sha(run/"scene_copy/scenario.json") != sha(scenario_path)
            or meta["scenario_sha256"] != sha(scenario_path)
            or result["pose_source"] != "odometry" or meta["device_actual"] != "cpu"
            or meta["seed"] != 42 or meta["gyro_comparison"]["gyro_bias_deg_s"] != 0.1
            or meta["gyro_comparison"]["profile"] != "baseline"):
        raise ValueError("Unexpected route, fixture or sensor settings")
    for path, digest in meta["code_sha256"].items():
        if sha(run/"code"/path) != digest:
            raise ValueError(f"Inconsistent source snapshot: {path}")
    with (run/"contacts.csv").open(newline="") as stream:
        contacts = audit_rows(stream, meta, result)
    check = audit(run)
    actual = tuple(event["action"] for event in check["navigation_events"])
    goal_ok = result["status"] == "goal_reached" and result["goal_error_m"] <= meta["goal_radius_m"]
    passed = goal_ok and contacts["field_steps"] == 0 and actual == case.actions
    return dict(**check, case=case.name, route=case.route, passed=passed, field_steps=contacts["field_steps"],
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
