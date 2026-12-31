"""Comparable measurements for complete, audited Agro Field v1 groups."""
import csv
import json
import math
from itertools import islice

from ..localization.odometry import HZ
from ..localization.scan_stability import check_window
from ..planning.local_map import route_margin
from ..sensors.lidar import RATE_HZ
from ..sensors.recording import read_scans
from .crossing import CROSSING_CASES, TRACK_CASES
from .route_suite import CASES, LANE_CASES, NOISE_CASES, measure

SUITES = dict(routes=CASES, noise=NOISE_CASES, lane=LANE_CASES,
              crossing=CROSSING_CASES, tracking=TRACK_CASES)


def path_errors(rows, points, events, steps):
    """Distance to the plan in effect during each 60 Hz interval after calibration."""
    replans = iter(e for e in events if e["action"] == "replanned")
    change = next(replans, None)
    square = peak = 0.
    count = 0
    for step, row in enumerate(rows, HZ):
        stamp = int(row["stamp_ns"])
        if stamp != round(step / HZ * 1e9):
            raise ValueError("Invalid truth clock")
        if step == HZ:
            continue
        while change and change["stamp_ns"] < stamp:
            points = change["waypoints_xy_m"]
            change = next(replans, None)
        xy = float(row["physx_x_m"]), float(row["physx_y_m"])
        distance = route_margin(points, xy, 0.)
        if not math.isfinite(distance):
            raise ValueError("Invalid path error")
        square += distance**2
        peak = max(peak, distance)
        count += 1
    if not count or count != steps-HZ or change:
        raise ValueError("Incomplete trajectory or plan history")
    return dict(path_rmse_m=math.sqrt(square/count), path_max_m=peak, samples=count)


def score_group(folder):
    suite = folder.name.split("-v1-")[0]
    if suite not in SUITES:
        raise ValueError(f"Unknown v1 suite {folder}")
    cases = SUITES[suite]
    saved = json.loads((folder/"audit.json").read_text())
    if set(saved) != {case.name for case in cases}:
        raise ValueError(f"Incomplete group {folder}")
    rows = []
    for case in cases:
        previous = saved[case.name]
        run, = (folder/case.name).glob("*Z")
        score = measure(run, case, folder/(case.route+".json"))
        code = int((folder/(case.name+".exit")).read_text())
        score["passed"] &= code == int(case.expected_status != "goal_reached")
        if any(previous[key] != score[key] for key in score.keys() & previous.keys()):
            raise ValueError(f"Audit mismatch in {run}")
        meta = json.loads((run/"metadata.json").read_text())
        plan = json.loads((run/"plan.json").read_text())
        events = score["navigation_events"]
        with (run/"odometry.csv").open(newline="") as stream:
            errors = path_errors(csv.DictReader(stream), plan["waypoints_xy_m"], events,
                                 score["verified_commands"])
        with (run/"scans.jsonl").open() as stream:
            stability = check_window([(s.stamp_ns, s.ranges_m)
                                      for s in islice(read_scans(stream), RATE_HZ)])
        reached = score["status"] == "goal_reached" and score["goal_error_m"] <= meta["goal_radius_m"]
        rows.append(dict(group=folder.name, case=case.name, run=run.name, route=case.route,
                         initial_plan_sha256=score["initial_plan_sha256"],
                         response=case.response, sim_seed=meta["seed"], noise_seed=case.noise_seed,
                         expected=case.expected_status, status=score["status"], passed=score["passed"],
                         reached=reached, field_steps=score["field_steps"], steps=score["verified_commands"],
                         elapsed_s=score["elapsed_s"], travelled_m=score["travelled_m"],
                         final_distance_m=score["goal_error_m"], min_clearance_m=score["min_clearance_m"],
                         odometry_rmse_m=score["odometry_rmse_m"], switches_outside=score["switches_outside"],
                         replans=sum(e["action"] == "replanned" for e in events),
                         detections=sum(e["action"] == "detected" for e in events),
                         calibration_scan=stability, **errors))
    return rows


def summarize(rows):
    if not rows or len({row["run"] for row in rows}) != len(rows):
        raise ValueError("Empty suite or repeated run ID")
    goals = [row for row in rows if row["expected"] == "goal_reached"]
    holds = [row for row in rows if row["expected"] == "obstacle_stop"]
    return dict(runs=len(rows), passed=sum(r["passed"] for r in rows),
                goal_trials=len(goals), goals_reached=sum(r["reached"] for r in goals),
                stop_trials=len(holds), stops_verified=sum(r["passed"] for r in holds),
                steps=sum(r["steps"] for r in rows), field_steps=sum(r["field_steps"] for r in rows))
