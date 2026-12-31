"""Build offline display data. Never expose collider identities to navigation."""
import csv
import json
import math
from pathlib import Path

from ..sensors.recording import read_scans
from ..simulation.navigation_overlay import scan_geometry
from .provenance import sha


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def single_run(folder):
    runs = list(folder.glob("*Z/result.json"))
    if len(runs) != 1:
        raise ValueError(f"Expected exactly one completed run in {folder}")
    return runs[0].parent


def field(run):
    scenario = run/"scene_copy/scenario.json"
    if sha(scenario) != read(run/"metadata.json")["scenario_sha256"]:
        raise ValueError("Scenario checksum mismatch")
    scene = read(scenario)
    return dict(name=scene["name"], bounds=scene["bounds_xy_m"], objects=scene["non_traversable"],
                points=read(run/"plan.json")["waypoints_xy_m"], goal=scene["goal_radius_m"])


def lidar_review(folder):
    run = single_run(folder)
    data = read(folder/"audit/edges.json")
    if data["run"] != run.name:
        raise ValueError("Wrong audit for this run")
    for name in ("scans.jsonl", "surfaces.jsonl", "trajectory.csv", "scene_copy/scenario.json"):
        if sha(run/name) != data["input_sha256"][name]:
            raise ValueError(f"Audit checksum mismatch for {name}")
    events = data["events"]
    by_stamp = {}
    for event in events:
        by_stamp.setdefault(event["stamp_ns"], []).append(event)
    trail = []
    with (run/"scans.jsonl").open() as stream:
        for scan in read_scans(stream):
            trail.append([round(x, 5) for x in scan.truth[:2]])
            if scan.stamp_ns in by_stamp:
                _, _, hits = scan_geometry(scan, 1)
                for event in by_stamp.pop(scan.stamp_ns):
                    event["hits"] = [[round(x, 5), round(y, 5)] for x, y, _ in hits]
                    event["frame"] = len(trail) - 1
    if by_stamp:
        raise ValueError("Event refers to an absent scan")
    return dict(mode="lidar", field=field(run), trail=trail, **data)


def odometry_series(stream):
    """Decimate to 10 Hz for display, keeping the terminal sample and exact switches."""
    frames, switches = [], []
    previous = None
    for i, row in enumerate(csv.DictReader(stream)):
        stamp = int(row["stamp_ns"])
        if stamp != round((i+60) * (1/60) * 1e9):
            raise ValueError("Unexpected odometry timestamp")
        p = [float(row[f"{source}_{axis}"]) for source in ("physx", "odom")
             for axis in ("x_m", "y_m", "yaw_rad")]
        frame = [stamp/1e9, *p, math.dist(p[:2], p[3:5])]
        index = int(row["waypoint_index"])
        if previous is not None and index != last_index:
            if index != last_index + 1:
                raise ValueError("Unexpected waypoint change")
            switches.append(dict(index=last_index, frame=previous))
        if i % 6 == 0:
            frames.append(frame)
        last_index, previous = index, frame
    if previous is None:
        raise ValueError("Empty odometry log")
    if frames[-1] != previous:
        frames.append(previous)
    return frames, switches


def route_review(folder, mode):
    from .crossing import CROSSING_CASES, positions, validate_crossing
    from .route_suite import CASES, LANE_CASES, NOISE_CASES, noise_summary, validate_lane, validate_pairs
    profiles = {"routes": tuple(c.name for c in CASES),
                "noise": tuple(c.name for c in NOISE_CASES),
                "lane": tuple(c.name for c in LANE_CASES),
                "crossing": tuple(c.name for c in CROSSING_CASES),
                "contacts": ("detour",), "gyro": ("baseline", "noise", "settle-offset", "drift"),
                "obstacles": ("clear", "stop", "detour", "blocked")}[mode]
    audited = mode in ("routes", "noise", "lane", "crossing")
    if audited:
        records = read(folder/"audit.json")
        if mode == "noise":
            summary = noise_summary(records)
        elif mode == "lane":
            validate_lane(records)
        elif mode == "crossing":
            validate_crossing(records)
        else:
            validate_pairs(records)
    runs = []
    base = single_run(folder/profiles[0])
    for profile in profiles:
        run = single_run(folder/profile)
        if audited:
            record = records[profile]
            if mode in ("routes", "noise"):
                base = single_run(folder/(record["route"]+("-turn" if mode == "noise" else "-clear")))
            if (record["run"] != run.name or sha(run/"odometry.csv") != record["odometry_sha256"]
                    or sha(run/"plan.json") != record["initial_plan_sha256"]):
                raise ValueError(f"Audit mismatch for {profile}")
        meta = read(run/"metadata.json")
        result = read(run/"result.json")
        settings = meta["gyro_comparison"]
        if mode in ("lane", "crossing") and (
                record["settings"]["obstacle_response"] != meta["obstacle_response"]
                or record["navigation_events"] != result["navigation_events"]):
            raise ValueError(f"Lane audit mismatch for {profile}")
        if mode == "noise":
            seed = record["noise_seed"]
            if (settings["profile"] != ("noise" if seed is not None else "baseline")
                    or seed is not None and settings["noise_seed"] != seed
                    or record["odometry_rmse_m"] != result["odometry"]["rmse_xy_m"]
                    or record["goal_error_m"] != result["goal_error_m"]
                    or record["field_steps"] != result["contacts"]["field_steps"]):
                raise ValueError(f"Noise audit mismatch for {profile}")
        if (sha(run/"plan.json") != sha(base/"plan.json")
                or meta["scenario_sha256"] != sha(base/"scene_copy/scenario.json")
                or result["pose_source"] != "odometry" or not result["physics_executed"]):
            raise ValueError(f"Unexpected comparison inputs for {profile}")
        if mode == "gyro" and settings["profile"] != profile:
            raise ValueError(f"Wrong gyro profile for {profile}")
        with (run/"odometry.csv").open(newline="") as stream:
            frames, switches = odometry_series(stream)
        if not math.isclose(frames[-1][0], result["elapsed_sim_s"], abs_tol=1e-9):
            raise ValueError("Odometry log and result end times differ")
        runs.append(dict(id=run.name, profile=profile, frames=frames, switches=switches,
                         field=field(run), field_steps=result.get("contacts", {}).get("field_steps"),
                         settings=settings, rmse=result["odometry"]["rmse_xy_m"],
                         tolerance=meta["waypoint_tolerance_m"], goal=result["goal_error_m"],
                         mode=meta.get("obstacle_response"), events=result.get("navigation_events", []),
                         clearance=result["min_geometric_body_clearance_m"], status=result["status"],
                         travelled=result["travelled_m"]))
        if mode in ("lane", "crossing"):
            removal = result.get("fixture_removed_after_step")
            runs[-1].update(removed_s=removal*meta["physics_dt_s"] if removal else None,
                            cylinder_scans=record["cylinder_scans"])
        if mode == "crossing":
            runs[-1]["cylinder"] = positions(run, profile, record["verified_commands"])
    review = dict(mode=mode, field=field(base), runs=runs)
    if mode == "noise":
        review["summary"] = summary
        for item in runs:
            record = records[item["profile"]]
            item.update(route=record["route"], seed=record["noise_seed"],
                        bias=record["estimated_bias_deg_s"])
    if mode == "contacts":
        from .contact_audit import contact_review
        review["contacts"] = contact_review(folder)["runs"]
    return review


def render_page(template: Path, data):
    # Local recordings may contain free text. Never interpret it as HTML.
    payload = json.dumps(data, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    return template.read_text(encoding="utf-8").replace("__REVIEW_DATA__", payload)
