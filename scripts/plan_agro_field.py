#!/usr/bin/env python3
"""Run A* and a clearly-labelled kinematic controller smoke test (not Isaac)."""
import argparse
import csv
import hashlib
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from ugv_route_planning.agro_astar import Follower, Scenario, plan_route, wrap, SOURCE_COMMIT
from ugv_route_planning.drive import DifferentialDrive, MemoryTrackBackend


def run_kinematic(scenario, plan, output, timeout=400.0):
    # Approximate gains from stage-3 forward/turn probes, no physics/contact.
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("timeout must be finite and positive")
    dt = 1/60
    drive = DifferentialDrive(MemoryTrackBackend())
    follower = Follower(plan.waypoints, profile=drive.profile)
    x, y = scenario.start
    heading = scenario.yaw
    elapsed = distance = 0.0
    min_clearance = scenario.center_clearance((x, y)) - scenario.body_radius
    status = "timeout"
    with (output / "kinematic_trajectory.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["sim_s", "x_m", "y_m", "heading_rad", "waypoint_index",
                         "PosX_surface_y_mps", "NegX_surface_y_mps"])
        writer.writerow([0, x, y, heading, follower.index, 0, 0])
        max_steps = max(1, round(timeout / dt))
        for i in range(max_steps):
            tracks = drive.step(follower.target(x, y, heading, drive.current), dt)
            pos, neg = tracks.pos_x_mps, tracks.neg_x_mps
            v = 0.47 * (pos+neg)/2
            w = 0.42 * (pos-neg)/0.8
            prev = (x, y)
            x += v * math.cos(heading+w*dt/2) * dt
            y += v * math.sin(heading+w*dt/2) * dt
            heading = wrap(heading+w*dt)
            elapsed = (i+1)*dt
            distance += math.dist(prev, (x, y))
            min_clearance = min(min_clearance, scenario.center_clearance((x, y)) - scenario.body_radius)
            if not scenario.safe_motion(prev, (x, y)):
                status = "geometric_guard"
            elif follower.done:
                status = "goal_reached" if math.dist((x,y), scenario.goal) <= scenario.goal_radius else "goal_error"
            if i % 6 == 5 or status != "timeout" or i+1 == max_steps:
                writer.writerow([elapsed, x, y, heading, follower.index, pos, neg])
            if status != "timeout":
                break
    return {"mode": "kinematic_smoke_test_NOT_ISAAC", "status": status,
            "success": status == "goal_reached", "physics_executed": False,
            "nominal_forward_gain": 0.47, "nominal_turn_gain": 0.42,
            "elapsed_model_s": elapsed, "travelled_m": distance,
            "final_xy_m": [x,y], "goal_error_m": math.dist((x,y), scenario.goal),
            "min_geometric_body_clearance_m": min_clearance}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", type=Path, default=ROOT/"assets/agro-field-v0/scenario.json")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--resolution", type=float, default=0.1)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    scenario = Scenario.load(args.scenario)
    plan = plan_route(scenario, args.resolution)
    (args.output_dir/"plan.json").write_text(json.dumps(plan.as_dict(scenario), indent=2)+"\n")
    result = run_kinematic(scenario, plan, args.output_dir)
    result["base_commit"] = SOURCE_COMMIT
    result["scenario_sha256"] = hashlib.sha256(args.scenario.read_bytes()).hexdigest()
    (args.output_dir/"result.json").write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps(result, indent=2))
    return 0 if result["success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
