#!/usr/bin/env python3
"""Measure waypoint distances on a recorded trajectory without changing drive commands."""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.control.path_follower import Follower
from ugv_route_planning.experiments.sensor_replay import read_run
from ugv_route_planning.planning.astar import plan_route
from ugv_route_planning.planning.scenario import Scenario


def measure(frames, final_xy, targets, tolerance):
    """Check distance only. Entering a disk does not imply the drive has stopped."""
    if not targets:
        raise ValueError("Missing target waypoints")
    minima = [math.inf] * len(targets)
    actual = [math.inf] * len(targets)
    matched = total = 0
    peak = squared = 0.0
    for frame in frames:
        if frame.odom is None:
            continue
        pose = frame.odom.pose
        xy = (pose.x, pose.y)
        total += 1
        for i, target in enumerate(targets):
            minima[i] = min(minima[i], math.dist(xy, target))
        if frame.scan is None:
            continue
        truth = frame.scan.truth[:2]
        for i, target in enumerate(targets):
            actual[i] = min(actual[i], math.dist(truth, target))
        error = math.dist(xy, truth)
        peak = max(peak, error)
        squared += error**2
        matched += 1
    if not total or not all(map(math.isfinite, final_xy)):
        raise ValueError("Missing odometry or invalid final reference")
    # Include the last partial LiDAR interval exactly once, as in gyro_calibration.
    if frame.scan is None:
        for i, target in enumerate(targets):
            actual[i] = min(actual[i], math.dist(final_xy, target))
        error = math.dist(xy, final_xy)
        peak = max(peak, error)
        squared += error**2
        matched += 1
    elif tuple(final_xy) != frame.scan.truth[:2]:
        raise ValueError("Last scan differs from final pose")
    return dict(odometry_samples=total, matched_samples=matched,
                rmse_xy_m=math.sqrt(squared / matched), max_error_m=peak,
                distance_threshold_m=tolerance,
                targets=[dict(xy_m=target, min_physx_m=a, min_odom_m=b,
                              odom_entered_radius=b <= tolerance)
                         for target, a, b in zip(targets, actual, minima)])


def audit(run):
    scenario = Scenario.load(run/"scene_copy/scenario.json")
    plan = json.loads((run/"plan.json").read_text())
    points = plan_route(scenario, plan["resolution_m"]).waypoints
    if list(map(list, points)) != plan["waypoints_xy_m"]:
        raise ValueError("Recorded waypoints differ from A* on the saved scenario")
    result = json.loads((run/"result.json").read_text())
    return measure(read_run(run), result["final_pose"][:2], points[1:],
                   Follower(points).waypoint_tolerance)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    print(json.dumps(audit(args.run), indent=2, allow_nan=False))
