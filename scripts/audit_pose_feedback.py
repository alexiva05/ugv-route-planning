#!/usr/bin/env python3
"""Replay logged control decisions and measure distances at waypoint switches."""
import argparse
import csv
import json
import math
import sys
from contextlib import ExitStack
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.control.path_follower import Follower
from ugv_route_planning.control.obstacle_response import ObstacleResponse
from ugv_route_planning.drive import DifferentialDrive, MemoryTrackBackend, ZERO_MOTION
from ugv_route_planning.experiments.gyro_calibration import observation
from ugv_route_planning.localization.dead_reckoning import Pose2D
from ugv_route_planning.localization.odometry import CalibratedOdometry, DT, HZ
from ugv_route_planning.planning.scenario import Scenario
from ugv_route_planning.sensors.recording import read_scans


def logged_pose(sample, prefix):
    return tuple(float(sample[f"{prefix}_{key}"]) for key in ("x_m", "y_m", "yaw_rad"))


def audit(run):
    meta = json.loads((run/"metadata.json").read_text())
    result = json.loads((run/"result.json").read_text())
    source = meta["pose_source"]
    if (source not in ("physx", "odometry") or result["pose_source"] != source
            or not result["physics_executed"] or not result["source_scene_unchanged"]
            or meta["physics_dt_s"] != DT or "odometry" not in result):
        raise ValueError(f"Expected a completed 60 Hz feedback log in {run}")
    scenario = Scenario.load(run/"scene_copy/scenario.json")
    plan = json.loads((run/"plan.json").read_text())
    points = plan["waypoints_xy_m"]
    follower = Follower(points, waypoint_tolerance=meta["waypoint_tolerance_m"])
    drive = DifferentialDrive(MemoryTrackBackend())
    estimator = CalibratedOdometry(Pose2D(*scenario.start, scenario.yaw))
    switches = []
    truth = None
    response = None
    with ExitStack() as stack:
        gyro = stack.enter_context((run/"gyro.csv").open(newline=""))
        log = stack.enter_context((run/"odometry.csv").open(newline=""))
        if "obstacle_response" in meta:
            response = ObstacleResponse(scenario, plan["resolution_m"], follower,
                                        meta["obstacle_response"]["mode"])
            scans = read_scans(stack.enter_context((run/"scans.jsonl").open()))
        poses = csv.DictReader(log)
        steps = 0
        for steps, row in enumerate(csv.DictReader(gyro), 1):
            applied, wz = observation(steps, row)
            target = ZERO_MOTION
            if steps > HZ:
                p = estimator.pose
                odom = (p.x, p.y, p.yaw)
                feedback = truth if source == "physx" else odom
                index = follower.index
                if response is None:
                    target = follower.target(*feedback, drive.current)
                else:
                    target = response.target(round((steps-1)*DT*1e9), feedback, drive.current)
                    if follower is not response.follower:
                        follower = response.follower
                        points = follower.waypoints
                        index = follower.index
                if follower.index != index:
                    switches.append(dict(index=index, sim_s=(steps-1)*DT,
                                         physx_m=math.dist(truth[:2], points[index]),
                                         odom_m=math.dist(odom[:2], points[index])))
            drive.step(target, DT)
            if drive.current != applied:
                raise ValueError(f"Applied command mismatch at step {steps}")
            estimator.step(applied, wz)
            if response is not None and steps % 6 == 0:
                scan = next(scans, None)
                if scan is None or scan.stamp_ns != int(row["stamp_ns"]):
                    raise ValueError(f"Missing scan at step {steps}")
                if estimator.pose is not None:
                    p = estimator.pose
                    response.observe(scan.stamp_ns, (p.x, p.y, p.yaw), scan.ranges_m)
            if steps < HZ:
                continue
            sample = next(poses, None)
            p = estimator.pose
            if (sample is None or sample["stamp_ns"] != row["stamp_ns"]
                    or int(sample["waypoint_index"]) != follower.index
                    or (p.x, p.y, p.yaw) != logged_pose(sample, "odom")):
                raise ValueError(f"Feedback log mismatch at step {steps}")
            truth = logged_pose(sample, "physx")
        if response is not None and (next(scans, None) is not None
                or json.loads(json.dumps(response.events)) != result["navigation_events"]
                or response.status is not None and response.status != result["status"]):
            raise ValueError("Navigation event mismatch")
        if (steps <= HZ or next(poses, None) is not None or steps != result["gyro_comparison"]["samples"]
                or steps-HZ != result["odometry"]["samples"] or follower.index != result["completed_waypoints"]
                or not math.isclose(math.dist(truth[:2], scenario.goal), result["goal_error_m"])):
            raise ValueError("Inconsistent final pose or counters")
    return dict(run=run.name, source=source, status=result["status"], verified_commands=steps,
                switches=switches, goal_error_m=result["goal_error_m"],
                navigation_events=result.get("navigation_events", []))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    print(json.dumps([audit(run) for run in parser.parse_args().runs], indent=2, allow_nan=False))
