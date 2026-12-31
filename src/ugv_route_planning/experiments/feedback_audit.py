"""Verify the applied command, sensor feedback and turn decisions at each physics step."""
import csv
import json
import math
from contextlib import ExitStack

from ..control.path_follower import Follower
from ..control.obstacle_response import ObstacleResponse
from ..drive import DifferentialDrive, MemoryTrackBackend, ZERO_MOTION
from ..experiments.gyro_calibration import observation
from ..localization.dead_reckoning import Pose2D
from ..localization.odometry import CalibratedOdometry, DT, HZ
from ..planning.scenario import Scenario
from ..sensors.recording import read_scans


def logged_pose(sample, prefix):
    return tuple(float(sample[f"{prefix}_{key}"]) for key in ("x_m", "y_m", "yaw_rad"))


def audit(run, *, replay_mode=None):
    """Alternative controller replay is valid only up to the first command mismatch."""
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
    squared_error = 0.0
    truth = None
    mode = meta.get("obstacle_response", {}).get("mode", "off")
    if replay_mode is not None:
        if mode != "wait" or replay_mode != "track":
            raise ValueError("Only wait to track replay is supported")
        mode = replay_mode
    response = ObstacleResponse(scenario, plan["resolution_m"], follower, mode)
    with ExitStack() as stack:
        gyro = stack.enter_context((run/"gyro.csv").open(newline=""))
        log = stack.enter_context((run/"odometry.csv").open(newline=""))
        if mode != "off":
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
            if mode != "off" and steps % 6 == 0:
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
            if steps > HZ:
                squared_error += math.dist(truth[:2], (p.x, p.y))**2
        if mode != "off" and (next(scans, None) is not None
                or replay_mode is None and json.loads(json.dumps(response.events)) != result["navigation_events"]
                or response.status is not None and response.status != result["status"]):
            raise ValueError("Navigation event mismatch")
        if (steps <= HZ or next(poses, None) is not None or steps != result["gyro_comparison"]["samples"]
                or steps-HZ != result["odometry"]["samples"] or follower.index != result["completed_waypoints"]
                or not math.isclose(math.dist(truth[:2], scenario.goal), result["goal_error_m"])):
            raise ValueError("Inconsistent final pose or counters")
        if (not math.isclose(math.sqrt(squared_error/(steps-HZ)), result["odometry"]["rmse_xy_m"])
                or not math.isclose(math.degrees(estimator.bias), result["odometry"]["bias_deg_s"])):
            raise ValueError("Inconsistent odometry RMSE or gyro calibration")
    return dict(run=run.name, source=source, status=result["status"], verified_commands=steps,
                switches=switches, goal_error_m=result["goal_error_m"],
                navigation_events=response.events if replay_mode else result.get("navigation_events", []))
