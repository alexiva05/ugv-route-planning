#!/usr/bin/env python3
"""A* + closed-loop surface-drive run on the copied stage-3 scene in Isaac Lab 3.0.0."""
import argparse
import json
import math
import sys
import traceback
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from ugv_route_planning.drive import STAGE3_PROFILE
from ugv_route_planning.experiments.classical import run
from ugv_route_planning.experiments.gyro_conditions import PROFILES
from ugv_route_planning.experiments.obstacles import FIXTURES
from ugv_route_planning.experiments.provenance import SOURCE_COMMIT, sha, snapshot_code, write_json
from ugv_route_planning.planning.astar import plan_route
from ugv_route_planning.planning.scenario import Scenario

DEFAULT_SCENE = Path("/workspace/research-data/assets/ugv/working/ugv_tracks_stage3_mass50_2026-10-09.usd")
DEFAULT_ASSETS = ROOT / "assets/agro-field-v0"
DEFAULT_OUTPUT = Path("/workspace/research-data/runs/agro_field_classical")


def main():
    from isaaclab.app import AppLauncher
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
    parser.add_argument("--field", type=Path, default=DEFAULT_ASSETS/"field.usda")
    parser.add_argument("--scenario", type=Path, default=DEFAULT_ASSETS/"scenario.json")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--resolution", type=float, default=0.1)
    parser.add_argument("--timeout-s", type=float, default=400)
    parser.add_argument("--render", action="store_true", help="Render every physics step (GUI)")
    parser.add_argument("--lidar", action="store_true", help="Record a 10 Hz planar PhysX scan (CPU)")
    parser.add_argument("--lidar-surfaces", action="store_true",
                        help="Also log the nearest collider for each LiDAR return (diagnostics only)")
    parser.add_argument("--obstacle-response", choices=("off", "stop", "replan", "route", "wait", "track"), default="off",
                        help="Use odometry and LiDAR. wait and track require observed free space to resume")
    lane = parser.add_mutually_exclusive_group()
    lane.add_argument("--temporary-lane", action="store_true",
                      help="Remove the lane cylinder after 12 simulation seconds (wait experiment)")
    lane.add_argument("--lane-motion", choices=("fixed", "crossing"),
                      help="Use a kinematic cylinder and log its PhysX pose")
    parser.add_argument("--fixture", choices=FIXTURES, default="clear",
                        help="Extra static cylinder in the physical scene, absent from the known map")
    parser.add_argument("--contacts", action="store_true", help="Log PhysX contact pairs on CPU")
    parser.add_argument("--contact-probe", action="store_true",
                        help="Stationary one-second positive control with a test pad under one track")
    parser.add_argument("--pose-source", choices=("physx", "odometry"), default="physx",
                        help="Pose for waypoint control (default: physx). Odometry enables --gyro")
    parser.add_argument("--gyro", action="store_true", help="Log virtual gyro and motion estimates")
    parser.add_argument("--live-sensors", action="store_true",
                        help="Flush every gyro sample and pace the simulation for an external reader")
    parser.add_argument("--bias-deg-s", type=float, default=0.0, help="Constant simulated Z gyro bias")
    parser.add_argument("--gyro-profile", choices=PROFILES, default="baseline",
                        help="Synthetic Z perturbation in addition to bias. settle-offset changes "
                             "only the first second of measurements, not the physical pose")
    parser.add_argument("--gyro-noise-seed", type=int,
                        help="Independent random seed for the noise profile (default 42)")
    parser.add_argument("--draw-navigation", action="store_true",
                        help="Show the A* plan, driven trail and LiDAR in the Kit viewport")
    parser.add_argument("--ray-step", type=int, default=5,
                        help="Draw every Nth beam with a return, keeping all hit points (default 5)")
    parser.add_argument("--prepare-only", action="store_true", help="Compose and validate USD, no physics")
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    if args.obstacle_response != "off" and args.pose_source != "odometry":
        parser.error("--obstacle-response requires --pose-source odometry")
    if args.fixture != "clear" and args.obstacle_response == "off":
        parser.error("--fixture requires an obstacle response mode")
    if (args.temporary_lane or args.lane_motion) and (args.fixture != "lane" or args.obstacle_response not in ("wait", "track")):
        parser.error("Lane experiments require --fixture lane --obstacle-response wait or track")
    if args.lidar_surfaces or args.obstacle_response != "off":
        args.lidar = True
    if args.pose_source == "odometry":
        args.gyro = True
    if args.contact_probe:
        args.contacts = True
        if args.lidar or args.gyro:
            parser.error("--contact-probe is an isolated stationary test, omit navigation sensors")
    if args.contacts and (args.prepare_only or args.device != "cpu"):
        parser.error("--contacts requires a CPU physics run")
    if not math.isfinite(args.timeout_s) or args.timeout_s <= 0:
        parser.error("--timeout-s must be finite and positive")
    if not math.isfinite(args.bias_deg_s) or (args.bias_deg_s and not args.gyro):
        parser.error("--bias-deg-s requires --gyro and a finite bias")
    if args.gyro_profile != "baseline" and not args.gyro:
        parser.error("--gyro-profile requires --gyro or --pose-source odometry")
    if args.gyro_noise_seed is not None and (args.gyro_profile != "noise" or args.gyro_noise_seed < 0):
        parser.error("--gyro-noise-seed requires --gyro-profile noise and a nonnegative integer")
    if args.live_sensors and not (args.gyro and args.lidar):
        parser.error("--live-sensors requires --gyro --lidar")
    if args.gyro and args.prepare_only:
        parser.error("--gyro requires a physics run")
    if args.lidar and (args.prepare_only or args.device != "cpu"):
        parser.error("--lidar requires a physics run with --device cpu")
    if args.draw_navigation and not (args.render and args.lidar and "kit" in (args.visualizer or ())):
        parser.error("--draw-navigation requires --viz kit --device cpu --render --lidar")
    if not 1 <= args.ray_step <= 360:
        parser.error("--ray-step must be between 1 and 360")
    run_dir = args.output_dir / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    run_dir.mkdir(parents=True, exist_ok=False)
    print(f"Run directory: {run_dir}", flush=True)
    result = {"mode": "isaac_physx", "status": "initializing", "success": False,
              "physics_executed": False, "contact_events_measured": False, "seed": 42,
              "pose_source": args.pose_source}
    app = None
    code = 1
    try:
        scenario = Scenario.load(args.scenario)
        plan = plan_route(scenario, args.resolution)
        write_json(run_dir/"plan.json", plan.as_dict(scenario))
        metadata = {
            "base_commit": SOURCE_COMMIT,
            **snapshot_code(ROOT, run_dir, Path(__file__)),
            "source_scene": str(args.scene), "source_sha256": sha(args.scene),
            "field_sha256": sha(args.field), "scenario_sha256": sha(args.scenario),
            "command": sys.argv, "seed": 42, "device_requested": args.device,
            "timeout_s": args.timeout_s, "pose_source": args.pose_source,
            "reference_pose": "live PhysX rigid body transforms",
            "goal_radius_m": scenario.goal_radius,
            "yaw_convention": "CCW from +X, visual front local +Y",
            "drive": "DifferentialDrive + PhysxSurfaceVelocityBackend",
            "drive_profile": asdict(STAGE3_PROFILE),
            "drive_command_semantics": "nominal calibrated body commands; not measured velocities",
            "guard": "PDF circumscribed disk + 0.02 m runtime reserve; not contact telemetry",
        }
        write_json(run_dir/"metadata.json", metadata)
        app = AppLauncher(args).app
        run(args, run_dir, scenario, plan, metadata, result)
        code = 0 if result["success"] or args.prepare_only or result["status"] == "probe_verified" else 1
    except BaseException as exc:
        result.update(status="error", success=False, error=f"{type(exc).__name__}: {exc}")
        traceback.print_exc()
    finally:
        # A live reader uses this file as the end marker for both closed streams.
        write_json(run_dir/"result.json.tmp", result)
        (run_dir/"result.json.tmp").replace(run_dir/"result.json")
        print(json.dumps(result, indent=2), flush=True)
        if app is not None:
            app.close(exit_code=code)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
