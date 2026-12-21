#!/usr/bin/env python3
"""A* + closed-loop surface-drive run on the copied stage-3 scene in Isaac Lab 3.0.0."""
import argparse
import csv
import hashlib
import json
import math
import shutil
import subprocess
import sys
import traceback
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from ugv_route_planning.agro_astar import Follower, Scenario, plan_route, SOURCE_COMMIT
from ugv_route_planning.drive import DifferentialDrive, STAGE3_PROFILE, ZERO_MOTION
from ugv_route_planning.physx_drive import PhysxSurfaceVelocityBackend

DEFAULT_SCENE = Path("/workspace/research-data/assets/ugv/working/ugv_tracks_stage3_mass50_2026-10-09.usd")
DEFAULT_ASSETS = ROOT / "assets/agro-field-v0"
DEFAULT_OUTPUT = Path("/workspace/research-data/runs/agro_field_classical")


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False)+"\n", encoding="utf-8")


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def pose(state):
    x, y, z, qx, qy, qz, qw = state
    # Root's visual/drive front is +Y in bbd1fa2, not the usual +X.
    heading = math.atan2(1-2*(qx*qx+qz*qz), 2*(qx*qy-qw*qz))
    roll = math.atan2(2*(qw*qx+qy*qz), 1-2*(qx*qx+qy*qy))
    pitch = math.asin(max(-1., min(1., 2*(qw*qy-qz*qx))))
    return x, y, z, heading, roll, pitch


def rotate(q, v):
    x, y, z, w = q
    a, b, c = v
    tx, ty, tz = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
    return (a+w*tx+y*tz-z*ty, b+w*ty+z*tx-x*tz, c+w*tz+x*ty-y*tx)


def anchor(state, local):
    offset = rotate(state[3:], local)
    return tuple(state[i]+offset[i] for i in range(3))


def run(args, run_dir, scenario, plan, metadata, result):
    from isaaclab import sim as sim_utils
    from isaaclab.sim import SimulationCfg, SimulationContext
    from isaaclab.utils.seed import configure_seed
    import warp as wp
    from pxr import Gf
    from ugv_route_planning.agro_scene import copy_inputs, compose, sha256, SCENE_SHA, ROBOT, TRACKS, DT

    source = args.scene.resolve(strict=True)
    drive = None
    sim = None
    try:
        target = copy_inputs(source, args.field, args.scenario, run_dir)
        stage = sim_utils.open_stage(str(target))
        attrs, frames, scene_info = compose(stage, scenario)
        drive = DifferentialDrive(PhysxSurfaceVelocityBackend(attrs, Gf.Vec3f))
        metadata.update(scene_info)
        metadata["copied_scene"] = str(target)
        metadata["composed_scene_sha256"] = sha256(target)
        write_json(run_dir/"metadata.json", metadata)
        if args.prepare_only:
            result.update(status="scene_prepared", physics_executed=False)
            return
        configure_seed(42)
        sim = SimulationContext(SimulationCfg(device=args.device, dt=DT, create_stage_in_memory=False))
        if sim.stage is not stage:
            raise RuntimeError("SimulationContext did not attach to copied scene")
        # Same readback approach as the validated GA probe. GPU direct API
        # bypasses the USD/contact update path on which this drive depends.
        if "cuda" in args.device:
            sim.set_setting("/physics/suppressReadback", False)
            if sim.get_setting("/physics/suppressReadback") is not False:
                raise RuntimeError("Could not allow GPU readback")
        sim.reset()
        result["physics_executed"] = True
        metadata["device_actual"] = str(sim.device)
        metadata["physics_dt_s"] = sim.get_physics_dt()
        metadata["suppress_readback"] = sim.get_setting("/physics/suppressReadback")
        write_json(run_dir/"metadata.json", metadata)
        if "cuda" in args.device and metadata["suppress_readback"] is not False:
            raise RuntimeError("GPU readback override lost during reset")
        views = {"body": sim.physics_sim_view.create_rigid_body_view(ROBOT)}
        views.update({side: sim.physics_sim_view.create_rigid_body_view(path)
                      for side, path in TRACKS.items()})
        if any(view.count != 1 for view in views.values()):
            raise RuntimeError("Expected exactly three rigid bodies")
        def read_states():
            states = {name: wp.to_torch(view.get_transforms())[0].tolist()
                      for name, view in views.items()}
            if not all(math.isfinite(v) for state in states.values() for v in state):
                raise RuntimeError("Non-finite PhysX pose")
            return states
        dt = sim.get_physics_dt()
        settle_steps = round(1.0/dt)
        follower = Follower(plan.waypoints, profile=drive.profile)
        states = read_states()
        current = pose(states["body"])
        previous = current[:2]
        if math.dist(previous, scenario.start) > 0.02:
            raise RuntimeError(f"PhysX spawn differs from planned start: {previous}")
        if abs(math.remainder(current[3]-scenario.yaw, 2*math.pi)) > 0.02:
            raise RuntimeError("PhysX spawn heading differs from planned heading")
        result["initial_pose"] = list(current)
        elapsed = travel = max_tilt = max_gap = 0.0
        min_clearance = scenario.center_clearance(previous)-scenario.body_radius
        status = "timeout"
        stopped_steps = 0
        pos = neg = 0.0
        render = bool(args.render)
        max_steps = round(args.timeout_s/dt)+settle_steps
        with (run_dir/"trajectory.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(["sim_s", "phase", "x_m", "y_m", "z_m", "heading_rad",
                             "roll_rad", "pitch_rad", "waypoint_index",
                             "PosX_surface_y_mps", "NegX_surface_y_mps",
                             "geometric_body_clearance_m", "max_fixed_joint_gap_m",
                             "forward_command_mps", "yaw_command_rad_s"])
            writer.writerow([0, "spawn", *current, follower.index, 0, 0, min_clearance, 0, 0, 0])
            for i in range(max_steps):
                if i < settle_steps:
                    phase, target_cmd = "settle", ZERO_MOTION
                else:
                    phase = "stop" if follower.done else "follow"
                    target_cmd = follower.target(*current[:2], current[3], drive.current)
                tracks = drive.step(target_cmd, dt)
                pos, neg = tracks.pos_x_mps, tracks.neg_x_mps
                sim.step(render=render)
                states = read_states()
                current = pose(states["body"])
                elapsed = (i+1)*dt
                travel += math.dist(previous, current[:2])
                clear = scenario.center_clearance(current[:2])-scenario.body_radius
                min_clearance = min(min_clearance, clear)
                max_tilt = max(max_tilt, abs(math.degrees(current[4])), abs(math.degrees(current[5])))
                gap = max(math.dist(anchor(states["body"], frames[side][0]),
                                    anchor(states[side], frames[side][1])) for side in TRACKS)
                max_gap = max(max_gap, gap)
                if not scenario.safe_motion(previous, current[:2]):
                    status = "geometric_guard"
                elif max_tilt > 10:
                    status = "tilt_limit"
                elif gap > 0.02:
                    status = "fixed_joint_limit"
                previous = current[:2]
                if follower.done:
                    stopped_steps += 1
                    if stopped_steps >= settle_steps and status == "timeout":
                        status = ("goal_reached" if math.dist(previous, scenario.goal) <= scenario.goal_radius
                                  else "goal_error")
                if i % 6 == 5 or status != "timeout" or i+1 == max_steps:
                    writer.writerow([elapsed, phase, *current, follower.index, pos, neg, clear, gap,
                                     drive.current.forward_mps, drive.current.yaw_rad_s])
                # Keep partial trajectory and measurements even if a step fails.
                if i % 60 == 59 or status != "timeout":
                    stream.flush()
                    result.update(elapsed_sim_s=elapsed, travelled_m=travel,
                                  final_pose=list(current), goal_error_m=math.dist(previous, scenario.goal),
                                  min_geometric_body_clearance_m=min_clearance,
                                  max_tilt_deg=max_tilt, max_fixed_joint_gap_m=max_gap)
                if status != "timeout":
                    break
        result.update(status=status, success=status=="goal_reached", elapsed_sim_s=elapsed,
                      travelled_m=travel, final_pose=list(current),
                      goal_error_m=math.dist(previous, scenario.goal),
                      min_geometric_body_clearance_m=min_clearance, max_tilt_deg=max_tilt,
                      max_fixed_joint_gap_m=max_gap, completed_waypoints=follower.index,
                      waypoint_count=len(plan.waypoints))
    finally:
        try:
            try:
                if drive is not None:
                    drive.stop()
            finally:
                if sim is not None:
                    sim.stop()
        finally:
            result["source_scene_unchanged"] = sha256(source) == SCENE_SHA
            if not result["source_scene_unchanged"]:
                raise RuntimeError("Source scene checksum mismatch")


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
    parser.add_argument("--prepare-only", action="store_true", help="Compose and validate USD, no physics")
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    if not math.isfinite(args.timeout_s) or args.timeout_s <= 0:
        parser.error("--timeout-s must be finite and positive")
    run_dir = args.output_dir / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    run_dir.mkdir(parents=True, exist_ok=False)
    print(f"Run directory: {run_dir}", flush=True)
    result = {"mode": "isaac_physx", "status": "initializing", "success": False,
              "physics_executed": False, "contact_events_measured": False, "seed": 42}
    app = None
    code = 1
    try:
        scenario = Scenario.load(args.scenario)
        plan = plan_route(scenario, args.resolution)
        write_json(run_dir/"plan.json", plan.as_dict(scenario))
        # Capture executable provenance even if the patch is not committed yet.
        source_files = [Path(__file__), ROOT/"src/ugv_route_planning/agro_astar.py",
                        ROOT/"src/ugv_route_planning/agro_scene.py",
                        ROOT/"src/ugv_route_planning/drive.py",
                        ROOT/"src/ugv_route_planning/physx_drive.py"]
        commit = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "HEAD"],
                                capture_output=True, text=True, check=False)
        metadata = {"base_commit": SOURCE_COMMIT, "code_commit": commit.stdout.strip() or None,
                    "code_sha256": {p.name: sha(p) for p in source_files},
                    "source_scene": str(args.scene), "source_sha256": sha(args.scene),
                    "field_sha256": sha(args.field), "scenario_sha256": sha(args.scenario),
                    "command": sys.argv, "seed": 42, "device_requested": args.device,
                    "timeout_s": args.timeout_s, "pose_source": "live PhysX rigid body transforms",
                    "yaw_convention": "CCW from +X, visual front local +Y",
                    "drive": "DifferentialDrive + PhysxSurfaceVelocityBackend",
                    "drive_profile": asdict(STAGE3_PROFILE),
                    "drive_command_semantics": "nominal calibrated body commands; not measured velocities",
                    "guard": "PDF circumscribed disk + 0.02 m runtime reserve; not contact telemetry"}
        snapshot = run_dir/"code"
        snapshot.mkdir()
        for p in source_files:
            shutil.copyfile(p, snapshot/p.name)
        write_json(run_dir/"metadata.json", metadata)
        app = AppLauncher(args).app
        run(args, run_dir, scenario, plan, metadata, result)
        code = 0 if result["success"] or args.prepare_only else 1
    except BaseException as exc:
        result.update(status="error", success=False, error=f"{type(exc).__name__}: {exc}")
        traceback.print_exc()
    finally:
        write_json(run_dir/"result.json", result)
        print(json.dumps(result, indent=2), flush=True)
        if app is not None:
            app.close(exit_code=code)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
