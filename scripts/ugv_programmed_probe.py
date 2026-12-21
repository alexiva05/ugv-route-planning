"""Run a short, repeatable UGV motion probe in an isolated copy of the USD scene.

Inside the existing Isaac Lab container:

    cd /workspace/isaaclab
    /isaac-sim/python.sh /workspace/ugv-route-planning/scripts/ugv_programmed_probe.py --viz none --device cpu

The original scene is read only. Each run gets its own directory under
/workspace/research-data/runs/programmed_probe/.
"""

import argparse
import csv
import hashlib
import json
import math
import shutil
import subprocess
from datetime import datetime, timezone
from pathlib import Path

from isaaclab.app import AppLauncher


DEFAULT_SCENE = Path(
    "/workspace/research-data/assets/ugv/working/ugv_tracks_stage3_mass50_2026-10-09.usd"
)
DEFAULT_OUTPUT = Path("/workspace/research-data/runs/programmed_probe")
EXPECTED_SHA256 = "45f80a229b406570b31eca00e4ce6b2f394957ec05db890b537455ae3df8173a"

parser = argparse.ArgumentParser(description="Programmed UGV motion and pose probe")
parser.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT)
parser.add_argument("--max-tilt-deg", type=float, default=10.0,
                    help="Diagnostic acceptance limit for rotation about X or Y, in degrees")
parser.add_argument("--solver-position-iterations", type=int, default=None,
                    help="Override the minimum PhysX position iterations (1..255)")
parser.add_argument("--solver-velocity-iterations", type=int, default=None,
                    help="Override the minimum PhysX velocity iterations (0..255)")
parser.add_argument("--surface-frame", choices=("local", "world"), default="local",
                    help="Author surface velocity locally, or convert the scaled local target to world space")
parser.add_argument("--disable-direct-gpu", action="store_true",
                    help="Allow PhysX readback before scene creation; retain GPU dynamics but disable Direct GPU API")
parser.add_argument(
    "--motion", choices=("sequence", "left", "forward", "reverse", "right"),
    default="sequence", help="Run the full sequence or one maneuver from the scene's initial state",
)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
if not math.isfinite(args.max_tilt_deg) or args.max_tilt_deg <= 0:
    parser.error("--max-tilt-deg must be finite and positive")
for name, minimum in (("solver_position_iterations", 1), ("solver_velocity_iterations", 0)):
    value = getattr(args, name)
    if value is not None and not minimum <= value <= 255:
        parser.error(f"--{name.replace('_', '-')} must be between {minimum} and 255")

app = AppLauncher(args).app

import isaaclab.sim as sim_utils  # noqa: E402
import warp as wp  # noqa: E402
from isaaclab.sim import SimulationCfg, SimulationContext  # noqa: E402
from isaaclab.utils.seed import configure_seed  # noqa: E402
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics  # noqa: E402


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def usd_pose(stage):
    prim = stage.GetPrimAtPath("/World/UGV")
    matrix = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(prim)
    position = matrix.ExtractTranslation()
    forward = matrix.TransformDir(Gf.Vec3d(0.0, -1.0, 0.0))
    heading = math.atan2(forward[0], -forward[1])
    return position[0], position[1], position[2], heading


def physics_pose(body_view):
    """Read the live rigid body transform from PhysX (x, y, z, qx, qy, qz, qw)."""
    x, y, z, qx, qy, qz, qw = wp.to_torch(body_view.get_transforms())[0].tolist()
    # This yaw convention matches the original pose logger.
    heading = math.atan2(2.0 * (qw * qz - qx * qy), 1.0 - 2.0 * (qx * qx + qz * qz))
    roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    pitch_sin = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
    pitch = math.asin(pitch_sin)
    return x, y, z, heading, roll, pitch


def rigid_state(view):
    return wp.to_torch(view.get_transforms())[0].tolist()


def rotate_vector(q, v):
    """Rotate a vector by a unit quaternion in XYZW order."""
    x, y, z, w = q
    tx = 2 * (y * v[2] - z * v[1])
    ty = 2 * (z * v[0] - x * v[2])
    tz = 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + y * tz - z * ty,
            v[1] + w * ty + z * tx - x * tz,
            v[2] + w * tz + x * ty - y * tx)


def multiply_quaternions(a, b):
    x, y, z, w = a
    u, v, s, t = b
    return (w * u + x * t + y * s - z * v,
            w * v - x * s + y * t + z * u,
            w * s + x * v - y * u + z * t,
            w * t - x * u - y * v - z * s)


def surface_velocity_vector(speed, frame, orientation_xyzw, world_scale):
    if frame == "local":
        return (0.0, speed, 0.0)
    # Local-space surface velocity includes the rigid body's scale. Preserve
    # the intended target when explicitly authoring world-space velocity.
    return rotate_vector(orientation_xyzw, (0.0, speed * world_scale[1], 0.0))


def joint_errors(body_state, track_state, frame):
    points = []
    rotations = []
    for state, position, rotation in zip(
        (body_state, track_state), frame["positions"], frame["rotations"]
    ):
        offset = rotate_vector(state[3:], position)
        points.append([state[i] + offset[i] for i in range(3)])
        rotations.append(multiply_quaternions(state[3:], rotation))
    gap = math.sqrt(sum((a - b) ** 2 for a, b in zip(*points)))
    norms = [math.sqrt(sum(v * v for v in q)) for q in rotations]
    dot = abs(sum(a * b for a, b in zip(*rotations))) / (norms[0] * norms[1])
    angle = math.degrees(2 * math.acos(max(0.0, min(1.0, dot))))
    return gap, angle


def mass_snapshot(view):
    return {
        "mass_kg": float(wp.to_torch(view.get_masses()).reshape(-1)[0].item()),
        "com_local_pose_xyzw": wp.to_torch(view.get_coms()).reshape(-1, 7)[0].tolist(),
        "inertia_matrix_kg_m2": wp.to_torch(view.get_inertias()).reshape(-1, 9)[0].tolist(),
    }


def approach(value, target, limit):
    return value + max(-limit, min(limit, target - value))


def main():
    scene = args.scene.resolve(strict=True)
    if sha256(scene) != EXPECTED_SHA256:
        raise RuntimeError(f"Unexpected scene checksum: {scene}")
    if not (scene.parent / "props").is_dir():
        raise RuntimeError(f"Missing relative USD assets: {scene.parent / 'props'}")

    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    run_dir = args.output_dir / stamp
    run_dir.mkdir(parents=True, exist_ok=False)
    shutil.copy2(Path(__file__).resolve(), run_dir / "probe_script.py")
    copy_dir = run_dir / "scene_copy"
    copy_dir.mkdir()
    copy = copy_dir / scene.name
    shutil.copy2(scene, copy)
    (copy_dir / "props").symlink_to(scene.parent / "props", target_is_directory=True)
    if sha256(copy) != EXPECTED_SHA256:
        raise RuntimeError("Copied scene checksum differs from the source")

    stage = sim_utils.open_stage(str(copy))
    root = stage.GetPrimAtPath("/World/UGV")
    if not root.IsValid() or not UsdPhysics.RigidBodyAPI(root):
        raise RuntimeError("Missing UGV rigid body")
    if args.disable_direct_gpu and "cuda" not in args.device:
        raise RuntimeError("--disable-direct-gpu is a GPU diagnostic; use --device cuda:0")
    attrs = {}
    track_scales = {}
    for side in ("PosX", "NegX"):
        prim = stage.GetPrimAtPath(f"/World/UGV/Colliders/TrackCollider_{side}")
        attr = prim.GetAttribute("physxSurfaceVelocity:surfaceVelocity")
        if not prim.IsValid() or not attr.IsValid():
            raise RuntimeError(f"Missing surface drive on {side} track")
        attrs[side] = attr
        attr.Set(Gf.Vec3f(0.0, 0.0, 0.0))
        frame_attr = prim.GetAttribute("physxSurfaceVelocity:surfaceVelocityLocalSpace")
        if not frame_attr.IsValid():
            raise RuntimeError(f"Missing surface frame attribute on {side}")
        frame_attr.Set(args.surface_frame == "local")
        world = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        track_scales[side] = list(Gf.Transform(world).GetScale())

    if args.disable_direct_gpu:
        # DirectGPU already disables sleeping. Preserve that behavior when
        # allowing readback: surface velocity changes alone do not wake bodies.
        for path in ("/World/UGV", *(
            f"/World/UGV/Colliders/TrackCollider_{side}" for side in attrs
        )):
            PhysxSchema.PhysxRigidBodyAPI.Apply(stage.GetPrimAtPath(path)).CreateSleepThresholdAttr(0.0)

    configure_seed(42)
    physics_cfg = None
    if args.solver_position_iterations is not None or args.solver_velocity_iterations is not None:
        from isaaclab_physx.physics.physx_manager_cfg import PhysxCfg
        physics_cfg = PhysxCfg()
        if args.solver_position_iterations is not None:
            physics_cfg.min_position_iteration_count = args.solver_position_iterations
        if args.solver_velocity_iterations is not None:
            physics_cfg.min_velocity_iteration_count = args.solver_velocity_iterations
    sim = SimulationContext(SimulationCfg(
        device=args.device, dt=1.0 / 60.0, create_stage_in_memory=False, physics=physics_cfg
    ))
    if sim.stage is not stage:
        raise RuntimeError("SimulationContext did not attach to the copied scene")
    suppress_readback_before_override = sim.get_setting("/physics/suppressReadback")
    if args.disable_direct_gpu:
        # PhysX consumes this process setting when the scene is first attached
        # during sim.reset(). SimulationContext has already set its own default.
        sim.set_setting("/physics/suppressReadback", False)
        if sim.get_setting("/physics/suppressReadback") is not False:
            raise RuntimeError("Could not allow PhysX readback before scene initialization")
    dt = sim.get_physics_dt()
    maneuvers = [
        ("left", 4.0, 0.0, -0.375),
        ("forward", 4.0, 0.225, 0.0),
        ("reverse", 4.0, -0.225, 0.0),
        ("right", 4.0, 0.0, 0.375),
    ]
    if args.motion != "sequence":
        maneuvers = [phase for phase in maneuvers if phase[0] == args.motion]
    phases = [("settle", 1.0, 0.0, 0.0)]
    for name, seconds, target_forward, target_yaw in maneuvers:
        phases.extend([(name, seconds, target_forward, target_yaw),
                       (f"stop_after_{name}", 1.0, 0.0, 0.0)])
    commit = subprocess.run(
        ["git", "-C", "/workspace/ugv-route-planning", "rev-parse", "HEAD"],
        capture_output=True, text=True, check=False,
    )
    metadata = {
        "source_scene": str(scene), "source_sha256": EXPECTED_SHA256,
        "copied_scene": str(copy), "physics_dt_s": dt,
        "code_commit": commit.stdout.strip() if commit.returncode == 0 else None,
        "script_sha256": sha256(Path(__file__)),
        "seed": 42, "motion": args.motion, "phases": phases,
        "device": sim.device, "max_tilt_deg": args.max_tilt_deg,
        "solver_min_position_iterations_override": args.solver_position_iterations,
        "solver_min_velocity_iterations_override": args.solver_velocity_iterations,
        "surface_velocity_frame": args.surface_frame,
        "disable_direct_gpu_requested": args.disable_direct_gpu,
        "sleep_threshold_zero_for_readback_test": args.disable_direct_gpu,
        "suppress_readback_before_override": suppress_readback_before_override,
        "suppress_readback_before_reset": sim.get_setting("/physics/suppressReadback"),
        "source_track_world_scales": track_scales,
        "axis_convention": "Z up, visual front +Y at initial pose; X rotation is fore-aft tilt, Y rotation is lateral tilt",
        "pose_source": "PhysX rigid body views; USD pose is logged separately for diagnosis",
        "note": "Surface velocity model; no animated track chain or motor dynamics.",
    }
    scene_prim = stage.GetPrimAtPath(sim.cfg.physics_prim_path)
    metadata["physx_scene_attributes"] = {}
    for name in ("enableGPUDynamics", "enableDirectGPUAPI", "solverType", "broadphaseType",
                 "minPositionIterationCount", "minVelocityIterationCount"):
        attr = scene_prim.GetAttribute(f"physxScene:{name}")
        metadata["physx_scene_attributes"][name] = attr.Get() if attr.IsValid() else None
    (run_dir / "metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(f"UGV programmed probe: {run_dir}")

    forward = yaw = elapsed = 0.0
    step_index = 0
    starts = {}
    endpoints = {}
    max_rotation_x = max_rotation_y = max_track_height_difference = 0.0
    max_joint_gap = max_joint_angle = 0.0
    csv_path = run_dir / "pose.csv"
    try:
        sim.reset()
        metadata["suppress_readback_after_reset"] = sim.get_setting("/physics/suppressReadback")
        if args.disable_direct_gpu and metadata["suppress_readback_after_reset"] is not False:
            raise RuntimeError("PhysX readback override was lost during scene initialization")
        body_view = sim.physics_sim_view.create_rigid_body_view("/World/UGV")
        if body_view.count != 1:
            raise RuntimeError(f"Expected one UGV rigid body in PhysX, got {body_view.count}")
        track_views = {}
        for side in ("PosX", "NegX"):
            path = f"/World/UGV/Colliders/TrackCollider_{side}"
            track_views[side] = sim.physics_sim_view.create_rigid_body_view(path)
            if track_views[side].count != 1:
                raise RuntimeError(f"Expected one {side} track body in PhysX, got {track_views[side].count}")
        joint_frames = {}
        for side in track_views:
            joint = UsdPhysics.Joint(stage.GetPrimAtPath(f"/World/UGV/Joints/Track_{side}_Fixed"))
            positions, rotations = [], []
            for rel, pos_attr, rot_attr in (
                (joint.GetBody0Rel(), joint.GetLocalPos0Attr(), joint.GetLocalRot0Attr()),
                (joint.GetBody1Rel(), joint.GetLocalPos1Attr(), joint.GetLocalRot1Attr()),
            ):
                body = stage.GetPrimAtPath(rel.GetTargets()[0])
                world = UsdGeom.Xformable(body).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                scale = Gf.Transform(world).GetScale()
                pos, rot = pos_attr.Get(), rot_attr.Get()
                positions.append([float(pos[i] * scale[i]) for i in range(3)])
                rotations.append([*map(float, rot.GetImaginary()), float(rot.GetReal())])
            joint_frames[side] = {"positions": positions, "rotations": rotations}
        views = {"body": body_view, **track_views}
        metadata["physx_mass_properties"] = {name: mass_snapshot(view) for name, view in views.items()}
        weighted_com = [0.0, 0.0, 0.0]
        total_mass = 0.0
        for name, view in views.items():
            properties, state = metadata["physx_mass_properties"][name], rigid_state(view)
            mass = properties["mass_kg"]
            offset = rotate_vector(state[3:], properties["com_local_pose_xyzw"][:3])
            total_mass += mass
            for i in range(3):
                weighted_com[i] += mass * (state[i] + offset[i])
        metadata["physx_total_mass_kg"] = total_mass
        metadata["physx_initial_combined_com_world_m"] = [v / total_mass for v in weighted_com]
        (run_dir / "metadata.json").write_text(
            json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        print(f"PhysX total mass: {total_mass:.3f} kg; initial combined COM: "
              f"{metadata['physx_initial_combined_com_world_m']}")
        print(f"Physics device: {sim.device}; configured GPU dynamics: "
              f"{metadata['physx_scene_attributes']['enableGPUDynamics']}; suppressReadback: "
              f"{metadata['suppress_readback_after_reset']}")
        with csv_path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(["sim_s", "phase", "x_m", "y_m", "z_m", "heading_rad", "rotation_x_rad", "rotation_y_rad",
                             "pos_x_surface_y_mps", "neg_x_surface_y_mps",
                             "pos_x_authored_surface_vx", "pos_x_authored_surface_vy", "pos_x_authored_surface_vz",
                             "neg_x_authored_surface_vx", "neg_x_authored_surface_vy", "neg_x_authored_surface_vz",
                             "pos_x_track_z_m", "neg_x_track_z_m",
                             "pos_x_joint_gap_m", "neg_x_joint_gap_m",
                             "pos_x_joint_angle_error_deg", "neg_x_joint_angle_error_deg",
                             "usd_x_m", "usd_y_m", "usd_heading_rad"])
            for name, seconds, target_forward, target_yaw in phases:
                starts[name] = physics_pose(body_view)
                for _ in range(round(seconds / dt)):
                    forward = approach(forward, target_forward, 0.25 * dt)
                    yaw = approach(yaw, target_yaw, 0.5 * dt)
                    pos_x = forward - yaw * 0.40
                    neg_x = forward + yaw * 0.40
                    authored = {}
                    for side, speed in (("PosX", pos_x), ("NegX", neg_x)):
                        orientation = rigid_state(track_views[side])[3:] if args.surface_frame == "world" else None
                        authored[side] = surface_velocity_vector(speed, args.surface_frame, orientation, track_scales[side])
                        attrs[side].Set(Gf.Vec3f(*authored[side]))
                    sim.step(render=False)
                    elapsed += dt
                    step_index += 1
                    if step_index % 6 == 0:
                        usd_x, usd_y, _, usd_heading = usd_pose(stage)
                        current_pose = physics_pose(body_view)
                        root_state = rigid_state(body_view)
                        states = {side: rigid_state(view) for side, view in track_views.items()}
                        pos_z, neg_z = states["PosX"][2], states["NegX"][2]
                        errors = {side: joint_errors(root_state, states[side], joint_frames[side])
                                  for side in states}
                        max_joint_gap = max(max_joint_gap, *(e[0] for e in errors.values()))
                        max_joint_angle = max(max_joint_angle, *(e[1] for e in errors.values()))
                        max_rotation_x = max(max_rotation_x, abs(current_pose[4]))
                        max_rotation_y = max(max_rotation_y, abs(current_pose[5]))
                        max_track_height_difference = max(max_track_height_difference, abs(pos_z - neg_z))
                        writer.writerow([f"{elapsed:.6f}", name, *current_pose,
                                         pos_x, neg_x, *authored["PosX"], *authored["NegX"], pos_z, neg_z,
                                         errors["PosX"][0], errors["NegX"][0],
                                         errors["PosX"][1], errors["NegX"][1],
                                         usd_x, usd_y, usd_heading])
                stream.flush()
                endpoints[name] = physics_pose(body_view)
                print(f"{name}: t={elapsed:.2f}s, PhysX pose={endpoints[name]}")
    finally:
        attrs["PosX"].Set(Gf.Vec3f(0.0, 0.0, 0.0))
        attrs["NegX"].Set(Gf.Vec3f(0.0, 0.0, 0.0))
        sim.stop()
    def displacement(name):
        before, after = starts[name], endpoints[name]
        return math.hypot(after[0] - before[0], after[1] - before[1])

    def turn(name):
        before, after = starts[name], endpoints[name]
        return math.atan2(math.sin(after[3] - before[3]), math.cos(after[3] - before[3]))

    result = {"motion": args.motion}
    checks = []
    if "left" in endpoints:
        result["left_turn_rad"] = turn("left")
        checks.append(result["left_turn_rad"] > 0.2)
    if "forward" in endpoints:
        result["forward_displacement_m"] = displacement("forward")
        checks.append(result["forward_displacement_m"] > 0.1)
    if "reverse" in endpoints:
        result["reverse_displacement_m"] = displacement("reverse")
        checks.append(result["reverse_displacement_m"] > 0.1)
    if "right" in endpoints:
        result["right_turn_rad"] = turn("right")
        checks.append(result["right_turn_rad"] < -0.2)
    for name, _, _, _ in maneuvers:
        result[f"{name}_height_change_m"] = endpoints[name][2] - starts[name][2]
    result["motion_ok"] = all(checks)
    result["max_rotation_x_deg"] = math.degrees(max_rotation_x)
    result["max_rotation_y_deg"] = math.degrees(max_rotation_y)
    result["max_track_height_difference_m"] = max_track_height_difference
    result["max_fixed_joint_anchor_gap_m"] = max_joint_gap
    result["max_fixed_joint_angle_error_deg"] = max_joint_angle
    result["attitude_ok"] = max(max_rotation_x, max_rotation_y) <= math.radians(args.max_tilt_deg)
    result["probe_ok"] = result["motion_ok"] and result["attitude_ok"]
    (run_dir / "result.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(f"Pose log: {csv_path}")
    print(f"Measured motion: {result}")
    if not result["probe_ok"]:
        raise RuntimeError("Motion or attitude failed the probe limits; inspect pose.csv and result.json")


if __name__ == "__main__":
    try:
        main()
    except BaseException:
        import traceback
        traceback.print_exc()
        app.close(exit_code=1)
        raise
    else:
        app.close()
