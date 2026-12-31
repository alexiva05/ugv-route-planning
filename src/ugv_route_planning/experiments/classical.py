"""Execute the known-map classical baseline on a copy of the USD scene.

Isaac and OpenUSD imports remain inside run; importing the package is safe
in the standard-library-only test environment.
"""
import csv
import math
import time
from contextlib import ExitStack
from dataclasses import asdict, replace

from ..control.obstacle_response import ObstacleResponse
from ..control.path_follower import Follower
from ..drive import DifferentialDrive, ZERO_MOTION
from ..drive.physx_backend import PhysxSurfaceVelocityBackend
from ..localization.dead_reckoning import Pose2D
from ..localization.odometry import CalibratedOdometry, DT as ODOM_DT, HZ, MAX_STD_RAD_S
from ..simulation.pose import pose, anchor
from .provenance import write_json
from .obstacles import physical_scene


def control_pose(source, truth, estimator):
    if source == "physx":
        return truth[0], truth[1], truth[3]
    if source != "odometry" or estimator is None or estimator.pose is None:
        raise ValueError(f"Control pose unavailable: {source}")
    p = estimator.pose
    return p.x, p.y, p.yaw


def run(args, run_dir, scenario, plan, metadata, result):
    from isaaclab import sim as sim_utils
    from isaaclab.sim import SimulationCfg, SimulationContext
    from isaaclab.utils.seed import configure_seed
    import warp as wp
    from pxr import Gf
    from ..simulation.scene import copy_inputs, compose, sha256, SCENE_SHA, ROBOT, TRACKS, DT

    source = args.scene.resolve(strict=True)
    drive = None
    sim = None
    try:
        target = copy_inputs(source, args.field, args.scenario, run_dir)
        stage = sim_utils.open_stage(str(target))
        world = physical_scene(scenario, args.fixture)
        fixture = world.obstacles[-1] if args.fixture != "clear" else None
        attrs, frames, scene_info = compose(stage, world, fixture)
        if args.lane_motion:
            from ..simulation.scene import kinematic_cylinder
            from .crossing import Crossing
            motion = Crossing(args.lane_motion)
            kinematic_cylinder(stage, fixture)
            metadata["lane_motion"] = asdict(motion)
        if args.contacts:
            from ..simulation.scene import enable_contacts
            metadata["contacts"] = enable_contacts(stage, args.contact_probe)
        drive = DifferentialDrive(PhysxSurfaceVelocityBackend(attrs, Gf.Vec3f))
        metadata.update(scene_info)
        metadata["copied_scene"] = str(target)
        metadata["composed_scene_sha256"] = sha256(target)
        write_json(run_dir/"metadata.json", metadata)
        if args.prepare_only:
            result.update(status="scene_prepared", physics_executed=False)
            return
        configure_seed(metadata["seed"])
        cfg = SimulationCfg(device=args.device, dt=DT, create_stage_in_memory=False)
        if args.lidar:
            cfg.enable_scene_query_support = True
        sim = SimulationContext(cfg)
        if sim.stage is not stage:
            raise RuntimeError("SimulationContext did not attach to copied scene")
        # Same readback approach as the validated GA probe. GPU direct API
        # bypasses the USD/contact update path on which this drive depends.
        if "cuda" in args.device:
            sim.set_setting("/physics/suppressReadback", False)
            if sim.get_setting("/physics/suppressReadback") is not False:
                raise RuntimeError("Could not allow GPU readback")
        if args.contacts:
            sim.set_setting("/physics/disableContactProcessing", False)
        sim.reset()
        if args.contacts and sim.get_setting("/physics/disableContactProcessing") is not False:
            raise RuntimeError("Contact reporting disabled after reset")
        result["physics_executed"] = True
        metadata["device_actual"] = str(sim.device)
        metadata["physics_dt_s"] = sim.get_physics_dt()
        metadata["suppress_readback"] = sim.get_setting("/physics/suppressReadback")
        if "cuda" in args.device and metadata["suppress_readback"] is not False:
            raise RuntimeError("GPU readback override lost during reset")
        views = {"body": sim.physics_sim_view.create_rigid_body_view(ROBOT)}
        views.update({side: sim.physics_sim_view.create_rigid_body_view(path)
                      for side, path in TRACKS.items()})
        if any(view.count != 1 for view in views.values()):
            raise RuntimeError("Expected exactly three rigid bodies")
        if args.lane_motion:
            from ..simulation.scene import FIELD
            barrel = sim.physics_sim_view.create_rigid_body_view(FIELD+"/"+fixture.prim)
            if barrel.count != 1:
                raise RuntimeError("Missing kinematic cylinder")
            barrel_indices = wp.array([0], dtype=wp.int32, device="cpu")
            barrel_target = wp.array([[*motion.position(0), 0., 0., 0., 1.]], dtype=wp.float32, device="cpu")
            barrel_xyz = barrel_target.numpy()[0, :3]
        def read_states():
            states = {name: wp.to_torch(view.get_transforms())[0].tolist()
                      for name, view in views.items()}
            if not all(math.isfinite(v) for state in states.values() for v in state):
                raise RuntimeError("Non-finite PhysX pose")
            return states
        dt = sim.get_physics_dt()
        settle_steps = round(1.0/dt)
        follower = Follower(plan.waypoints, profile=drive.profile)
        response = None
        if args.obstacle_response != "off":
            response = ObstacleResponse(scenario, plan.resolution, follower, args.obstacle_response)
            metadata["obstacle_response"] = dict(mode=response.mode, fixture=args.fixture,
                physical_obstacle=asdict(fixture) if fixture else None,
                detection=asdict(response.local_map.config))
            result["navigation_events"] = response.events
            if args.obstacle_response == "wait":
                metadata["obstacle_response"]["max_wait_ns"] = response.MAX_WAIT_NS
                metadata["obstacle_response"]["remove_after_step"] = 12*HZ if args.temporary_lane else None
        metadata["waypoint_tolerance_m"] = follower.waypoint_tolerance
        write_json(run_dir/"metadata.json", metadata)
        states = read_states()
        current = pose(states["body"])
        previous = current[:2]
        if math.dist(previous, scenario.start) > 0.02:
            raise RuntimeError(f"PhysX spawn differs from planned start: {previous}")
        if abs(math.remainder(current[3]-scenario.yaw, 2*math.pi)) > 0.02:
            raise RuntimeError("PhysX spawn heading differs from planned heading")
        result["initial_pose"] = list(current)
        elapsed = travel = max_tilt = max_gap = 0.0
        min_clearance = world.center_clearance(previous)-world.body_radius
        status = "timeout"
        stopped_steps = 0
        pos = neg = 0.0
        render = bool(args.render)
        max_steps = round(args.timeout_s/dt)+settle_steps
        with ExitStack() as stack:
            if args.lane_motion:
                log = stack.enter_context((run_dir/"cylinder.csv").open("x", newline=""))
                cylinder = csv.writer(log)
                cylinder.writerow(("step", "x_m", "y_m", "z_m"))
            contacts = None
            if args.contacts:
                from ..sensors.contacts import ContactLog, subscribe
                from ..simulation.scene import FIELD

                stream = stack.enter_context((run_dir/"contacts.csv").open("x", newline=""))
                contacts = ContactLog(stream, ROBOT, metadata["floor"], FIELD)
                subscription = subscribe(contacts)
                if args.contact_probe:
                    result["mode"] = "stationary_contact_probe"
                    max_steps = settle_steps
            comparison = None
            estimator = None
            if args.gyro:
                from ..sensors.lidar import ros_base_pose
                from .gyro_comparison import Comparison, OdometryLog

                gyro_log = stack.enter_context((run_dir/"gyro.csv").open("x", newline="", encoding="utf-8"))
                comparison = Comparison(gyro_log, scenario, ros_base_pose(states["body"])[3:], dt,
                                        args.bias_deg_s, profile=args.gyro_profile,
                                        seed=42 if args.gyro_noise_seed is None else args.gyro_noise_seed)
                metadata["gyro_comparison"] = comparison.config
                if dt != ODOM_DT:
                    raise ValueError("Calibrated odometry requires 60 Hz")
                estimator = CalibratedOdometry(Pose2D(*scenario.start, scenario.yaw))
                metadata["odometry"] = dict(calibration_steps=HZ, max_std_rad_s=MAX_STD_RAD_S,
                                            initial_pose="scenario start")
                odom_log = stack.enter_context((run_dir/"odometry.csv").open("x", newline="", encoding="utf-8"))
                odometry_log = OdometryLog(odom_log)
                write_json(run_dir/"metadata.json", metadata)
            overlay = None
            if args.draw_navigation:
                from ..simulation.navigation_overlay import NavigationOverlay, kit_draw

                overlay = NavigationOverlay(kit_draw(), plan.waypoints, previous, args.ray_step)
                stack.callback(overlay.clear)
                # Set an initial overview once. The user can freely orbit or zoom.
                sim.set_camera_view(eye=(1.0, -7.0, 16.0), target=(1.0, 0.0, 0.0))
                metadata["navigation_overlay"] = {"ray_step": args.ray_step, "backend": "isaacsim.util.debug_draw"}
                print("Viewport: green A*, yellow trail, cyan rays, red hits", flush=True)
            recorder = None
            if args.lidar:
                from ..sensors.physx import live_raycast
                from ..sensors.recording import PhysxRecorder, SurfaceLog

                scans = stack.enter_context((run_dir/"scans.jsonl").open("x", encoding="utf-8"))
                surfaces = None
                if args.lidar_surfaces:
                    stream = stack.enter_context((run_dir/"surfaces.jsonl").open("x", encoding="utf-8"))
                    surfaces = SurfaceLog(stream)
                    metadata["lidar_surfaces"] = "surfaces.jsonl"
                cast = live_raycast(ROBOT, surfaces.paths.append if surfaces else None)
                recorder = PhysxRecorder(scans, dt, cast)
                metadata["lidar"] = recorder.info
                write_json(run_dir/"metadata.json", metadata)
            stream = stack.enter_context((run_dir/"trajectory.csv").open("w", newline="", encoding="utf-8"))
            writer = csv.writer(stream)
            writer.writerow(["sim_s", "phase", "x_m", "y_m", "z_m", "heading_rad",
                             "roll_rad", "pitch_rad", "waypoint_index",
                             "PosX_surface_y_mps", "NegX_surface_y_mps",
                             "geometric_body_clearance_m", "max_fixed_joint_gap_m",
                             "forward_command_mps", "yaw_command_rad_s"])
            writer.writerow([0, "spawn", *current, follower.index, 0, 0, min_clearance, 0, 0, 0])
            live = getattr(args, "live_sensors", False)
            if live:
                # The profile and both log headers must be visible before the reader starts.
                gyro_log.flush()
                (run_dir/"sensors.ready").touch(exist_ok=False)
                next_tick = time.monotonic()
            for i in range(max_steps):
                if args.lane_motion:
                    expected = motion.position((i+1)*dt)
                    barrel_xyz[:] = expected
                    barrel.set_kinematic_targets(barrel_target, barrel_indices)
                if args.temporary_lane and i == metadata["obstacle_response"]["remove_after_step"]:
                    # The schedule is private to the simulated world and geometric scorer.
                    from ..simulation.scene import FIELD, required
                    if not required(stage, FIELD+"/"+fixture.prim).SetActive(False):
                        raise RuntimeError("Could not deactivate the temporary fixture")
                    world = scenario
                    result["fixture_removed_after_step"] = i
                if i < settle_steps:
                    phase, target_cmd = "settle", ZERO_MOTION
                else:
                    phase = "stop" if follower.done else "follow"
                    feedback = control_pose(args.pose_source, current, estimator)
                    if response is None:
                        target_cmd = follower.target(*feedback, drive.current)
                    else:
                        if response.braking:
                            phase = "brake"
                        target_cmd = response.target(round(i*dt*1e9), feedback, drive.current)
                        if response.follower is not follower:
                            follower = response.follower
                            if overlay is not None:
                                overlay.set_plan(follower.waypoints)
                tracks = drive.step(target_cmd, dt)
                pos, neg = tracks.pos_x_mps, tracks.neg_x_mps
                # In overlay mode render once, after submitting this step's scan.
                if contacts is not None:
                    contacts.begin(i+1)
                sim.step(render=render and overlay is None)
                if args.lane_motion:
                    xyz = wp.to_torch(barrel.get_transforms())[0].tolist()[:3]
                    cylinder.writerow((i+1, *xyz))
                    if not math.dist(xyz, expected) < 1e-5:
                        raise RuntimeError(f"Cylinder did not follow script at step {i+1}: {xyz} vs {expected}")
                    actual = replace(fixture, center=tuple(xyz[:2]))
                    world = replace(scenario, obstacles=(*scenario.obstacles, actual))
                if contacts is not None:
                    contacts.check()
                states = read_states()
                current = pose(states["body"])
                if recorder is not None:
                    scan = recorder.step(i+1, states["body"])
                    if surfaces is not None and scan is not None:
                        surfaces.append(scan)
                    if overlay is not None and scan is not None:
                        overlay.update(scan)
                if overlay is not None:
                    sim.render()
                elapsed = (i+1)*dt
                if comparison is not None:
                    stamp = round(elapsed*1e9)
                    wz = comparison.step(stamp, drive.current, ros_base_pose(states["body"]))
                    if estimator is not None:
                        try:
                            estimator.step(drive.current, wz)
                        except ValueError as exc:
                            result["odometry_error"] = str(exc)
                            if args.pose_source == "odometry":
                                raise
                            # A rejected calibration must not interrupt a passive PhysX run.
                            estimator = None
                        if estimator is not None and estimator.pose is not None:
                            odometry_log.record(stamp, current, estimator.pose, follower.index)
                            if response is not None and scan is not None:
                                p = estimator.pose
                                response.observe(stamp, (p.x, p.y, p.yaw), scan.ranges_m)
                if live:
                    gyro_log.flush()
                    # Cap wall-clock speed without changing the PhysX step or catching up in bursts.
                    next_tick += dt
                    time.sleep(max(0.0, next_tick - time.monotonic()))
                    next_tick = max(next_tick, time.monotonic())
                travel += math.dist(previous, current[:2])
                clear = world.center_clearance(current[:2])-world.body_radius
                min_clearance = min(min_clearance, clear)
                max_tilt = max(max_tilt, abs(math.degrees(current[4])), abs(math.degrees(current[5])))
                gap = max(math.dist(anchor(states["body"], frames[side][0]),
                                    anchor(states[side], frames[side][1])) for side in TRACKS)
                max_gap = max(max_gap, gap)
                if not world.safe_motion(previous, current[:2]):
                    status = "geometric_guard"
                elif max_tilt > 10:
                    status = "tilt_limit"
                elif gap > 0.02:
                    status = "fixed_joint_limit"
                elif response is not None and response.status:
                    status = response.status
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
            if contacts is not None:
                subscription = None
                result["contacts"] = contacts.summary()
                result["contact_events_measured"] = True
                if args.contact_probe and status == "timeout":
                    pad = metadata["contacts"]["pad"]
                    pair = tuple(sorted((TRACKS["PosX"], pad)))
                    status = "probe_verified" if contacts.pairs[pair] else "probe_failed"
            if recorder is not None:
                result["lidar"] = recorder.finish()
            if overlay is not None:
                result["overlay_frames"] = overlay.frames
            if comparison is not None:
                result["gyro_comparison"] = comparison.summary()
            if estimator is not None and odometry_log.samples:
                result["odometry"] = odometry_log.summary(estimator.bias)
        result.update(status=status, success=status=="goal_reached", elapsed_sim_s=elapsed,
                      travelled_m=travel, final_pose=list(current),
                      goal_error_m=math.dist(previous, scenario.goal),
                      min_geometric_body_clearance_m=min_clearance, max_tilt_deg=max_tilt,
                      max_fixed_joint_gap_m=max_gap, completed_waypoints=follower.index,
                      waypoint_count=len(follower.waypoints))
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
