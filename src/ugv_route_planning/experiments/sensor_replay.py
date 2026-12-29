"""Synchronize completed Stage 3 gyro and LiDAR logs in simulation time."""
import csv
import json
import math
from dataclasses import dataclass

from ..localization.dead_reckoning import FORWARD_GAIN, Pose2D
from ..localization.gyro_bias import stationary_bias
from ..planning.scenario import Scenario
from ..sensors.lidar import BASE_FRAME, Scan, sample_stride
from ..sensors.recording import profile, read_scans
from .gyro_calibration import DT, HZ, MAX_STD_RAD_S, observation
from .provenance import sha

STRIDE = sample_stride(DT)


@dataclass(frozen=True)
class Estimate:
    pose: Pose2D
    forward: float
    yaw_rate: float


@dataclass(frozen=True)
class Frame:
    stamp_ns: int
    scan: Scan | None
    rates: tuple[float, float, float] | None = None
    odom: Estimate | None = None


def synchronize(rows, scans, start, steps):
    """Do not use the logged estimates, simulator pose or injected bias for odometry."""
    if type(steps) is not int or steps <= HZ:
        raise ValueError("Expected a complete calibration interval and motion data")
    scans = iter(scans)
    pose = start
    window = []
    step = 0
    for step, row in enumerate(rows, 1):
        if step > steps:
            raise ValueError("Extra gyro sample")
        command, wz = observation(step, row)
        stamp = int(row["stamp_ns"])
        rates = float(row["wx_rad_s"]), float(row["wy_rad_s"]), wz
        if not all(map(math.isfinite, rates)):
            raise ValueError(f"Invalid angular velocity at step {step}")
        odom = None
        if step <= HZ:
            window.append((command, wz))
            if step == HZ:
                bias = stationary_bias(window, max_std_rad_s=MAX_STD_RAD_S)
        else:
            pose = pose.advance(DT, command, wz - bias)
            odom = Estimate(pose, FORWARD_GAIN * command.forward_mps, wz - bias)
        scan = None
        if step % STRIDE == 0:
            scan = next(scans, None)
            if scan is None or scan.stamp_ns != stamp:
                raise ValueError(f"Missing or misaligned LiDAR at step {step}")
        yield Frame(stamp, scan, rates, odom)
    # Exhaust the JSONL reader to verify its end marker even for a partial last cycle.
    if step != steps or next(scans, None) is not None:
        raise ValueError("Incomplete gyro or extra scans")


def read_run(run):
    meta = json.loads((run/"metadata.json").read_text())
    result = json.loads((run/"result.json").read_text())
    path = run/"scene_copy/scenario.json"
    cfg = meta["gyro_comparison"]
    steps = result["gyro_comparison"]["samples"]
    if (not result["physics_executed"] or not result["success"]
            or meta["physics_dt_s"] != DT or cfg["dt_s"] != DT
            or cfg["frame"] != BASE_FRAME or cfg["forward_gain"] != FORWARD_GAIN
            or meta["scenario_sha256"] != sha(path)
            or not math.isclose(steps * DT, result["elapsed_sim_s"], abs_tol=1e-9)
            or result["lidar"]["scans"] != steps // STRIDE
            or meta["lidar"] != profile("physx_raycast_all")):
        raise ValueError("Incompatible or incomplete 60 Hz PhysX run")
    scene = Scenario.load(path)
    with (run/"gyro.csv").open(newline="") as gyro, (run/"scans.jsonl").open() as lidar:
        if json.loads(lidar.readline()) != meta["lidar"]:
            raise ValueError("LiDAR profile differs from metadata")
        lidar.seek(0)
        hits = 0
        for frame in synchronize(csv.DictReader(gyro), read_scans(lidar),
                                 Pose2D(*scene.start, scene.yaw), steps):
            if frame.scan:
                hits += sum(r is not None for r in frame.scan.ranges_m)
            yield frame
        if hits != result["lidar"]["valid_returns"]:
            raise ValueError("LiDAR hit count differs from result.json")
