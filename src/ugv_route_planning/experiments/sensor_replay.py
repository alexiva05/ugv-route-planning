"""Synchronize live or completed Stage 3 gyro and LiDAR logs in simulation time."""
import csv
import json
import math
import time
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
    if steps is not None and (type(steps) is not int or steps <= HZ):
        raise ValueError("Expected a complete calibration interval and motion data")
    scans = iter(scans)
    pose = start
    window = []
    step = 0
    for step, row in enumerate(rows, 1):
        if steps is not None and step > steps:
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
    if step <= HZ or (steps is not None and step != steps) or next(scans, None) is not None:
        raise ValueError("Incomplete gyro or extra scans")


def growing_lines(stream, end, timeout=60.0):
    """Expose complete CSV lines until the producer atomically publishes result.json."""
    pending = ""
    deadline = time.monotonic() + timeout
    while True:
        # Check before reading: once the marker exists the writer has closed the file.
        closed = end.exists()
        part = stream.readline()
        pending += part
        if pending.endswith("\n"):
            yield pending
            pending = ""
            deadline = time.monotonic() + timeout
        elif closed:
            if pending:
                raise ValueError("Partial last gyro row")
            return
        elif time.monotonic() >= deadline:
            raise TimeoutError("Timed out waiting for gyro data or result.json")
        else:
            time.sleep(0.002)


def wait_ready(run, timeout=180.0):
    deadline = time.monotonic() + timeout
    while not (run/"sensors.ready").exists():
        if (run/"result.json").exists():
            raise ValueError("Run finished without live sensor streams")
        if time.monotonic() >= deadline:
            raise TimeoutError("Waiting for Isaac sensor streams")
        time.sleep(0.05)


def completed_steps(end):
    result = json.loads(end.read_text())
    if not result["physics_executed"] or not result["success"]:
        raise ValueError("Unsuccessful PhysX run")
    steps = result["gyro_comparison"]["samples"]
    if (type(steps) is not int or steps <= HZ
            or not math.isclose(steps * DT, result["elapsed_sim_s"], abs_tol=1e-9)
            or result["lidar"]["scans"] != steps // STRIDE):
        raise ValueError("Inconsistent PhysX counters")
    return steps, result["lidar"]["valid_returns"]


def read_run(run, *, follow=False):
    end = run/"result.json"
    if follow:
        wait_ready(run)
    meta = json.loads((run/"metadata.json").read_text())
    path = run/"scene_copy/scenario.json"
    cfg = meta["gyro_comparison"]
    if (meta["physics_dt_s"] != DT or cfg["dt_s"] != DT
            or cfg["frame"] != BASE_FRAME or cfg["forward_gain"] != FORWARD_GAIN
            or meta["scenario_sha256"] != sha(path)
            or meta["lidar"] != profile("physx_raycast_all")):
        raise ValueError("Incompatible 60 Hz PhysX run")
    scene = Scenario.load(path)
    steps = None if follow else completed_steps(end)[0]
    with (run/"gyro.csv").open(newline="") as gyro, (run/"scans.jsonl").open() as lidar:
        if json.loads(lidar.readline()) != meta["lidar"]:
            raise ValueError("LiDAR profile differs from metadata")
        lidar.seek(0)
        lines = growing_lines(gyro, end) if follow else gyro
        frames = synchronize(csv.DictReader(lines), read_scans(lidar, follow=follow),
                             Pose2D(*scene.start, scene.yaw), steps)
        hits = 0
        for count, frame in enumerate(frames, 1):
            if frame.scan:
                hits += sum(r is not None for r in frame.scan.ranges_m)
            yield frame
        if (count, hits) != completed_steps(end):
            raise ValueError("Sensor counts differ from result.json")
