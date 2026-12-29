"""Replay a Stage 3 gyro log. Only the scorer reads reference trajectories."""
import csv
import json
import math
from itertools import islice

from ..drive import MotionCommand
from ..geometry import wrap
from ..localization.dead_reckoning import Pose2D
from ..localization.gyro_bias import stationary_bias
from ..planning.scenario import Scenario
from .provenance import sha

HZ = 60
DT = 1 / HZ
# Simulation-only dispersion guard. Does not detect uniform external rotation.
MAX_STD_RAD_S = math.radians(0.01)


def observation(step, row):
    if int(row["stamp_ns"]) != round(step * DT * 1e9):
        raise ValueError(f"Unexpected gyro timestamp at step {step}")
    command = MotionCommand(float(row["forward_command_mps"]), float(row["yaw_command_rad_s"]))
    wz = float(row["wz_rad_s"])
    if not math.isfinite(wz):
        raise ValueError("Invalid gyro sample")
    return command, wz


def observations(rows):
    for step, row in enumerate(rows, 1):
        yield observation(step, row)


def evaluate(rows, reference, start, steps):
    """Hold both estimates at the planned start until the one-second settle ends."""
    samples = observations(rows)
    window = list(islice(samples, HZ))
    if len(window) != HZ or steps <= HZ:
        raise ValueError("Need one second at rest and subsequent motion data")
    bias = stationary_bias(window, max_std_rad_s=MAX_STD_RAD_S)
    estimates = {"raw": start, "corrected": start}
    squared = dict.fromkeys(estimates, 0.0)
    final_yaw = {}
    count = 0

    def truth(step):
        row = next(reference, None)
        if row is None or round(float(row["sim_s"]) * 1e9) != round(step * DT * 1e9):
            raise ValueError(f"Unexpected trajectory timestamp at step {step}")
        return row

    if truth(0)["phase"] != "spawn":
        raise ValueError("Missing spawn")
    for tick in range(6, HZ + 1, 6):
        if truth(tick)["phase"] != "settle":
            raise ValueError("Missing stationary interval")
    step = HZ
    for step, (command, wz) in enumerate(samples, HZ + 1):
        if step > steps:
            raise ValueError("Extra gyro sample")
        estimates["raw"] = estimates["raw"].advance(DT, command, wz)
        estimates["corrected"] = estimates["corrected"].advance(DT, command, wz - bias)
        if step % 6 and step != steps:
            continue
        row = truth(step)
        x, y, yaw = (float(row[key]) for key in ("x_m", "y_m", "heading_rad"))
        if not all(map(math.isfinite, (x, y, yaw))):
            raise ValueError("Invalid reference pose")
        for key, pose in estimates.items():
            squared[key] += (pose.x - x)**2 + (pose.y - y)**2
            final_yaw[key] = math.degrees(wrap(pose.yaw - yaw))
        count += 1
    if step != steps or next(reference, None) is not None:
        raise ValueError("Incomplete gyro or extra trajectory data")
    return {"bias_deg_s": math.degrees(bias), "reference_samples": count,
            "rmse_xy_m": {k: math.sqrt(v / count) for k, v in squared.items()},
            "final_yaw_error_deg": final_yaw}


def replay(run):
    meta = json.loads((run/"metadata.json").read_text())
    result = json.loads((run/"result.json").read_text())
    scenario_file = run/"scene_copy/scenario.json"
    steps = result["gyro_comparison"]["samples"]
    if (not result["physics_executed"] or not result["success"]
            or meta["physics_dt_s"] != DT or meta["gyro_comparison"]["frame"] != "sim_base_link"
            or meta["scenario_sha256"] != sha(scenario_file)
            or not math.isclose(steps * DT, result["elapsed_sim_s"], abs_tol=1e-9)):
        raise ValueError("Expected a complete 60 Hz simulation and matching scenario")
    scenario = Scenario.load(scenario_file)
    with (run/"gyro.csv").open(newline="") as gyro, (run/"trajectory.csv").open(newline="") as truth:
        return evaluate(csv.DictReader(gyro), csv.DictReader(truth),
                        Pose2D(*scenario.start, scenario.yaw), steps)
