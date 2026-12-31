"""Observe two estimates in parallel. Ground truth is used for sensor synthesis and scoring."""
import csv
import math
from dataclasses import asdict

from ..geometry import wrap
from ..localization.dead_reckoning import Pose2D, FORWARD_GAIN, TURN_GAIN
from ..sensors.gyro import body_rates
from ..simulation.pose import rotate
from .gyro_conditions import PROFILES, z_offsets


class Comparison:
    def __init__(self, stream, scenario, initial_q, dt, bias_deg_s=0.0, *,
                 profile="baseline", seed=42):
        if not math.isfinite(bias_deg_s) or not math.isfinite(dt) or dt <= 0:
            raise ValueError("Invalid gyro settings")
        self.dt = dt
        self.bias = math.radians(bias_deg_s)
        condition = PROFILES[profile]
        self.offsets = z_offsets(condition, dt, seed) if profile != "baseline" else None
        self.previous = initial_q
        self.n = 0
        self.poses = dict.fromkeys(("commands", "gyro"), Pose2D(*scenario.start, scenario.yaw))
        self.stats = {k: [0.0, 0.0, 0.0] for k in self.poses}
        self.config = dict(frame="sim_base_link", dt_s=dt, gyro_bias_deg_s=bias_deg_s,
                           profile=profile, noise_seed=seed, **asdict(condition),
                           forward_gain=FORWARD_GAIN, turn_gain=TURN_GAIN,
                           translation="nominal command model, no encoders",
                           gyro_source="synthetic relative rotation of consecutive simulated poses")
        self.writer = csv.writer(stream)
        self.writer.writerow(["stamp_ns", "wx_rad_s", "wy_rad_s", "wz_rad_s",
                              "forward_command_mps", "yaw_command_rad_s"] +
                             [f"{k}_{unit}" for k in self.poses
                              for unit in ("x_m","y_m","yaw_rad","error_m","yaw_error_deg")])

    def step(self, stamp_ns, command, base):
        if stamp_ns != round((self.n + 1) * self.dt * 1e9):
            raise ValueError("Missing or repeated gyro input")
        wx, wy, wz = body_rates(self.previous, base[3:], self.dt)
        self.previous = base[3:]
        wz += self.bias
        if self.offsets is not None:
            wz += next(self.offsets)
        self.poses["commands"] = self.poses["commands"].advance(self.dt, command)
        self.poses["gyro"] = self.poses["gyro"].advance(self.dt, command, wz)
        # Score after prediction. Never feed pose errors back to either integrator.
        fx, fy, _ = rotate(base[3:], (1, 0, 0))
        heading = math.atan2(fy, fx)
        row = [stamp_ns, wx, wy, wz, command.forward_mps, command.yaw_rad_s]
        for k, pose in self.poses.items():
            error = math.hypot(pose.x-base[0], pose.y-base[1])
            yaw_error = math.degrees(wrap(pose.yaw-heading))
            row.extend((pose.x, pose.y, pose.yaw, error, yaw_error))
            stats = self.stats[k]
            stats[0] += error**2
            stats[1] = max(stats[1], error)
            stats[2] = error
        self.writer.writerow(row)
        self.n += 1
        return wz

    def summary(self):
        if not self.n:
            raise ValueError("Empty gyro comparison")
        return {"samples": self.n, **{
            k: dict(rmse_xy_m=math.sqrt(square/self.n), max_xy_m=peak, final_xy_m=final)
            for k, (square, peak, final) in self.stats.items()}}


class OdometryLog:
    """Record both poses after each step. Score only integrated estimates."""
    def __init__(self, stream):
        self.writer = csv.writer(stream)
        self.writer.writerow(["stamp_ns", "physx_x_m", "physx_y_m", "physx_yaw_rad",
                              "odom_x_m", "odom_y_m", "odom_yaw_rad", "waypoint_index"])
        self.samples = 0
        self.squared = self.peak = self.final = 0.0

    def record(self, stamp, truth, pose, index):
        self.writer.writerow([stamp, *truth[:2], truth[3], pose.x, pose.y, pose.yaw, index])
        if stamp == 1_000_000_000:  # planned initial pose at the end of calibration
            return
        self.final = math.hypot(pose.x-truth[0], pose.y-truth[1])
        self.squared += self.final**2
        self.peak = max(self.peak, self.final)
        self.samples += 1

    def summary(self, bias):
        return dict(samples=self.samples, bias_deg_s=math.degrees(bias),
                    rmse_xy_m=math.sqrt(self.squared/self.samples), max_xy_m=self.peak,
                    final_xy_m=self.final)
