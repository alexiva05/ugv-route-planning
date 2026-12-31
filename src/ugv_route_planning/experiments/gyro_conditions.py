"""One-factor Z gyro experiments. Levels are synthetic, not device specifications."""
import math
from dataclasses import asdict, dataclass
from random import Random
from statistics import pstdev

from ..drive import ZERO_MOTION
from ..geometry import wrap
from ..localization.dead_reckoning import Pose2D
from ..localization.odometry import CalibratedOdometry, DT, HZ, MAX_STD_RAD_S


@dataclass(frozen=True)
class Condition:
    noise_std_deg_s: float = 0.0
    drift_deg_s2: float = 0.0
    settle_offset_deg_s: float = 0.0


PROFILES = {
    "baseline": Condition(),
    "noise": Condition(noise_std_deg_s=0.005),
    "drift": Condition(drift_deg_s2=0.00003),
    # Emulate only the gyro signature of rotation. The simulated body is not turned.
    "settle-offset": Condition(settle_offset_deg_s=0.005),
}


def z_offsets(condition, dt, seed):
    """Additional rad/s for each interval, with linear drift averaged over the step."""
    rng = Random(seed)
    step = 0
    while True:
        t = (step + 0.5) * dt
        value = condition.drift_deg_s2 * t
        if t < 1.0:
            value += condition.settle_offset_deg_s
        if condition.noise_std_deg_s:
            value += rng.gauss(0.0, condition.noise_std_deg_s)
        yield math.radians(value)
        step += 1


def trial(condition, *, bias_deg_s=0.1, rotation_deg_s=0.0, seed=42, duration_s=337):
    """Known rotation about Z during calibration, then a known turn for duration_s.

    The planned heading is zero at t=0. Compare with both accumulated truth
    and the turn since t=1, to separate the initial heading error from rate error.
    """
    offsets = z_offsets(condition, DT, seed)
    bias = math.radians(bias_deg_s)
    rotation = math.radians(rotation_deg_s)
    turn = math.radians(0.25)
    estimator = CalibratedOdometry(Pose2D(0, 0, 0))
    window = [rotation + bias + next(offsets) for _ in range(HZ)]
    std = pstdev(window)
    result = dict(**asdict(condition), bias_deg_s=bias_deg_s, rotation_deg_s=rotation_deg_s,
                  seed=seed, duration_after_calibration_s=duration_s, turn_deg_s=math.degrees(turn),
                  window_std_deg_s=math.degrees(std))
    try:
        for wz in window:
            estimator.step(ZERO_MOTION, wz)
    except ValueError:
        if std <= MAX_STD_RAD_S:
            raise
        return dict(result, accepted=False)
    for _ in range(duration_s * HZ):
        estimator.step(ZERO_MOTION, turn + bias + next(offsets))
    error = estimator.pose.yaw - turn * duration_s
    return dict(result, accepted=True, estimated_bias_deg_s=math.degrees(estimator.bias),
                turn_error_deg=math.degrees(wrap(error)),
                final_heading_error_deg=math.degrees(wrap(error - rotation)))


def calibration_suite():
    baseline = PROFILES["baseline"]
    return {
        "hz": HZ, "calibration_steps": HZ, "max_std_deg_s": math.degrees(MAX_STD_RAD_S),
        "trials": {
            "zero": trial(baseline, bias_deg_s=0.0),
            **{name: trial(condition) for name, condition in PROFILES.items()},
            "rotation": trial(baseline, rotation_deg_s=PROFILES["settle-offset"].settle_offset_deg_s),
            "excess_noise": trial(Condition(noise_std_deg_s=0.02)),
        },
    }
