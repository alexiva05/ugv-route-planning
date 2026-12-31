"""Estimate a constant Z rate offset during a known stationary interval."""
import math
from statistics import fmean, pstdev


def stationary_bias(samples, *, max_std_rad_s):
    """Samples are (command, wz). The caller must independently ensure rest."""
    if not math.isfinite(max_std_rad_s) or max_std_rad_s <= 0:
        raise ValueError("Invalid dispersion threshold")
    values = []
    for command, wz in samples:
        if not command.stopped or not math.isfinite(wz):
            raise ValueError("Expected zero commands and finite gyro readings")
        values.append(wz)
    if len(values) < 2 or pstdev(values) > max_std_rad_s:
        raise ValueError("Insufficient or unstable gyro readings")
    return fmean(values)
