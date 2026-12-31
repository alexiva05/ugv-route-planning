"""Experimental, range-only check of the first second in the v1 simulator."""
import math

from ..sensors.lidar import BEAMS, PERIOD_NS, RANGE_MAX, RANGE_MIN, RATE_HZ

# Ideal simulated ranges only. This threshold is not a hardware specification.
MAX_CHANGE_M = 50e-6
MIN_COMMON = 100


def check_window(window):
    """Compare every scan to the first at fixed bearings, without pose or gyro.

    Stable ranges cannot rule out motion along a featureless wall or in
    rotationally symmetric geometry. Missing coverage is inconclusive.
    """
    if len(window) != RATE_HZ:
        raise ValueError("Expected one second of scans")
    peak = 0.
    common = BEAMS
    first = window[0][1]
    for i, (stamp, ranges) in enumerate(window, 1):
        if (stamp != i*PERIOD_NS or len(ranges) != BEAMS or
                any(r is not None and not RANGE_MIN <= r <= RANGE_MAX for r in ranges)):
            raise ValueError("Invalid calibration scan")
        deltas = sorted(abs(a-b) for a, b in zip(first, ranges) if a is not None and b is not None)
        common = min(common, len(deltas))
        if deltas:
            peak = max(peak, deltas[math.ceil(.90*len(deltas))-1])
    if common < MIN_COMMON:
        return dict(state="insufficient", common_beams=common, max_p90_m=None)
    return dict(state="stable" if peak <= MAX_CHANGE_M else "changed",
                common_beams=common, max_p90_m=peak)
