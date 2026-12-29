"""Shared planar geometry conventions; metres and CCW radians."""
from __future__ import annotations

import math

Point = tuple[float, float]


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value: float, low: float, high: float) -> float:
    return min(high, max(low, value))
