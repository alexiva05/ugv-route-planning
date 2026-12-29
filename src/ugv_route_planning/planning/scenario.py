"""Known field geometry, footprint, and continuous clearance checks."""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

from ..geometry import Point

PDF_SIZE = (1.16, 1.07, 1.02)


@dataclass(frozen=True)
class Obstacle:
    prim: str
    kind: str
    center: Point
    size: Point | None = None
    radius: float | None = None


@dataclass(frozen=True)
class Scenario:
    low: Point
    high: Point
    start: Point
    goal: Point
    yaw: float
    goal_radius: float
    size: tuple[float, float, float]
    clearance: float
    obstacles: tuple[Obstacle, ...]

    @property
    def body_radius(self):
        return math.hypot(self.size[0], self.size[1]) / 2

    @property
    def plan_radius(self):
        return self.body_radius + self.clearance

    @classmethod
    def load(cls, path):
        d = json.loads(Path(path).read_text(encoding="utf-8"))

        def pair(value):
            if len(value) != 2 or not all(math.isfinite(x) for x in value):
                raise ValueError(f"Expected finite XY pair, got {value}")
            return tuple(map(float, value))

        if d["units"] != "m" or d["frame"] != "field local XY with Z up":
            raise ValueError("Expected metre-scale XY field with Z up")
        size = tuple(d["robot"]["reference_body_size_m"])
        if size != PDF_SIZE:
            raise ValueError(f"Geometry differs from the robot PDF: {size}")
        clearance = float(d["robot"]["provisional_side_clearance_m"])
        low, high = map(pair, d["bounds_xy_m"])
        if any(a >= b for a, b in zip(low, high)):
            raise ValueError("Invalid field bounds")
        if not math.isfinite(clearance) or clearance < 0:
            raise ValueError("Invalid clearance")
        obstacles = []
        for o in d["non_traversable"]:
            center = pair(o["center_m"])
            if o["kind"] == "box":
                size_xy = pair(o["size_m"])
                if min(size_xy) <= 0:
                    raise ValueError("Invalid box")
                obstacles.append(Obstacle(o["prim"], o["kind"], center, size=size_xy))
            elif o["kind"] == "circle":
                radius = float(o["radius_m"])
                if not math.isfinite(radius) or radius <= 0:
                    raise ValueError("Invalid circle")
                obstacles.append(Obstacle(o["prim"], o["kind"], center, radius=radius))
            else:
                raise ValueError(f"Unsupported obstacle: {o}")
        if len({o.prim for o in obstacles}) != len(obstacles):
            raise ValueError("Duplicate obstacle prims")
        yaw, goal_radius = float(d["spawn_yaw_rad"]), float(d["goal_radius_m"])
        if not math.isfinite(yaw) or not math.isfinite(goal_radius) or goal_radius <= 0:
            raise ValueError("Invalid spawn yaw or goal radius")
        return cls(low, high, pair(d["spawn_xy_m"]), pair(d["goal_xy_m"]),
                   yaw, goal_radius, size, clearance, tuple(obstacles))

    def center_clearance(self, p: Point) -> float:
        """Distance to forbidden obstacles and outside of the field (metres)."""
        return self.cardinal_clearance(p, p)

    def cardinal_clearance(self, a: Point, b: Point) -> float:
        """Exact minimum center clearance over a horizontal/vertical segment.

        Boxes are measured by Euclidean distance, circles by point-to-segment
        distance minus radius. Field edges count as obstacles.
        """
        if abs(a[0] - b[0]) > 1e-8 and abs(a[1] - b[1]) > 1e-8:
            raise ValueError("Expected a cardinal segment")
        lo = tuple(min(x, y) for x, y in zip(a, b))
        hi = tuple(max(x, y) for x, y in zip(a, b))
        result = min(*(lo[i] - self.low[i] for i in range(2)),
                     *(self.high[i] - hi[i] for i in range(2)))
        for o in self.obstacles:
            if o.kind == "box":
                gaps = [max(0.0, lo[i] - (o.center[i] + o.size[i] / 2),
                            (o.center[i] - o.size[i] / 2) - hi[i]) for i in range(2)]
                result = min(result, math.hypot(*gaps))
            else:
                gaps = [max(0.0, lo[i] - o.center[i], o.center[i] - hi[i]) for i in range(2)]
                result = min(result, math.hypot(*gaps) - o.radius)
        return result

    def safe_motion(self, a, b, reserve=0.02):
        """Conservative swept-disk check for measured arbitrary short segments.

        Distance-to-obstacle is 1-Lipschitz. Every point on the segment is
        within half its length of an endpoint. This is a geometric guard,
        not a PhysX contact measurement.
        """
        threshold = self.body_radius + reserve + math.dist(a, b) / 2
        return min(self.center_clearance(a), self.center_clearance(b)) >= threshold
