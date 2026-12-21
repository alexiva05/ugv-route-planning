"""Deterministic 2-D known-map planner and calibrated surface-drive follower.

Coordinates: metres, XY, heading CCW from +X. The planning disk encloses
the full PDF rectangle at *every* heading, including in-place rotation.
No Isaac, NumPy or ROS dependencies.
"""
from __future__ import annotations

import heapq
import itertools
import json
import math
from dataclasses import dataclass
from pathlib import Path

from .drive import DriveProfile, MotionCommand, STAGE3_PROFILE, ZERO_MOTION, clamp

PDF_SIZE = (1.16, 1.07, 1.02)
SOURCE_COMMIT = "bbd1fa2f021ee1a8418c2df3828f99955d82f3f8"
DIRECTIONS = ((1, 0), (0, 1), (-1, 0), (0, -1))
Point = tuple[float, float]


class NoPath(ValueError):
    """No route respecting the configured footprint exists."""


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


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


@dataclass(frozen=True)
class Plan:
    points: tuple[Point, ...]
    waypoints: tuple[Point, ...]
    expanded: int
    resolution: float
    min_center_clearance: float

    @property
    def length(self):
        return sum(math.dist(a, b) for a, b in zip(self.points, self.points[1:]))

    def as_dict(self, scenario):
        return {
            "planner": "A* 4-connected; lexicographic grid length then turns",
            "frame": "XY metres, heading CCW from +X",
            "resolution_m": self.resolution,
            "body_size_m": list(scenario.size),
            "body_circumscribed_radius_m": scenario.body_radius,
            "provisional_clearance_m": scenario.clearance,
            "inflation_radius_m": scenario.plan_radius,
            "path_length_m": self.length,
            "min_center_clearance_m": self.min_center_clearance,
            "min_guaranteed_body_clearance_m": self.min_center_clearance - scenario.body_radius,
            "expanded_states": self.expanded,
            "grid_path_xy_m": self.points,
            "waypoints_xy_m": self.waypoints,
        }


def plan_route(scenario: Scenario, resolution=0.1) -> Plan:
    """4-neighbour A*: validate swept edges, optimize shortest length then turns.

    Spawn and goal are exact grid nodes in agro-field-v0. Reject incompatible
    resolutions rather than silently snapping the robot or its destination.
    """
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("Resolution must be finite and positive")

    def index(p):
        cell = tuple(round((x - lo) / resolution) for x, lo in zip(p, scenario.low))
        if math.dist(p, point(cell)) > 1e-7:
            raise ValueError(f"Endpoint {p} is not on the {resolution} m grid")
        return cell

    def point(cell):
        return tuple(round(lo + i * resolution, 12) for lo, i in zip(scenario.low, cell))

    start, goal = index(scenario.start), index(scenario.goal)
    radius = scenario.plan_radius
    for name, p in (("start", scenario.start), ("goal", scenario.goal)):
        if scenario.center_clearance(p) < radius:
            raise NoPath(f"{name} cannot fit the inflated robot")
    # Direction is part of state so the secondary turn objective is exact.
    start_dir = min(range(4), key=lambda i: abs(wrap(scenario.yaw - i * math.pi / 2)))
    first = (*start, start_dir)
    seq = itertools.count()
    def heuristic(x, y):
        return abs(x - goal[0]) + abs(y - goal[1])

    queue = [(heuristic(*start), 0, heuristic(*start), next(seq), first, 0)]
    best = {first: (0, 0)}
    previous = {}
    expanded = 0
    while queue:
        _, turns, _, _, current, steps = heapq.heappop(queue)
        if best[current] != (steps, turns):
            continue
        expanded += 1
        x, y, old_dir = current
        if (x, y) == goal:
            break
        for direction, (dx, dy) in enumerate(DIRECTIONS):
            nxt = (x + dx, y + dy, direction)
            if scenario.cardinal_clearance(point((x, y)), point(nxt[:2])) + 1e-10 < radius:
                continue
            cost = (steps + 1, turns + (direction != old_dir))
            if nxt in best and best[nxt] <= cost:
                continue
            best[nxt], previous[nxt] = cost, current
            h = heuristic(*nxt[:2])
            heapq.heappush(queue, (cost[0] + h, cost[1], h, next(seq), nxt, cost[0]))
    else:
        raise NoPath("No route satisfies the inflated robot footprint")

    cells = [current]
    while cells[-1] != first:
        cells.append(previous[cells[-1]])
    cells.reverse()
    points = tuple(point(cell[:2]) for cell in cells)
    # Merge only collinear same-direction edges; never cut a corner.
    waypoints = [points[0]]
    for i in range(1, len(points) - 1):
        if cells[i][2] != cells[i+1][2]:
            waypoints.append(points[i])
    if len(points) > 1:
        waypoints.append(points[-1])
    edges = list(zip(waypoints, waypoints[1:])) or [(points[0], points[0])]
    minimum = min(scenario.cardinal_clearance(a, b) for a, b in edges)
    if minimum + 1e-10 < radius:
        raise RuntimeError("Internal error: merged path is not collision-free")
    return Plan(points, tuple(waypoints), expanded, resolution, minimum)


@dataclass
class Follower:
    """Point-and-turn controller; produces only nominal body commands.

    The actuator boundary owns ramping, mixing and I/O. Pass its last applied
    command to keep the historic stop-before-next-waypoint behavior.
    """
    waypoints: tuple[Point, ...]
    waypoint_tolerance: float = 0.06
    profile: DriveProfile = STAGE3_PROFILE
    index: int = 1

    @property
    def done(self):
        return self.index >= len(self.waypoints)

    def target(self, x, y, heading, applied: MotionCommand) -> MotionCommand:
        if self.done:
            return ZERO_MOTION
        dx, dy = self.waypoints[self.index][0] - x, self.waypoints[self.index][1] - y
        distance = math.hypot(dx, dy)
        if distance <= self.waypoint_tolerance:
            if applied.stopped:
                self.index += 1
            return ZERO_MOTION
        error = wrap(math.atan2(dy, dx) - heading)
        target_w = clamp(2.0 * error, -self.profile.max_yaw_rad_s,
                         self.profile.max_yaw_rad_s)
        target_v = (min(self.profile.max_forward_mps, max(0.06, 0.8 * distance))
                    if abs(error) < 0.16 else 0.0)
        return MotionCommand(target_v, target_w)
