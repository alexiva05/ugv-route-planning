"""Deterministic four-connected A* on the known 2-D field map."""
from __future__ import annotations

import heapq
import itertools
import math
from dataclasses import dataclass

from ..geometry import Point, wrap
from .scenario import Scenario

DIRECTIONS = ((1, 0), (0, 1), (-1, 0), (0, -1))


class NoPath(ValueError):
    """No route respecting the configured footprint exists."""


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
