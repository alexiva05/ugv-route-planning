"""Static obstacle updates from range endpoints and the navigation pose only."""
import math
from dataclasses import dataclass, replace
from statistics import fmean

from ..sensors.lidar import BEAMS, DIRECTIONS, PERIOD_NS, RANGE_MIN, RANGE_MAX
from .astar import NoPath, plan_route
from .scenario import Obstacle


def route_margin(points, center, radius):
    """Signed clearance of a disk from the remaining polyline, including both ends."""
    distance = math.dist(center, points[0])
    for (x, y), (u, v) in zip(points, points[1:]):
        dx, dy = u-x, v-y
        square = dx*dx + dy*dy
        if square:
            t = ((center[0]-x)*dx + (center[1]-y)*dy)/square
            t = min(1.0, max(0.0, t))
            distance = min(distance, math.dist(center, (x+t*dx, y+t*dy)))
    return distance - radius


@dataclass(frozen=True)
class DetectionConfig:
    horizon_m: float = 2.8
    known_margin_m: float = 0.20
    cluster_gap_m: float = 0.12
    min_beams: int = 4
    min_scans: int = 3
    match_m: float = 0.18
    depth_m: float = 0.12
    padding_m: float = 0.10


def clusters(points, gap):
    """Split ordered laser endpoints at missing beams or large jumps, joining ±π."""
    groups = []
    previous = None
    for p in points:
        if p is not None:
            if previous is None or math.dist(previous, p) > gap:
                groups.append([])
            groups[-1].append(p)
        previous = p
    if (len(groups) > 1 and points[0] is not None and points[-1] is not None
            and math.dist(points[-1], points[0]) <= gap):
        groups[0] = groups.pop() + groups[0]
    return groups


def candidates(scenario, pose, ranges, cfg):
    """Approximate each unknown compact object with a padded enclosing disk."""
    x, y, yaw = pose
    if len(ranges) != BEAMS or not all(map(math.isfinite, pose)):
        raise ValueError("Invalid pose or beam count")
    c, s = math.cos(yaw), math.sin(yaw)
    points = [None] * BEAMS
    for i, d in enumerate(ranges):
        if d is None:
            continue
        if not RANGE_MIN <= d <= RANGE_MAX:
            raise ValueError("Invalid laser return")
        if d > cfg.horizon_m:
            continue
        dx, dy, _ = DIRECTIONS[i]
        p = x+d*(c*dx-s*dy), y+d*(s*dx+c*dy)
        if scenario.center_clearance(p) > cfg.known_margin_m:
            points[i] = p
    for group in clusters(points, cfg.cluster_gap_m):
        if len(group) < cfg.min_beams:
            continue
        mx, my = (fmean(axis) for axis in zip(*group))
        # Account for the unobserved far side. This prior is for compact field objects.
        bearing = math.atan2(my-y, mx-x)
        center = mx+cfg.depth_m*math.cos(bearing), my+cfg.depth_m*math.sin(bearing)
        radius = max(math.dist(center, p) for p in group) + cfg.padding_m
        yield center, radius, len(group)


class LocalMap:
    def __init__(self, scenario, config=DetectionConfig()):
        self.scenario = scenario
        self.config = config
        self.last_stamp = None
        self.pending = []
        self.updates = []

    def observe(self, stamp_ns, pose, ranges):
        """Require a cluster to persist across contiguous scans before committing it."""
        if (stamp_ns <= 0 or stamp_ns % PERIOD_NS or
                self.last_stamp is not None and stamp_ns != self.last_stamp + PERIOD_NS):
            raise ValueError("Non-contiguous scan")
        self.last_stamp = stamp_ns
        pending = []
        changes = []
        groups = list(candidates(self.scenario, pose, ranges, self.config))
        for center, radius, count in groups:
            chain = []
            if self.pending:
                best = min(self.pending, key=lambda group: math.dist(center, group[-1][0]))
                if math.dist(center, best[-1][0]) <= self.config.match_m:
                    self.pending.remove(best)
                    chain = best
            chain.append((center, radius))
            if len(chain) < self.config.min_scans:
                pending.append(chain)
                continue
            mean = tuple(fmean(axis) for axis in zip(*(p for p, _ in chain)))
            bound = max(r + math.dist(p, mean) for p, r in chain)
            obstacle = Obstacle(f"Observed_{len(self.updates)+1}", "circle", mean, radius=bound)
            self.scenario = replace(self.scenario, obstacles=(*self.scenario.obstacles, obstacle))
            self.updates.append(obstacle)
            changes.append(dict(stamp_ns=stamp_ns, center_m=mean, radius_m=bound, beams=count))
        self.pending = pending
        return changes

    def replan(self, pose, resolution):
        """Use a nearby grid anchor only if the stopped pose can join it safely."""
        x, y, yaw = pose
        anchor = tuple(round(lo+round((v-lo)/resolution)*resolution, 12)
                       for v, lo in zip((x, y), self.scenario.low))
        error = math.dist((x, y), anchor)
        # Skipping the grid anchor can displace the first edge by at most error.
        if (error > self.scenario.clearance - 0.02 or
                not self.scenario.safe_motion((x, y), anchor)):
            raise NoPath("Cannot connect stopped pose to planning grid")
        return plan_route(replace(self.scenario, start=anchor, yaw=yaw), resolution)
