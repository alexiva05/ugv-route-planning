"""Obstacle updates from range endpoints and the navigation pose only."""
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


def visible_free_beams(obstacle, pose, ranges, min_beams):
    """Require positive returns beyond the entire disk, never infer free space from nulls."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    a, b = obstacle.center[0]-x, obstacle.center[1]-y
    u, v = c*a+s*b, c*b-s*a
    if math.hypot(u, v) <= obstacle.radius + RANGE_MIN:
        return 0
    count = 0
    for (dx, dy, _), distance in zip(DIRECTIONS, ranges, strict=True):
        along = u*dx + v*dy
        square = obstacle.radius**2 - (u*dy-v*dx)**2
        if along <= 0 or square < 0:
            continue
        if distance is None or distance <= along + math.sqrt(square):
            return 0
        count += 1
    return count if count >= min_beams else 0


class LocalMap:
    def __init__(self, scenario, config=DetectionConfig(), *, tracking=False):
        self.base = scenario
        self.tracking = tracking
        self.history = {}
        self.scenario = scenario
        self.config = config
        self.last_stamp = None
        self.pending = []
        self.updates = []
        self.active = {}
        self.free_scans = {}

    def _associate(self, groups, changes):
        """One-to-one nearest matches. Unmatched disks remain occupied through dropouts."""
        edges = sorted((math.dist(center, disk.center), key, i)
                       for key, disk in self.active.items()
                       for i, (center, _, _) in enumerate(groups))
        used = set()
        for distance, key, i in edges:
            if distance > self.config.match_m:
                break
            history = self.history[key]
            if i in used or history[-1][0] == self.last_stamp:
                continue
            used.add(i)
            center, radius, count = groups[i]
            disk = replace(self.active[key], center=center, radius=radius)
            self.active[key] = disk
            history.append((self.last_stamp, disk))
            changes.append(dict(stamp_ns=self.last_stamp, track_id=key, tracked=True,
                                center_m=center, radius_m=radius, beams=count))
        self.scenario = replace(self.base, obstacles=(*self.base.obstacles, *self.active.values()))
        return [group for i, group in enumerate(groups) if i not in used]

    def observe(self, stamp_ns, pose, ranges):
        """Require a cluster to persist across contiguous scans before committing it."""
        if (stamp_ns <= 0 or stamp_ns % PERIOD_NS or
                self.last_stamp is not None and stamp_ns != self.last_stamp + PERIOD_NS):
            raise ValueError("Non-contiguous scan")
        self.last_stamp = stamp_ns
        pending = []
        changes = []
        # Mask only fixed geometry when tracking. Masking a previous detection
        # would hide the next return until the object had moved a full diameter.
        background = self.base if self.tracking else self.scenario
        groups = list(candidates(background, pose, ranges, self.config))
        if self.tracking:
            groups = self._associate(groups, changes)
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
            self.active[obstacle.prim] = obstacle
            changes.append(dict(stamp_ns=stamp_ns, center_m=mean, radius_m=bound, beams=count))
            if self.tracking:
                self.history[obstacle.prim] = [(stamp_ns, obstacle)]
                changes[-1]["track_id"] = obstacle.prim
        self.pending = pending
        return changes

    def clear_visible(self, pose, ranges):
        """Only after observe() validated this scan, and only while stopped."""
        cleared = []
        for key, disk in list(self.active.items()):
            beams = visible_free_beams(disk, pose, ranges, self.config.min_beams)
            if self.tracking:
                # Require positive evidence for the entire observed trace. An
                # association alone cannot prove the previous location is free.
                history = self.history[key]
                if self.pending or history[-1][0] == self.last_stamp:
                    beams = 0
                elif beams:
                    for _, previous in history[:-1]:
                        beams = min(beams, visible_free_beams(previous, pose, ranges, self.config.min_beams))
                        if not beams:
                            break
            self.free_scans[key] = self.free_scans.get(key, 0) + 1 if beams else 0
            if self.free_scans[key] < self.config.min_scans:
                continue
            objects = tuple(o for o in self.scenario.obstacles if o is not disk)
            self.scenario = replace(self.scenario, obstacles=objects)
            del self.active[key]
            cleared.append(dict(stamp_ns=self.last_stamp, center_m=disk.center, radius_m=disk.radius,
                                beams=beams, scans=self.free_scans.pop(key)))
            if self.tracking:
                del self.history[key]
                cleared[-1]["track_id"] = key
        return cleared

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
