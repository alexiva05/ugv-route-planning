"""Audit the identity of the first surface at grazing angles on a recorded route."""
import csv
import json
import math
from collections import Counter

from ..planning.scenario import Scenario
from ..sensors.lidar import BEAMS, DIRECTIONS, MOUNT, RANGE_MAX, RANGE_MIN
from ..sensors.recording import profile, read_scans
from ..sensors.reference import intersection
from ..simulation.pose import rotate
from .provenance import sha

FIELD = "/World/AgroField/"
RANGE_ALERT_M = 0.01


def nearest(obstacles, origin, direction):
    """Project a unit spatial beam into XY. Return the slant range to a vertical side."""
    norm = math.hypot(*direction[:2])
    if norm < 1e-12:
        raise ValueError("Vertical beam has no horizontal projection")
    xy = direction[0]/norm, direction[1]/norm
    closest = None
    name = None
    for obj in obstacles:
        d = intersection(obj, origin, xy, RANGE_MAX * norm)
        if d is not None and (closest is None or d < closest):
            closest, name = d, obj.prim
    if closest is None or closest < RANGE_MIN * norm:
        return None, None
    return name, closest / norm


def grazing_gap(obj, origin, direction):
    """Signed perpendicular gap to a silhouette line, negative on the inside."""
    dx, dy = direction[:2]
    x, y = obj.center[0]-origin[0], obj.center[1]-origin[1]
    norm = math.hypot(dx, dy)
    support = (obj.radius if obj.kind == "circle" else
               (abs(dy)*obj.size[0] + abs(dx)*obj.size[1]) / (2*norm))
    return abs(x*dy-y*dx)/norm - support


def category(actual, expected):
    if actual is None:
        return "missing" if expected is not None else "empty"
    if expected is None:
        return "extra"
    return "same" if actual == expected else "different"


def surface_paths(scan, stream):
    record = json.loads(next(stream, "null"))
    if (not isinstance(record, list) or len(record) != 2 or record[0] != scan.stamp_ns
            or not isinstance(record[1], list) or len(record[1]) != BEAMS):
        raise ValueError(f"Missing or misaligned surfaces at {scan.stamp_ns}")
    for path, distance in zip(record[1], scan.ranges_m):
        if ((distance is None) != (path is None)
                or path is not None and (not isinstance(path, str) or not path.startswith("/"))):
            raise ValueError("Surface identity disagrees with return mask")
    return record[1]


def audit(scans, surfaces, trajectory, scenario):
    objects = {o.prim: o for o in scenario.obstacles}
    counts = Counter()
    events = []
    rows = csv.DictReader(trajectory)
    if float(next(rows)["sim_s"]) != 0:
        raise ValueError("Missing spawn row")
    for scan in read_scans(scans):
        row = next(rows, None)
        if row is None or round(float(row["sim_s"])*1e9) != scan.stamp_ns:
            raise ValueError("Trajectory and scan clocks differ")
        origin = tuple(float(row[k]) for k in ("x_m", "y_m"))
        if origin != scan.truth[:2]:
            raise ValueError("Trajectory and scan origins differ")
        yaw = float(row["heading_rad"])
        c, s = math.cos(yaw), math.sin(yaw)
        q = scan.truth[3:]
        mount = tuple(x+y for x, y in zip(scan.truth, rotate(q, MOUNT)))
        paths = surface_paths(scan, surfaces)
        for i, (direction, r, path) in enumerate(zip(DIRECTIONS, scan.ranges_m, paths)):
            dx, dy, _ = direction
            flat = c*dx-s*dy, s*dx+c*dy
            name, d = nearest(scenario.obstacles, origin, flat)
            actual = path.removeprefix(FIELD) if path else None
            kind = category(actual, name)
            counts[kind] += 1
            if kind == "empty" or (kind == "same" and abs(r-d) <= RANGE_ALERT_M):
                continue
            if kind == "same":
                kind = "range"
            beam = rotate(q, direction)
            tilted, slant = nearest(scenario.obstacles, mount, beam)
            # At an occlusion boundary the *nearer* of the two targets matters.
            front = actual if d is None or (r is not None and r < d) else name
            obj = objects.get(front)
            events.append(dict(stamp_ns=scan.stamp_ns, beam=i, kind=kind,
                               origin=origin, direction=flat, mount=mount, ray=beam,
                               physx=actual, physx_m=r, flat=name, flat_m=d,
                               projected=tilted, projected_m=slant, front=front,
                               geometry=obj.kind if obj else "unknown",
                               gap_m=grazing_gap(obj, origin, flat) if obj else None,
                               projected_gap_m=grazing_gap(obj, mount, beam) if obj else None))
    if next(surfaces, None) is not None:
        raise ValueError("Trailing surface records")
    tail = next(rows, None)
    if tail is not None and (not scan.stamp_ns < round(float(tail["sim_s"])*1e9) < scan.stamp_ns + 100_000_000
                             or next(rows, None) is not None):
        raise ValueError("Unexpected trajectory tail")
    return dict(beams=sum(counts.values()), counts=dict(counts), range_alert_m=RANGE_ALERT_M,
                event_types=dict(Counter(e["kind"] for e in events)),
                front_geometry=dict(Counter(e["geometry"] for e in events)),
                events=events)


def audit_run(run):
    meta = json.loads((run/"metadata.json").read_text())
    result = json.loads((run/"result.json").read_text())
    scenario = run/"scene_copy/scenario.json"
    if (not result["physics_executed"] or meta["scenario_sha256"] != sha(scenario)
            or meta["lidar"] != profile("physx_raycast_all")):
        raise ValueError("Expected PhysX scans and matching scenario")
    with (run/"scans.jsonl").open() as scans, (run/"surfaces.jsonl").open() as surfaces, \
            (run/"trajectory.csv").open(newline="") as trajectory:
        if json.loads(scans.readline()) != meta["lidar"]:
            raise ValueError("Inconsistent scan source")
        scans.seek(0)
        data = audit(scans, surfaces, trajectory, Scenario.load(scenario))
    if data["beams"] != result["lidar"]["scans"] * BEAMS:
        raise ValueError("Inconsistent beam count")
    inputs = ("scans.jsonl", "surfaces.jsonl", "trajectory.csv", "scene_copy/scenario.json")
    return dict(run=run.name, input_sha256={k: sha(run/k) for k in inputs}, **data)
