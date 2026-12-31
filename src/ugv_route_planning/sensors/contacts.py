"""Count PhysX contact manifolds separately from the route's geometric guard."""
import csv
import math
from collections import Counter


def under(path, root):
    return path == root or path.startswith(root + "/")


def classify(a, b, robot, floor, field):
    inside = under(a, robot), under(b, robot)
    if all(inside):
        return "internal"
    if not any(inside):
        raise ValueError(f"No robot collider in contact pair: {a}, {b}")
    other = b if inside[0] else a
    if other == floor:
        return "ground"
    if under(other, field):
        return "field"
    raise ValueError(f"Unclassified external collider: {other}")


class ContactLog:
    """One CSV row per pair report containing points. LOST events alone do not count."""
    def __init__(self, stream, robot, floor, field):
        self.writer = csv.writer(stream)
        self.writer.writerow(["step", "category", "collider_a", "collider_b", "points",
                              "min_separation_m", "event"])
        self.roots = robot, floor, field
        self.step = 0
        self.error = None
        self.steps = Counter()
        self.reports = Counter()
        self.last = {}
        self.first_field_step = None
        self.pairs = Counter()

    def begin(self, step):
        self.check()
        if step != self.step + 1:
            raise ValueError("Non-contiguous contact steps")
        self.step = step

    def record(self, a, b, separations, event):
        if not separations:
            return
        if not self.step or not all(map(math.isfinite, separations)):
            raise ValueError("Invalid contact data")
        kind = classify(a, b, *self.roots)
        self.writer.writerow([self.step, kind, a, b, len(separations), min(separations), event])
        self.reports[kind] += 1
        self.pairs[tuple(sorted((a, b)))] += 1
        if self.last.get(kind) != self.step:
            self.steps[kind] += 1
            self.last[kind] = self.step
        if kind == "field" and self.first_field_step is None:
            self.first_field_step = self.step

    def check(self):
        if self.error is not None:
            raise RuntimeError("PhysX contact callback failed") from self.error

    def summary(self):
        self.check()
        if not self.steps["ground"]:
            raise RuntimeError("Missing ground contacts, cannot verify reporting")
        return dict(physics_steps=self.step, ground_steps=self.steps["ground"],
                    field_steps=self.steps["field"], internal_steps=self.steps["internal"],
                    first_field_step=self.first_field_step, reports=dict(self.reports),
                    pairs=[dict(colliders=pair, reports=n) for pair, n in sorted(self.pairs.items())])


def subscribe(log):
    """Keep the returned subscription alive only while stepping the simulation."""
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools

    paths = {}

    def path(key):
        if key not in paths:
            paths[key] = str(PhysicsSchemaTools.intToSdfPath(key))
        return paths[key]

    def callback(headers, data):
        # Exceptions in a native callback may otherwise be printed and swallowed.
        try:
            for header in headers:
                start, count = header.contact_data_offset, header.num_contact_data
                if count:
                    log.record(path(header.collider0), path(header.collider1),
                               [float(data[i].separation) for i in range(start, start+count)],
                               str(header.type))
        except Exception as exc:
            log.error = exc

    return get_physx_simulation_interface().subscribe_contact_report_events(callback)
