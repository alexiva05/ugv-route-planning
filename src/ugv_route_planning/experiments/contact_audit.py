"""Recount raw PhysX pair reports without loading the scene or the simulator."""
import csv
import json
import math
from collections import Counter

from ..sensors.contacts import classify
from .provenance import sha


def audit_rows(stream, meta, result):
    if not result["physics_executed"] or not result["contact_events_measured"]:
        raise ValueError("Contact reporting was not verified")
    config = meta["contacts"]
    dt = meta["physics_dt_s"]
    steps = round(result["elapsed_sim_s"]/dt)
    if (steps < 1 or not math.isclose(steps*dt, result["elapsed_sim_s"], abs_tol=1e-9)
            or config["threshold"] != 0 or len(config["bodies"]) != 3):
        raise ValueError("Inconsistent contact configuration")
    robot, *tracks = config["bodies"]
    field = meta["field_reference"].split(":")[-1]
    # The reference path is relative to /World, while reported collider paths are absolute.
    field = "/World" + field
    counts, pairs = Counter(), Counter()
    coverage = {key: set() for key in ("ground", "field", "internal")}
    support = {k: set() for k in tracks}
    samples = {}
    last = 0
    for row in csv.DictReader(stream):
        step, n = int(row["step"]), int(row["points"])
        a, b = row["collider_a"], row["collider_b"]
        value = float(row["min_separation_m"])
        kind = classify(a, b, robot, meta["floor"], field)
        if (row["category"] != kind or not 1 <= step <= steps or step < last or n <= 0
                or not math.isfinite(value) or not row["event"].endswith(("_FOUND", "_PERSIST"))):
            raise ValueError("Invalid contact row")
        last = step
        if kind == "ground":
            for track in tracks:
                if track in (a, b):
                    support[track].add(step)
        counts[kind] += 1
        coverage[kind].add(step)
        pair = tuple(sorted((a, b)))
        pairs[pair] += 1
        item = samples.setdefault(pair, dict(colliders=list(pair), category=kind, points=0,
                                             first=step, minimum_m=value, maximum_m=value))
        item.update(points=item["points"]+n, last=step, minimum_m=min(item["minimum_m"], value),
                    maximum_m=max(item["maximum_m"], value))
    summary = dict(physics_steps=steps, first_field_step=min(coverage["field"], default=None),
                   reports=dict(counts), **{k+"_steps": len(v) for k,v in coverage.items()},
                   pairs=[dict(colliders=list(k), reports=v) for k,v in sorted(pairs.items())])
    if summary != result["contacts"]:
        raise ValueError("Raw pair reports disagree with result")
    if any(len(frames) != steps for frames in support.values()):
        raise ValueError("Missing floor observation in this level-field experiment")
    if config["probe"] and (len(coverage["field"]) != steps or
                           not pairs[tuple(sorted((config["pad"], tracks[0])))]):
        raise ValueError("Positive control missing the expected track/pad pair")
    return dict(steps=steps, duration_s=result["elapsed_sim_s"], field_steps=len(coverage["field"]),
                ground_steps=len(coverage["ground"]), probe=config["probe"],
                pairs=[dict(**samples[k], reports=v) for k, v in sorted(pairs.items())])


def contact_review(folder):
    runs = []
    for case in ("probe", "detour"):
        paths = list((folder/case).glob("*Z/contacts.csv"))
        if len(paths) != 1:
            raise ValueError(f"Expected one contact log for {case}")
        path = paths[0]
        run = path.parent
        meta = json.loads((run/"metadata.json").read_text())
        result = json.loads((run/"result.json").read_text())
        with path.open(newline="") as stream:
            data = audit_rows(stream, meta, result)
        if data["probe"] != (case == "probe"):
            raise ValueError("Mismatched contact case")
        runs.append(dict(id=run.name, status=result["status"], sha256=sha(path), **data))
    return dict(mode="contacts", runs=runs)
