"""Read-only, random-access replay of audited Agro Field v1 route recordings."""
import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path

from ..localization.scan_stability import check_window
from ..sensors.lidar import PERIOD_NS, RATE_HZ
from ..sensors.recording import read_scans
from .crossing import positions
from .provenance import sha
from .route_metrics import path_errors

SUITES = ("crossing", "tracking", "lane", "noise", "routes", "live")


@dataclass(frozen=True)
class Entry:
    suite: str
    name: str
    run: Path
    record: dict

    @property
    def in_lane(self):
        return self.record["route"] == "lane"


def catalog(root):
    """Use only the last complete group per suite. Ignore incomplete experiments."""
    entries = []
    for suite in SUITES:
        audit = max(root.glob(f"{suite}-v1-*/audit.json"), key=lambda p: p.stat().st_mtime, default=None)
        if audit is None:
            continue
        records = json.loads(audit.read_text())
        for name, record in records.items():
            if not record["passed"]:
                continue
            run = audit.parent/name/record["run"]
            if run.resolve().parent.parent != audit.parent.resolve() or record["case"] != name:
                raise ValueError(f"Unexpected run path in {audit}")
            entries.append(Entry(suite, name, run, record))
    return entries


def navigation_at(initial, events, stamp):
    """Rebuild the plan and active observations even after seeking backwards."""
    plan, disks, last = initial, [], None
    tracks = {}
    for event in events:
        if event["stamp_ns"] > stamp:
            break
        last = event["action"]
        if last == "replanned":
            plan = event["waypoints_xy_m"]
        elif "track_id" in event:
            key = event["track_id"]
            if last == "cleared":
                del tracks[key]
            else:
                tracks[key] = (event["center_m"], event["radius_m"])
        elif last in ("detected", "mapped"):
            disks.append((event["center_m"], event["radius_m"]))
        elif last == "cleared":
            disks.remove((event["center_m"], event["radius_m"]))
    return plan, disks + list(tracks.values()), last


def body_quaternion(q):
    """Undo ros_base_pose's right multiplication by a +90 degree Z rotation."""
    x, y, z, w = q
    return tuple(v/math.sqrt(2) for v in (x-y, y+x, z-w, w+z))


class Recording:
    def __init__(self, entry):
        self.entry = entry
        folder, record = entry.run, entry.record
        self.meta = json.loads((folder/"metadata.json").read_text())
        self.result = json.loads((folder/"result.json").read_text())
        self.events = self.result["navigation_events"]
        self.scene = folder/"scene_copy"/Path(self.meta["copied_scene"]).name
        if (not self.result["physics_executed"] or self.result["status"] != record["status"]
                or self.events != record["navigation_events"]
                or self.meta["field_sha256"] != record["field_sha256"]
                or sha(self.scene) != self.meta["composed_scene_sha256"]
                or sha(folder/"scene_copy/field.usda") != record["field_sha256"]
                or sha(folder/"plan.json") != record["initial_plan_sha256"]
                or sha(folder/"odometry.csv") != record["odometry_sha256"]):
            raise ValueError(f"Recording and audit disagree in {folder}")
        self.plan = json.loads((folder/"plan.json").read_text())["waypoints_xy_m"]
        with (folder/"scans.jsonl").open() as stream:
            self.scans = list(read_scans(stream))
        self.stride = round(1/(RATE_HZ*self.meta["physics_dt_s"]))
        if (self.stride != 6 or len(self.scans) != record["verified_commands"]//self.stride
                or len(self.scans) != self.result["lidar"]["scans"]):
            raise ValueError(f"Unexpected sensor clock in {folder}")
        with (folder/"odometry.csv").open(newline="") as stream:
            self.errors = path_errors(csv.DictReader(stream), self.plan, self.events, record["verified_commands"])
        self.stability = check_window([(s.stamp_ns, s.ranges_m) for s in self.scans[:RATE_HZ]])
        self.motion = (positions(folder, self.meta["lane_motion"]["mode"], record["verified_commands"])
                       if "lane_motion" in self.meta else None)
        self.fixture = self.meta["obstacle_response"]["physical_obstacle"]
        self.removal = self.result.get("fixture_removed_after_step")
        self.trail = [(s.truth[0], s.truth[1], .055) for s in self.scans]

    def center(self, frame):
        step = (frame+1)*self.stride
        if not self.fixture or self.removal is not None and step > self.removal:
            return None
        return self.motion[step-1] if self.motion else self.fixture["center"]

    def event_frames(self):
        frames = {min(len(self.scans)-1, (e["stamp_ns"]-1)//PERIOD_NS) for e in self.events
                  if e["action"] != "tracked"}
        if self.removal is not None:
            frames.add(min(len(self.scans)-1, self.removal//self.stride))
        if self.motion:
            # The crossing experiment has a horizontal route and a measured cylinder pose.
            y = self.plan[0][1]
            for i in range(1, len(self.scans)):
                a, b = self.center(i-1)[1], self.center(i)[1]
                if a != b and min(a, b) <= y <= max(a, b):
                    frames.add(i)
                    break
        return sorted(frames)
