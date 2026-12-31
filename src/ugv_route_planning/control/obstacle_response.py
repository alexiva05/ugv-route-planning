"""Opt-in brake and replan controller for static obstacles."""
from ..drive import ZERO_MOTION
from ..planning.astar import NoPath
from ..planning.local_map import LocalMap, route_margin
from .path_follower import Follower


class ObstacleResponse:
    def __init__(self, scenario, resolution, follower, mode):
        if mode not in ("stop", "replan", "route"):
            raise ValueError("Unknown obstacle response")
        self.local_map = LocalMap(scenario)
        self.resolution = resolution
        self.follower = follower
        self.mode = mode
        self.braking = False
        self.status = None
        self.events = []

    def observe(self, stamp_ns, pose, ranges):
        if self.follower.done or self.status:
            return
        for change in self.local_map.observe(stamp_ns, pose, ranges):
            if self.mode == "route":
                points = (pose[:2], *self.follower.waypoints[self.follower.index:])
                radius = change["radius_m"] + self.local_map.scenario.plan_radius
                gap = route_margin(points, change["center_m"], radius)
                change["route_margin_m"] = gap
                if gap > 0:
                    self.events.append(dict(action="mapped", pose=pose, **change))
                    continue
            self.events.append(dict(action="detected", pose=pose, **change))
            self.braking = True

    def target(self, stamp_ns, pose, applied):
        if self.status:
            return ZERO_MOTION
        if not self.braking:
            return self.follower.target(*pose, applied)
        if not applied.stopped:
            return ZERO_MOTION
        event = dict(stamp_ns=stamp_ns, pose=pose, old_index=self.follower.index)
        if self.mode == "stop":
            self.status = "obstacle_stop"
        else:
            try:
                plan = self.local_map.replan(pose, self.resolution)
            except NoPath as exc:
                self.status = "no_path"
                event["reason"] = str(exc)
            else:
                self.follower = Follower(plan.waypoints, waypoint_tolerance=self.follower.waypoint_tolerance,
                                         profile=self.follower.profile)
                event.update(waypoints_xy_m=plan.waypoints, path_length_m=plan.length,
                             min_center_clearance_m=plan.min_center_clearance)
        self.braking = False
        self.events.append(dict(action=self.status or "replanned", **event))
        return ZERO_MOTION
