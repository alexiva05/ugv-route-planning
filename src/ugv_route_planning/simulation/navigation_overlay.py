"""Kit viewport overlay. No prim creation or changes to physics or sensor data."""
import math

from ..sensors.lidar import DIRECTIONS, MOUNT
from .pose import anchor, rotate

PLAN = (0.10, 1.0, 0.20, 1.0)
TRAIL = (1.0, 0.82, 0.015, 1.0)
RAY = (0.02, 0.72, 1.0, 0.65)
HIT = (1.0, 0.025, 0.025, 1.0)


def kit_draw():
    """Only import Kit after AppLauncher has initialized the GUI."""
    import omni.kit.app

    manager = omni.kit.app.get_app().get_extension_manager()
    name = "isaacsim.util.debug_draw"
    if not manager.is_extension_enabled(name):
        manager.set_extension_enabled_immediate(name, True)
    if not manager.is_extension_enabled(name):
        raise RuntimeError(f"Unable to enable {name}. Run without --draw-navigation to disable the overlay.")
    from isaacsim.util.debug_draw import _debug_draw

    return _debug_draw.acquire_debug_draw_interface()


def scan_geometry(scan, ray_step):
    """Project the sampled laser plane, including chassis tilt, into world XYZ."""
    origin = anchor(scan.truth, MOUNT)
    rays, hits = [], []
    for i, distance in enumerate(scan.ranges_m):
        if distance is None:
            continue
        direction = rotate(scan.truth[3:], DIRECTIONS[i])
        point = tuple(a + distance*b for a, b in zip(origin, direction))
        hits.append(point)
        if i % ray_step == 0:
            rays.append(point)
    return origin, rays, hits


class NavigationOverlay:
    """Own the standalone runner's persistent debug buffers until the run ends."""

    def __init__(self, draw, waypoints, spawn, ray_step=5):
        if not 1 <= ray_step <= len(DIRECTIONS):
            raise ValueError("Invalid ray stride")
        self.draw = draw
        self.ray_step = ray_step
        self.set_plan(waypoints)
        self.trail = [(spawn[0], spawn[1], 0.055)]
        self.frames = 0

    def set_plan(self, waypoints):
        self.plan = [(x, y, 0.035) for x, y in waypoints]

    def clear(self):
        self.draw.clear_lines()
        self.draw.clear_points()

    def _line_strip(self, points, color, width):
        n = len(points)-1
        if n > 0:
            self.draw.draw_lines(points[:-1], points[1:], [color]*n, [width]*n)

    def update(self, scan, *, show_laser=True):
        origin, rays, hits = scan_geometry(scan, self.ray_step) if show_laser else (None, [], [])
        # Keep the entire driven route but avoid thousands of coincident segments
        # while settling or turning. Always connect the newest sample.
        head = (scan.truth[0], scan.truth[1], 0.055)
        if math.dist(self.trail[-1], head) >= 0.03:
            self.trail.append(head)
        trail = self.trail if head == self.trail[-1] else [*self.trail, head]
        self.clear()
        if rays:
            n = len(rays)
            self.draw.draw_lines([origin]*n, rays, [RAY]*n, [1.0]*n)
        self._line_strip(self.plan, PLAN, 6.0)
        self._line_strip(trail, TRAIL, 3.0)
        if hits:
            self.draw.draw_points(hits, [HIT]*len(hits), [4.0]*len(hits))
        self.frames += 1
