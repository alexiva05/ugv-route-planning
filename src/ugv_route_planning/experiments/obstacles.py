"""Static fixtures for Agro Field v1. Never pass the scoring scene to navigation."""
from dataclasses import replace

from ..planning.scenario import Obstacle

FIXTURES = {
    "clear": None,
    "headland": (3.85, -1.55),
    "east-side": (5.85, -1.55),
    "west-turn": (-3.85, 1.45),
    "west-side": (-5.85, 1.45),
    "blocked": (0.0, -3.0),
    "lane": (-2.2, -2.36),
}


def physical_scene(scenario, fixture):
    center = FIXTURES[fixture]
    if center is None:
        return scenario
    obstacle = Obstacle("TestBarrel", "circle", center, radius=0.16)
    if scenario.center_clearance(center) < obstacle.radius:
        raise ValueError("Test fixture intersects field geometry")
    return replace(scenario, obstacles=(*scenario.obstacles, obstacle))
