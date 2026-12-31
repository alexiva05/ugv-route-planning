"""Regression checks for the v1 map and USD layer without Isaac or external models."""
import hashlib
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"scripts"))
import build_agro_field_v1 as builder
from ugv_route_planning.planning.astar import plan_route
from ugv_route_planning.planning.scenario import Scenario


class AgroFieldV1Tests(unittest.TestCase):
    def setUp(self):
        self.scene = Scenario.load(builder.MAP)

    def test_three_pass_route(self):
        plan = plan_route(self.scene)
        self.assertEqual(plan.waypoints, ((-3.5, -3), (4.3, -3), (4.3, 0),
                                          (-4.3, 0), (-4.3, 3), (3.5, 3)))
        self.assertAlmostEqual(plan.length, 30.2)
        for a, b in zip(plan.waypoints, plan.waypoints[1:]):
            self.assertGreaterEqual(self.scene.cardinal_clearance(a, b), self.scene.plan_radius)

    def test_layer_matches_verified_runs(self):
        layer = "\n".join(builder.field(self.scene))+"\n"
        self.assertEqual(hashlib.sha256(layer.encode()).hexdigest(),
                         "72050555cb8bfe8662415018fd2d6f9ee9c435cefc1aa4ee6296715ca01fb156")
        self.assertEqual(layer.count("PhysicsCollisionAPI"), 1 + len(self.scene.obstacles))
        self.assertEqual(layer.count("instanceable = true"), 192 + 6)
        manifests = {folder: json.loads((builder.MAP.parent/f"{folder}.json").read_text())["sha256"]
                     for folder in (builder.CROPS, builder.MATERIALS)}
        for ref in set(layer.split("@")[1::2]):
            folder, name = Path(ref).relative_to(builder.MOUNT).as_posix().split("/", 1)
            self.assertIn(name, manifests[folder])
