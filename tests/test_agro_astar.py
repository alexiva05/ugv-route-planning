"""Standard-library tests; no GPU or Isaac required."""
import dataclasses
import importlib.util
import math
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.drive import DifferentialDrive, MemoryTrackBackend, MotionCommand, ZERO_MOTION
from ugv_route_planning.agro_astar import (
    Follower, NoPath, Obstacle, Scenario, plan_route,
)

SCENARIO = ROOT/"assets/agro-field-v0/scenario.json"


class PlannerTests(unittest.TestCase):
    def setUp(self):
        self.map = Scenario.load(SCENARIO)

    def test_pdf_dimensions_and_inflation(self):
        self.assertEqual(self.map.size, (1.16, 1.07, 1.02))
        self.assertAlmostEqual(self.map.body_radius, math.hypot(1.16, 1.07)/2)
        self.assertAlmostEqual(self.map.plan_radius, 0.9390659034580064)

    def test_real_field_expected_optimal_route(self):
        plan = plan_route(self.map)
        self.assertEqual(plan.waypoints, ((-4.,-2.6),(6.,-2.6),(6.,2.6),(4.,2.6)))
        self.assertAlmostEqual(plan.length, 17.2)
        self.assertEqual(plan.points[0], self.map.start)
        self.assertEqual(plan.points[-1], self.map.goal)
        self.assertAlmostEqual(plan.min_center_clearance, 1.0)
        # One must clear x=5 at the end of the bed with inflated radius.
        self.assertGreaterEqual(max(x for x, _ in plan.points), 5+self.map.plan_radius)
        for a,b in zip(plan.points, plan.points[1:]):
            self.assertAlmostEqual(math.dist(a,b), .1)
            self.assertGreaterEqual(self.map.cardinal_clearance(a,b)+1e-10, self.map.plan_radius)
        for a,b in zip(plan.waypoints, plan.waypoints[1:]):
            self.assertGreaterEqual(self.map.cardinal_clearance(a,b), self.map.plan_radius)

    def test_determinism(self):
        self.assertEqual(plan_route(self.map), plan_route(self.map))

    def test_box_edge_sweeps_not_endpoints(self):
        a,b = (0.,-2.6),(0.,0.)
        self.assertGreater(self.map.center_clearance(a), self.map.plan_radius)
        self.assertGreater(self.map.center_clearance(b), self.map.plan_radius)
        self.assertEqual(self.map.cardinal_clearance(a,b), 0.)

    def test_circle_clearance(self):
        # Isolate a trunk so nearby beds cannot dominate the measurement.
        m = dataclasses.replace(self.map, obstacles=(Obstacle("tree","circle",(0.,0.),radius=.25),))
        self.assertAlmostEqual(m.cardinal_clearance((-1.,1.),(1.,1.)), .75)
        self.assertAlmostEqual(m.cardinal_clearance((-1.,0.),(1.,0.)), -.25)

    def test_boundary_inflation(self):
        self.assertAlmostEqual(self.map.center_clearance((-8.5,0)), .5)
        with self.assertRaises(NoPath):
            plan_route(dataclasses.replace(self.map,start=(-8.5,0)))

    def test_blocked_goal(self):
        with self.assertRaises(NoPath):
            plan_route(dataclasses.replace(self.map,goal=(0.,1.3)))

    def test_no_route_across_full_width_wall(self):
        m = dataclasses.replace(self.map, obstacles=(Obstacle("wall","box",(0.,0.),(18.,.2)),))
        with self.assertRaises(NoPath):
            plan_route(m)

    def test_narrow_corridor_rejects_enlarged_safety_margin(self):
        m = dataclasses.replace(self.map,clearance=.25)
        with self.assertRaises(NoPath):
            plan_route(m)

    def test_off_grid_and_invalid_resolution(self):
        with self.assertRaises(ValueError):
            plan_route(self.map, .3)
        for resolution in (0,-1,float("nan"),float("inf")):
            with self.assertRaises(ValueError):
                plan_route(self.map,resolution)

    def test_safe_motion_detects_crossing(self):
        self.assertFalse(self.map.safe_motion((0.,-2.6),(0.,0.)))
        self.assertTrue(self.map.safe_motion((-4.,-2.6),(-3.99,-2.6)))

    def test_start_equals_goal(self):
        plan = plan_route(dataclasses.replace(self.map,goal=self.map.start))
        self.assertEqual(plan.points,(self.map.start,))
        self.assertEqual(plan.length,0)
        self.assertTrue(Follower(plan.waypoints).done)


class FollowerTests(unittest.TestCase):
    def test_forward_and_turn_sign_match_probe(self):
        for target, sign in (((1.,0.), 0), ((0.,1.), 1), ((0.,-1.), -1)):
            f = Follower(((0.,0.), target))
            drive = DifferentialDrive(MemoryTrackBackend())
            command = f.target(0,0,0,drive.current)
            tracks = drive.step(command, 1/60)
            pos, neg = tracks.pos_x_mps, tracks.neg_x_mps
            if sign == 0:
                self.assertGreater(pos,0)
                self.assertEqual(pos,neg)
            else:
                self.assertGreater(sign*(pos-neg),0)
                self.assertAlmostEqual(pos,-neg)

    def test_waits_for_stopped_drive_before_next_waypoint(self):
        f = Follower(((0.,0.),(1.,0.),(1.,1.)))
        self.assertEqual(f.target(1.,0.,0.,MotionCommand(.1,0)), ZERO_MOTION)
        self.assertEqual(f.index,1)
        self.assertEqual(f.target(1.,0.,0.,ZERO_MOTION), ZERO_MOTION)
        self.assertEqual(f.index,2)
        self.assertGreater(f.target(1.,0.,0.,ZERO_MOTION).yaw_rad_s,0.)

    def test_closed_loop_kinematic(self):
        spec = importlib.util.spec_from_file_location("offline",ROOT/"scripts/plan_agro_field.py")
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        scenario = Scenario.load(SCENARIO)
        with tempfile.TemporaryDirectory() as d:
            result = mod.run_kinematic(scenario,plan_route(scenario),Path(d))
            self.assertTrue(result["success"])
            self.assertFalse(result["physics_executed"])
            self.assertLessEqual(result["goal_error_m"], scenario.goal_radius)
            self.assertGreater(result["min_geometric_body_clearance_m"], .15)
            self.assertGreater((Path(d)/"kinematic_trajectory.csv").stat().st_size, 1000)


if __name__ == "__main__":
    unittest.main()
