import io
import json
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.experiments.lidar_edges import audit, grazing_gap, nearest, surface_paths
from ugv_route_planning.planning.scenario import Obstacle
from ugv_route_planning.sensors.lidar import BEAMS, PERIOD_NS, Scan
from ugv_route_planning.sensors.physx import scene_raycast
from ugv_route_planning.sensors.recording import ScanWriter, SurfaceLog


class EdgeTests(unittest.TestCase):
    def test_silhouette_both_sides_and_exact_tangent(self):
        for obj in (Obstacle("Bed", "box", (2, 1), size=(2, 2)),
                    Obstacle("Tree", "circle", (2, 1), radius=1)):
            for offset in (-1e-6, 0, 1e-6):
                origin = (0, offset)
                self.assertAlmostEqual(grazing_gap(obj, origin, (1, 0)), -offset)
                self.assertEqual(nearest([obj], origin, (1, 0))[0],
                                 obj.prim if offset >= 0 else None)

    def test_corner_occludes_further_trunk(self):
        bed = Obstacle("Bed", "box", (2, 4), size=(2, 2))
        trunk = Obstacle("Tree", "circle", (6, 6), radius=0.25)
        ray = (math.sqrt(0.5), math.sqrt(0.5))
        self.assertAlmostEqual(grazing_gap(bed, (0, 0), ray), 0)
        self.assertEqual(nearest([trunk, bed], (0, 0), ray)[0], "Bed")
        self.assertEqual(nearest([trunk, bed], (0, -0.0001), ray)[0], "Tree")
        self.assertEqual(nearest([trunk, bed], (0, 0.0001), ray)[0], "Bed")
        self.assertAlmostEqual(nearest([bed], (2, 0), (0, 0.6, 0.8))[1], 5)

    def test_nearest_path_and_range_clipping(self):
        def query(origin, direction, limit, visit):
            for name, distance in (("/UGV/wheel", 0.05), ("/Tree", 2), ("/Bed", 1)):
                visit(SimpleNamespace(collision=name, distance=distance))
        stream = io.StringIO()
        log = SurfaceLog(stream)
        cast = scene_raycast("/UGV", SimpleNamespace(raycast_all=query), tuple3, log.paths.append)
        self.assertEqual(cast((0, 0, 0), (1, 0, 0), 40), 1)
        scan = Scan(PERIOD_NS, (0, 0, 0, 0, 0, 0, 1), (1,) + (None,)*(BEAMS-1))
        with self.assertRaises(ValueError):
            log.append(scan)
        log.paths.extend(["/TooNear"]*(BEAMS-1))
        log.append(scan)
        self.assertEqual(log.paths, [])
        stream.seek(0)
        self.assertEqual(surface_paths(scan, stream), ["/Bed"] + [None]*(BEAMS-1))
        for bad in ([PERIOD_NS, [None]*BEAMS], [0, ["/Bed"]*BEAMS], [PERIOD_NS, ["/Bed"]]):
            with self.assertRaises(ValueError):
                surface_paths(scan, iter([json.dumps(bad)]))

    def test_different_surface_is_not_a_miss_or_same_object_range_error(self):
        scenario = SimpleNamespace(obstacles=[Obstacle("Bed", "box", (2, 0), size=(2, 1))])
        distances = [None]*BEAMS
        distances[180:183] = [3, 1.5, None]
        distances[0] = 4
        scan = Scan(PERIOD_NS, (0, 0, 0, 0, 0, 0, 1), tuple(distances))
        scans = io.StringIO()
        writer = ScanWriter(scans, "physx_raycast_all")
        writer.append(scan)
        writer.finish()
        paths = [None]*BEAMS
        paths[0] = paths[180] = "/World/AgroField/Tree"
        paths[181] = "/World/AgroField/Bed"
        scans.seek(0)
        trajectory = io.StringIO("sim_s,x_m,y_m,heading_rad\n0,0,0,0\n0.1,0,0,0\n")
        data = audit(scans, iter([json.dumps([PERIOD_NS, paths])]), trajectory, scenario)
        events = {e["beam"]: e["kind"] for e in data["events"]}
        self.assertEqual([events[i] for i in (0, 180, 181, 182)],
                         ["extra", "different", "range", "missing"])
        self.assertEqual(sum(data["counts"].values()), BEAMS)


def tuple3(*v):
    return v
