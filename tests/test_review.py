import io
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.experiments.review import odometry_series, render_page


class ReviewTests(unittest.TestCase):
    def test_exact_pre_switch_frame_and_partial_last_cycle(self):
        rows = ["stamp_ns,physx_x_m,physx_y_m,physx_yaw_rad,odom_x_m,odom_y_m,odom_yaw_rad,waypoint_index"]
        for i in range(60, 68):
            rows.append(f"{round(i/60*1e9)},{i},0,0,{i},0.03,0,{1 if i < 65 else 2}")
        frames, switches = odometry_series(io.StringIO("\n".join(rows)))
        self.assertEqual([p[1] for p in frames], [60, 66, 67])
        self.assertEqual(switches[0]["index"], 1)
        self.assertEqual(switches[0]["frame"][1], 64)
        self.assertAlmostEqual(switches[0]["frame"][-1], 0.03)
        with self.assertRaises(ValueError):
            odometry_series(io.StringIO("\n".join(rows[:3]+rows[4:])))

    def test_review_escapes_recording_text(self):
        obj = {"prim": "</script><script>unexpected()</script>"}
        page = render_page(ROOT/"scripts/ui/review.html", obj)
        self.assertNotIn(obj["prim"], page)
        data = page.split('id="data">', 1)[1].split('</script>', 1)[0]
        self.assertEqual(json.loads(data), obj)
