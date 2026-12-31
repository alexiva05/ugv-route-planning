import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.experiments.gyro_calibration import evaluate
from ugv_route_planning.localization.dead_reckoning import Pose2D


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.steps = 127
        self.rows = [dict(stamp_ns=round(i/60*1e9), forward_command_mps=float(i > 60),
                          yaw_command_rad_s=0, wz_rad_s=-0.02) for i in range(1, self.steps + 1)]
        self.reference = [dict(sim_s=i/60, x_m=max(0, i-60)*0.47/60, y_m=0, heading_rad=0,
                               phase="spawn" if not i else "settle" if i <= 60 else "follow")
                          for i in [*range(0, self.steps, 6), self.steps]]

    def run_replay(self):
        return evaluate(self.rows, iter(self.reference), Pose2D(0, 0, 0), self.steps)

    def test_signed_bias_and_last_partial_interval(self):
        stats = self.run_replay()
        self.assertAlmostEqual(stats["bias_deg_s"], math.degrees(-0.02))
        self.assertEqual(stats["reference_samples"], 12)
        self.assertAlmostEqual(stats["rmse_xy_m"]["corrected"], 0)
        self.assertGreater(stats["rmse_xy_m"]["raw"], 0)

    def test_does_not_remove_subsequent_turn_or_fit_to_truth(self):
        for row in self.rows[60:]:
            row["wz_rad_s"] += 0.1
        stats = self.run_replay()
        self.assertAlmostEqual(stats["final_yaw_error_deg"]["corrected"], math.degrees(0.1*67/60))
        self.reference[-1]["x_m"] += 10
        second = self.run_replay()
        self.assertEqual(stats["bias_deg_s"], second["bias_deg_s"])
        self.assertGreater(second["rmse_xy_m"]["corrected"], 1)

    def test_reject_motion_unstable_window_and_nonfinite_data(self):
        for index, key, value in ((0, "forward_command_mps", 0.01), (59, "yaw_command_rad_s", 0.1),
                                  (14, "wz_rad_s", 0.3), (10, "wz_rad_s", math.nan),
                                  (90, "wz_rad_s", math.inf), (61, "stamp_ns", 0)):
            with self.subTest(key=key, index=index):
                original = self.rows[index][key]
                self.rows[index][key] = value
                with self.assertRaises(ValueError):
                    self.run_replay()
                self.rows[index][key] = original

    def test_reject_short_and_extra_logs(self):
        for n in (30, 60, 126):
            with self.subTest(n=n), self.assertRaises(ValueError):
                evaluate(self.rows[:n], iter(self.reference), Pose2D(0, 0, 0), self.steps)
        with self.assertRaises(ValueError):
            evaluate(self.rows, iter(self.reference), Pose2D(0, 0, 0), 126)
        self.reference.pop()
        with self.assertRaises(ValueError):
            self.run_replay()

    def test_reject_missing_settle_and_misaligned_reference(self):
        self.reference[2]["phase"] = "follow"
        with self.assertRaises(ValueError):
            self.run_replay()
        self.reference[2]["phase"] = "settle"
        self.reference[12]["sim_s"] += 0.1
        with self.assertRaises(ValueError):
            self.run_replay()
