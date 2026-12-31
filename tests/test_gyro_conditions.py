import csv
import io
import math
import random
import sys
import unittest
from pathlib import Path
from statistics import fmean
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.drive import ZERO_MOTION
from ugv_route_planning.experiments.gyro_comparison import Comparison
from ugv_route_planning.experiments.gyro_conditions import PROFILES, calibration_suite, trial
from ugv_route_planning.localization.odometry import DT, HZ


class CalibrationSignalTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.trials = calibration_suite()["trials"]

    def test_constant_bias_does_not_remove_subsequent_turn(self):
        for name, bias in (("zero", 0), ("baseline", 0.1)):
            case = self.trials[name]
            self.assertAlmostEqual(case["estimated_bias_deg_s"], bias)
            self.assertAlmostEqual(case["final_heading_error_deg"], 0)

    def test_rotation_indistinguishable_from_offset_but_changes_start_heading(self):
        spin = self.trials["rotation"]
        offset = self.trials["settle-offset"]
        self.assertEqual(spin["window_std_deg_s"], 0)
        self.assertAlmostEqual(spin["estimated_bias_deg_s"], 0.105)
        self.assertAlmostEqual(spin["turn_error_deg"], offset["turn_error_deg"])
        self.assertAlmostEqual(spin["final_heading_error_deg"], -0.005 * 338)
        self.assertAlmostEqual(offset["final_heading_error_deg"], -0.005 * 337)

    def test_linear_drift_matches_integral_for_both_phases(self):
        case = self.trials["drift"]
        self.assertAlmostEqual(case["estimated_bias_deg_s"], 0.1 + 0.00003 / 2)
        self.assertAlmostEqual(case["turn_error_deg"], 0.00003 * 337 * 338 / 2)

    def test_noise_and_rejection(self):
        rng = random.Random(42)
        mean = fmean(rng.gauss(0, 0.005) for _ in range(HZ))
        total = math.fsum(rng.gauss(0, 0.005) for _ in range(337 * HZ))
        case = self.trials["noise"]
        self.assertAlmostEqual(case["estimated_bias_deg_s"], 0.1 + mean)
        self.assertAlmostEqual(case["turn_error_deg"], total * DT - mean * 337)
        self.assertFalse(self.trials["excess_noise"]["accepted"])
        self.assertNotIn("estimated_bias_deg_s", self.trials["excess_noise"])

    def test_observer_raw_z_and_metadata(self):
        q = (0, 0, 0, 1)
        scenario = SimpleNamespace(start=(0, 0), yaw=0)
        for profile in PROFILES:
            stream = io.StringIO()
            obs = Comparison(stream, scenario, q, DT, 0.1, profile=profile, seed=7)
            self.assertEqual(obs.config["profile"], profile)
            self.assertEqual(obs.config["noise_seed"], 7)
            state = random.getstate()
            samples = [obs.step(round(i * DT * 1e9), ZERO_MOTION, (0, 0, 0, *q))
                       for i in range(1, HZ + 2)]
            self.assertEqual(random.getstate(), state)
            stream.seek(0)
            rows = list(csv.DictReader(stream))
            self.assertEqual(samples, [float(row["wz_rad_s"]) for row in rows])
            self.assertTrue(all(float(row["wx_rad_s"]) == float(row["wy_rad_s"]) == 0
                                for row in rows))
            case = trial(PROFILES[profile], seed=7, duration_s=1)
            self.assertAlmostEqual(math.degrees(fmean(samples[:HZ])), case["estimated_bias_deg_s"])
            if profile == "settle-offset":
                self.assertAlmostEqual(math.degrees(samples[-1]), 0.1)
            if profile == "baseline":
                self.assertEqual(samples, [math.radians(0.1)] * (HZ + 1))
