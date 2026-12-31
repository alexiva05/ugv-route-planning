import csv
import io
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.experiments.provenance import sha, write_json
from ugv_route_planning.experiments.sensor_replay import DT, growing_lines, read_run, wait_ready
from ugv_route_planning.sensors.lidar import Scan
from ugv_route_planning.sensors.recording import ScanWriter


class LiveTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.run = Path(tmp.name)
        self.end = self.run/"result.json"
        scene = self.run/"scene_copy/scenario.json"
        scene.parent.mkdir()
        scene.write_bytes((ROOT/"assets/agro-field-v0/scenario.json").read_bytes())
        self.gyro = (self.run/"gyro.csv").open("w", newline="")
        self.lidar = (self.run/"scans.jsonl").open("w")
        self.addCleanup(self.gyro.close)
        self.addCleanup(self.lidar.close)
        self.writer = csv.writer(self.gyro)
        self.writer.writerow(("stamp_ns", "wx_rad_s", "wy_rad_s", "wz_rad_s",
                              "forward_command_mps", "yaw_command_rad_s"))
        self.scans = ScanWriter(self.lidar, "physx_raycast_all")
        write_json(self.run/"metadata.json", dict(physics_dt_s=DT, scenario_sha256=sha(scene),
                   gyro_comparison=dict(dt_s=DT, frame="sim_base_link", forward_gain=0.47),
                   lidar=self.scans.info))
        (self.run/"sensors.ready").touch()

    def append(self, first, last):
        for i in range(first, last + 1):
            t = round(i*DT*1e9)
            if i % 6 == 0:
                self.scans.append(Scan(t, (0,0,0,0,0,0,1), (1.,)*360))
            self.writer.writerow((t, 0, 0, 0.02, 0.1 if i>60 else 0, 0))
        self.gyro.flush()

    def close_run(self, steps=71):
        lidar = self.scans.finish()
        self.gyro.close()
        self.lidar.close()
        write_json(self.end, dict(physics_executed=True, success=True, elapsed_sim_s=steps*DT,
                                  gyro_comparison=dict(samples=steps), lidar=lidar))

    def test_receive_before_finish_then_five_tail_steps(self):
        self.append(1, 66)
        live = read_run(self.run, follow=True)
        frames = [next(live) for _ in range(66)]
        self.assertFalse(self.end.exists())
        self.assertIsNotNone(frames[-1].odom)
        self.assertIsNotNone(frames[-1].scan)
        self.append(67, 71)
        self.close_run()
        tail = list(live)
        self.assertEqual(len(tail), 5)
        self.assertTrue(all(f.odom and not f.scan for f in tail))
        self.assertEqual(frames + tail, list(read_run(self.run)))

    def test_no_partial_csv_publication(self):
        stream = io.StringIO("1,2")
        def finish(_):
            offset = stream.tell()
            stream.write(",3\r\n")
            stream.seek(offset)
            self.end.touch()
        with patch("time.sleep", finish):
            self.assertEqual(list(growing_lines(stream, self.end)), ["1,2,3\r\n"])

    def test_incomplete_or_stalled_stream(self):
        with self.assertRaises(TimeoutError):
            next(growing_lines(io.StringIO(), self.end, timeout=0))
        self.end.touch()
        with self.assertRaisesRegex(ValueError, "Partial"):
            next(growing_lines(io.StringIO("12,"), self.end))

    def test_bad_end_counters(self):
        self.append(1, 71)
        self.close_run(70)
        with self.assertRaisesRegex(ValueError, "counts"):
            list(read_run(self.run, follow=True))

    def test_reject_failed_result(self):
        self.append(1, 71)
        self.close_run()
        write_json(self.end, dict(physics_executed=True, success=False))
        with self.assertRaisesRegex(ValueError, "Unsuccessful"):
            list(read_run(self.run, follow=True))

    def test_missing_ready_file(self):
        (self.run/"sensors.ready").unlink()
        with self.assertRaises(TimeoutError):
            wait_ready(self.run, timeout=0)
        self.end.touch()
        with self.assertRaisesRegex(ValueError, "without live"):
            wait_ready(self.run)
