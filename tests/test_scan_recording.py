import io
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.sensors.recording import PhysxRecorder, read_scans


class RecordingTests(unittest.TestCase):
    def record(self):
        stream = io.StringIO()
        # A wall at world X=3. Root +Y points along world +X.
        def cast(o, d, limit):
            return (3-o[0])/d[0] if d[0] > 1e-8 else None
        rec = PhysxRecorder(stream, 1/60, cast)
        for i in range(1, 18):
            rec.step(i, (max(0, i-6)/60, 0, 0, 0, 0, -math.sqrt(0.5), math.sqrt(0.5)))
        self.assertEqual(rec.finish()["scans"], 2)
        return stream.getvalue()

    def test_motion_and_timestamps(self):
        log = self.record()
        self.assertEqual(log, self.record())
        scans = list(read_scans(io.StringIO(log)))
        self.assertEqual([s.stamp_ns for s in scans], [100000000, 200000000])
        self.assertEqual([s.ranges_m[180] for s in scans], [3, 2.9])
        self.assertIsNone(scans[0].ranges_m[0])

    def test_corrupt_log(self):
        log = self.record()
        lines = log.splitlines(keepends=True)
        for broken in (log[:-2], log+lines[1], log.replace('200000000','100000000'),
                       log.replace('physx_raycast_all', 'unknown'), ''.join(lines[:-1]),
                       log.replace('"scans":2', '"scans":3'), log.replace('null', 'NaN', 1)):
            with self.assertRaises(ValueError):
                list(read_scans(io.StringIO(broken)))

    def test_follow_partial_line_and_stall(self):
        log = self.record()
        chunks = iter([log[:20], '', *log[20:].splitlines(keepends=True), ''])
        class GrowingFile:
            def readline(self):
                return next(chunks)
        self.assertEqual(len(list(read_scans(GrowingFile(), follow=True))), 2)
        with self.assertRaises(TimeoutError):
            list(read_scans(io.StringIO(""), follow=True, idle_timeout=0))

    def test_no_scene_queries_not_a_success(self):
        rec = PhysxRecorder(io.StringIO(), 1/60, lambda *args: None)
        rec.step(6, (0,0,0,0,0,0,1))
        with self.assertRaises(RuntimeError):
            rec.finish()
