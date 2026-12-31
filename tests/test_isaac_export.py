import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
sys.path.insert(0, str(ROOT/"scripts"))
from check_routes import LIVE_CASES, command
from ugv_route_planning.experiments.kit_replay import catalog
from ugv_route_planning.experiments.video import Clip, DEMO, clip_filter


class IsaacExportTests(unittest.TestCase):
    def test_live_launch_preserves_case_and_default_mode(self):
        for name, case in LIVE_CASES.items():
            with self.subTest(case=name):
                normal = command(Path("out"), case)
                live = command(Path("out"), case, live=True)
                self.assertEqual(normal[normal.index("--viz")+1], "none")
                self.assertEqual(live[live.index("--viz")+1], "kit")
                self.assertEqual(live[-3:], ["--render", "--draw-navigation", "--live-sensors"])
                live[live.index("--viz")+1] = "none"
                self.assertEqual(live[:-3], normal)
        for name, _ in DEMO:
            self.assertIn(name, LIVE_CASES)

    def test_caption_waits_for_first_sample_after_event(self):
        events = [dict(action="detected", stamp_ns=1_000_000_000),
                  dict(action="waiting", stamp_ns=1_300_000_001),
                  dict(action="resumed", stamp_ns=2_100_000_000)]
        clip = Clip("lane/temporary", 2, "run", 25, dict(
            navigation_events=events, status="goal_reached", goal_error_m=.0371))
        self.assertEqual(clip.frames, 13)
        self.assertEqual([i for i, _ in clip.captions()], [0, 5, 7, 10, 13])
        self.assertIn("3,71", clip_filter(clip))
        self.assertIn("×2", clip_filter(clip))

    def test_only_audited_live_recording_is_listed(self):
        with tempfile.TemporaryDirectory() as work:
            folder = Path(work)/"live-v1-test"
            folder.mkdir()
            self.assertEqual(catalog(Path(work)), [])
            record = dict(passed=True, case="crossing", route="lane", run="runZ")
            (folder/"audit.json").write_text(json.dumps({"crossing": record}))
            entry, = catalog(Path(work))
            self.assertTrue(entry.in_lane)
            self.assertEqual(entry.suite, "live")
            self.assertEqual(entry.run, folder/"crossing/runZ")

    def test_stop_is_not_captioned_as_arrival(self):
        clip = Clip("live/crossing", 1, "id", 173,
                    dict(status="obstacle_stop", navigation_events=[]))
        self.assertIn("Пересечение", clip.title)
        self.assertNotIn("Цель достигнута", clip_filter(clip))
