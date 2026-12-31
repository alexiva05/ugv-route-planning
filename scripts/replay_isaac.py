#!/usr/bin/env python3
"""Replay stored measurements in Isaac Sim without starting the physics timeline."""
import argparse
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.experiments.kit_replay import Recording, catalog

RUNS = Path("/workspace/research-data/runs")


def main():
    from isaaclab.app import AppLauncher
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", help="Initial suite/case, e.g. lane/temporary or noise/west-turn-43")
    parser.add_argument("--check", action="store_true", help="Exercise playback and close Kit")
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    entries = catalog(RUNS)
    names = [e.suite+"/"+e.name for e in entries]
    if not names or args.case and args.case not in names:
        parser.error("Available recordings: "+", ".join(names))
    index = names.index(args.case or ("crossing/crossing" if "crossing/crossing" in names else names[0]))
    rec = Recording(entries[index])
    app = AppLauncher(args).app
    code = 1
    try:
        import omni.timeline
        from ugv_route_planning.simulation.kit_replay import Player, ReplayScene

        timeline = omni.timeline.get_timeline_interface()
        timeline.stop()
        scene = ReplayScene(rec)
        for _ in range(10):
            app.update()
        player = Player(entries, index, rec, scene)
        if args.check:
            from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
            output = Path(tempfile.mkdtemp(prefix="kit-check-", dir=RUNS))
            print("KIT PREVIEWS", output, flush=True)
            for i, entry in enumerate(entries):
                player.selector.model.get_item_value_model().set_value(i)
                player.update()
                if entry.name in ("crossing", "temporary", "west-turn-43"):
                    frame = {"crossing": 89, "temporary": 120, "west-turn-43": 415}[entry.name]
                    player.seek(min(frame, len(player.rec.scans)-1))
                    for _ in range(50):
                        app.update()
                    path = output/(entry.name+".png")
                    capture = capture_viewport_to_file(get_active_viewport(), file_path=str(path))
                    for _ in range(120):
                        app.update()
                        if path.is_file() and path.stat().st_size:
                            break
                    else:
                        raise RuntimeError(f"No viewport capture for {entry.name}")
                player.jump(1)
                player.seek(len(player.rec.scans)-1)
                player.jump(-1)
                player.toggle_laser()
                player.toggle_laser()
                player.restart()
                app.update()
                if player.index != i or player.frame != 0 or timeline.is_playing():
                    raise RuntimeError(f"Unexpected playback state for {entry.name}")
            print("KIT CHECK PASS", len(entries), flush=True)
        else:
            ready = False
            while app.is_running():
                start = time.monotonic()
                if timeline.is_playing():
                    timeline.stop()
                player.update()
                app.update()
                if not ready and player.frame > 0:
                    print("KIT PLAYING", player.rec.entry.run.name, player.frame, flush=True)
                    ready = True
                time.sleep(max(0., 1/30-(time.monotonic()-start)))
        code = 0
    except Exception:
        import traceback
        traceback.print_exc()
    finally:
        app.close(exit_code=code)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
