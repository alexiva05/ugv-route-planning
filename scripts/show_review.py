#!/usr/bin/env python3
"""Open a self-contained offline review of a LiDAR, gyro or navigation experiment."""
import argparse
import tempfile
import sys
import webbrowser
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.experiments.review import lidar_review, render_page, route_review

RUNS = Path.home()/"robotics/research-data/runs/isaaclab-3.0.0"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("lidar", "gyro", "obstacles", "contacts"))
    parser.add_argument("folder", type=Path, nargs="?", help="Experiment group (default: latest complete)")
    parser.add_argument("--output", type=Path, help="New .html path, defaults to a new review folder under runs")
    parser.add_argument("--no-open", action="store_true", help="Generate the page without launching a browser")
    args = parser.parse_args()
    folder = args.folder
    if folder is None:
        pattern = ("lidar-edges-*/audit/edges.json" if args.mode == "lidar"
                   else f"{args.mode}-v1-*/audit.json")
        latest = max(RUNS.glob(pattern), key=lambda p: p.stat().st_mtime, default=None)
        if latest is None:
            parser.error(f"No {pattern} under {RUNS}")
        folder = latest.parents[1] if args.mode == "lidar" else latest.parent
    data = lidar_review(folder) if args.mode == "lidar" else route_review(folder, args.mode)
    page = render_page(ROOT/"scripts/ui/review.html", data)
    output = args.output or Path(tempfile.mkdtemp(prefix="review-", dir=RUNS))/f"{args.mode}.html"
    with output.open("x", encoding="utf-8") as stream:
        stream.write(page)
    print(output.resolve())
    if not args.no_open and not webbrowser.open(output.resolve().as_uri()):
        print("Откройте сохранённый HTML в браузере.", file=sys.stderr)


if __name__ == "__main__":
    main()
