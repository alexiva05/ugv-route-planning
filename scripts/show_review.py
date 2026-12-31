#!/usr/bin/env python3
"""Open offline reviews of completed LiDAR, gyro, contact and navigation experiments."""
import argparse
import sys
import tempfile
import webbrowser
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.experiments.review import lidar_review, render_page, route_review

RUNS = Path.home()/"robotics/research-data/runs/isaaclab-3.0.0"
TITLES = {"routes": "Два разворота", "noise": "Шум на разворотах",
          "lane": "Ожидание", "crossing": "Пересечение пути",
          "obstacles": "Препятствия", "contacts": "Контакты",
          "lidar": "Лучи LiDAR", "gyro": "Гироскоп"}


def latest_folder(mode, runs):
    pattern = ("lidar-edges-*/audit/edges.json" if mode == "lidar"
               else f"{mode}-v1-*/audit.json")
    latest = max(runs.glob(pattern), key=lambda p: p.stat().st_mtime, default=None)
    if latest:
        return latest.parents[1] if mode == "lidar" else latest.parent


def export(mode, folder, output, navigation=""):
    data = lidar_review(folder) if mode == "lidar" else route_review(folder, mode)
    page = render_page(ROOT/"scripts/ui/review.html", data)
    with output.open("x", encoding="utf-8") as stream:
        stream.write(page.replace("<!-- navigation -->", navigation, 1))
    print(output.resolve())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=(*TITLES, "all"), nargs="?", default="all")
    parser.add_argument("folder", type=Path, nargs="?", help="Experiment group (default: latest complete)")
    parser.add_argument("--output", type=Path, help="New .html path, or a new directory for all modes")
    parser.add_argument("--no-open", action="store_true", help="Generate pages without launching a browser")
    args = parser.parse_args()
    if args.mode == "all":
        if args.folder:
            parser.error("Choose a single mode to specify an experiment group")
        folders = {m: f for m in TITLES if (f := latest_folder(m, RUNS))}
        if not folders:
            parser.error(f"No completed reviews under {RUNS}")
        dest = args.output or Path(tempfile.mkdtemp(prefix="review-", dir=RUNS))
        if args.output:
            dest.mkdir(parents=True, exist_ok=False)
        pages = {m: dest/("index.html" if i == 0 else m+".html") for i, m in enumerate(folders)}
        for mode, folder in folders.items():
            nav = "".join(f'<a href="{p.name}" class="{"active" if key == mode else ""}">{TITLES[key]}</a>'
                          for key, p in pages.items())
            export(mode, folder, pages[mode], f'<nav aria-label="Эксперименты">{nav}</nav>')
        output = dest/"index.html"
    else:
        folder = args.folder or latest_folder(args.mode, RUNS)
        if folder is None:
            parser.error(f"No {args.mode} recordings under {RUNS}")
        output = args.output or Path(tempfile.mkdtemp(prefix="review-", dir=RUNS))/f"{args.mode}.html"
        export(args.mode, folder, output)
    if not args.no_open and not webbrowser.open(output.resolve().as_uri()):
        print("Откройте сохранённый HTML в браузере.", file=sys.stderr)


if __name__ == "__main__":
    main()
