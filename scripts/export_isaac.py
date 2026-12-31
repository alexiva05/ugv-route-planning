#!/usr/bin/env python3
"""Host MP4 export. Without --case, render a narrated-by-captions three-run demo."""
import argparse
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.experiments.kit_replay import Recording, catalog
from ugv_route_planning.experiments.provenance import sha, snapshot_code, write_json
from ugv_route_planning.experiments.video import Clip, DEMO, clip_filter, credit_filter
from ugv_route_planning.sensors.lidar import RATE_HZ

RUNS = Path.home()/"robotics/research-data/runs/isaaclab-3.0.0"


def clips_for(entries, selection):
    for case, stride in selection:
        rec = Recording(entries[case])
        yield Clip(case, stride, rec.entry.run.name, len(rec.scans), rec.entry.record)


def render(out, folder, clip):
    target = "/workspace/research-data/runs/"+str(folder.relative_to(RUNS))
    args = ["bash", str(ROOT/"scripts/show_isaac.sh"), "--case", clip.case, "--run-id", clip.run,
            "--stride", str(clip.stride), "--export-frames", target]
    log = out/(folder.name+".log")
    print("Rendering", clip.case, clip.run, "log", log, flush=True)
    with log.open("x") as stream:
        subprocess.run(args, stdout=stream, stderr=subprocess.STDOUT, check=True)


def encode(out, clips, folders):
    """Build matching constant-rate H.264 segments, then concatenate without re-encoding."""
    common = ["ffmpeg", "-nostdin", "-v", "error", "-n"]
    codec = ["-an", "-c:v", "libx264", "-threads", "6", "-preset", "medium", "-crf", "19",
             "-pix_fmt", "yuv420p", "-profile:v", "high", "-level:v", "3.1"]
    entries = []
    with tempfile.TemporaryDirectory(dir=out) as working:
        work = Path(working)
        for i, (clip, folder) in enumerate(zip(clips, folders, strict=True)):
            if (len(list(folder.glob("*.png"))) != clip.frames or
                    not all((folder/f"{j:06d}.png").is_file() for j in range(clip.frames))):
                raise ValueError(f"Incomplete frame sequence for {clip.case}")
            segment = work/f"{i}.mp4"
            subprocess.run([*common, "-framerate", str(RATE_HZ), "-i", str(folder/"%06d.png"),
                            "-vf", clip_filter(clip), *codec, str(segment)], check=True)
            entries.append(dict(case=clip.case, run=clip.run, speed=clip.stride, frames=clip.frames))
        subprocess.run([*common, "-f", "lavfi", "-i", "color=c=0x071f25:s=1280x720:r=30:d=6",
                        "-vf", credit_filter(), *codec, str(work/"credits.mp4")], check=True)
        playlist = work/"list.txt"
        playlist.write_text("".join(f"file '{i}.mp4'\n" for i in range(len(entries)))+"file 'credits.mp4'\n")
        filename = "Agro-Field-v1.mp4" if len(entries)>1 else entries[0]["case"].replace("/", "-")+".mp4"
        video = out/filename
        subprocess.run([*common, "-f", "concat", "-i", str(playlist), "-c", "copy", "-movflags", "+faststart",
                        "-metadata", "title=Автономная навигация • Agro Field v1",
                        "-metadata", "copyright=FieldForge corn © 2026 Łukasiewicz – PIT, CC BY-NC-SA 4.0",
                        str(video)], check=True)
    probe = json.loads(subprocess.check_output(["ffprobe", "-v", "error", "-select_streams", "v:0",
        "-show_entries", "stream=codec_name,pix_fmt,width,height,nb_frames,duration", "-of", "json", str(video)]))
    stream, = probe["streams"]
    expected = 180+sum((clip.frames+25)*3 for clip in clips)
    if (stream["codec_name"] != "h264" or stream["pix_fmt"] != "yuv420p" or
            (stream["width"], stream["height"]) != (1280, 720) or int(stream["nb_frames"]) != expected):
        raise ValueError(f"Unexpected video format or frame count: {stream}")
    subprocess.run([*common, "-xerror", "-i", str(video), "-f", "null", "-"], check=True)
    write_json(out/"video.json", dict(clips=entries, stream=stream, sha256=sha(video)))
    print(video, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", help="Export one run, e.g. crossing/crossing")
    parser.add_argument("--speed", type=int, choices=(1, 2, 4, 6, 10), help="Playback multiplier for one case")
    parser.add_argument("--list", action="store_true", help="List recordings without launching Kit")
    args = parser.parse_args()
    entries = {e.suite+"/"+e.name: e for e in catalog(RUNS)}
    if args.list:
        for name, entry in entries.items():
            print(f"{name:28} {entry.run.name}")
        return
    if args.speed and not args.case:
        parser.error("--speed needs --case")
    selection = [(args.case, args.speed or 1)] if args.case else DEMO
    for case, _ in selection:
        if case not in entries:
            parser.error(f"Missing audited recording {case}. Use --list.")
    for tool in ("ffmpeg", "ffprobe", "docker"):
        if not shutil.which(tool):
            parser.error(f"Missing {tool}")
    clips = list(clips_for(entries, selection))
    out = Path(tempfile.mkdtemp(prefix="video-v1-", dir=RUNS))
    meta = snapshot_code(ROOT, out, Path(__file__))
    for name in ("replay_isaac.py", "show_isaac.sh"):
        source, copy = ROOT/"scripts"/name, out/"code/scripts"/name
        shutil.copyfile(source, copy)
        meta["code_sha256"]["scripts/"+name] = sha(copy)
    write_json(out/"metadata.json", meta)
    with tempfile.TemporaryDirectory(dir=out) as frames:
        folders = [Path(frames)/str(i) for i in range(len(clips))]
        for folder, clip in zip(folders, clips):
            render(out, folder, clip)
        encode(out, clips, folders)


if __name__ == "__main__":
    main()
