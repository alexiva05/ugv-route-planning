#!/usr/bin/env python3
"""Replay logged control decisions and measure distances at waypoint switches."""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.experiments.feedback_audit import audit


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    print(json.dumps([audit(run) for run in parser.parse_args().runs], indent=2, allow_nan=False))
