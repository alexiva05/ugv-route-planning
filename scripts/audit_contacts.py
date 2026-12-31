#!/usr/bin/env python3
"""Check all contact pairs and presence of floor reports at every simulation step."""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.experiments.contact_audit import contact_review

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="Group produced by check_contacts.sh")
    print(json.dumps(contact_review(parser.parse_args().folder), indent=2, allow_nan=False))
