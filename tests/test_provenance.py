"""Verify clean imports and a replayable source layout without Isaac."""
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.experiments.provenance import sha, snapshot_code


class ArchitectureTests(unittest.TestCase):
    def test_planner_does_not_import_runtime_or_drive(self):
        env = dict(os.environ, PYTHONPATH=str(ROOT/"src"))
        code = """import sys
from ugv_route_planning.planning.astar import plan_route
assert not any(k.startswith(('isaaclab','pxr','ugv_route_planning.drive','ugv_route_planning.control')) for k in sys.modules)
"""
        subprocess.run([sys.executable, "-c", code], env=env, check=True)

    def test_snapshot_preserves_package_paths_and_imports(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            data = snapshot_code(ROOT, out, ROOT/"scripts/run_agro_field.py")
            snapshot = out/"code"
            self.assertEqual(data["code_snapshot_layout"],"repository-relative-v1")
            expected = {"scripts/run_agro_field.py"} | {
                p.relative_to(ROOT).as_posix()
                for p in (ROOT/"src/ugv_route_planning").rglob("*.py")
            }
            self.assertEqual(set(data["code_sha256"]),expected)
            for relative, digest in data["code_sha256"].items():
                self.assertEqual(sha(snapshot/relative),digest)
                self.assertEqual((snapshot/relative).read_bytes(),(ROOT/relative).read_bytes())
            code = """import sys, runpy
runner = runpy.run_path(sys.argv[1], run_name="snapshot_test")
assert callable(runner["main"])
assert callable(runner["run"])
assert not any(k.startswith(("isaaclab","pxr")) for k in sys.modules)
"""
            subprocess.run([sys.executable,"-c",code,str(snapshot/"scripts/run_agro_field.py")],
                           cwd=out, check=True)


if __name__ == "__main__":
    unittest.main()
