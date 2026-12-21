"""Reproducible code snapshots for physical experiments."""
import json
import shutil
import subprocess
from pathlib import Path

from ..filesystem import sha256 as sha

# Original validated migration baseline; code_commit records actual HEAD.
SOURCE_COMMIT = "bbd1fa2f021ee1a8418c2df3828f99955d82f3f8"


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False)+"\n", encoding="utf-8")


def snapshot_code(root: Path, run_dir: Path, entrypoint: Path):
    """Copy the entrypoint and complete Python package preserving paths.

    code_sha256 keys are paths relative to code/, not flat filenames.
    Capture dirty/untracked state because HEAD alone cannot identify code
    executed before commit. Hash the copied bytes, then compare the originals.
    """
    root = root.resolve()
    snapshot = run_dir / "code"
    snapshot.mkdir()
    package = root / "src/ugv_route_planning"
    files = [entrypoint.resolve(), *sorted(package.rglob("*.py"))]
    hashes = {}
    for source in files:
        relative = source.relative_to(root)
        target = snapshot / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, target)
        digest = sha(target)
        if sha(source) != digest:
            raise RuntimeError(f"Code changed during snapshot: {source}")
        hashes[relative.as_posix()] = digest

    def git(*args):
        try:
            result = subprocess.run(["git", "-C", str(root), *args],
                                    capture_output=True, text=True, check=False)
        except OSError:
            return None
        return result.stdout.strip() if result.returncode == 0 else None

    commit = git("rev-parse", "HEAD")
    status = git("status", "--porcelain") if commit else None
    return {
        "code_commit": commit,
        "code_worktree_dirty": bool(status) if status is not None else None,
        "code_snapshot_layout": "repository-relative-v1",
        "code_sha256": hashes,
    }
