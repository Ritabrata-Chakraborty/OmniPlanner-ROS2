#!/usr/bin/env python3
"""Check that third-party clones are clean at their pinned commits and the maps match the port."""

import hashlib
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
EXTERNAL = ROOT / "external"
PORT_BRANCH = "ros2-jazzy"
WORLDS = ("darpa_cave_01", "cargo_hold", "niosh_osrf")


def git(clone: Path, *args: str) -> str:
    """Return stripped git stdout for a clone ('' on failure)."""
    result = subprocess.run(["git", "-C", str(clone), *args], capture_output=True, text=True)
    return result.stdout.strip() if result.returncode == 0 else ""


def pinned_commits() -> dict[str, str]:
    """Read {clone name: commit} from external.repos."""
    data = yaml.safe_load((ROOT / "external.repos").read_text())
    return {name: entry["version"] for name, entry in data["repositories"].items()}


def check_clones() -> list[str]:
    """Return problems: wrong commit or tracked-file changes (port: branch and ancestry)."""
    problems = []
    for name, commit in pinned_commits().items():
        clone = EXTERNAL / name
        if not (clone / ".git").exists():
            problems.append(f"{name}: clone missing")
            continue

        # The port is a local branch built on the pinned upstream commit.
        if name == "omniplanner":
            branch = git(clone, "rev-parse", "--abbrev-ref", "HEAD")
            is_ancestor = subprocess.run(["git", "-C", str(clone), "merge-base", "--is-ancestor",
                                          commit, "HEAD"]).returncode == 0
            if branch != PORT_BRANCH or not is_ancestor:
                problems.append(f"{name}: expected branch {PORT_BRANCH} on top of {commit[:7]}, "
                                f"found {branch}")
        elif git(clone, "rev-parse", "HEAD") != commit:
            problems.append(f"{name}: HEAD is not the pinned {commit[:7]}")

        # Untracked build output is tolerated; any tracked change is not.
        if git(clone, "status", "--porcelain", "--untracked-files=no") or (
                name != "omniplanner" and git(clone, "status", "--porcelain")):
            problems.append(f"{name}: working tree is not clean")
    return problems


def sha256_of(path: Path) -> str:
    """Return the hex sha256 of a file."""
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check_worlds() -> list[str]:
    """Return problems for maps/omniplanner worlds that differ from the port's copies."""
    problems = []
    for world in WORLDS:
        mine = ROOT / "maps/omniplanner" / f"{world}.sdf"
        theirs = EXTERNAL / "omniplanner/sim/gbplanner_gz_sim/worlds" / f"{world}.sdf"
        if not mine.is_file() or not theirs.is_file():
            problems.append(f"{world}.sdf: missing ({mine.is_file()=}, {theirs.is_file()=})")
        elif sha256_of(mine) != sha256_of(theirs):
            problems.append(f"{world}.sdf: differs from the port's copy")
    return problems


def main() -> int:
    problems = check_clones() + check_worlds()
    for problem in problems:
        print(f"FAIL {problem}")
    print("external pristine: " + ("FAILED" if problems else "ok"))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
