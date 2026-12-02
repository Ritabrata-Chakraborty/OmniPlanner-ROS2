#!/usr/bin/env python3
"""Download native dependency packages into a private sysroot (no host install)."""

import concurrent.futures
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]
RUNTIME = ROOT / ".runtime"
PACKAGES = [
    "libgflags-dev", "libgoogle-glog-dev", "libprotobuf-dev", "protobuf-compiler",
    "liboctomap-dev", "libdw-dev", "libelf-dev", "git-lfs", "ros-jazzy-backward-ros",
    "ros-jazzy-grid-map-ros", "ros-jazzy-grid-map-filters", "ros-jazzy-grid-map-cv",
    "ros-jazzy-behaviortree-cpp", "ros-jazzy-ros-gz-sim", "ros-jazzy-ros-gz-bridge",
    "ros-jazzy-ros-gz-image", "ros-jazzy-octomap-msgs",
]


def run(args: list[str]) -> str:
    """Run a command and return its stdout."""
    return subprocess.check_output(args, text=True)


def download(package: str) -> None:
    """Fetch one .deb into the private download directory."""
    subprocess.run(["apt-get", "download", package], cwd=RUNTIME / "debs", check=True)


def main() -> None:
    for directory in ["debs", "sysroot", "logs"]:
        (RUNTIME / directory).mkdir(parents=True, exist_ok=True)

    plan = run(["apt-get", "-s", "--no-install-recommends", "install", *PACKAGES])
    (RUNTIME / "logs/apt-plan.txt").write_text(plan)
    packages = [line.split()[1] for line in plan.splitlines() if line.startswith("Inst ")]

    with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
        list(pool.map(download, packages))

    for archive in sorted((RUNTIME / "debs").glob("*.deb")):
        subprocess.run(["dpkg-deb", "-x", str(archive), str(RUNTIME / "sysroot")], check=True)


if __name__ == "__main__":
    main()
