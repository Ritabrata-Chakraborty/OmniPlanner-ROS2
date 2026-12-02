#!/usr/bin/env python3
"""Fail when config.py changes an upstream parameter that docs/CHANGES_FROM_UPSTREAM.md omits."""

import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import config as Config  # noqa: E402
import run_demo  # noqa: E402

ROOT = run_demo.ROOT
DOC = ROOT / "docs/CHANGES_FROM_UPSTREAM.md"
CONFIG_ROOT = run_demo.PORT / "gbplanner/config"
FOLLOWER = run_demo.PORT / "sim/gbplanner_gz_control/config" / run_demo.FOLLOWER_YAML
HEADER = ("file", "key", "upstream", "new")


def parse_cell(text: str):
    """Read a markdown table cell as a YAML scalar (backticks stripped)."""
    return yaml.safe_load(text.strip().strip("`").strip())


def documented_deltas(doc: Path = DOC) -> list[tuple[str, str, object]]:
    """Return (file, key, new) rows from every markdown table headed file|key|upstream|new."""
    if not doc.is_file():
        return []

    rows, is_in_table = [], False
    for line in doc.read_text().splitlines():
        cells = [cell.strip() for cell in line.strip().strip("|").split("|")]
        if not line.strip().startswith("|"):
            is_in_table = False
        elif tuple(c.lower() for c in cells[:4]) == HEADER:
            is_in_table = True
        elif is_in_table and len(cells) >= 4 and not set(cells[0]) <= set("-: "):
            rows.append((cells[0].strip("`"), cells[1].strip("`"), parse_cell(cells[3])))
    return rows


def effective_deltas() -> list[dict]:
    """Deltas config.py produces for the selected map, measured against the port sources."""
    base = Config.MAPS[Config.MAP]["base_config"]
    files = run_demo.upstream_files(CONFIG_ROOT / "uav/gz" / base, FOLLOWER)
    return run_demo.compute_deltas(files, run_demo.collect_overrides())


def undocumented(deltas: list[dict], rows: list[tuple[str, str, object]]) -> list[dict]:
    """Return the deltas with no matching documented row."""
    tools = run_demo.load_yaml_tools()
    missing = []
    for delta in deltas:
        is_listed = any(file == delta["file"] and key == delta["key"]
                        and type(new) is type(delta["new"]) and tools.same(new, delta["new"])
                        for file, key, new in rows)
        if not is_listed:
            missing.append(delta)
    return missing


def main() -> int:
    run_demo.validate_config()
    deltas = effective_deltas()

    if not DOC.is_file():
        for delta in deltas:
            print(f"{delta['file']}:{delta['key']} {delta['upstream']} -> {delta['new']}")
        print(f"{len(deltas)} effective delta(s); {DOC.name} is local and not present here")
        return 0

    missing = undocumented(deltas, documented_deltas())

    for delta in missing:
        print(f"UNDOCUMENTED {delta['file']}:{delta['key']} {delta['upstream']} -> {delta['new']}")

    print(f"{len(deltas)} effective delta(s), {len(missing)} undocumented")
    return 1 if missing else 0


if __name__ == "__main__":
    sys.exit(main())
