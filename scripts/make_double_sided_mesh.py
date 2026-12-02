#!/usr/bin/env python3
"""Write a double-sided copy of a COLLADA mesh: every triangle plus its reverse, normals negated.

Gazebo's GPU LiDAR and cameras render with back-face culling, so walls that are single-sided
or face the wrong way are invisible from one side and LiDAR rays pass through them (CMU's
indoor.dae leaks 0.3% of rays this way). Physics is unaffected and keeps using the original.
"""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import config as Config  # noqa: E402

NS = "http://www.collada.org/2005/11/COLLADASchema"
ET.register_namespace("", NS)


def q(tag: str) -> str:
    return f"{{{NS}}}{tag}"


def make_double_sided(source: Path, target: Path) -> int:
    """Duplicate every <triangles> primitive reversed; return the number of triangles added."""
    tree = ET.parse(source)
    root = tree.getroot()
    sources = {s.get("id"): s for s in root.iter(q("source"))}
    flipped_normals = {}  # normal source id -> offset of its negated copy (in vectors)
    added = 0
    for tris in root.iter(q("triangles")):
        inputs = tris.findall(q("input"))
        stride = max(int(i.get("offset")) for i in inputs) + 1
        normal_input = next((i for i in inputs if i.get("semantic") == "NORMAL"), None)
        p = tris.find(q("p"))
        idx = np.array(p.text.split(), dtype=np.int64).reshape(-1, 3, stride)
        reverse = idx[:, ::-1, :].copy()  # (v0, v1, v2) -> (v2, v1, v0)
        if normal_input is not None:
            nid = normal_input.get("source").lstrip("#")
            if nid not in flipped_normals:
                array = sources[nid].find(q("float_array"))
                values = np.array(array.text.split(), dtype=np.float64)
                count = values.size // 3
                array.text = " ".join(f"{v:.6g}" for v in np.concatenate([values, -values]))
                array.set("count", str(values.size * 2))
                sources[nid].find(f".//{q('accessor')}").set("count", str(count * 2))
                flipped_normals[nid] = count
            reverse[:, :, int(normal_input.get("offset"))] += flipped_normals[nid]
        both = np.concatenate([idx, reverse])
        p.text = " ".join(map(str, both.ravel()))
        tris.set("count", str(len(both)))
        added += len(reverse)
    tree.write(target, xml_declaration=True, encoding="utf-8")
    return added


def main() -> int:
    """Write indoor_double_sided.dae next to CMU's indoor.dae (paths from config.py)."""
    mesh_dir = ROOT / Config.CMU_MESH_DIR
    source = mesh_dir / "indoor.dae"
    target = mesh_dir / "indoor_double_sided.dae"

    if not source.is_file():
        print(f"no such mesh: {source}", file=sys.stderr)
        return 1

    added = make_double_sided(source, target)
    print(f"{target}: added {added} reversed triangles")
    return 0


if __name__ == "__main__":
    sys.exit(main())
