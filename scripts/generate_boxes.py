#!/usr/bin/env python3
"""Place coloured boxes on the free floor of CMU Indoor; write boxes.json and cmu_indoor_boxes.sdf.

Seeded by config.BOX_SEED. Walls and furniture come from rasterising the CMU mesh; boxes stay
inside the building (reachable from the spawn), away from walls, apart from each other, and never
narrow a corridor below config.BOX_MIN_CORRIDOR_M. cmu_indoor.sdf is read, never changed.
"""

import argparse
import json
import sys
from collections import Counter
from pathlib import Path

import numpy as np
from scipy import ndimage

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

import cmu_mesh as Mesh  # noqa: E402
import config as Config  # noqa: E402

RES_M = 0.1
CANDIDATE_STEP_M = 0.5
TOP_FRACTION = 0.15  # pick randomly among this share of the farthest candidates
SAME_COLOR_MIN_M = 10.0  # same-colour boxes are placed at least this far apart
WING_X_EDGES_M = (36.0, 88.0)  # west / centre / east columns of the building
SOURCE_SDF = "maps/cmu_indoor/cmu_indoor.sdf"
BOX_MODEL = """    <model name="{name}">
      <static>true</static>
      <pose>{x:.2f} {y:.2f} {z:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{s} {s} {s}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{s} {s} {s}</size></box></geometry>
          <material>
            <ambient>{r:.2f} {g:.2f} {b:.2f} 1</ambient>
            <diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse>
            <specular>0 0 0 1</specular>
          </material>
        </visual>
      </link>
    </model>
"""


def to_px(x_m: float, y_m: float, extent: tuple) -> tuple[int, int]:
    """World (x, y) to grid (row, col); row 0 is the northern edge."""
    return round((extent[3] - y_m) / RES_M), round((x_m - extent[0]) / RES_M)


def to_world(row: np.ndarray, col: np.ndarray, extent: tuple) -> tuple[np.ndarray, np.ndarray]:
    """Grid (row, col) to world (x, y) [m]."""
    return extent[0] + col * RES_M, extent[3] - row * RES_M


def stamp_box(is_blocked: np.ndarray, row: int, col: int) -> np.ndarray:
    """Copy of the grid with the box footprint marked as blocked."""
    half = round(0.5 * Config.BOX_SIZE_M / RES_M)
    out = is_blocked.copy()
    out[row - half:row + half + 1, col - half:col + half + 1] = True
    return out


def is_corridor_kept(is_blocked: np.ndarray, before_labels: np.ndarray, row: int,
                     col: int) -> bool:
    """True if cells that were connected at corridor width stay connected around the new box."""
    half_width_m = 0.5 * Config.BOX_MIN_CORRIDOR_M
    after = ndimage.distance_transform_edt(~stamp_box(is_blocked, row, col)) * RES_M
    after_labels, _ = ndimage.label(after >= half_width_m)
    reach = round(6.0 / RES_M)
    r0, c0 = max(row - reach, 0), max(col - reach, 0)
    window = (slice(r0, row + reach + 1), slice(c0, col + reach + 1))
    rr, cc = np.mgrid[window]
    dist_m = np.hypot(rr - row, cc - col) * RES_M
    is_ring = dist_m >= half_width_m + 0.8
    old, new = before_labels[window][is_ring], after_labels[window][is_ring]

    for label in np.unique(old[old > 0]):
        kept = np.unique(new[(old == label) & (new > 0)])

        if len(kept) > 1:
            return False

        if (new[old == label] == 0).any():
            return False
    return True


def find_candidates(tris: np.ndarray, extent: tuple) -> tuple[np.ndarray, np.ndarray, float]:
    """Return (is_blocked grid, candidate (row, col) array, floor height) inside the building."""
    floor_m = Mesh.floor_height_m(tris)
    is_blocked = Mesh.obstacle_grid(tris, extent, RES_M, floor_m)
    clear_m = Mesh.clearance_m(is_blocked, RES_M)

    # Interior = connected to the spawn through cells a drone-sized body can pass.
    start = to_px(*Config.MAPS["cmu_indoor"]["spawn_xyz_m"][:2], extent)
    passable, _ = ndimage.label(clear_m >= 0.4)
    interior = passable == passable[start]

    center_m = Config.BOX_MIN_WALL_M + 0.5 * Config.BOX_SIZE_M
    is_ok = interior & (clear_m >= center_m)
    step = round(CANDIDATE_STEP_M / RES_M)
    sampled = np.zeros_like(is_ok)
    sampled[::step, ::step] = True
    rows, cols = np.nonzero(is_ok & sampled)
    return is_blocked, np.stack([rows, cols], axis=1), floor_m


def place_boxes(is_blocked: np.ndarray, candidates: np.ndarray, extent: tuple,
                rng: np.random.Generator) -> list[tuple[float, float]]:
    """Pick one position per box, round-robin over wings, farthest-point sampling with noise."""
    count = len(Config.BOX_COLORS)
    x, y = to_world(candidates[:, 0], candidates[:, 1], extent)
    xy = np.stack([x, y], axis=1)
    spawn = np.array(Config.MAPS["cmu_indoor"]["spawn_xyz_m"][:2])
    wing = np.digitize(x, WING_X_EDGES_M)
    clear_m = Mesh.clearance_m(is_blocked, RES_M)
    labels, _ = ndimage.label(clear_m >= 0.5 * Config.BOX_MIN_CORRIDOR_M)

    chosen: list[int] = []
    taken = np.zeros(len(xy), dtype=bool)

    for k in range(count):
        # Cycle west, centre, east so every wing gets boxes; shuffle the order once.
        want_wing = int(k % 3)
        mask = ~taken & (wing == want_wing)
        mask &= np.linalg.norm(xy - spawn, axis=1) >= Config.BOX_MIN_START_M

        if chosen:
            dist = np.min(np.linalg.norm(xy[:, None] - xy[chosen][None], axis=2), axis=1)
            mask &= dist >= Config.BOX_MIN_SEP_M
        else:
            dist = np.full(len(xy), 1e9)

        pool = np.nonzero(mask)[0]
        pool = pool[np.argsort(-dist[pool])]
        pool = pool[:max(1, int(len(pool) * TOP_FRACTION))]
        order = rng.permutation(pool)

        for index in order:
            row, col = candidates[index]

            if is_corridor_kept(is_blocked, labels, int(row), int(col)):
                chosen.append(int(index))
                break
        else:
            raise SystemExit(f"no valid position for box {k} in wing {want_wing}")

        taken[chosen[-1]] = True
    return [(float(xy[i, 0]), float(xy[i, 1])) for i in chosen]


def assign_colors(positions: list[tuple[float, float]], rng: np.random.Generator) -> list[str]:
    """Shuffle BOX_COLORS so same-colour boxes are at least SAME_COLOR_MIN_M apart."""
    for _ in range(1000):
        colors = [str(c) for c in rng.permutation(list(Config.BOX_COLORS))]
        is_ok = all(
            np.hypot(positions[i][0] - positions[j][0], positions[i][1] - positions[j][1])
            >= SAME_COLOR_MIN_M
            for i in range(len(colors)) for j in range(i) if colors[i] == colors[j])

        if is_ok:
            return colors
    raise SystemExit("could not separate same-colour boxes")


def build_boxes(positions: list[tuple[float, float]], colors: list[str], floor_m: float) -> list:
    """Box records (name, colour, centre, size) in placement order."""
    seen: Counter = Counter()
    boxes = []

    for (x, y), color in zip(positions, colors):
        seen[color] += 1
        boxes.append({
            "name": f"{color}_box_{seen[color]}",
            "color": color,
            "x": round(x, 2),
            "y": round(y, 2),
            "z": round(floor_m + 0.5 * Config.BOX_SIZE_M, 3),
            "size_m": Config.BOX_SIZE_M,
            "rgb": list(Config.BOX_RGB[color]),
        })
    return boxes


def build_sdf(boxes: list) -> str:
    """cmu_indoor.sdf text with one static model per box added before </world>."""
    text = (ROOT / SOURCE_SDF).read_text()
    models = "".join(
        BOX_MODEL.format(name=b["name"], x=b["x"], y=b["y"], z=b["z"], s=b["size_m"],
                         r=b["rgb"][0], g=b["rgb"][1], b=b["rgb"][2]) for b in boxes)
    note = ("    <!-- Coloured boxes generated by scripts/generate_boxes.py (seed "
            f"{Config.BOX_SEED}); ground truth in boxes.json. -->\n")
    head, tail = text.rsplit("  </world>", 1)
    return head + note + models + "  </world>" + tail


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=Config.BOX_SEED)
    args = parser.parse_args()

    extent = Config.MAPS["cmu_indoor"]["bev_extent_m"]
    rng = np.random.default_rng(args.seed)
    tris = Mesh.load_triangles()
    is_blocked, candidates, floor_m = find_candidates(tris, extent)
    print(f"{len(candidates)} candidate positions, floor z = {floor_m:.3f} m")

    positions = place_boxes(is_blocked, candidates, extent, rng)
    boxes = build_boxes(positions, assign_colors(positions, rng), floor_m)

    data = {
        "frame": "world: x east, y north, metres; z is the box centre",
        "seed": args.seed,
        "floor_z_m": round(floor_m, 3),
        "constraints": {
            "min_wall_m": Config.BOX_MIN_WALL_M, "min_separation_m": Config.BOX_MIN_SEP_M,
            "min_corridor_m": Config.BOX_MIN_CORRIDOR_M, "min_start_m": Config.BOX_MIN_START_M,
        },
        "boxes": boxes,
    }
    (ROOT / Config.BOXES_JSON).write_text(json.dumps(data, indent=2) + "\n")
    (ROOT / Config.BOX_WORLD_SDF).write_text(build_sdf(boxes))

    for b in boxes:
        print(f"{b['name']:14s} x={b['x']:7.2f} y={b['y']:7.2f} z={b['z']:.3f}")


if __name__ == "__main__":
    main()
