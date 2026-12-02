#!/usr/bin/env python3
"""Render an oblique 3D image of CMU Indoor with the boxes (ceiling hidden) using numpy + OpenCV.

Orthographic painter's-algorithm rasteriser on the CMU mesh; no GPU, no simulator needed.
Usage: render_world_3d.py [output.png]; the render is cached under config.WORLD_3D_CACHE.
"""

import hashlib
import json
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

import cmu_mesh as Mesh  # noqa: E402
import config as Config  # noqa: E402

ELEVATION_DEG = 55.0  # camera elevation above the horizon
AZIMUTH_DEG = 18.0  # camera rotated this far from due south (towards the east)
SCALE_PX_PER_M = 14.0
SUPERSAMPLE = 2
MARGIN_PX = 70
CEILING_Z_M = 3.0  # horizontal triangles above this are roof/ceiling and are not drawn
LIGHT = np.array([-0.45, -0.35, 0.82])
FLOOR_RGB = (150, 152, 158)
WALL_RGB = (236, 232, 222)
TABLE_RGB = (160, 120, 80)
BACKGROUND_RGB = (252, 252, 252)
VERSION = 3  # bump when the drawing changes, to invalidate caches


def projector(center: np.ndarray):
    """Return project(points) -> (screen_x, screen_y_up, depth) for the fixed oblique camera."""
    az, el = np.radians(AZIMUTH_DEG), np.radians(ELEVATION_DEG)
    ca, sa, ce, se = np.cos(az), np.sin(az), np.cos(el), np.sin(el)

    def project(p: np.ndarray):
        d = p - center
        right = d[..., 0] * ca - d[..., 1] * sa
        fwd = d[..., 0] * sa + d[..., 1] * ca  # away from the camera, horizontally
        up = d[..., 2]
        return right, fwd * se + up * ce, fwd * ce - up * se

    return project


def shade(base: tuple, tris: np.ndarray) -> np.ndarray:
    """Per-triangle two-sided Lambert shading of a base RGB, returned as (N, 3) uint8."""
    normal = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12)
    lit = np.abs(normal @ LIGHT)
    return np.clip(np.asarray(base)[None] * (0.55 + 0.45 * lit[:, None]), 0, 255).astype(np.uint8)


def box_triangles(x: float, y: float, z: float, size: float) -> np.ndarray:
    """Twelve triangles of an axis-aligned cube centred at (x, y, z)."""
    h = 0.5 * size
    c = np.array([[sx, sy, sz] for sz in (-h, h) for sy in (-h, h) for sx in (-h, h)]) + (x, y, z)
    quads = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    return np.array([c[[a, b, d]] for a, b, d, e in quads for a, b, d in ((a, b, d), (a, d, e))])


def render(boxes: list, out_path: Path) -> None:
    """Draw mesh, boxes, start marker and axes into out_path (PNG)."""
    tris = Mesh.load_triangles()
    floor_m = Mesh.floor_height_m(tris)
    normal = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    nz = np.abs(normal[:, 2]) / np.maximum(np.linalg.norm(normal, axis=1), 1e-12)
    z_mean = tris[:, :, 2].mean(1)
    is_flat = nz > Mesh.FLOOR_NORMAL_Z_MIN
    is_roof = is_flat & (z_mean > CEILING_Z_M)
    tris = tris[~is_roof]
    is_flat, z_mean = is_flat[~is_roof], z_mean[~is_roof]
    is_floor = is_flat & (z_mean < floor_m + 0.15)
    is_table = is_flat & ~is_floor & (z_mean < 1.4)

    groups = []
    for mask, color in ((is_floor, FLOOR_RGB), (~is_floor & ~is_table, WALL_RGB),
                        (is_table, TABLE_RGB)):
        groups.append((tris[mask], shade(color, tris[mask])))

    box_tris = [box_triangles(b["x"], b["y"], b["z"], b["size_m"]) for b in boxes]
    box_cols = [shade(tuple(int(255 * v) for v in b["rgb"]), t) for b, t in zip(boxes, box_tris)]

    extent = Config.MAPS["cmu_indoor"]["bev_extent_m"]
    center = np.array([0.5 * (extent[0] + extent[2]), 0.5 * (extent[1] + extent[3]), 0.0])
    project = projector(center)

    corners = np.array([[x, y, z] for x in (extent[0], extent[2]) for y in (extent[1], extent[3])
                        for z in (floor_m, 3.9)])
    sx, sy, _ = project(corners)
    scale = SCALE_PX_PER_M * SUPERSAMPLE
    width = int((sx.max() - sx.min()) * scale + 2 * MARGIN_PX * SUPERSAMPLE)
    height = int((sy.max() - sy.min()) * scale + 2 * MARGIN_PX * SUPERSAMPLE)
    ox, oy = sx.min() * scale - MARGIN_PX * SUPERSAMPLE, sy.max() * scale + MARGIN_PX * SUPERSAMPLE

    def to_image(p: np.ndarray) -> np.ndarray:
        right, up, _ = project(p)
        return np.stack([right * scale - ox, oy - up * scale], axis=-1)

    image = np.full((height, width, 3), BACKGROUND_RGB, np.uint8)

    def draw(t: np.ndarray, colors: np.ndarray, is_sorted: bool) -> None:
        if len(t) == 0:
            return

        poly = to_image(t)
        depth = project(t.mean(1))[2]
        order = np.argsort(-depth) if is_sorted else np.arange(len(t))

        for i in order:
            cv2.fillConvexPoly(image, np.rint(poly[i] * 16).astype(np.int32),
                               tuple(int(v) for v in colors[i][::-1]), cv2.LINE_AA, 4)

    # Floor first, then walls, furniture and boxes back to front.
    draw(*groups[0], False)
    solid = np.concatenate([groups[1][0], groups[2][0]] + box_tris)
    colors = np.concatenate([groups[1][1], groups[2][1]] + box_cols)
    draw(solid, colors, True)

    # Overlay: start marker, labels, axes.
    font = cv2.FONT_HERSHEY_SIMPLEX
    label_scale = 0.9 * SUPERSAMPLE
    thick = 2 * SUPERSAMPLE
    start = Config.MAPS["cmu_indoor"]["spawn_xyz_m"]
    u, v = to_image(np.array([start[0], start[1], floor_m]))
    cv2.drawMarker(image, (int(u), int(v)), (0, 0, 0), cv2.MARKER_STAR, 34 * SUPERSAMPLE, thick + 2)
    cv2.drawMarker(image, (int(u), int(v)), (255, 255, 255), cv2.MARKER_STAR, 28 * SUPERSAMPLE,
                   thick)
    cv2.putText(image, "START (0, 0)", (int(u) + 20 * SUPERSAMPLE, int(v) + 30 * SUPERSAMPLE), font,
                label_scale, (0, 0, 0), thick, cv2.LINE_AA)

    for b in boxes:
        u, v = to_image(np.array([b["x"], b["y"], b["z"] + 0.3]))
        cv2.circle(image, (int(u), int(v + 0.3 * scale)), 11 * SUPERSAMPLE, (0, 0, 0), -1,
                   cv2.LINE_AA)
        cv2.circle(image, (int(u), int(v + 0.3 * scale)), 8 * SUPERSAMPLE,
                   tuple(int(255 * c) for c in b["rgb"][::-1]), -1, cv2.LINE_AA)
        text = f"{b['name']} ({b['x']:.0f},{b['y']:.0f})"
        cv2.putText(image, text, (int(u) - 60 * SUPERSAMPLE, int(v) - 14 * SUPERSAMPLE), font,
                    0.7 * SUPERSAMPLE, (0, 0, 0), thick + 3, cv2.LINE_AA)
        cv2.putText(image, text, (int(u) - 60 * SUPERSAMPLE, int(v) - 14 * SUPERSAMPLE), font,
                    0.7 * SUPERSAMPLE, tuple(int(255 * c) for c in b["rgb"][::-1]), thick,
                    cv2.LINE_AA)

    # Axis gizmo at the lower left: x east, y north, z up, plus a north arrow.
    origin = np.array([extent[0] + 4.0, extent[1] + 2.0, floor_m])
    for vec, name, color in (((12, 0, 0), "x (east)", (0, 0, 200)), ((0, 12, 0), "y (north)",
                                                                      (0, 140, 0)),
                             ((0, 0, 8), "z", (200, 0, 0))):
        a = to_image(origin)
        b = to_image(origin + np.array(vec))
        cv2.arrowedLine(image, tuple(int(c) for c in a), tuple(int(c) for c in b), color,
                        3 * SUPERSAMPLE, cv2.LINE_AA, tipLength=0.12)
        cv2.putText(image, name, (int(b[0]) + 8, int(b[1]) - 8), font, label_scale, color, thick,
                    cv2.LINE_AA)

    top = to_image(np.array([extent[2] - 8.0, extent[1] + 4.0, floor_m]))
    tip = to_image(np.array([extent[2] - 8.0, extent[1] + 16.0, floor_m]))
    cv2.arrowedLine(image, tuple(int(c) for c in top), tuple(int(c) for c in tip), (0, 0, 0),
                    5 * SUPERSAMPLE, cv2.LINE_AA, tipLength=0.2)
    cv2.putText(image, "N", (int(tip[0]) - 14 * SUPERSAMPLE, int(tip[1]) - 12 * SUPERSAMPLE), font,
                1.8 * SUPERSAMPLE, (0, 0, 0), 3 * SUPERSAMPLE, cv2.LINE_AA)
    cv2.putText(image, "CMU Indoor with boxes (ceiling hidden; x east, y north, metres)",
                (30 * SUPERSAMPLE, 40 * SUPERSAMPLE), font, 1.1 * SUPERSAMPLE, (0, 0, 0), thick,
                cv2.LINE_AA)

    image = cv2.resize(image, (width // SUPERSAMPLE, height // SUPERSAMPLE),
                       interpolation=cv2.INTER_AREA)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), image)


def cache_key(boxes_path: Path) -> str:
    """Hash of everything the picture depends on."""
    digest = hashlib.sha256(boxes_path.read_bytes())
    digest.update(Path(__file__).read_bytes())
    digest.update(Path(Mesh.__file__).read_bytes())
    digest.update(str(VERSION).encode())
    return digest.hexdigest()


def render_cached(out_path: Path) -> Path:
    """Write the world image to out_path, reusing the cached render when inputs are unchanged."""
    boxes_path = ROOT / Config.BOXES_JSON
    cache = ROOT / Config.WORLD_3D_CACHE.replace("*", "png")
    key_file = cache.with_suffix(".sha256")
    key = cache_key(boxes_path)
    is_fresh = cache.is_file() and key_file.is_file() and key_file.read_text().strip() == key

    if not is_fresh:
        render(json.loads(boxes_path.read_text())["boxes"], cache)
        key_file.write_text(key + "\n")

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(cache.read_bytes())
    return out_path


if __name__ == "__main__":
    target = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "results/world_3d.png"
    print(render_cached(target))
