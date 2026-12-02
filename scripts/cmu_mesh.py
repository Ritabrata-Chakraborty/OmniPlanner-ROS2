"""Load the CMU Indoor COLLADA mesh as triangles and rasterise its obstacles to a 2D grid."""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np
from scipy import ndimage

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import config as Config  # noqa: E402

NS = "{http://www.collada.org/2005/11/COLLADASchema}"
FLOOR_NORMAL_Z_MIN = 0.95  # |n_z| above this = horizontal surface
FLOOR_Z_MAX_M = 0.1  # horizontal triangles below this are floor, not obstacles


def load_triangles(path: Path | None = None) -> np.ndarray:
    """Return all mesh triangles as an (N, 3, 3) float array in metres (no node transform)."""
    path = path or ROOT / Config.CMU_MESH_DIR / "indoor.dae"
    root = ET.parse(path).getroot()
    sources = {s.get("id"): s for s in root.iter(f"{NS}source")}
    out = []

    for tris in root.iter(f"{NS}triangles"):
        inputs = tris.findall(f"{NS}input")
        stride = max(int(i.get("offset")) for i in inputs) + 1
        vin = next(i for i in inputs if i.get("semantic") == "VERTEX")
        verts = root.find(f".//{NS}vertices[@id='{vin.get('source').lstrip('#')}']")
        pos = sources[verts.find(f"{NS}input").get("source").lstrip("#")]
        points = np.array(pos.find(f"{NS}float_array").text.split(), float).reshape(-1, 3)
        idx = np.array(tris.find(f"{NS}p").text.split(), int).reshape(-1, 3, stride)
        out.append(points[idx[:, :, int(vin.get("offset"))]])
    return np.concatenate(out)


def load_triangle_colors(path: Path | None = None) -> np.ndarray:
    """RGB (N, 3) uint8 per triangle of load_triangles: mean texture colour or lit material."""
    path = path or ROOT / Config.CMU_MESH_DIR / "indoor.dae"
    root = ET.parse(path).getroot()
    files = {i.get("id"): i.find(f"{NS}init_from").text for i in root.iter(f"{NS}image")}
    effects = {}

    for effect in root.iter(f"{NS}effect"):
        diffuse = effect.find(f".//{NS}diffuse")
        texture = diffuse.find(f"{NS}texture")

        if texture is not None:
            name = files[texture.get("texture").removesuffix("-sampler")]
            bgr = cv2.imread(str(path.parent / name))
            effects[effect.get("id")] = bgr.reshape(-1, 3).mean(0)[::-1]
        else:
            rgb = np.array(diffuse.find(f"{NS}color").text.split()[:3], float)
            glow = np.array(effect.find(f".//{NS}emission/{NS}color").text.split()[:3], float)
            effects[effect.get("id")] = 255.0 * np.clip(rgb + glow * (rgb < glow), 0.0, 1.0)

    materials = {m.get("id"): effects[m.find(f"{NS}instance_effect").get("url")[1:]]
                 for m in root.iter(f"{NS}material")}
    out = [np.tile(materials[t.get("material")], (int(t.get("count")), 1))
           for t in root.iter(f"{NS}triangles")]
    return np.concatenate(out).astype(np.uint8)


def floor_height_m(tris: np.ndarray, xy_m: tuple = (0.0, 0.0)) -> float:
    """Height of the horizontal floor triangle under xy_m (default: the spawn, inside the building).

    The mesh has a second, lower ground plane outside the building, so a global median is wrong.
    """
    normal = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    area = np.linalg.norm(normal, axis=1)
    nz = np.abs(normal[:, 2]) / np.maximum(area, 1e-12)
    flat = tris[(nz > FLOOR_NORMAL_Z_MIN) & (tris[:, :, 2].max(1) < FLOOR_Z_MAX_M)]
    a, b, c = flat[:, 0, :2], flat[:, 1, :2], flat[:, 2, :2]
    p = np.asarray(xy_m)

    def side(p0, p1):
        return (p1[:, 0] - p0[:, 0]) * (p[1] - p0[:, 1]) - (p1[:, 1] - p0[:, 1]) * (p[0] - p0[:, 0])

    s1, s2, s3 = side(a, b), side(b, c), side(c, a)
    inside = ((s1 >= 0) & (s2 >= 0) & (s3 >= 0)) | ((s1 <= 0) & (s2 <= 0) & (s3 <= 0))

    if not inside.any():
        raise ValueError(f"no floor triangle under {xy_m}")
    return float(flat[inside][:, :, 2].mean(1).max())


def obstacle_grid(tris: np.ndarray, extent_m: tuple, res_m: float, floor_m: float,
                  z_band_m: tuple = (0.15, 1.2)) -> np.ndarray:
    """Boolean (H, W) grid, row 0 = ymax (north up), True where the mesh blocks a box.

    Rasterises every non-floor triangle whose height range overlaps floor + z_band_m, so
    walls, pillars and table tops all count.
    """
    x_min, y_min, x_max, y_max = extent_m
    width = round((x_max - x_min) / res_m)
    height = round((y_max - y_min) / res_m)
    normal = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    area = 0.5 * np.linalg.norm(normal, axis=1)
    nz = np.abs(normal[:, 2]) / np.maximum(2 * area, 1e-12)
    z_lo, z_hi = tris[:, :, 2].min(1), tris[:, :, 2].max(1)
    is_floor = (nz > FLOOR_NORMAL_Z_MIN) & (z_hi < floor_m + FLOOR_Z_MAX_M)
    is_in_band = (z_hi >= floor_m + z_band_m[0]) & (z_lo <= floor_m + z_band_m[1])
    keep = tris[is_in_band & ~is_floor & (area > 0)]

    u = (keep[:, :, 0] - x_min) / res_m
    v = (y_max - keep[:, :, 1]) / res_m
    polygons = np.stack([u, v], axis=-1)
    image = np.zeros((height, width), np.uint8)
    shift = 4

    for poly in polygons:
        cv2.fillConvexPoly(image, np.rint(poly * (1 << shift)).astype(np.int32), 1, shift=shift)
    return image.astype(bool)


def clearance_m(is_blocked: np.ndarray, res_m: float) -> np.ndarray:
    """Distance from each cell to the nearest blocked cell, in metres."""
    return ndimage.distance_transform_edt(~is_blocked) * res_m
