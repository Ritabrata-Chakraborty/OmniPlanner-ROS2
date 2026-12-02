"""Scene-graph memory of the mission (SPINE-style regions and objects) and its JSON form.

Storage is spine.mapping.graph_util.GraphHandler (networkx). Region nodes are places the UAV
has been; object nodes come only from the detector. Ground truth never enters this module.
"""

import json
import math
from pathlib import Path

from spine.mapping.graph_util import GraphHandler

FRAME_TEXT = "world: x east, y north, metres. BEV: north is up"
REGION_REUSE_M = 0.75  # a new waypoint closer than this to a region node reuses that node
MAX_EDGES_PER_REGION = 3
MAX_EDGE_RANGE_M = 12.0
OBJECT_NEAR_REGION_M = 8.0
OBJECT_KEYS = ("z", "color", "class", "size_m", "lidar_support_points", "confidence")


def round_xy(xy) -> list:
    """[x, y] rounded to 2 decimals as plain floats."""
    return [round(float(xy[0]), 2), round(float(xy[1]), 2)]


class Memory:
    """Regions, objects, connections, notes and explored areas, serialisable per step."""

    def __init__(self, keyframe_m: float = 3.0, is_line_free=None) -> None:
        self.handler = GraphHandler("")
        self.keyframe_m = keyframe_m
        self.is_line_free = is_line_free  # callable ((x, y), (x, y)) -> bool, or None
        self.robot = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0, "region": None}
        self.explored_areas: list = []
        self.region_count = 0
        self.last_keyframe_xy: tuple | None = None

    @property
    def graph(self):
        """The networkx graph inside the SPINE handler."""
        return self.handler.graph

    def has_node(self, name: str) -> bool:
        """True when a region or object of that name exists."""
        return self.handler.contains_node(name)

    def nodes_of(self, kind: str) -> list:
        """Names of the nodes of type 'region' or 'object', in insertion order."""
        return [n for n, d in self.graph.nodes(data=True) if d["type"] == kind]

    def nearest_region(self, xy, max_dist_m: float = math.inf) -> dict | None:
        """{name, coords, dist_m} of the region closest to xy, or None."""
        best = None

        for name in self.nodes_of("region"):
            coords = self.graph.nodes[name]["coords"]
            dist = math.dist(coords, xy)

            if dist <= max_dist_m and (best is None or dist < best["dist_m"]):
                best = {"name": name, "coords": coords, "dist_m": dist}
        return best

    # ── Regions ──────────────────────────────────────────────────────────────

    def add_region(self, xy, kind: str, step: int) -> str:
        """Add (or reuse, within REGION_REUSE_M) a region node and connect it to free neighbours."""
        near = self.nearest_region(xy, REGION_REUSE_M)

        if near:
            node = self.graph.nodes[near["name"]]

            if kind == "visited":
                node["kind"] = "visited"
            return near["name"]

        self.region_count += 1
        name = f"region_{self.region_count}"
        candidates = sorted(
            ((math.dist(self.graph.nodes[r]["coords"], xy), r) for r in self.nodes_of("region")))
        self.handler.update_with_node(
            name, [], {"type": "region", "coords": round_xy(xy), "kind": kind, "notes": [],
                       "step": step})
        links = 0

        for dist, other in candidates:
            if links >= MAX_EDGES_PER_REGION or dist > MAX_EDGE_RANGE_M:
                break

            other_xy = self.graph.nodes[other]["coords"]

            if self.is_line_free is None or self.is_line_free(xy, other_xy):
                self.handler.update_with_edge((name, other), {"type": "region", "weight": dist})
                links += 1
        return name

    def observe_pose(self, x: float, y: float, z: float, yaw: float, step: int) -> None:
        """Update the robot pose; add a trajectory keyframe region every keyframe_m metres."""
        xy = (x, y)

        if self.last_keyframe_xy is None or math.dist(xy, self.last_keyframe_xy) >= self.keyframe_m:
            self.add_region(xy, "visited", step)
            self.last_keyframe_xy = xy

        near = self.nearest_region(xy)
        self.robot = {"x": round(x, 2), "y": round(y, 2), "z": round(z, 2),
                      "yaw": round(yaw, 3), "region": near["name"] if near else None}

        if near:
            self.handler.update_location(near["name"])

    def add_waypoint(self, xy, step: int) -> str:
        """Record an executed waypoint as a visited region (also resets the keyframe origin)."""
        name = self.add_region(xy, "visited", step)
        self.last_keyframe_xy = tuple(xy)
        return name

    def add_area_centre(self, rect: list, step: int) -> str:
        """Region node at the centre of an explored rectangle (kind explored_area_centre)."""
        centre = ((rect[0] + rect[2]) / 2.0, (rect[1] + rect[3]) / 2.0)
        name = self.add_region(centre, "explored_area_centre", step)
        return name

    # ── Objects, notes, areas ────────────────────────────────────────────────

    def update_objects(self, detections: list, step: int) -> list:
        """Add or refresh object nodes from detector output; return the names new this step."""
        new_names = []

        for det in detections:
            name = det["name"]
            attrs = {key: det[key] for key in OBJECT_KEYS if key in det}
            attrs["class"] = det.get("class", "box")
            coords = round_xy((det["x"], det["y"]))

            if self.has_node(name):
                self.graph.nodes[name].update(attrs)
                self.graph.nodes[name]["coords"] = coords
                continue

            near = self.nearest_region(self.robot_xy(), OBJECT_NEAR_REGION_M)
            attrs.update({"type": "object", "coords": coords, "notes": [],
                          "first_seen_step": step})
            self.handler.update_with_node(name, [], attrs)

            if near:
                self.handler.update_with_edge((name, near["name"]), {
                    "type": "object", "weight": math.dist(coords, near["coords"])})

            new_names.append(name)
        return new_names

    def robot_xy(self) -> tuple:
        """Current robot (x, y)."""
        return self.robot["x"], self.robot["y"]

    def add_note(self, name: str, note: str) -> None:
        """Attach a free-text note to an existing node."""
        self.graph.nodes[name]["notes"].append(note)

    def mark_area(self, rect: list, status: str, step: int) -> None:
        """Record an explored rectangle with its status (complete, partial or timeout)."""
        self.explored_areas.append({"rect_world_m": [round(float(v), 2) for v in rect],
                                    "status": status, "step": step})

    # ── Serialisation ────────────────────────────────────────────────────────

    def to_dict(self) -> dict:
        """The memory in the JSON schema the model receives (docs/SPINE_UAV_PLAN.md 2.4)."""
        regions, objects, region_edges, object_edges = [], [], [], []

        for name, data in self.graph.nodes(data=True):
            if data["type"] == "region":
                regions.append({"name": name, "coords": data["coords"], "kind": data["kind"],
                                "notes": data["notes"]})
            else:
                obj = {"name": name, "coords": data["coords"]}
                obj.update({k: data[k] for k in OBJECT_KEYS if k in data})
                obj.update({"first_seen_step": data["first_seen_step"],
                            "seen_from": [], "notes": data["notes"]})
                objects.append(obj)

        by_name = {o["name"]: o for o in objects}

        for a, b, data in self.graph.edges(data=True):
            if data["type"] == "region":
                region_edges.append(sorted([a, b]))
            else:
                obj, region = (a, b) if a in by_name else (b, a)
                object_edges.append([obj, region])
                by_name[obj]["seen_from"].append(region)

        return {"frame": FRAME_TEXT, "robot": dict(self.robot), "regions": regions,
                "objects": objects, "region_connections": region_edges,
                "object_connections": object_edges,
                "explored_areas": list(self.explored_areas)}

    def save(self, path: Path) -> None:
        """Write the memory JSON."""
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        Path(path).write_text(json.dumps(self.to_dict(), indent=2) + "\n")

    @classmethod
    def from_dict(cls, data: dict, keyframe_m: float = 3.0) -> "Memory":
        """Rebuild a memory from to_dict() output."""
        memory = cls(keyframe_m)
        memory.robot = dict(data["robot"])
        memory.explored_areas = list(data["explored_areas"])

        for region in data["regions"]:
            memory.handler.update_with_node(region["name"], [], {
                "type": "region", "coords": list(region["coords"]), "kind": region["kind"],
                "notes": list(region["notes"]), "step": 0})
            memory.region_count = max(memory.region_count,
                                      int(region["name"].rsplit("_", 1)[1]))

        for obj in data["objects"]:
            attrs = {k: obj[k] for k in OBJECT_KEYS if k in obj}
            attrs.update({"type": "object", "coords": list(obj["coords"]),
                          "notes": list(obj["notes"]),
                          "first_seen_step": obj["first_seen_step"]})
            memory.handler.update_with_node(obj["name"], [], attrs)

        for a, b in data["region_connections"]:
            memory.handler.update_with_edge(
                (a, b), {"type": "region", "weight": math.dist(
                    memory.graph.nodes[a]["coords"], memory.graph.nodes[b]["coords"])})

        for obj, region in data["object_connections"]:
            memory.handler.update_with_edge(
                (obj, region), {"type": "object", "weight": math.dist(
                    memory.graph.nodes[obj]["coords"], memory.graph.nodes[region]["coords"])})
        return memory
