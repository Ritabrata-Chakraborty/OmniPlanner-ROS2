"""Geometric and graph validation of one action against the LiDAR-built occupancy grid.

Check order follows SPINE's plan validation (spine/spine.py extract_plan): arguments, graph
references, geometry, with text feedback naming the problem. The straight-line test reuses
spine.mapping.frontiers.FrontierExtractor (BSD 3-Clause, Kumar Robotics) unmodified.
"""

import math
from dataclasses import dataclass, field

import numpy as np
from scipy import ndimage

from spine.mapping.frontiers import CostMapWithInfo, FrontierExtractor
from spine.mapping.graph_util import GraphHandler

from omniplanner_spine.llm_client import ACTIONS

MIN_RECT_SIDE_M = 2.0
MAX_PATH_END_ERROR_M = 1.0
UNITS_PER_M = 10.0  # line checks run in decimetres: SPINE truncates its points to integers


class GridMap:
    """Occupancy grid (-1 unknown, 0 free, 100 occupied; row 0 = y_min) with clearance."""

    def __init__(self, grid: np.ndarray, x_min_m: float, y_min_m: float, res_m: float) -> None:
        self.grid = grid
        self.x_min_m = x_min_m
        self.y_min_m = y_min_m
        self.res_m = res_m
        self.height, self.width = grid.shape
        self.extent_m = (x_min_m, y_min_m, x_min_m + self.width * res_m,
                         y_min_m + self.height * res_m)
        occupied = grid >= 50

        # Distance [m] of every cell to the nearest occupied cell (large without obstacles).
        if occupied.any():
            self.clearance_m = ndimage.distance_transform_edt(~occupied) * res_m
        else:
            self.clearance_m = np.full(grid.shape, 1e3)

        self.extractor = FrontierExtractor(GraphHandler(""))
        self.edge_clearance_m = 0.0
        self.edge_info = None
        self.set_edge_clearance(0.3)

    def set_edge_clearance(self, clearance_m: float) -> None:
        """Rebuild the blocked map used by line_is_free (cells closer than this to a wall)."""
        self.edge_clearance_m = clearance_m
        blocked = (self.clearance_m < clearance_m).astype(np.uint8)
        origin = np.array([self.x_min_m, self.y_min_m]) * UNITS_PER_M
        self.edge_info = CostMapWithInfo(map=blocked, resolution_m_p_cell=1.0, pos=origin, yaw=0.0)

    def cell_of(self, x_m: float, y_m: float) -> tuple[int, int] | None:
        """(ix, iy) of a world point, or None outside the grid."""
        ix = int(math.floor((x_m - self.x_min_m) / self.res_m))
        iy = int(math.floor((y_m - self.y_min_m) / self.res_m))

        if 0 <= ix < self.width and 0 <= iy < self.height:
            return ix, iy
        return None

    def is_inside(self, x_m: float, y_m: float) -> bool:
        """True when the point lies within the BEV extent."""
        x0, y0, x1, y1 = self.extent_m
        return x0 <= x_m <= x1 and y0 <= y_m <= y1

    def state_at(self, x_m: float, y_m: float) -> str:
        """'unknown', 'occupied' or 'free' for the cell under a point."""
        cell = self.cell_of(x_m, y_m)

        if cell is None:
            return "unknown"

        value = self.grid[cell[1], cell[0]]
        return "unknown" if value < 0 else "occupied" if value >= 50 else "free"

    def is_goal_ok(self, x_m: float, y_m: float, clearance_m: float) -> bool:
        """Free cell with at least clearance_m to the nearest occupied cell."""
        cell = self.cell_of(x_m, y_m)

        if cell is None:
            return False
        return bool(self.grid[cell[1], cell[0]] == 0
                    and self.clearance_m[cell[1], cell[0]] >= clearance_m)

    def is_line_free(self, a_xy: tuple, b_xy: tuple) -> bool:
        """True when the straight line a-b stays clear of walls (SPINE line_is_free)."""
        start = np.array(a_xy, dtype=float) * UNITS_PER_M
        end = np.array(b_xy, dtype=float) * UNITS_PER_M
        return bool(self.extractor.line_is_free(start, end, self.edge_info, 1))

    def nearest_free_reachable(self, target_xy: tuple, robot_xy: tuple,
                               clearance_m: float) -> tuple[float, float] | None:
        """Free cell with clearance, connected to the robot, closest to the target (world m)."""
        valid = (self.grid == 0) & (self.clearance_m >= clearance_m)
        labels, count = ndimage.label(valid, structure=np.ones((3, 3)))

        if count == 0:
            return None

        robot_cell = self.cell_of(*robot_xy)

        if robot_cell is not None and labels[robot_cell[1], robot_cell[0]] > 0:
            mask = labels == labels[robot_cell[1], robot_cell[0]]
        else:
            mask = valid

        rows, cols = np.nonzero(mask)
        x = self.x_min_m + (cols + 0.5) * self.res_m
        y = self.y_min_m + (rows + 0.5) * self.res_m
        best = int(np.argmin((x - target_xy[0]) ** 2 + (y - target_xy[1]) ** 2))
        return round(float(x[best]), 2), round(float(y[best]), 2)

    @classmethod
    def from_occupancy_msg(cls, msg) -> "GridMap":
        """Build from a nav_msgs/OccupancyGrid (row 0 = origin y)."""
        grid = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        return cls(grid, msg.info.origin.position.x, msg.info.origin.position.y,
                   msg.info.resolution)


@dataclass
class Validation:
    """Outcome of validating one action."""

    is_valid: bool
    errors: list = field(default_factory=list)
    warnings: list = field(default_factory=list)
    feedback: str = ""
    suggestion_xy: tuple | None = None
    path: list = field(default_factory=list)  # [(x, y, z), ...] from the planner


def is_number(value) -> bool:
    """True for a finite int/float (not bool)."""
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


def check_schema(action) -> list:
    """Argument checks that the structured-output schema cannot express (ranges, shapes)."""
    if not isinstance(action, dict):
        return ["the action must be a JSON object"]

    errors = []
    kind = action.get("action")

    if kind not in ACTIONS:
        return [f"unknown action {kind!r}; use one of {', '.join(ACTIONS)}"]

    if kind == "goto_xy":
        if not (is_number(action.get("x")) and is_number(action.get("y"))):
            errors.append("goto_xy needs numeric x and y")

    if kind == "explore_area":
        rect = action.get("rect_world_m")

        if not (isinstance(rect, list) and len(rect) == 4 and all(is_number(v) for v in rect)):
            errors.append("explore_area needs rect_world_m = [x_min, y_min, x_max, y_max]")
        elif not (rect[0] < rect[2] and rect[1] < rect[3]):
            errors.append("rect_world_m needs x_min < x_max and y_min < y_max")
        elif min(rect[2] - rect[0], rect[3] - rect[1]) < MIN_RECT_SIDE_M:
            errors.append(f"rect_world_m sides must be at least {MIN_RECT_SIDE_M:.0f} m")

    if kind == "answer" and not (isinstance(action.get("answer"), str) and action["answer"]):
        errors.append("answer needs a non-empty answer text")

    if kind == "clarify" and not (isinstance(action.get("question"), str)
                                  and action["question"]):
        errors.append("clarify needs a non-empty question")

    notes = action.get("notes", [])

    if not isinstance(notes, list) or not all(
            isinstance(n, dict) and isinstance(n.get("node"), str)
            and isinstance(n.get("note"), str) for n in notes):
        errors.append("notes must be a list of {node, note} string pairs")
    return errors


def overlap_fraction(rect: list, other: list) -> float:
    """Fraction of rect's area covered by other (both [x_min, y_min, x_max, y_max])."""
    width = min(rect[2], other[2]) - max(rect[0], other[0])
    height = min(rect[3], other[3]) - max(rect[1], other[1])

    if width <= 0 or height <= 0:
        return 0.0
    return width * height / ((rect[2] - rect[0]) * (rect[3] - rect[1]))


class Validator:
    """Validate actions against the current grid, the planner's path check and the memory."""

    def __init__(self, goal_clearance_m: float, plan_path=None) -> None:
        self.goal_clearance_m = goal_clearance_m
        self.plan_path = plan_path  # callable (x, y, z) -> [(x, y, z), ...] or None
        self.grid: GridMap | None = None

    def set_grid(self, grid: GridMap) -> None:
        """Use a fresh map for the next checks."""
        self.grid = grid

    def check(self, action: dict, pose: dict, memory) -> Validation:
        """Run schema, extent, occupancy, path and memory checks; build feedback on failure."""
        errors = check_schema(action)

        if errors:
            return self.fail(action, errors, pose, memory)

        kind = action["action"]
        result = Validation(True)
        errors += self.check_notes(action, memory)
        errors += self.check_answer(action, memory)

        if kind == "goto_xy":
            errors += self.check_goto(action, pose, result)

        if kind == "explore_area":
            errors += self.check_area(action, memory, result)

        if errors:
            result = self.fail(action, errors, pose, memory, result)
        return result

    def check_notes(self, action: dict, memory) -> list:
        """Every note must refer to an existing memory node."""
        return [f"notes refer to {note['node']!r}, which is not a node in the memory"
                for note in action.get("notes", []) if not memory.has_node(note["node"])]

    @staticmethod
    def check_answer(action: dict, memory) -> list:
        """Every answered node must be an object in the memory."""
        if action.get("action") != "answer":
            return []

        known = memory.nodes_of("object")
        return [f"answer_nodes contains {name!r}, which is not an object in the memory"
                for name in action.get("answer_nodes") or [] if name not in known]

    def check_area(self, action: dict, memory, result: Validation) -> list:
        """explore_area: the rectangle must lie inside the BEV; warn on re-exploring."""
        x0, y0, x1, y1 = self.grid.extent_m
        rect = action["rect_world_m"]

        if rect[0] < x0 or rect[1] < y0 or rect[2] > x1 or rect[3] > y1:
            return [f"rect_world_m {rect} is not inside the map extent "
                    f"[{x0:g}, {y0:g}, {x1:g}, {y1:g}]"]

        for area in memory.explored_areas:
            if area["status"] == "complete" and overlap_fraction(rect, area["rect_world_m"]) > 0.8:
                result.warnings.append(
                    f"more than 80% of this rectangle was already explored (complete): "
                    f"{area['rect_world_m']}")
        return []

    def check_goto(self, action: dict, pose: dict, result: Validation) -> list:
        """goto_xy: inside the BEV, free with clearance, and a collision-checked path exists."""
        x, y = float(action["x"]), float(action["y"])

        if not self.grid.is_inside(x, y):
            return [f"({x:.2f}, {y:.2f}) is outside the map extent {list(self.grid.extent_m)}"]

        state = self.grid.state_at(x, y)

        if state == "unknown":
            return [f"({x:.2f}, {y:.2f}) is in unknown space; use explore_area to map it first"]

        if state == "occupied":
            return [f"({x:.2f}, {y:.2f}) is inside a wall or obstacle"]

        if not self.grid.is_goal_ok(x, y, self.goal_clearance_m):
            clearance = float(self.grid.clearance_m[self.grid.cell_of(x, y)[::-1]])
            return [f"({x:.2f}, {y:.2f}) is only {clearance:.2f} m from a wall or obstacle; "
                    f"at least {self.goal_clearance_m:.2f} m are required"]

        if self.plan_path is None:
            return []

        path = self.plan_path(x, y, pose["z"])

        if not path:
            return [f"the planner found no collision-free path to ({x:.2f}, {y:.2f}); its path "
                    "search only covers space it has already explored, so explore_area towards "
                    "the goal first or choose a goal closer to the known regions"]

        end_error = math.dist(path[-1][:2], (x, y))

        if end_error > MAX_PATH_END_ERROR_M:
            return [f"the collision-free path ends {end_error:.1f} m short of ({x:.2f}, "
                    f"{y:.2f}); the goal is not reachable"]

        result.path = path
        return []

    def fail(self, action, errors: list, pose: dict, memory,
             result: Validation | None = None) -> Validation:
        """Compose SPINE-style feedback: what failed, nearest free reachable point and region."""
        result = result or Validation(False)
        result.is_valid = False
        result.errors = errors
        lines = [f"Your action {self.describe(action)} was rejected:"]
        lines += [f"- {error}" for error in errors]

        if isinstance(action, dict) and action.get("action") == "goto_xy" \
                and is_number(action.get("x")) and is_number(action.get("y")) and self.grid:
            target = (float(action["x"]), float(action["y"]))
            near = self.grid.nearest_free_reachable(target, (pose["x"], pose["y"]),
                                                    self.goal_clearance_m)
            result.suggestion_xy = near

            if near:
                lines.append(f"The nearest free reachable point to your goal is "
                             f"({near[0]:.2f}, {near[1]:.2f}).")

            region = memory.nearest_region(target)

            if region:
                lines.append(f"The nearest known region is {region['name']} at "
                             f"({region['coords'][0]:.1f}, {region['coords'][1]:.1f}).")

        result.feedback = "\n".join(lines + [f"Warning: {w}" for w in result.warnings])
        return result

    @staticmethod
    def describe(action) -> str:
        """Short text of an action for feedback."""
        if not isinstance(action, dict):
            return "(not an object)"

        kind = action.get("action")

        if kind == "goto_xy":
            return f"goto_xy(x={action.get('x')}, y={action.get('y')})"

        if kind == "explore_area":
            return f"explore_area(rect_world_m={action.get('rect_world_m')})"
        return f"{kind}()"
