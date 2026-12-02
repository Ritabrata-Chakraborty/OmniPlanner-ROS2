"""ROS 2 mission node: snapshot -> one stateless LLM call -> validation -> execution -> memory.

Run by scripts/run_demo.py when config.SHOULD_RUN_MISSION is set (the simulator and the
planner are already running). Loop structure follows SPINE's spine_node (receding horizon).
Writes actions.json, memory/step_<k>.json, llm/step_<k>.{json,png}, trajectory.csv,
final_grid.npz and mission_result.json into the run directory.
"""

import argparse
import csv
import json
import os
import sys
import time
from pathlib import Path

ROOT = Path(os.environ.get("OMNIPLANNER_ROOT", Path.cwd()))

# The repository root (config.py) and scripts/ (region.py) are not installed packages.
for _path in (ROOT, ROOT / "scripts"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import Point  # noqa: E402
from nav_msgs.msg import OccupancyGrid  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402
from std_msgs.msg import ColorRGBA, String  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402

from omniplanner_spine import llm_client as Llm  # noqa: E402
from omniplanner_spine.executor import Executor  # noqa: E402
from omniplanner_spine.memory import Memory  # noqa: E402
from omniplanner_spine.validator import GridMap, Validator  # noqa: E402

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
COLOR_RGB = {"red": (1.0, 0.1, 0.1), "gray": (0.6, 0.6, 0.6), "green": (0.1, 0.8, 0.2),
             "blue": (0.2, 0.3, 1.0), "yellow": (1.0, 0.9, 0.1), "orange": (1.0, 0.5, 0.0),
             "purple": (0.6, 0.2, 0.8)}
SETTLE_S = 2.5  # sim seconds after an action for the detector to publish


def load_mission_text(config, root: Path) -> str:
    """MISSION_TEXT if set, else the text of MISSION_ID in the missions file."""
    if config.MISSION_TEXT:
        return config.MISSION_TEXT

    missions = json.loads((root / config.MISSIONS_JSON).read_text())["missions"]

    for mission in missions:
        if mission["id"] == config.MISSION_ID:
            return mission["text"]
    raise SystemExit(f"mission id {config.MISSION_ID} not found in {config.MISSIONS_JSON}")


def history_for_prompt(history: list) -> list:
    """Compact view of the actions history sent to the model (no reasoning text)."""
    rows = []

    for entry in history:
        action = entry["action"] or {}
        args = {k: action[k] for k in ("action", "x", "y", "rect_world_m") if action.get(k)}
        row = {"step": entry["step"], "action": args,
               "validation": entry["validation"]["status"], "attempts": entry["attempts"]}

        if entry["validation"]["errors"]:
            row["validation_errors"] = entry["validation"]["errors"]

        if entry["result"]:
            row["result"] = {k: v for k, v in entry["result"].items()
                             if k in ("status", "duration_s", "distance_m", "error_m",
                                      "final_xy", "new_objects", "volume_gain_m3")}
        rows.append(row)
    return rows


class MissionNode(Node):
    """Owns the sensing callbacks, the memory and the step loop."""

    def __init__(self, config, root: Path, run_dir: Path, launch_log: Path | None) -> None:
        super().__init__("omniplanner_spine_mission",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.config = config
        self.root = root
        self.run_dir = run_dir
        entry = config.MAPS[config.MAP]
        self.extent_m = tuple(entry["bev_extent_m"])
        self.res_m = config.BEV_RESOLUTION_M
        self.grid_msg: OccupancyGrid | None = None
        self.bev: np.ndarray | None = None
        self.detections: list = []
        self.step = 0

        self.create_subscription(OccupancyGrid, "/omniplanner_cmu/occupancy_grid",
                                 self.on_grid, LATCHED)
        self.create_subscription(Image, "/omniplanner_cmu/bev_llm_image", self.on_bev, 1)
        self.create_subscription(String, "/omniplanner_spine/detections", self.on_detections,
                                 LATCHED)
        self.marker_pub = self.create_publisher(MarkerArray, "/omniplanner_spine/memory_markers",
                                                LATCHED)

        self.motion = Executor(self, {
            "step_timeout_s": config.STEP_TIMEOUT_S, "goal_reached_m": config.GOAL_REACHED_M,
            "stall_s": config.EXPLORE_STALL_S,
            "extent_m": self.extent_m, "res_m": self.res_m,
            "margin_m": config.RECT_ROBOT_MARGIN_M}, launch_log)
        self.grid: GridMap | None = None
        self.validator = Validator(config.GOAL_CLEARANCE_M, self.motion.plan_path)
        self.memory = Memory(config.MEMORY_KEYFRAME_M, self.is_line_free)
        self.motion.on_pose = self.on_pose
        self.logger = Llm.StepLogger(run_dir / "llm")
        self.backend = Llm.make_backend(config, self.logger, root, run_dir)

    # ── Callbacks ────────────────────────────────────────────────────────────

    def on_grid(self, msg: OccupancyGrid) -> None:
        """Keep the latest occupancy grid message."""
        self.grid_msg = msg

    def on_bev(self, msg: Image) -> None:
        """Keep the latest annotated BEV as an rgb8 array."""
        self.bev = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3).copy()

    def on_detections(self, msg: String) -> None:
        """Keep the latest detector output."""
        try:
            self.detections = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warning("detector message is not valid JSON")

    def on_pose(self, x: float, y: float, z: float, yaw: float) -> None:
        """Feed the trajectory into memory (keyframes every MEMORY_KEYFRAME_M)."""
        if self.grid is not None:
            self.memory.observe_pose(x, y, z, yaw, self.step)

    def is_line_free(self, a: tuple, b: tuple) -> bool:
        """Line test against the grid of the latest snapshot."""
        return self.grid.is_line_free(a, b) if self.grid else False

    # ── Snapshot ─────────────────────────────────────────────────────────────

    def refresh_grid(self) -> None:
        """Rebuild the grid helper from the latest occupancy message."""
        self.grid = GridMap.from_occupancy_msg(self.grid_msg)
        self.validator.set_grid(self.grid)

    def draw_memory(self, image: np.ndarray) -> np.ndarray:
        """Draw memory regions (small dots, edges) and objects (coloured squares) on the BEV."""
        out = image.copy()
        data = self.memory.to_dict()
        coords = {n["name"]: n["coords"] for n in data["regions"] + data["objects"]}

        def px(xy) -> tuple:
            u, v = self.world_to_px(*xy)
            return int(round(u)), int(round(v))

        for a, b in data["region_connections"]:
            cv2.line(out, px(coords[a]), px(coords[b]), (0, 150, 0), 1, cv2.LINE_AA)

        for region in data["regions"]:
            cv2.circle(out, px(region["coords"]), 4, (0, 150, 0), -1)
            cv2.putText(out, region["name"],
                        (px(region["coords"])[0] + 5, px(region["coords"])[1] - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 110, 0), 1, cv2.LINE_AA)

        for obj in data["objects"]:
            u, v = px(obj["coords"])
            rgb = tuple(int(255 * c) for c in COLOR_RGB.get(obj.get("color"), (1, 1, 1)))
            cv2.rectangle(out, (u - 6, v - 6), (u + 6, v + 6), rgb, -1)
            cv2.rectangle(out, (u - 6, v - 6), (u + 6, v + 6), (0, 0, 0), 1)
            cv2.putText(out, obj["name"], (u + 9, v + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        (0, 0, 0), 1, cv2.LINE_AA)
        return out

    def world_to_px(self, x: float, y: float) -> tuple:
        """World (x, y) to BEV image (u, v)."""
        return ((x - self.extent_m[0]) / self.res_m, (self.extent_m[3] - y) / self.res_m)

    def publish_markers(self) -> None:
        """MarkerArray of regions (green spheres), their edges and objects (coloured cubes)."""
        data = self.memory.to_dict()
        coords = {n["name"]: n["coords"] for n in data["regions"] + data["objects"]}
        z_m = self.motion.pose["z"] if self.motion.pose else 1.0
        stamp = self.get_clock().now().to_msg()
        markers = [Marker(action=Marker.DELETEALL)]

        def base(ns: str, ident: int, kind: int) -> Marker:
            marker = Marker()
            marker.header.frame_id = "world"
            marker.header.stamp = stamp
            marker.ns, marker.id, marker.type, marker.action = ns, ident, kind, Marker.ADD
            marker.pose.orientation.w = 1.0
            return marker

        edges = base("region_edges", 0, Marker.LINE_LIST)
        edges.scale.x = 0.06
        edges.color = ColorRGBA(r=0.0, g=0.7, b=0.0, a=0.9)

        for a, b in data["region_connections"]:
            for name in (a, b):
                edges.points.append(Point(x=coords[name][0], y=coords[name][1], z=z_m))
        markers.append(edges)

        for index, region in enumerate(data["regions"]):
            sphere = base("regions", index, Marker.SPHERE)
            sphere.pose.position = Point(x=region["coords"][0], y=region["coords"][1], z=z_m)
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.35
            sphere.color = ColorRGBA(r=0.0, g=0.8, b=0.0, a=0.9)
            markers.append(sphere)

        for index, obj in enumerate(data["objects"]):
            r, g, b = COLOR_RGB.get(obj.get("color"), (1.0, 1.0, 1.0))
            cube = base("objects", index, Marker.CUBE)
            cube.pose.position = Point(x=obj["coords"][0], y=obj["coords"][1], z=obj.get("z", 0.3))
            cube.scale.x = cube.scale.y = cube.scale.z = obj.get("size_m", 0.6)
            cube.color = ColorRGBA(r=r, g=g, b=b, a=0.9)
            text = base("object_names", index, Marker.TEXT_VIEW_FACING)
            text.pose.position = Point(x=obj["coords"][0], y=obj["coords"][1], z=1.0)
            text.scale.z = 0.5
            text.text = obj["name"]
            text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            markers += [cube, text]
        self.marker_pub.publish(MarkerArray(markers=markers))

    def answer_items(self, action: dict) -> list:
        """The answered nodes with their values from the memory (the model only names them)."""
        rows = []

        for name in action.get("answer_nodes") or []:
            node = self.memory.graph.nodes[name]
            rows.append({"node": name, "class": node.get("class"), "color": node.get("color"),
                         "x": node["coords"][0], "y": node["coords"][1], "z": node.get("z"),
                         "confidence": node.get("confidence")})
        return rows

    def settle(self, seconds_s: float) -> None:
        """Let callbacks (detector, grid) run for some sim seconds."""
        self.motion.spin_until(lambda: False, seconds_s)

    # ── Step loop ────────────────────────────────────────────────────────────

    def wait_for_inputs(self, timeout_s: float = 90.0) -> None:
        """Block until odometry, services, a grid and a BEV image are available."""
        if not self.motion.wait_ready(timeout_s):
            raise SystemExit("planner services or odometry not available")

        if not self.motion.spin_until(
                lambda: self.grid_msg is not None and self.bev is not None, timeout_s):
            raise SystemExit("no occupancy grid / BEV image received")

    def snapshot(self, mission: str) -> Llm.Snapshot:
        """Refresh grid and memory, draw the BEV and save the memory for this step."""
        self.refresh_grid()
        pose = self.motion.pose
        self.memory.observe_pose(pose["x"], pose["y"], pose["z"], pose["yaw"], self.step)
        self.memory.update_objects(self.detections, self.step)
        memory = self.memory.to_prompt()
        self.memory.save(self.run_dir / "memory" / f"step_{self.step}.json")
        self.publish_markers()
        ok, png = cv2.imencode(".png", cv2.cvtColor(self.draw_memory(self.bev),
                                                    cv2.COLOR_RGB2BGR))
        png_bytes = png.tobytes()
        path = self.logger.save_png(self.step, png_bytes)
        return Llm.Snapshot(step=self.step, max_steps=self.config.MAX_STEPS, mission=mission,
                            memory=memory, history=[], pose=dict(memory["robot"], **{
                                k: pose[k] for k in ("x", "y", "z", "yaw")}),
                            last_result=None, bev_png=png_bytes, bev_path=path)

    def choose_action(self, snap: Llm.Snapshot, history: list, last_result) -> tuple:
        """Ask until an action validates (<= MAX_VALIDATION_ATTEMPTS attempts).

        Returns (action, validation_info, attempts, invalid_attempts, validation).
        """
        snap.history = history_for_prompt(history)
        snap.last_result = last_result
        max_attempts = self.config.MAX_VALIDATION_ATTEMPTS
        feedback, errors, invalid_count = None, [], 0
        action, validation = None, None

        for attempt in range(1, max_attempts + 1):
            decision = self.backend.decide(snap, feedback, attempt, max_attempts)
            action = decision.action

            if decision.error:
                feedback = f"Your previous response could not be used: {decision.error}."
                errors = [decision.error]
                invalid_count += 1
                continue

            validation = self.validator.check(
                action, dict(snap.pose, z=self.motion.hold_z_m), self.memory)

            if validation.is_valid:
                return action, {"status": "valid", "errors": [],
                                "warnings": validation.warnings}, attempt, invalid_count, \
                    validation

            feedback, errors = validation.feedback, validation.errors
            invalid_count += 1
            print(f"Step {self.step} attempt {attempt}: rejected: {errors}", flush=True)
        return action, {"status": "invalid", "errors": errors, "warnings": []}, max_attempts, \
            invalid_count, validation

    def execute(self, action: dict, validation) -> dict:
        """Run a validated action; returns the execution result dict."""
        kind = action["action"]

        if kind == "goto_xy":
            result = self.motion.goto(validation.path, (action["x"], action["y"]))

            if result["status"] == "reached":
                self.memory.add_waypoint((action["x"], action["y"]), self.step)

        elif kind == "explore_area":
            result = self.motion.explore(action["rect_world_m"])
            self.memory.mark_area(action["rect_world_m"], result["status"], self.step)

        elif kind == "explore_full":
            result = self.motion.explore(None)
            self.memory.mark_area(list(self.extent_m), result["status"], self.step)

        elif kind == "look_around":
            result = self.motion.look_around()
        else:
            result = {"status": "ended"}
        return result

    def run(self, mission: str) -> dict:
        """The mission loop; returns the mission_result dict."""
        cfg = self.config
        self.wait_for_inputs()
        self.motion.update_hold_height()
        started_wall = time.monotonic()
        started_sim = self.motion.now_s()
        history: list = []
        last_result = None
        invalid_total = 0
        end = {"status": "max_steps", "answer": None, "question": None}
        self.motion.distance_m = 0.0

        for self.step in range(1, cfg.MAX_STEPS + 1):
            if self.motion.now_s() - started_sim >= cfg.SIM_SECONDS:
                end["status"] = "budget"
                break

            snap = self.snapshot(mission)
            t0 = time.monotonic()

            try:
                action, vinfo, attempts, invalid, validation = self.choose_action(
                    snap, history, last_result)
            except Llm.LLMError as error:
                end.update(status="llm_error", error=str(error))
                break

            invalid_total += invalid
            llm_s = time.monotonic() - t0
            entry = {"step": self.step, "action": action, "validation": vinfo,
                     "attempts": attempts, "llm_s": round(llm_s, 2), "result": None,
                     "sim_start_s": round(self.motion.now_s() - started_sim, 1)}

            if vinfo["status"] == "valid":
                before = set(self.memory.nodes_of("object"))
                result = self.execute(action, validation)

                if action["action"] not in ("answer", "clarify"):
                    self.settle(SETTLE_S)

                self.memory.update_objects(self.detections, self.step)
                result["new_objects"] = sorted(set(self.memory.nodes_of("object")) - before)

                for note in action.get("notes", []):
                    self.memory.add_note(note["node"], note["note"])

                entry["result"] = result
                entry["exec_wall_s"] = round(time.monotonic() - t0 - llm_s, 2)
                last_result = {"step": self.step, "action": action["action"], **result}
            else:
                last_result = {"step": self.step, "status": "invalid_action",
                               "errors": vinfo["errors"]}

            history.append(entry)
            (self.run_dir / "actions.json").write_text(json.dumps(history, indent=2) + "\n")

            if vinfo["status"] == "valid" and action["action"] in ("answer", "clarify"):
                end.update(status="answered" if action["action"] == "answer" else "clarified",
                           answer=action.get("answer"), question=action.get("question"),
                           answer_value=action.get("answer_value"),
                           answer_items=self.answer_items(action))
                break

        self.memory.save(self.run_dir / "memory" / "final.json")
        self.publish_markers()
        return self.finish(end, history, invalid_total, started_wall, started_sim, mission)

    def finish(self, end: dict, history: list, invalid_total: int, started_wall: float,
               started_sim: float, mission: str) -> dict:
        """Write trajectory, final grid and mission_result.json."""
        with (self.run_dir / "trajectory.csv").open("w") as handle:
            writer = csv.writer(handle)
            writer.writerow(["sim_s", "x_m", "y_m", "z_m"])
            writer.writerows(self.motion.trace)

        if self.grid is not None:
            np.savez_compressed(self.run_dir / "final_grid.npz", grid=self.grid.grid,
                                x_min_m=self.grid.x_min_m, y_min_m=self.grid.y_min_m,
                                res_m=self.grid.res_m)

        pose = self.motion.pose or {}
        result = dict(end, mission_id=None if self.config.MISSION_TEXT else self.config.MISSION_ID,
                      mission_text=mission, start_sim_s=round(started_sim, 2),
                      steps=len(history), llm_calls=self.backend.call_count,
                      invalid_attempts=invalid_total, llm_backend=self.config.LLM_BACKEND,
                      sim_s=round(self.motion.now_s() - started_sim, 1),
                      wall_s=round(time.monotonic() - started_wall, 1),
                      path_length_m=round(self.motion.distance_m, 2),
                      final_pose=pose)
        (self.run_dir / "mission_result.json").write_text(json.dumps(result, indent=2) + "\n")
        return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", default=os.environ.get("OMNIPLANNER_ROOT", "."))
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--launch-log", default="")
    args = parser.parse_args()
    root = Path(args.root).resolve()
    import config as Config

    rclpy.init()
    try:
        node = MissionNode(Config, root, Path(args.run_dir),
                           Path(args.launch_log) if args.launch_log else None)
    except Llm.AgentUnavailableError as error:
        print(f"ERROR: {error}", file=sys.stderr, flush=True)
        raise SystemExit(2)

    mission = load_mission_text(Config, root)
    print(f"Mission: {mission}", flush=True)

    try:
        result = node.run(mission)
        print(json.dumps(result, indent=2), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        node.backend.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
