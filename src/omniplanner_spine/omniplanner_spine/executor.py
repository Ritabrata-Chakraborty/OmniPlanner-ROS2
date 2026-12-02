"""Execute validated actions through the planner and PCI services.

Only frontier exploration may change the height; goto and look_around hold the height at which
the last exploration ended (hold_z_m).

Goto: the planner's collision-checked path is flown waypoint by waypoint with PCI
pci_to_waypoint (PCI itself flies a straight line and does no collision check). Exploration:
/gbplanner/set_global_bound (scripts/region.py) plus the automatic planning trigger. Between
steps the drone hovers.
"""

import math
from pathlib import Path

import rclpy
import region as Region
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from planner_msgs.srv import PciToWaypoint, PlannerGoToWaypoint, PlannerSetGlobalBound
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Float64, Float64MultiArray
from std_srvs.srv import Trigger

ROBOT = "rmf_owl"
NO_FRONTIER_TEXT = "No frontier exists"
SETTLE_SPEED_MPS = 0.2
WAYPOINT_SPACING_M = 2.0
INTERMEDIATE_REACHED_M = 0.8
SERVICE_TIMEOUT_S = 15.0
YAW_TOLERANCE_RAD = 0.25
TURN_TIMEOUT_S = 20.0
STALL_GAIN = 1.01
STOP_SETTLE_S = 1.5
HOVER_TIMEOUT_S = 8.0
CHECK_PERIOD_S = 1.0


def quaternion_of_yaw(yaw: float) -> tuple:
    """(x, y, z, w) of a rotation about +z."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def yaw_of_quaternion(q) -> float:
    """Yaw [rad] of a geometry_msgs quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_angle(angle: float) -> float:
    """Wrap to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def thin_path(path: list, spacing_m: float = WAYPOINT_SPACING_M) -> list:
    """Keep path points at least spacing_m apart (horizontal), always the last one."""
    if not path:
        return []

    kept = []
    for point in path[:-1]:
        if not kept or math.dist(point[:2], kept[-1][:2]) >= spacing_m:
            kept.append(point)

    if kept and math.dist(kept[-1][:2], path[-1][:2]) < 0.5 * spacing_m:
        kept.pop()

    kept.append(path[-1])
    return kept


class Executor:
    """Owns odometry, the planner service clients and the blocking wait loops of one node."""

    def __init__(self, node, cfg: dict, launch_log: Path | None = None) -> None:
        self.node = node
        self.cfg = cfg  # step_timeout_s, goal_reached_m, stall_s, extent_m, ...
        self.launch_log = Path(launch_log) if launch_log else None
        self.pose: dict | None = None
        self.hold_z_m: float | None = None  # height of goto/look_around; set by exploration
        self.speed_mps = 0.0
        self.distance_m = 0.0
        self.volume_m3: float | None = None
        self.trace: list = []  # (sim_s, x, y, z)
        self.on_pose = None  # callback(x, y, z, yaw)
        self.is_bound_restricted = False

        node.create_subscription(Odometry, f"/{ROBOT}/odometry", self.on_odometry,
                                 qos_profile_sensor_data)
        node.create_subscription(Float64, "/omniplanner_cmu/explored_volume_m3",
                                 self.on_volume, 10)
        self.goto_client = node.create_client(PciToWaypoint, "/pci_to_waypoint")
        self.plan_client = node.create_client(PlannerGoToWaypoint, "/gbplanner/go_to_waypoint")
        self.bound_client = node.create_client(PlannerSetGlobalBound,
                                               "/gbplanner/set_global_bound")
        self.auto_client = node.create_client(
            Trigger, "/planner_control_interface/std_srvs/automatic_planning")
        self.stop_client = node.create_client(Trigger, "/planner_control_interface/std_srvs/stop")
        self.rect_pub = node.create_publisher(
            Float64MultiArray, "/omniplanner_cmu/explore_rect",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    # ── Sensing and waiting ──────────────────────────────────────────────────

    def on_odometry(self, msg: Odometry) -> None:
        """Track pose, speed, path length and the trace."""
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        new = {"x": p.x, "y": p.y, "z": p.z, "yaw": yaw_of_quaternion(msg.pose.pose.orientation)}

        if self.pose is not None:
            self.distance_m += math.dist((new["x"], new["y"], new["z"]),
                                         (self.pose["x"], self.pose["y"], self.pose["z"]))

        self.pose = new
        self.speed_mps = math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2)
        self.trace.append((self.now_s(), p.x, p.y, p.z))

        if self.on_pose:
            self.on_pose(new["x"], new["y"], new["z"], new["yaw"])

    def on_volume(self, msg: Float64) -> None:
        """Latest explored free volume [m^3]."""
        self.volume_m3 = msg.data

    def now_s(self) -> float:
        """Node (sim) time [s]."""
        return self.node.get_clock().now().nanoseconds * 1e-9

    def spin_until(self, is_done, timeout_s: float) -> bool:
        """Spin the node until is_done() or timeout_s of sim time (wall cap 4x + 30 s)."""
        import time

        end_sim = self.now_s() + timeout_s
        end_wall = time.monotonic() + 4.0 * timeout_s + 30.0

        while not is_done():
            if self.now_s() >= end_sim or time.monotonic() >= end_wall:
                return False
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return True

    def wait_ready(self, timeout_s: float = 60.0) -> bool:
        """Wait for odometry and the services the actions use."""
        clients = (self.goto_client, self.plan_client, self.bound_client, self.auto_client,
                   self.stop_client)
        return self.spin_until(
            lambda: self.pose is not None and all(c.service_is_ready() for c in clients),
            timeout_s)

    def call(self, client, request, timeout_s: float = SERVICE_TIMEOUT_S):
        """Blocking service call; the response or None on timeout."""
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout_s)
        return future.result()

    # ── Planner interface ────────────────────────────────────────────────────

    def stop(self) -> bool:
        """Stop the planner and hover; wait for PCI to process the stop.

        A waypoint sent right after the stop is lost (PCI stays busy with its hover path), so
        the next command waits STOP_SETTLE_S of sim time.
        """
        response = self.call(self.stop_client, Trigger.Request())
        self.spin_until(lambda: False, STOP_SETTLE_S)
        return bool(response and response.success)

    def reset_bound(self) -> dict:
        """Return the planner to its default global bound."""
        record = Region.set_planner_bound(self.node, self.bound_client, None)

        if record["service_success"]:
            self.is_bound_restricted = False
            self.publish_rect(None)
        return record

    def update_hold_height(self) -> None:
        """Hold the present height from now on: at mission start and after exploration only."""
        self.spin_until(lambda: self.speed_mps < SETTLE_SPEED_MPS, HOVER_TIMEOUT_S)
        self.hold_z_m = self.pose["z"]

    def publish_rect(self, region: dict | None) -> None:
        """Publish [requested px, applied px] for the BEV rectangle overlay (empty clears)."""
        msg = Float64MultiArray()
        msg.data = ([float(v) for v in region["requested_px"] + region["applied_px"]]
                    if region else [])
        self.rect_pub.publish(msg)

    def plan_path(self, x: float, y: float, z: float) -> list:
        """Collision-checked path (x, y, z) list from /gbplanner/go_to_waypoint, [] if none."""
        if self.is_bound_restricted:
            self.reset_bound()

        request = PlannerGoToWaypoint.Request()
        request.check_collision = True
        request.waypoint.header.frame_id = "world"
        request.waypoint.pose.position.x = float(x)
        request.waypoint.pose.position.y = float(y)
        request.waypoint.pose.position.z = float(z)
        request.waypoint.pose.orientation.w = 1.0
        response = self.call(self.plan_client, request, 45.0)

        if response is None:
            return []
        return [(p.position.x, p.position.y, p.position.z) for p in response.path]

    def send_waypoint(self, x: float, y: float, z: float, yaw: float) -> bool:
        """pci_to_waypoint at (x, y, z) with the given yaw."""
        request = PciToWaypoint.Request()
        request.header.frame_id = "world"
        request.waypoint = Pose()
        request.waypoint.position.x = float(x)
        request.waypoint.position.y = float(y)
        request.waypoint.position.z = float(z)
        qx, qy, qz, qw = quaternion_of_yaw(yaw)
        request.waypoint.orientation.x, request.waypoint.orientation.y = qx, qy
        request.waypoint.orientation.z, request.waypoint.orientation.w = qz, qw
        return self.call(self.goto_client, request) is not None

    # ── Actions ──────────────────────────────────────────────────────────────

    def goto(self, path: list, goal_xy: tuple) -> dict:
        """Fly the planned path at the held height; done within goal_reached_m and settled."""
        started = self.now_s()
        start_distance = self.distance_m
        self.stop()
        waypoints = thin_path(path)
        reached = False

        for index, point in enumerate(waypoints):
            is_last = index == len(waypoints) - 1
            target = goal_xy if is_last else point[:2]
            origin = (self.pose["x"], self.pose["y"])
            yaw = (math.atan2(target[1] - origin[1], target[0] - origin[0])
                   if math.dist(origin, target) > 0.3 else self.pose["yaw"])
            remaining = self.cfg["step_timeout_s"] - (self.now_s() - started)

            if remaining <= 0 or not self.send_waypoint(
                    target[0], target[1], self.hold_z_m, yaw):
                break

            tolerance = self.cfg["goal_reached_m"] if is_last else INTERMEDIATE_REACHED_M

            def is_there() -> bool:
                near = math.dist((self.pose["x"], self.pose["y"]), target) <= tolerance
                return near and (not is_last or self.speed_mps < SETTLE_SPEED_MPS)

            reached = self.spin_until(is_there, remaining)

            if not reached:
                break

        if not reached:
            self.stop()

        return {"status": "reached" if reached else "timeout",
                "duration_s": round(self.now_s() - started, 1),
                "distance_m": round(self.distance_m - start_distance, 2),
                "error_m": round(math.dist((self.pose["x"], self.pose["y"]), goal_xy), 2),
                "final_xy": [round(self.pose["x"], 2), round(self.pose["y"], 2)]}

    def look_around(self) -> dict:
        """Yaw sweep in place: four quarter turns back to the initial heading."""
        started = self.now_s()
        self.stop()
        x, y, yaw0 = (self.pose[k] for k in ("x", "y", "yaw"))
        turned = 0

        for index in range(1, 5):
            target = wrap_angle(yaw0 + index * math.pi / 2.0)

            if not self.send_waypoint(x, y, self.hold_z_m, target):
                break

            is_turned = self.spin_until(
                lambda: abs(wrap_angle(self.pose["yaw"] - target)) < YAW_TOLERANCE_RAD,
                TURN_TIMEOUT_S)

            if not is_turned:
                break
            turned += 1

        if turned != 4:
            self.stop()

        return {"status": "complete" if turned == 4 else "partial", "quarter_turns": turned,
                "duration_s": round(self.now_s() - started, 1)}

    def explore(self, rect_world_m: list | None) -> dict:
        """Explore inside rect_world_m (None = whole map) until no frontier, a stall or timeout."""
        started = self.now_s()
        start_distance = self.distance_m
        start_volume = self.volume_m3
        record = {}

        # Frontier exploration plans in 3D and is the only action that may change the height.
        if rect_world_m is None:
            bound = Region.set_planner_bound(self.node, self.bound_client, None)
        else:
            x1, y1, x2, y2 = rect_world_m
            res, extent = self.cfg["res_m"], self.cfg["extent_m"]
            u1, v1 = Region.world_to_px(x1, y2, extent, res)
            u2, v2 = Region.world_to_px(x2, y1, extent, res)
            region = Region.plan_region((u1, v1, u2, v2), (self.pose["x"], self.pose["y"]),
                                        extent, res, self.cfg["margin_m"])
            bound = Region.set_planner_bound(self.node, self.bound_client,
                                             tuple(region["bound_xyxy_m"]))
            record["region"] = region

            if bound["service_success"]:
                self.is_bound_restricted = True
                self.publish_rect(region)

        record["bound"] = bound

        if not bound["service_success"]:
            return dict(record, status="failed", error="set_global_bound failed",
                        duration_s=0.0)

        offset = self.log_size()
        response = self.call(self.auto_client, Trigger.Request())

        if not (response and response.success):
            return dict(record, status="failed", error="automatic_planning trigger failed",
                        duration_s=0.0)

        history = [(self.now_s(), self.volume_m3 or 0.0)]
        state = {"status": "timeout"}

        def is_finished() -> bool:
            now = self.now_s()

            if now - history[-1][0] < CHECK_PERIOD_S:
                return False

            history.append((now, self.volume_m3 or 0.0))

            if NO_FRONTIER_TEXT in self.log_since(offset):
                state["status"] = "complete"
                return True

            old = [v for t, v in history if t <= now - self.cfg["stall_s"]]

            if old and (self.volume_m3 or 0.0) < STALL_GAIN * old[-1]:
                state["status"] = "partial"  # no progress for stall_s
                return True
            return False

        self.spin_until(is_finished, self.cfg["step_timeout_s"])
        self.stop()
        self.update_hold_height()

        if rect_world_m is not None:
            self.reset_bound()

        gain = (self.volume_m3 or 0.0) - (start_volume or 0.0)
        return dict(record, status=state["status"], duration_s=round(self.now_s() - started, 1),
                    distance_m=round(self.distance_m - start_distance, 2),
                    volume_gain_m3=round(gain, 1),
                    height_m=round(self.hold_z_m, 2))

    # ── Launch log ───────────────────────────────────────────────────────────

    def log_size(self) -> int:
        """Current size of the launch log (0 without one)."""
        return self.launch_log.stat().st_size if self.launch_log and self.launch_log.exists() else 0

    def log_since(self, offset: int) -> str:
        """Launch-log text written after offset."""
        if not self.launch_log or not self.launch_log.exists():
            return ""

        with self.launch_log.open(errors="replace") as handle:
            handle.seek(offset)
            return handle.read()
