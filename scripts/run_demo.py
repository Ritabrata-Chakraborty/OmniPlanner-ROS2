#!/usr/bin/env python3
"""Run one UAV exploration experiment as configured in config.py and record its measurements."""

import csv
import ctypes
import hashlib
import importlib.util
import json
import math
import os
import platform
import re
import shutil
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
from zoneinfo import ZoneInfo

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import config as Config  # noqa: E402
import region as Region  # noqa: E402

INSTALL = ROOT / ".runtime/ws_ros2/install"
PORT = ROOT / "external/omniplanner"
FOLLOWER_YAML = "uav_path_follower.yaml"
ROBOT = "rmf_owl"

# Config.UAV_* setting -> every upstream (yaml file, dotted key) it overrides. The follower
# caps the commanded velocity; the planner and the control interface plan and time the path
# with their own copies, which must agree with it. Keys deliberately NOT mapped:
# PlanningParams.v_homing_max, RobotDynamics.v_init_max and RobotDynamics.v_homing_max
# (separate homing/start limits), and the follower's kp_* gains (tracking, not speed limits).
UAV_KEY_MAP = {
    "UAV_V_MAX_XY_MPS": [
        (FOLLOWER_YAML, "v_max_xy"),
        ("gbplanner_config.yaml", "PlanningParams.v_max"),
        # PCI's RobotDynamics.v_max (upstream 2.0) only times the trajectory PCI emits; the
        # path follower tracks poses, so it is left at upstream.
    ],
    "UAV_V_MAX_Z_MPS": [
        (FOLLOWER_YAML, "v_max_z"),
    ],
    "UAV_YAW_RATE_MAX_RADPS": [
        (FOLLOWER_YAML, "yaw_rate_max"),
        ("gbplanner_config.yaml", "PlanningParams.yaw_rate_max"),
        ("planner_control_interface_sim_config.yaml", "RobotDynamics.yaw_rate_max"),
    ],
}

# ── Configuration and overrides ────────────────────────────────────────────


def load_yaml_tools():
    """Import the port's YAML loader (typed like rcl, used by its config parity check)."""
    path = PORT / "test/parity/check_config_vs_git.py"
    spec = importlib.util.spec_from_file_location("check_config_vs_git", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def upstream_files(config_dir: Path, follower: Path) -> dict[str, Path]:
    """Map yaml file name -> path for the files an override may target."""
    files = {path.name: path for path in config_dir.glob("*.yaml")}
    files[follower.name] = follower
    return files


def flat_params(path: Path) -> dict:
    """Flatten a ROS 2 parameter YAML to {dotted.key: typed value}."""
    tools = load_yaml_tools()
    issues: list = []
    tree = tools.load_ros2(path.read_text(), issues)
    return tools.flatten(tree)


def validate_config() -> None:
    """Fail early on an unknown map or an impossible run setting."""
    if Config.MAP not in Config.MAPS:
        raise SystemExit(f"config.MAP={Config.MAP!r} is not one of {sorted(Config.MAPS)}")

    for name in UAV_KEY_MAP:
        value = getattr(Config, name)
        if value is not None and not value > 0:
            raise SystemExit(f"config.{name} must be None or positive, got {value!r}")

    if Config.SIM_SECONDS <= 0 or Config.WALL_TIMEOUT_S <= 0 or Config.STALL_SECONDS <= 0:
        raise SystemExit("config.SIM_SECONDS, WALL_TIMEOUT_S and STALL_SECONDS must be positive")

    if Config.SEED is not None and not 0 <= Config.SEED <= 2**32 - 1:
        raise SystemExit("config.SEED must be None or an unsigned 32-bit integer")

    if Config.LIDAR_MAP_RANGE_M is not None and not Config.LIDAR_MAP_RANGE_M > 0:
        raise SystemExit("config.LIDAR_MAP_RANGE_M must be None or positive")

    fov = Config.LIDAR_FOV_DEG
    if fov is not None and not (0 < fov[0] <= 360 and 0 < fov[1] <= 90):
        raise SystemExit("config.LIDAR_FOV_DEG must be None or (0..360, 0..90) degrees")

    world = ROOT / Config.MAPS[Config.MAP]["world"]
    if not world.is_file():
        raise SystemExit(f"world file missing: {world}")

    if not isinstance(Config.PARAM_OVERRIDES, dict):
        raise SystemExit("config.PARAM_OVERRIDES must be a dict")

    if not Config.BEV_RESOLUTION_M > 0 or not Config.BEV_Z_BAND_M[0] < Config.BEV_Z_BAND_M[1]:
        raise SystemExit("config.BEV_RESOLUTION_M must be positive and BEV_Z_BAND_M ascending")

    if Config.SHOULD_RUN_MISSION:
        validate_mission_config()

    if Config.EXPLORE_RECT_XYXY_PX is not None and not Config.SHOULD_RUN_MISSION:
        extent = Config.MAPS[Config.MAP].get("bev_extent_m")

        if extent is None:
            raise SystemExit(f"config.EXPLORE_RECT_XYXY_PX needs MAPS[{Config.MAP!r}]"
                             "['bev_extent_m']")

        if Config.RECT_ROBOT_MARGIN_M < 0:
            raise SystemExit("config.RECT_ROBOT_MARGIN_M must be non-negative")

        try:
            Region.check_rect(tuple(Config.EXPLORE_RECT_XYXY_PX),
                              Region.image_size_px(extent, Config.BEV_RESOLUTION_M))
        except ValueError as error:
            raise SystemExit(f"config.EXPLORE_RECT_XYXY_PX: {error}")


def validate_mission_config() -> None:
    """Fail before the simulator starts when the mission cannot run."""
    if "bev_extent_m" not in Config.MAPS[Config.MAP]:
        raise SystemExit(f"config.SHOULD_RUN_MISSION needs MAPS[{Config.MAP!r}]['bev_extent_m']")

    if not (ROOT / Config.MISSIONS_JSON).is_file():
        raise SystemExit(f"missions file missing: {Config.MISSIONS_JSON}")

    if Config.LLM_BACKEND == "scripted":
        if not (ROOT / Config.LLM_SCRIPT_PATH).is_file():
            raise SystemExit(f"config.LLM_SCRIPT_PATH missing: {Config.LLM_SCRIPT_PATH}")
    elif Config.LLM_BACKEND == "claude_code":
        from omniplanner_spine.llm_client import AgentUnavailableError, check_agent_cli

        try:
            check_agent_cli()
        except AgentUnavailableError as error:
            raise SystemExit(f"config.LLM_BACKEND='claude_code': {error}")
    else:
        raise SystemExit(f"config.LLM_BACKEND={Config.LLM_BACKEND!r} must be 'claude_code' or "
                         "'scripted'")


def collect_overrides() -> dict[str, dict[str, object]]:
    """Merge UAV_* settings and PARAM_OVERRIDES into {file: {key: value}}."""
    merged: dict[str, dict[str, object]] = {}

    for name, targets in UAV_KEY_MAP.items():
        value = getattr(Config, name)
        if value is None:
            continue
        for file_name, key in targets:
            merged.setdefault(file_name, {})[key] = value

    if Config.LIDAR_FOV_DEG is not None:
        merged.setdefault("gbplanner_config.yaml", {})["SensorParams.OS064.fov"] = [
            round(math.radians(v), 6) for v in Config.LIDAR_FOV_DEG]

    if Config.LIDAR_MAP_RANGE_M is not None:
        merged.setdefault("voxblox_sim_config.yaml", {})["max_ray_length_m"] = float(
            Config.LIDAR_MAP_RANGE_M)

    for file_name, entries in Config.PARAM_OVERRIDES.items():
        for key, value in entries.items():
            if key in merged.get(file_name, {}):
                raise SystemExit(f"{file_name}:{key} is set by both a UAV_* setting and "
                                 "PARAM_OVERRIDES")
            merged.setdefault(file_name, {})[key] = value
    return merged


def compute_deltas(files: dict[str, Path], overrides: dict) -> list[dict]:
    """Return [{file, key, upstream, new}] for overrides that differ from upstream.

    Raises SystemExit when a file or key does not exist upstream or the value type differs.
    """
    tools = load_yaml_tools()
    deltas = []

    for file_name, entries in overrides.items():
        if file_name not in files:
            raise SystemExit(f"override file {file_name!r} is not an upstream file of this map "
                             f"({sorted(files)})")
        upstream = flat_params(files[file_name])

        for key, new in entries.items():
            if key not in upstream:
                raise SystemExit(f"{file_name}: key {key!r} does not exist upstream")
            old = upstream[key]
            is_bool_mismatch = isinstance(old, bool) != isinstance(new, bool)
            if is_bool_mismatch or type(old) is not type(new):
                raise SystemExit(f"{file_name}:{key}: type {type(new).__name__} differs from "
                                 f"upstream {type(old).__name__}")
            if not tools.same(old, new):
                deltas.append({"file": file_name, "key": key, "upstream": old, "new": new})
    return deltas


def format_yaml_value(value: object) -> str:
    """Render a Python scalar or list as a one-line YAML value."""
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, float):
        return repr(value)
    if isinstance(value, str):
        return json.dumps(value)
    if isinstance(value, list):
        return "[" + ", ".join(format_yaml_value(item) for item in value) + "]"
    return str(value)


def set_yaml_value(text: str, dotted_key: str, value: object) -> str:
    """Replace one leaf value in parameter-YAML text, keeping all other text and comments."""
    target = ["/**", "ros__parameters", *dotted_key.split(".")]
    line_re = re.compile(r"^(\s*)([^\s#:][^:]*?):(\s+(.*?))?(\s+#.*)?$")
    stack: list[tuple[int, str]] = []
    out, count = [], 0

    for line in text.splitlines():
        match = line_re.match(line) if not line.lstrip().startswith("#") else None
        if match:
            indent = len(match.group(1))
            while stack and stack[-1][0] >= indent:
                stack.pop()
            stack.append((indent, match.group(2).strip()))

            if [key for _, key in stack] == target and match.group(4):
                comment = match.group(5) or ""
                line = f"{match.group(1)}{match.group(2)}: {format_yaml_value(value)}{comment}"
                count += 1
        out.append(line)

    if count == 0:
        raise SystemExit(f"could not locate {dotted_key} in the YAML text")
    return "\n".join(out) + "\n"


def apply_overrides(run_files: dict[str, Path], overrides: dict) -> None:
    """Edit the per-run copies of the YAML files in place."""
    for file_name, entries in overrides.items():
        path = run_files[file_name]
        text = path.read_text()
        for key, value in entries.items():
            text = set_yaml_value(text, key, value)
        path.write_text(text)


# ── Process management ─────────────────────────────────────────────────────


def foreign_ros_nodes(wait_s: float = 3.0) -> list[str]:
    """Return nodes already alive on this ROS domain (stale runs corrupt a new one)."""
    import rclpy
    import rclpy.executors

    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node("omniplanner_preflight", context=context)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)

    end = time.monotonic() + wait_s
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.1)

    names = sorted(f"{ns.rstrip('/')}/{name}" for name, ns in node.get_node_names_and_namespaces()
                   if name != "omniplanner_preflight")
    node.destroy_node()
    rclpy.shutdown(context=context)
    return names


def die_with_parent() -> None:
    """In the launch child: get SIGINT if the runner dies, so no nodes are orphaned."""
    libc = ctypes.CDLL("libc.so.6", use_errno=True)
    libc.prctl(1, signal.SIGINT)  # PR_SET_PDEATHSIG


def terminate_gracefully(signum: int, frame) -> None:
    """Turn SIGTERM into the normal shutdown path so the launched stack is stopped."""
    raise KeyboardInterrupt


# ── Run directory ──────────────────────────────────────────────────────────


def git_output(*args: str, cwd: Path = ROOT) -> str:
    """Return git output, or an empty string when git or the repository is unavailable."""
    result = subprocess.run(["git", *args], cwd=cwd, capture_output=True, text=True)
    return result.stdout.strip() if result.returncode == 0 else ""


def sha256_of(path: Path) -> str:
    """Return the hex sha256 of a file."""
    return hashlib.sha256(path.read_bytes()).hexdigest()


def collect_versions() -> dict:
    """Record the software state the run used."""
    external = {}
    for clone in sorted((ROOT / "external").iterdir()):
        if (clone / ".git").exists():
            external[clone.name] = {
                "commit": git_output("rev-parse", "HEAD", cwd=clone),
                "branch": git_output("rev-parse", "--abbrev-ref", "HEAD", cwd=clone),
                "is_dirty": bool(git_output("status", "--porcelain", cwd=clone)),
            }
    binaries = [INSTALL / "lib/gbplanner/gbplanner_node",
                INSTALL / "lib/gbplanner_gz_control/uav_path_follower_node",
                INSTALL / "lib/pci_general/pci_general_ros_node"]
    return {
        "ros_distro": os.environ.get("ROS_DISTRO"),
        "ros_domain_id": os.environ.get("ROS_DOMAIN_ID"),
        "python": platform.python_version(),
        "platform": platform.platform(),
        "root_commit": git_output("rev-parse", "HEAD"),
        "root_is_dirty": bool(git_output("status", "--porcelain", "--untracked-files=no")),
        "external": external,
        "binary_sha256": {str(path.relative_to(INSTALL)): sha256_of(path)
                          for path in binaries if path.is_file()},
    }


def prepare_run(out: Path) -> tuple[Path, Path, list[dict], dict]:
    """Copy the upstream config set into out/config, apply overrides, return launch inputs."""
    entry = Config.MAPS[Config.MAP]
    base = entry["base_config"]
    share = INSTALL / "share/gbplanner/config"
    follower_src = INSTALL / "share/gbplanner_gz_control/config" / FOLLOWER_YAML

    for needed in (share / "uav/gz" / base, share / "bt_xml", follower_src):
        if not needed.exists():
            raise SystemExit(f"missing build output: {needed} (run scripts/build_jazzy.sh)")

    # The behaviour-tree XML includes ../../../bt_xml, so keep upstream's relative layout.
    config_dir = out / "config/uav/gz" / base
    shutil.copytree(share / "uav/gz" / base, config_dir)
    shutil.copytree(share / "bt_xml", out / "config/bt_xml")
    shutil.copy2(follower_src, out / "config" / FOLLOWER_YAML)

    # Deltas are measured against the untouched upstream copies, before editing.
    originals = upstream_files(share / "uav/gz" / base, follower_src)
    overrides = collect_overrides()
    deltas = compute_deltas(originals, overrides)

    run_files = upstream_files(config_dir, out / "config" / FOLLOWER_YAML)
    apply_overrides(run_files, overrides)

    shutil.copy2(ROOT / "config.py", out / "config_snapshot.py")
    (out / "deltas.json").write_text(json.dumps(deltas, indent=2) + "\n")
    return config_dir, out / "config" / FOLLOWER_YAML, deltas, overrides


def launch_command(config_dir: Path, follower: Path, out: Path) -> list[str]:
    """Build the ros2 launch command for omniplanner_cmu/uav.launch.py."""
    entry = Config.MAPS[Config.MAP]
    x, y, z = entry["spawn_xyz_m"]
    debug_dir = str(out / "detector_debug") if Config.SHOULD_SAVE_DETECTOR_DEBUG else ""
    resources = os.pathsep.join(str(ROOT / path) for path in Config.RESOURCE_DIRS)
    values = {
        "config_folder": config_dir,
        "world": ROOT / entry["world"],
        "resource_path": resources,
        "x": x, "y": y, "z": z,
        "yaw": entry["spawn_yaw_rad"],
        "controller_config": follower,
        "cam_pitch": str(entry["has_cam_pitch"]).lower(),
        "camera": str(Config.SHOULD_ENABLE_FRONT_CAMERA).lower(),
        "rviz": str(Config.SHOULD_OPEN_RVIZ).lower(),
        "follower": "" if Config.FOLLOWER is None else ",".join(
            f"{k}={float(v)}" for k, v in
            {"v_max": Config.UAV_V_MAX_XY_MPS or 1.0, **Config.FOLLOWER}.items()),
        "lidar_fov": ",".join(str(round(math.radians(v), 6))
                              for v in Config.LIDAR_FOV_DEG or ()),
        "bev_extent": ",".join(str(v) for v in entry.get("bev_extent_m", ())),
        "bev_resolution": Config.BEV_RESOLUTION_M,
        "bev_z_band": ",".join(str(v) for v in Config.BEV_Z_BAND_M),
        "color_z_max": Config.COLOR_BEV_Z_MAX_M,
        "color_sync": Config.COLOR_SYNC_S,
        "floor_z": Config.WORLD_FLOOR_Z_M,
        "box_min_support": Config.BOX_MIN_SUPPORT_POINTS,
        "box_match_dist": Config.BOX_MATCH_DIST_M,
        "box_size": Config.BOX_SIZE_M,
        "detector_debug_dir": debug_dir,
    }
    return ["ros2", "launch", "omniplanner_cmu", "uav.launch.py",
            *(f"{key}:={value}" for key, value in values.items())]


def apply_region(node, client, position: tuple, out: Path, publisher) -> bool:
    """Restrict the planner to Config.EXPLORE_RECT_XYXY_PX (grown to hold the robot).

    Uses region.set_planner_bound (z left unchanged). Records out/region.json.
    """
    from std_msgs.msg import Float64MultiArray

    entry = Config.MAPS[Config.MAP]
    region = Region.plan_region(tuple(Config.EXPLORE_RECT_XYXY_PX), position[:2],
                                entry["bev_extent_m"], Config.BEV_RESOLUTION_M,
                                Config.RECT_ROBOT_MARGIN_M)
    record = dict(region, robot_xyz_m=list(position))
    record.update(Region.set_planner_bound(node, client, tuple(region["bound_xyxy_m"])))

    (out / "region.json").write_text(json.dumps(record, indent=2) + "\n")
    print(f"Exploration region: {json.dumps(record)}", flush=True)

    if record["service_success"]:
        msg = Float64MultiArray()
        msg.data = [float(v) for v in region["requested_px"] + region["applied_px"]]
        publisher.publish(msg)
    return record["service_success"]


def tracking_stats(rows: list) -> dict:
    """Path error, guard activity and nearest obstacle of the path tracker's messages."""
    if not rows:
        return {}

    import numpy as np

    data = np.array(rows)
    near = data[:, 3][np.isfinite(data[:, 3])]
    return {"path_error_median_m": round(float(np.median(data[:, 0])), 3),
            "path_error_p95_m": round(float(np.percentile(data[:, 0], 95)), 3),
            "guard_active_fraction": round(float(data[:, 2].mean()), 3),
            "nearest_obstacle_m": round(float(near.min()), 3) if len(near) else None}


def score_mission_run(out: Path) -> dict:
    """Score the finished mission (scripts/score_mission.py); {} when scoring fails."""
    import score_mission

    try:
        score = score_mission.score_run(out)
    except (SystemExit, KeyError, ValueError, OSError) as error:
        print(f"Scoring failed: {error}", flush=True)
        return {}

    print(f"Mission score: {json.dumps(score)}", flush=True)
    return {"mission_score": score}


# ── Main ───────────────────────────────────────────────────────────────────


def main() -> None:
    validate_config()

    # Stale nodes from an earlier run share topics (odometry, /clock, commands) with a new
    # one and silently corrupt it, so refuse to start next to them.
    stale = foreign_ros_nodes()
    if stale:
        raise SystemExit(f"ROS domain {os.environ.get('ROS_DOMAIN_ID')} already has nodes "
                         f"running: {', '.join(stale)}. Stop them before starting a run.")

    import rclpy
    from nav_msgs.msg import Odometry, Path as RosPath
    from planner_msgs.srv import PciInitialization
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from planner_msgs.srv import PlannerSetGlobalBound
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Float64, Float64MultiArray
    from std_srvs.srv import Trigger

    from check_services import run_checks

    stamp = datetime.now(ZoneInfo("America/New_York")).strftime("%Y%m%d_%H%M%S")
    out = ROOT / Config.RESULTS_DIR / f"{stamp}_uav"
    out.mkdir(parents=True, exist_ok=False)

    config_dir, follower, deltas, overrides = prepare_run(out)
    command = launch_command(config_dir, follower, out)

    environment = dict(os.environ, GZ_PARTITION=f"omniplanner_{os.getpid()}")
    environment.pop("OMNIPLANNER_RANDOM_SEED", None)
    if Config.SEED is not None:
        environment["OMNIPLANNER_RANDOM_SEED"] = str(Config.SEED)

    metadata = {
        "purpose": "smoke_test_not_paper_reproduction",
        "map": Config.MAP,
        "command": command,
        "seed": Config.SEED,
        "seed_note": "None = upstream random_device (not reproducible)",
        "requested_sim_seconds": Config.SIM_SECONDS,
        "overrides": overrides,
        "deltas": deltas,
        "versions": collect_versions(),
    }
    (out / "metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(f"Results: {out}", flush=True)

    # Box world: render the 3D preview before anything else starts.
    if Config.MAP == "cmu_indoor_boxes":
        import render_world_3d as World3d
        World3d.render_cached(out / "world_3d.png")

    log = (out / "launch.log").open("w")
    signal.signal(signal.SIGTERM, terminate_gracefully)
    process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, env=environment,
                               start_new_session=True, preexec_fn=die_with_parent)

    rclpy.init()
    node = rclpy.create_node("omniplanner_measurement")
    state = {"odom": 0, "cloud": 0, "paths": 0, "distance_m": 0.0, "sim_time": None,
             "position": None, "free_volume_m3": None, "min_z_m": None}

    def on_odometry(msg: Odometry) -> None:
        p = msg.pose.pose.position
        point = (p.x, p.y, p.z)
        if state["position"] is not None:
            state["distance_m"] += math.dist(point, state["position"])
        state["position"] = point
        state["sim_time"] = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        state["odom"] += 1

        # Height after the mission started: a collapse toward the floor marks a fall/crash.
        if mission_start is not None:
            state["min_z_m"] = p.z if state["min_z_m"] is None else min(state["min_z_m"], p.z)

    def on_cloud(msg: PointCloud2) -> None:
        state["cloud"] += 1

    def on_path(msg: RosPath) -> None:
        if len(msg.poses) > 1:
            state["paths"] += 1

    def on_volume(msg: Float64) -> None:
        state["free_volume_m3"] = msg.data

    node.create_subscription(Odometry, f"/{ROBOT}/odometry", on_odometry,
                             qos_profile_sensor_data)
    node.create_subscription(PointCloud2, f"/{ROBOT}/lidar/points", on_cloud,
                             qos_profile_sensor_data)
    node.create_subscription(RosPath, "/pci_command_path", on_path, 10)
    node.create_subscription(Float64, "/omniplanner_cmu/explored_volume_m3", on_volume, 10)
    tracking: list = []
    node.create_subscription(Float64MultiArray, "/omniplanner_cmu/tracking",
                             lambda msg: tracking.append(list(msg.data)), 50)
    init = node.create_client(PciInitialization, "/pci_initialization_trigger")
    auto = node.create_client(Trigger, "/planner_control_interface/std_srvs/automatic_planning")
    bound_client = node.create_client(PlannerSetGlobalBound, "/gbplanner/set_global_bound")
    rect_pub = node.create_publisher(
        Float64MultiArray, "/omniplanner_cmu/explore_rect",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    is_region_applied = Config.EXPLORE_RECT_XYXY_PX is None or Config.SHOULD_RUN_MISSION
    mission_process = None
    mission_log = None

    started = time.monotonic()
    mission_start = None
    initial_position = None
    init_future = auto_future = None
    next_record = started
    next_frontier_check = started
    log_offset = 0
    volume_history: list[tuple[float, float]] = []
    status = "wall_timeout"
    summary_extra: dict = {}

    csv_file = (out / "telemetry.csv").open("w")
    writer = csv.writer(csv_file)
    writer.writerow(["wall_s", "sim_s", "x_m", "y_m", "z_m", "path_length_m",
                     "free_volume_m3", "odometry_messages", "cloud_messages", "executed_paths"])

    try:
        while time.monotonic() - started < Config.WALL_TIMEOUT_S:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()

            if process.poll() is not None:
                status = "launch_exited"
                break

            if state["cloud"] > 10 and state["odom"] > 10 and init.service_is_ready():
                if init_future is None:
                    init_future = init.call_async(PciInitialization.Request())

            if init_future is not None and init_future.done() and auto_future is None:
                if not init_future.result().success:
                    status = "initialization_failed"
                    break

                # Trigger only once the planner has a map to plan in: an operator would
                # wait for it, and planning in an empty map ends the mission at once.
                has_map = (state["free_volume_m3"] or 0.0) >= Config.MIN_START_VOLUME_M3
                is_ready = auto.service_is_ready() and has_map

                # The robot is still at its start pose, as the bound requires it to be inside.
                if is_ready and not is_region_applied:
                    if not bound_client.service_is_ready():
                        is_ready = False
                    elif apply_region(node, bound_client, state["position"], out, rect_pub):
                        is_region_applied = True
                    else:
                        status = "region_failed"
                        break

                if is_ready and Config.SHOULD_RUN_MISSION:
                    # The mission node plans, validates and triggers exploration itself.
                    auto_future = init_future
                    mission_start = state["sim_time"]
                    initial_position = state["position"]
                    mission_log = (out / "mission.log").open("w")
                    mission_process = subprocess.Popen(
                        [sys.executable, "-m", "omniplanner_spine.mission_node",
                         "--root", str(ROOT), "--run-dir", str(out),
                         "--launch-log", str(out / "launch.log")],
                        stdout=mission_log, stderr=subprocess.STDOUT, env=environment,
                        start_new_session=True, preexec_fn=die_with_parent)
                    print("Mission started", flush=True)
                elif is_ready:
                    auto_future = auto.call_async(Trigger.Request())

            if mission_process is not None and mission_process.poll() is not None:
                status = ("mission_complete" if mission_process.returncode == 0
                          else "mission_failed")
                break

            if auto_future is not None and auto_future.done() and mission_start is None:
                if not auto_future.result().success:
                    status = "trigger_failed"
                    break
                mission_start = state["sim_time"]
                initial_position = state["position"]
                print("Exploration triggered", flush=True)

            if now >= next_record and state["position"] is not None:
                writer.writerow([now - started, state["sim_time"], *state["position"],
                                 state["distance_m"], state["free_volume_m3"],
                                 state["odom"], state["cloud"], state["paths"]])
                csv_file.flush()
                next_record = now + 1.0

            if mission_start is None:
                continue

            elapsed = state["sim_time"] - mission_start

            # In mission mode the node enforces SIM_SECONDS itself; this only catches a hang.
            grace_s = 300.0 if Config.SHOULD_RUN_MISSION else 0.0
            if elapsed >= Config.SIM_SECONDS + grace_s:
                status = "duration_reached"
                break

            if Config.UNTIL_COMPLETE and not Config.SHOULD_RUN_MISSION:
                if state["free_volume_m3"] is not None:
                    volume_history.append((elapsed, state["free_volume_m3"]))

                if now >= next_frontier_check:
                    next_frontier_check = now + 5.0
                    with (out / "launch.log").open() as handle:
                        handle.seek(log_offset)
                        chunk = handle.read()
                        log_offset = handle.tell()
                    if "No frontier exists" in chunk:
                        status = "exploration_complete"
                        break

                old = [v for t, v in volume_history if t <= elapsed - Config.STALL_SECONDS]
                if (old and state["free_volume_m3"] is not None
                        and state["free_volume_m3"] < 1.01 * old[-1]):
                    status = "exploration_stalled"
                    break

        if Config.SHOULD_CHECK_SERVICES and status in ("duration_reached", "exploration_complete",
                                                       "exploration_stalled"):
            state["service_checks_passed"] = run_checks(node, out / "services.json",
                                                        initial_position)
    finally:
        if mission_process is not None and mission_process.poll() is None:
            os.killpg(mission_process.pid, signal.SIGINT)
            try:
                mission_process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(mission_process.pid, signal.SIGKILL)

        if mission_log is not None:
            mission_log.close()

        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=10)
        csv_file.close()
        log.close()
        node.destroy_node()
        rclpy.shutdown()

        if Config.SHOULD_RUN_MISSION and (out / "mission_result.json").is_file():
            summary_extra = score_mission_run(out)

        result = dict(state, **summary_extra, status=status, mission_start_sim_s=mission_start,
                      initial_position=initial_position, wall_s=time.monotonic() - started,
                      seed=Config.SEED, completion_claim=False)
        result.update(tracking_stats(tracking))
        (out / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result, indent=2), flush=True)

    if Config.SHOULD_RUN_MISSION:
        is_failed = status != "mission_complete" or not summary_extra
    else:
        is_failed = (status not in ("duration_reached", "exploration_complete")
                     or state["paths"] < 2 or state["distance_m"] < 2.0
                     or state.get("service_checks_passed") is False)

    if is_failed:
        raise SystemExit("Smoke test failed: inspect summary and launch log.")


if __name__ == "__main__":
    main()
