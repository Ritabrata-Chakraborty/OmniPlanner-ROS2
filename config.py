"""Run configuration for OmniPlanner UAV experiments in CMU Indoor and OmniPlanner maps."""

# ── Map ────────────────────────────────────────────────────────────────────
MAP = "cmu_indoor"  # one of MAPS
MAPS = {
    # name -> world file, spawn pose, upstream config set, actuated camera joint.
    "cmu_indoor": {
        "world": "maps/cmu_indoor/cmu_indoor.sdf",
        "spawn_xyz_m": (0.0, 0.0, 1.5),
        "spawn_yaw_rad": 0.0,
        "base_config": "cave_exploration",
        "has_cam_pitch": False,
        "bev_extent_m": (-5.0, -32.0, 131.0, 73.0),  # xmin, ymin, xmax, ymax (ceiling slab)
    },
    "darpa_cave_01": {
        "world": "maps/omniplanner/darpa_cave_01.sdf",
        "spawn_xyz_m": (40.0, 5.0, 1.5),
        "spawn_yaw_rad": 0.0,
        "base_config": "cave_exploration",
        "has_cam_pitch": False,
    },
    "cargo_hold": {
        "world": "maps/omniplanner/cargo_hold.sdf",
        "spawn_xyz_m": (0.0, -5.0, 1.5),
        "spawn_yaw_rad": 0.0,
        "base_config": "active_cam_inspection",
        "has_cam_pitch": True,
    },
    "niosh_osrf": {
        "world": "maps/omniplanner/niosh_osrf.sdf",
        "spawn_xyz_m": (0.0, 0.0, 0.5),
        "spawn_yaw_rad": 0.0,
        "base_config": "niosh_exploration",
        "has_cam_pitch": False,
    },
}

# Third-party asset directories (relative to the repository root) for model:// lookups.
RESOURCE_DIRS = ("external/subt_cave_sim/models", "maps/cmu_indoor")
CMU_MESH_DIR = "maps/cmu_indoor/indoor/meshes"  # holds indoor.dae; the generated copy goes here

# ── UAV motion ─────────────────────────────────────────────────────────────
# None = upstream value; a number overrides it (key mapping: UAV_KEY_MAP in scripts/run_demo.py).
UAV_V_MAX_XY_MPS = 1.5  # upstream 1.0; modest increase, see docs
UAV_V_MAX_Z_MPS = None
UAV_YAW_RATE_MAX_RADPS = None

# ── Parameter overrides (any upstream key; empty = pure upstream) ───────────
# {"<yaml file>": {"<dotted.key.path>": value}}; every entry must be listed in
# docs/CHANGES_FROM_UPSTREAM.md (enforced by scripts/check_param_deltas.py).
PARAM_OVERRIDES = {"uav_path_follower.yaml": {"kp_xy": 1.5, "kp_z": 1.5}}  # tracking at 1.5 m/s

# ── Bird's-eye-view (BEV) occupancy map ─────────────────────────────────────
# Needs MAPS[MAP]["bev_extent_m"]. Image: u (column) right = +x, v (row) down = -y.
BEV_RESOLUTION_M = 0.1
BEV_Z_BAND_M = (0.3, 2.5)  # height band projected into the 2D grid

# ── Exploration region ─────────────────────────────────────────────────────
# (x1, y1, x2, y2) in BEV image px, applied through the planner's set_global_bound service.
# Left wing of cmu_indoor; image px of the BEV (u right, v down); None = upstream global bound.
EXPLORE_RECT_XYXY_PX = (20, 180, 410, 950)
RECT_ROBOT_MARGIN_M = 3.0  # the rect is grown to contain the robot start pose plus this margin

# ── Run ────────────────────────────────────────────────────────────────────
SIM_SECONDS = 600.0
WALL_TIMEOUT_S = 900.0
SEED = 1  # None = upstream random_device; an int is exported as OMNIPLANNER_RANDOM_SEED
UNTIL_COMPLETE = False
STALL_SECONDS = 180.0
MIN_START_VOLUME_M3 = 20.0
SHOULD_OPEN_RVIZ = True
SHOULD_ENABLE_FRONT_CAMERA = True  # rmf_owl's upstream camera_front (and depth camera)
SHOULD_CHECK_SERVICES = False
ROS_DOMAIN_ID = 46
RESULTS_DIR = "results"
