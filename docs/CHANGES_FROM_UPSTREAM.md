# Changes from the original clones

This file records every change from the original third-party sources to this repository's
final state. It is the repository's only document.
Last updated: 2026-12-01.

## 1. Sources

| Path | Original | State |
| --- | --- | --- |
| `external/omniplanner` | ntnu-arl/gbplanner_ros `gbplanner3` @ `f9904bb` | Local branch `ros2-jazzy` (4 commits, §2), not published |
| `external/voxblox` | c3lab/voxblox-ros2 @ `19767a7` | unmodified |
| `external/pci_general_ros2` | c3lab/pci_general @ `a0e1f83` | unmodified |
| `external/adaptive_obb_ros2` | c3lab/adaptive_obb_ros @ `09661f4` | unmodified |
| `external/manhole_detector_ros2` | c3lab/manhole_detector_ros @ `d6580e5` | unmodified |
| `external/mav_comm` | ethz-asl/mav_comm @ `abc21fb` | unmodified; only `mav_msgs` is built (needed by `pci_general_ros2`) |
| `external/subt_cave_sim` | ntnu-arl/subt_cave_sim @ `c93db01` | unmodified (model assets) |
| `external/cmu_exploration_env` | HongbiaoZ/autonomous_exploration_development_environment `jazzy` @ `8313dfe` | unmodified; not built |

Pins: `external.repos`. `scripts/check_external_pristine.py` verifies the clones.
The ROS 2 port began from c3lab/gbplanner_ros `jazzy` @ `e2bae82`, which derives from NTNU-ARL's
OmniPlanner. Its copyright and licence notices are retained.

## 2. `external/omniplanner`: `git diff f9904bb ros2-jazzy`

The diff touches 282 files: 151 deleted, 71 modified, 26 renamed and 34 added. There are no algorithm or parameter value
changes. The only non-upstream behaviour is the optional seed in commit 4, which is off by default.

| Commit | Content |
| --- | --- |
| `98e9415` | Remove ROS 1 build and non-UAV files (deletions only) |
| `43a3efb` | Port retained upstream files to ROS 2 |
| `6b340ab` | Add files required on ROS 2 (new files only) |
| `d8e3c43` | Add optional sampler seed (non-upstream, default off) |
| `1e7804c` | Remove the 1 mm `camera_link` placeholder visual from the port's rmf_owl model (it showed as a black spot in `camera_front`) |

### 2.1 Removed

- **ROS 1:**
  - launch XML: `gbplanner/launch/{uav,ugv}/**` and `gbplanner_ui/launch/gbplanner_ui.launch`;
  - catkin build files;
  - `vcstool/*.repos`.
- **Gazebo Classic:**
  - `gbplanner/config/uav/gzc/**`;
  - `planner_gazebo_sim/` (Classic `.world` files).
- **Non-UAV:**
  - `gbplanner/config/ugv/**`;
  - `gbplanner/config/rviz/smb.rviz`;
  - `ugv_simulator/` (Husky, ANYmal C and Husky A200 models).
- **Docs and images:** `README.md` and `img/`. `LICENSE` is kept.

### 2.2 Modified upstream files (reason: ROS 2)

| Files | Change |
| --- | --- |
| `*/CMakeLists.txt`, `*/package.xml` (gbplanner, gbplanner_ui, kdtree, map_manager, planner_common, planner_control_interface, planner_msgs, planner_semantic_msgs) | catkin → ament with the same compile flags; `gbplanner` installs `config/` so relative BT includes resolve |
| `gbplanner_ui/plugin_description.xml`, `gbplanner_ui/src/*` | RViz2 / pluginlib |
| `planner_msgs/srv/*.srv` (25 files) | renamed snake_case → CamelCase (ROS 2 naming rule) |
| `planner_msgs/action/pathFollowerAction.action` | renamed `PathFollowerAction.action` |
| `planner_msgs/msg/{BehaviourPlannerLogger,CoveragePlannerLogger,Graph,PlannerStatus,RobotStatus}.msg` | `Header` → `std_msgs/Header` |
| `planner_msgs/msg/{BoundMode,ExecutionPathMode,PlanningMode,TriggerMode}.msg`, `planner_semantic_msgs/msg/*` | constant/type naming required by rosidl |
| `gbplanner/{include,src}/*` (gbplanner, gbplanner_ros, gbplanner_rviz, gbplanner_bt_nodes, rrg) | rclcpp / tf2 API; parameters via declare-on-demand `getParamOpt` |
| `gbplanner/src/gbplanner_ros_node.cpp` | `rclcpp::init`, ROS arguments stripped before gflags, `SingleThreadedExecutor` (= `ros::spin()`) |
| `gbplanner/src/rrg.cpp`, `rrg.h` | timers on the node (sim) clock, as ROS 1 timers used ROS time; global-graph expansion budget on the node clock; `spinOnceSubscriptions()` stands in for the upstream `ros::spinOnce()` after the 3 s wait; `getCurrentState()`/`state_mutex_` |
| `rrg.*`, `map_manager/*`, `voxblox_{alt,common}_impl.cpp` | voxblox-ros2 server API (explicit template instantiation, map `shared_mutex` access through `getMapMutex()`). With the single-threaded executor the lock is vestigial |
| `planner_common/{include,src}/*` | rclcpp API; `graph_manager.cpp` saves graphs as CDR, not ROS 1 wire format |
| `planner_control_interface/*` | rclcpp API |
| `gbplanner/config/uav/gz/{cave_exploration,active_cam_inspection}/*.yaml` | rosparam → `/**: ros__parameters`, with `rad()`/`deg()` expanded |
| `*.rviz` (`ui.rviz`, `config/rviz/{rmf_obelix,rmf_owl,rmf_owl_ign}.rviz`) | RViz1 → RViz2 format |

Config check: `python3 test/parity/check_config_vs_git.py --quiet-derived --ref f9904bb` compares 769 leaf
values and finds 0 unexplained differences. It has three allowlisted voxblox keys, none of which changes an effective value:
- `publish_tsdf_info` is a dead key, so it was dropped;
- `use_symmetric_weight_drop_off` is misspelled upstream, so it was dropped;
- `mesh_min_weight`: ROS 1 read the string `'1e-4'` as unset, and ROS 2 types it as the same default, 1e-4.

### 2.3 Added files (required on ROS 2)

| Files | Why |
| --- | --- |
| `gbplanner/launch/{gbplanner,uav_gz_cave_exploration,uav_gz_cargo_inspection,uav_gz_niosh_exploration}.launch.py` | ROS 2 launch format |
| `gbplanner/config/uav/gz/niosh_exploration/*` | ROS 2 form of upstream `uav/gzc/niosh_exploration`, with values identical (0 differences) |
| `planner_msgs/srv/{PlannerOpeningApproval,PlannerStringTrigger}.srv` | these renames also changed content, so git shows them as delete + add |
| `sim/gbplanner_gz_sim/` | ROS 2 / Gazebo Harmonic stand-in for ROS 1 `arl_gazebo_sim_ros`: `gz_sim.launch.py`, `rmf_owl` model, worlds `darpa_cave_01`, `cargo_hold`, `niosh_osrf` |
| `sim/gbplanner_gz_control/` | UAV path follower (see §2.5) |
| `test/parity/*` | ROS 2 config checker and native deterministic fixture |
| `planner_common/include/planner_common/random_seed.h` | optional seed (§2.4) |

### 2.4 Non-upstream behaviour

- **The only addition is the sampler seed (`d8e3c43`).** When `OMNIPLANNER_RANDOM_SEED` is set to a uint32, it
  seeds `RandomSampler` and `std::srand`. Unset, the code keeps upstream's `std::random_device` seeding.
  `scripts/run_demo.py` sets it from `config.SEED`.
- **Kept upstream as is:**
  - All shared UGV/elevation code paths inside `rrg.cpp`, and the `grid_map_*` dependencies.
  - An upstream defect in `Rrg::getGlobalPath`: `wp << x, y, z` on a 5-vector leaves 2 elements
    uninitialised in Release builds. It is not fixed here.
- **Not carried over from the earlier port:**
  - `PlanningParams.project_edge_endpoints`;
  - the frontier, target-cost, validate-frontier and explored-volume services and publishers, and `MapManager::getFreeVolume`;
  - port diagnostics;
  - `custom_robot` config, `deploy_gbplanner.launch.py`, `sim_gbplanner.launch.py`, `NODE_API.md`;
  - the derived `bwt_inspection` and `subt_final_exploration` configs;
  - the UGV follower, the Husky model and the elevation-mapping integration;
  - the PCI closest-waypoint patch;
  - the CMU-branch follower speed, guard and tracker options.

### 2.5 Simulation differences from ROS 1

- **The path follower works differently.**
  - Upstream ROS 1 `uav_gz_control` publishes `command/pose` to gz `MulticopterPositionControl`,
    with gains in the model SDF. Gazebo Harmonic has no such plugin.
  - `uav_path_follower` instead runs a saturated P loop to `command/velocity` for `MulticopterVelocityControl`.
  - It holds the last waypoint and hovers on stale odometry.
  - Its waypoint tolerances match upstream: `trans_tolerance` 0.25 m (the earlier port used 0.4) and
    `rot_tolerance` 0.5.
  - `kp_*`, `v_max_*` and `yaw_rate_max` have no ROS 1 counterpart. The packaged YAML sets
    `v_max_xy` 1.0, while the C++ default is 1.5.
- **The rmf_owl stand-in model has no `camera_link` visual** (`1e7804c`). Its 1 mm placeholder sat 7 cm in front of
  `camera_front` and appeared as a black spot near the top centre of every frame.
- **`camera_front` of the rmf_owl stand-in** is 1280 x 800, 90 x 64 deg, far clip 60 m (RealSense D455 colour camera). It was
  1440 x 1080 with intrinsics of 66 x 52 deg (the declared 120 deg was not what it rendered) and a 20 m far clip, which showed the
  background colour at the end of long corridors.
- **Gazebo Harmonic replaces Gazebo Classic.**
- **`darpa_cave_01.sdf` has no ground plane.**
- **World headers still mention UGV demos and `cave_box`.** They are left as is so the files stay identical to
  `maps/omniplanner/`.

## 3. Maps (`maps/`)

| Map | Source | Modified |
| --- | --- | --- |
| `omniplanner/darpa_cave_01.sdf`, `cargo_hold.sdf`, `niosh_osrf.sdf` | copies of `external/omniplanner/sim/gbplanner_gz_sim/worlds/` | no; sha256 equality is checked by `tests/test_maps.py` |
| `cmu_indoor/cmu_indoor.sdf` | CMU Indoor Corridors mesh, wrapped in an SDF world | yes, see below |
| `cmu_indoor/indoor/` (gitignored) | CMU `model.config`, `model.sdf`, `meshes/indoor.dae` (sha256 `a20425d0…`) and textures | no |
| `cmu_indoor/indoor/meshes/indoor_double_sided.dae` | generated by `scripts/make_double_sided_mesh.py` | generated, reproducible (sha256 `321d66e0…`) |

| `cmu_indoor/cmu_indoor_boxes.sdf`, `cmu_indoor/boxes.json` | generated by `scripts/generate_boxes.py` (seed `config.BOX_SEED`), tracked in git | `cmu_indoor.sdf` plus nine static boxes; `tests/test_boxes.py` checks it equals the regenerated file and that `cmu_indoor.sdf` is its prefix |

What `cmu_indoor.sdf` changes compared with CMU's environment:
- **Lighting is uniform ambient light without a sun,** because shadows below the added ceiling left bright floor patches.
- **Physics and GUI follow `darpa_cave_01.sdf`.** CMU's own world uses zero gravity and a kinematic vehicle.
- **Ceiling slab:** a 136 × 105 × 0.3 m box centred at (63, 20.5, 3.75). Without a roof, upward LiDAR rays never return and
  the space above the building stays unknown.
- **Ten window blockers:** 0.3 m-thick boxes, 3.5 m tall at z 2.05 m. They are gray and close the exterior window openings so
  the map does not leak outside.
- **Double-sided rendering mesh:** used only for rendering and sensors, because GPU LiDAR culls back faces. Physics uses CMU's original mesh.

## 4. Parameter overrides (root `config.py`)

All runs start from the upstream YAML in the installed `gbplanner` share. `run_demo.py` applies the overrides to a
per-run copy in `results/<run>/config/` and records `deltas.json`. `scripts/check_param_deltas.py` fails on
any delta that is not listed in the table below.

How the `UAV_*` settings map to upstream keys:

| Setting | File | Key | Upstream value |
| --- | --- | --- | --- |
| `UAV_V_MAX_XY_MPS` | `uav_path_follower.yaml` | `v_max_xy` | 1.0 |
| `UAV_V_MAX_XY_MPS` | `gbplanner_config.yaml` | `PlanningParams.v_max` | 1.0 |
| `UAV_V_MAX_Z_MPS` | `uav_path_follower.yaml` | `v_max_z` | 1.0 |
| `UAV_YAW_RATE_MAX_RADPS` | `uav_path_follower.yaml` | `yaw_rate_max` | 0.9 |
| `UAV_YAW_RATE_MAX_RADPS` | `gbplanner_config.yaml` | `PlanningParams.yaw_rate_max` | 0.9 |
| `UAV_YAW_RATE_MAX_RADPS` | `planner_control_interface_sim_config.yaml` | `RobotDynamics.yaw_rate_max` | 0.9 (niosh 0.3) |

PCI's `RobotDynamics.v_max` (upstream 2.0) is not mapped: it only times the trajectory PCI emits, and the path follower tracks poses.

Active deltas:

| file | key | upstream | new | reason |
| --- | --- | --- | --- | --- |
| `uav_path_follower.yaml` | `v_max_xy` | 1.0 | 2.5 | top speed (`UAV_V_MAX_XY_MPS`); unused while `FOLLOWER` is set |
| `gbplanner_config.yaml` | `PlanningParams.v_max` | 1.0 | 2.5 | planner speed consistent with the follower |
| `voxblox_sim_config.yaml` | `max_ray_length_m` | 15.0 | 20.0 | map as far as the planner scores views (`LIDAR_MAP_RANGE_M`) |
| `uav_path_follower.yaml` | `kp_xy` | 1.0 | 1.5 | tighter tracking at 1.5 m/s (keeps wall clearance) |
| `uav_path_follower.yaml` | `kp_z` | 1.0 | 1.5 | tighter height tracking (floor clearance) |
| `gbplanner_config.yaml` | `SensorParams.OS064.fov` | [6.283185, 1.570796] | [1.570796, 1.117011] | LiDAR sector equal to the camera view (`LIDAR_FOV_DEG`) |

Measured effect (CMU Indoor left wing, 300 sim s, seed 1, single runs; wall clearance is the distance from the
drone's centre to the nearest wall of the CMU mesh, sampled from recorded odometry; the body radius is ~0.25 m):

| Setting | Run | Distance | Free volume | Mean speed | Path deviation median / p95 | Min wall clearance | Min z |
| --- | --- | --- | --- | --- | --- | --- | --- |
| upstream (1.0 m/s, kp 1) | `results/20261201_210449_uav` | 271.5 m | 3,519 m³ | 0.76 m/s* | 0.16 / 1.24 m* | 0.36 m* | — |
| 1.5 m/s, kp 1 | `results/20261201_212247_uav` | 362.4 m | 3,595 m³ | 1.15 m/s | 0.12 / 1.11 m | **0.19 m** | 0.23 m |
| 1.5 m/s, kp 1.5 (adopted) | `results/20261201_213021_uav` | 350.1 m | 3,627 m³ | 1.10 m/s | 0.17 / 1.10 m | 0.37 m | 0.16 m |

\* from a separate 90 s recorded run at upstream settings (no rect). Another 1.5 m/s, kp 1 run
(`results/20261201_211522_uav`) reached min z 0.02 m. Single runs; repeat before drawing conclusions.

### 3.1 Box world (`MAP = "cmu_indoor_boxes"`)

- `scripts/generate_boxes.py` rasterises the CMU mesh (`scripts/cmu_mesh.py`: every non-floor triangle between 0.15 and
  1.2 m above the floor, 0.1 m cells) and places nine 0.6 m matte boxes (red x2, gray x2, green, blue, yellow, orange,
  purple) inside the building (cells reachable from the spawn). Constraints (`config.BOX_*`): edge at least 1.2 m from
  walls and furniture, centres at least 2 m apart and 2 m from the spawn, same-colour boxes at least 10 m apart, and
  no corridor narrowed below 1.5 m clear width. The wings (x < 36, 36-88, > 88 m) get boxes in rotation.
  `boxes.json` holds the ground truth (centre x, y, z, size, colour, name); it is never given to the planner or detector.
- The building floor is at z = -0.006 m. The mesh also has a lower exterior ground plane (-0.106 m), so
  `cmu_mesh.floor_height_m` takes the floor triangle under the spawn, not a global median.
- Gray boxes use albedo 0.62: gz renders surfaces at about 0.4 of their nominal value (orange (1, 0.45, 0) shows as
  RGB (100, 68, 0)), and the floor and desks render at about (130-150), the ceiling at about 78.
- `scripts/render_world_3d.py` draws an oblique 3D image of the world with the boxes (numpy + OpenCV painter's algorithm,
  ceiling hidden, no GPU needed, about 2 s). `run_demo.py` writes it to `results/<run>/world_3d.png` at the start of every
  `cmu_indoor_boxes` run (cache: `maps/cmu_indoor/world_3d_cache.*`, gitignored).

## 5. Evaluation-only additions (root)

- **Perception for the box world** (`src/omniplanner_cmu/scripts/`; no effect on planning):
  - `colorize_cloud_node.py` projects `/rmf_owl/lidar/points` into `/image` (pinhole, fx = fy = 640, cx 729.53,
    cy 544.99; camera at (0.18, 0, -0.025) m in `rmf_owl/base_link`, optical axis +x, image x right = -y, image y down = -z)
    using the nearest image within `COLOR_SYNC_S` (0.1 s), with TF `laser_link -> world -> base_link` at the image time.
    It publishes `/omniplanner_cmu/colored_points`: frame `world`, fields x y z, rgb (packed float), u, v (uint16 pixel in
    `/image`), only points inside the image.
  - `bev_map_node.py` keeps a running mean RGB per cell of coloured points with z <= `COLOR_BEV_Z_MAX_M` (1.0 m).
    Occupancy is unchanged. `/omniplanner_cmu/bev_image` shows free cells in their mean colour (white where none),
    walls black, unknown grey, plus trail, robot and rectangles. `/omniplanner_cmu/bev_llm_image` is the same plus a 10 m
    grid with metre labels, an "N" arrow and axis names.
  - `box_detector_node.py` (core in `box_detection.py`): HSV masks on `/image` for the seven colours, coloured points
    inside a mask between 0.08 and 0.95 m above the floor, grouped on a 0.25 m grid, merged into per-colour tracks
    (association distance `BOX_MATCH_DIST_M` 1 m). A track is published on `/omniplanner_spine/detections` (JSON
    `String`, latched, 1 Hz) when it has at least `BOX_MIN_SUPPORT_POINTS` (30) points, it was seen in at least 3 LiDAR frames, its top is 0.45-0.75 m above the
    floor and its footprint is 0.25-1.1 m: this rejects floor, walls and furniture of box-like colour (gray especially).
    The centre is the middle of the 3-97 percentile box of the track's points, corrected by the missing depth when only
    one face has been seen. Masks are eroded by 2 px at half resolution.
  - Thresholds were tuned on frames from the simulator (pillars render pink, S about 50; chromatic boxes need S >= 120-150).

- **`src/omniplanner_cmu/scripts/explored_volume_node.py`** measures explored volume and has no effect on planning.
  - It reads `/gbplanner_node/tsdf_map_out`. Upstream `voxblox_sim_config.yaml` already sets `publish_tsdf_map: True`, so no parameter changed.
  - A voxel counts as free when `weight >= 1e-6` and
    `distance > occupancy_distance_voxelsize_factor * voxel_size + 1e-6`. This is the same definition the earlier port's
    `getFreeVolume` used.
  - It publishes `/omniplanner_cmu/explored_volume_m3` about once per second of wall time, so values can lag by up to ~1 s.
- **`src/omniplanner_cmu/scripts/tsdf_layer.py`** holds the TSDF block decoding shared by the three nodes here.
- **`src/omniplanner_cmu/scripts/bev_map_node.py`** projects the TSDF layer into a 2D grid; it has no effect on planning.
  - Voxels whose centre lies in `BEV_Z_BAND_M` count. A voxel is occupied when `weight >= 1e-6` and
    `distance <= occupancy_distance_voxelsize_factor * voxel_size + 1e-6`, and free when it is observed and not occupied.
    A cell is occupied if any occupied voxel covers it, free if only free voxels do, and unknown otherwise.
  - It publishes `/omniplanner_cmu/occupancy_grid` (`nav_msgs/OccupancyGrid`, frame `world`, latched) and
    `/omniplanner_cmu/bev_image` (rgb8, the grid plus the trail, the robot and the requested/applied rectangles) at 1 Hz
    of sim time. It also publishes the rectangles as a latched wireframe-box `Marker` over the BEV height band on
    `/omniplanner_cmu/explore_rect_marker` (applied green, requested yellow when different).
  - Extent, resolution and band come from `config.py` through launch arguments.
- **`src/omniplanner_cmu/scripts/metrics_image_node.py`** publishes `/omniplanner_cmu/metrics_image` (rgb8, 1 Hz): explored
  volume and travelled distance against sim time.
- **`src/omniplanner_cmu/rviz/uav.rviz`** is upstream `config/uav/gz/cave_exploration/ui.rviz` plus a Map display
  (`/omniplanner_cmu/occupancy_grid`, alpha 0.6), a Marker display for the rectangle, and two Image displays: `Front Camera`
  on `/image` and `Metrics Image`.
  The two Image docks are stacked on the right of the window. The `QMainWindow State` was generated with a PyQt5
  `QMainWindow` whose docks carry the object names RViz uses (`Displays`, `Views`, `Time`, `GbPlanner Control`,
  `Front Camera`, `Metrics Image`). `uav.launch.py` starts the upstream gbplanner launch with its RViz off and starts this
  RViz instead when `SHOULD_OPEN_RVIZ` is true.
- **`/image` is rmf_owl's upstream `camera_front`** (1280x800, 20 Hz nominal, 90 x 64 deg), enabled with
  `config.SHOULD_ENABLE_FRONT_CAMERA` (the port launch's `camera` option, which also enables the depth camera and the
  camera pitch joint). `uav.launch.py` adds a second `ros_gz_bridge` that publishes the gz topic directly as `/image`.
- **`src/omniplanner_cmu/launch/uav.launch.py`** includes the port's `gz_sim.launch.py` and `gbplanner.launch.py`
  unchanged. Every value comes from `run_demo.py` as a launch argument.

### 5.1 Exploration region (runtime)

`config.EXPLORE_RECT_XYXY_PX` (image px of the BEV: u right, v down; `None` = upstream global bound) restricts exploration
without changing any YAML or planner code. `run_demo.py` calls the unmodified upstream service
`/gbplanner/set_global_bound` once, just before it triggers automatic planning, while the robot is still at its start pose.

- **Rect to bound** (`scripts/region.py`, tested in `tests/test_region.py`): the robot position is converted to px
  (`u = (x - xmin) / res`, `v = (ymax - y) / res`). If robot +- `RECT_ROBOT_MARGIN_M` is not inside the rect, the rect is
  grown per axis to contain it, then clipped to the image, and only then converted to a world min/max.
  The planner rejects a bound that does not contain the robot box, which is why the rect is grown first.
- **z handling:** upstream `Rrg::setGlobalBound` takes `min z` only when `use_z_val` is true and `max z` only when it is
  false. To leave z unchanged the runner first reads the bound (`get_current_bound`), then sends `use_z_val = false` with
  `min z` and `max z` equal to the current values. The quirk is upstream behaviour and is not changed.
- **Record:** `region.json` in the run directory holds the requested and applied px, the world bound, the robot position, the
  bound before and after and the service result. A failed call ends the run with status `region_failed`. The requested and
  applied px are also published latched on `/omniplanner_cmu/explore_rect` (`Float64MultiArray`, 8 values) for the BEV image.
- **Measured** (`results/20261201_210449_uav`, `cmu_indoor`, left wing `(20, 180, 410, 950)`, 300 sim s): the service
  succeeded with world bound x -3.0..36.0, y -22.0..55.0 m (z unchanged at -10.5..30.0 m, the robot at (0, 0) lay inside, so
  the rect was not grown). The robot's x was within -1.19..30.78 m and y within -18.90..52.06 m, so it stayed inside the bound
  (excursion 0 m). The run covered 271.5 m with 3,519 m^3 explored; the planner's median time was 61.8 ms over 39 calls. This is one
  smoke run, not a coverage or parity result.

## 6. Verification (2026-12-01)

| Check | Result |
| --- | --- |
| `scripts/build_jazzy.sh` | 21 packages, 0 failures |
| `pytest tests` | 11 passed |
| Port config check (`check_config_vs_git.py`) | 769 leaves, 0 unexplained failures |
| Native fixture (`scripts/test_jazzy.sh`) | 1,217 values, byte-identical across two runs and to the pre-restructure port |
| `check_param_deltas.py` / `check_external_pristine.py` | 0 deltas / ok |
| Ruff (`uvx ruff check --select E,F,W`) | pass |

Simulation runs (seed 1, upstream parameters). These are single runs, not a parity or paper reproduction.

| Run | Map | Sim s | Distance | Free volume | Planner time (median) | Notes |
| --- | --- | --- | --- | --- | --- | --- |
| darpa_cave_01 (run dir since deleted) | darpa_cave_01 | 120 | 109.6 m | 11,880 m³ | 122.7 ms | Pre-restructure port, same interval: 109.7 m, 11,672 m³, 151.0 ms |
| cmu_indoor (run dir since deleted) | cmu_indoor | 600 | 539.9 m | 5,748 m³ | 56.6 ms | **z dropped to 0.07 m ~10 s after start** (see below) |
| `results/20261201_200303_uav` | cargo_hold | 120 | 96.7 m | 790 m³ | 59.5 ms | min z 0.78 m; service checks passed |
| `results/20261201_200539_uav` | cmu_indoor | 600 | 541.5 m | 5,866 m³ | 62.9 ms | min z 0.26 m; service checks passed; RViz in foreground |

- **Service checks (`check_services.py`, after the mission):** all five passed on the `cmu_indoor` run and the `cargo_hold` run:
  - stop;
  - global bounds;
  - homing path plan (27 poses, 0.88 m from target);
  - point-navigation path plan;
  - graph save and load.

  They cover planning, not executing, the homing and waypoint paths.
- **Fresh-machine setup:** `scripts/setup_external.sh` ran in a fresh clone in 1 min 53 s.
  - All 8 clones came back at their pins with no changes.
  - CMU's Google Drive download produced `indoor.dae` with the same sha256 (`a20425d0…`), and the double-sided mesh was identical (`321d66e0…`).
  - It exits with status 1 only because `ros2-jazzy` is not published.
- **Floor dip, from a recorded 90 s run** (`/pci_command_path`, follower target, odometry):
  - The lowest commanded waypoint was 0.31 m.
  - At hover the follower's height error averaged −0.02 m, with a worst case of −0.25 m.
  - The CMU floor is at z −0.01 m, and the planner's 0.4 m box allows waypoint centres down to about 0.19 m.
  - Low but legal waypoints plus the follower's undershoot explain the 0.07 m minimum. Upstream's ROS 1
    position controller (position gain 6) tracked more tightly than the follower's `kp_z` of 1.
- **RViz:** the build now includes the unmodified `voxblox_rviz_plugin`, so the upstream `ui.rviz` mesh display loads.
- **Not tested:** `niosh_osrf`; executing homing, point navigation and inspection.

## 7. Box world and perception: measured (2026-12-01, Phase A of `docs/SPINE_UAV_PLAN.md`)

All numbers come from simulator runs of `cmu_indoor_boxes` (full map, ground truth `maps/cmu_indoor/boxes.json`);
they are smoke-level evidence, not paper results.

- **Autonomous exploration only** (`MAP = "cmu_indoor_boxes"`, 300 s and 800 s runs): the planner's own flight passed the
  purple box (start corridor), red_box_1 and, in one run, gray_box_1; the UAV fell at about 300-350 s in the 800 s run
  (undiagnosed, as in the DARPA-cave run). Detected boxes were within 0.02-0.04 m of ground truth. The other boxes were never
  in view, so exploration alone does not test the detector on all nine boxes.
- **Teleport fly-by** (all nine boxes; a scratch script moved `rmf_owl` with `gz service set_pose` to two or three viewpoints 2.5-3.5 m
  from each box, 5 s each, camera facing the box; the exploration node kept running underneath, so the BEV and the flight in
  that run are not meaningful): all nine boxes detected, no false positive, position error (nearest same-colour detection vs
  `boxes.json`, box centre) 0.002-0.048 m (mean 0.024 m), 9,300-20,200 supporting points each. This is an upper bound on what
  the planner's flights will give, because every box was viewed from close range and several sides.
- **Rejected by the 3D checks (not published):** red window blockers (3.5 m tall), pink pillars, gray desks and floor, and
  red/yellow/blue/gray points that bleed onto walls behind a box edge (points above 0.95 m or tops outside 0.45-0.75 m).
  An earlier threshold (top 0.35-0.85 m, no frame count) published three false red detections; tightening fixed them.
- **Rates:** `colored_points` 1-3 Hz (the LiDAR runs at about 4 Hz in these runs; the colouriser needs an image within 0.1 s),
  about 20-25k coloured points per cloud.
- **Rendering note:** gz renders materials at about 0.4 of their nominal value, so box pixels are dark (orange (1, 0.45, 0)
  appears as RGB (100, 68, 0)); the coloured BEV shows them correspondingly dim.

## 8. SPINE mission loop (Phase B of `docs/SPINE_UAV_PLAN.md`; root only, `external/` untouched)

### 8.1 What was added

- **`src/omniplanner_spine/`** (ament_python, built by `scripts/build_jazzy.sh`): `llm_client.py` and `agent_terminal.py` (Claude Code agent and scripted
  backends), `prompts.py`, `memory.py`, `validator.py`, `executor.py`, `mission_node.py`. `scripts/run_demo.py` starts the
  node as a subprocess when `config.SHOULD_RUN_MISSION` is set, then scores the run with `scripts/score_mission.py`.
- **SPINE reuse** (KumarRobotics/spine @ `e776a8a`, BSD 3-Clause, Copyright (c) 2025 Kumar Robotics; `external/spine/src`
  is on `PYTHONPATH` through `scripts/with_jazzy.sh` and is imported unmodified):
  - `spine.mapping.graph_util.GraphHandler` stores the memory graph (`memory.py`);
  - `spine.mapping.frontiers.FrontierExtractor.line_is_free` tests memory edges (`validator.py`). SPINE truncates the points it
    samples to integers, so the grid is passed in decimetre units (`UNITS_PER_M = 10`, resolution 1) to keep 0.1 m precision;
  - `spine.spine` is not imported (it imports `openai`). `prompts.py` adapts the wording of `prompts/base.py` and
    `prompts/api.py` with an attribution comment; the feedback format and the validation order follow `spine.py::extract_plan`.
- **Dependencies:** `networkx` 3.7 in `.runtime/pydeps` (`uv pip install --python /usr/bin/python3 --target .runtime/pydeps
  networkx`), on `PYTHONPATH` through `scripts/with_jazzy.sh`; the Claude Code CLI with a claude.ai login.
- **Mission files:** `missions/cmu_indoor_boxes.json` (generated by `scripts/generate_missions.py` from `boxes.json`):
  the plan's 20 missions, 3 invalid ones (21-23, expected `clarify`) and mission 24 ("Find the purple box ..."), each with
  `expected`. Changes to the plan's text, marked `modified_from_plan`: mission 12 now says 15 m (the nearest non-red box is
  purple at 11.5 m, so 5 m has no answer); mission 6 asks for the green box and the gray box closest to it (no gray box is
  near the green one and two red and two gray boxes exist). `missions/scripts/purple_box_demo.json` is the scripted-backend
  action list of the end-to-end run.
- **`config.py`:** `SHOULD_RUN_MISSION`, `MISSION_ID`, `MISSION_TEXT`, `MISSIONS_JSON`, `LLM_*`, `MAX_STEPS`,
  `MAX_VALIDATION_ATTEMPTS`, `STEP_TIMEOUT_S`, `GOAL_CLEARANCE_M`, `GOAL_REACHED_M`, `EXPLORE_STALL_S`,
  `MEMORY_KEYFRAME_M`, `SCORE_POSITION_TOL_M`. No upstream parameter changed.
- **`scripts/region.py`:** `set_planner_bound` (the service call and the z-quirk handling that used to live in
  `run_demo.apply_region`, which now calls it; normal runs behave as before, checked with a 20 s run). `None` resets
  the bound to the default.
- **RViz:** `uav.rviz` has a "Mission memory" `MarkerArray` display (`/omniplanner_spine/memory_markers`: regions green,
  edges, objects as coloured cubes with names).

### 8.2 How the loop behaves

- **One fresh Claude Code agent per step** (`claude -p`, `claude-sonnet-5-5`, effort medium), run inside a terminal window that
  shows its stream. Flags: `--safe-mode --setting-sources "" --strict-mcp-config --disable-slash-commands --tools ""
  --no-session-persistence --json-schema ... --input-format stream-json`. One user message: BEV PNG, then text. Empty working
  directory outside the repository; the environment is an allow-list (`agent_terminal.ENV_KEEP`). A probe with these flags
  reported no instruction files, memory, skills or tools; Claude Code still adds platform, date, directory and account email.
- **Billing guard:** only `authMethod: claude.ai` is accepted and API-key variables are dropped. The agent is killed when
  its stream reports an API key or paid extra usage; no agent starts once plan usage reaches `LLM_MAX_PLAN_UTILIZATION` (0.9).
  A single request that itself crosses the limit can only be prevented by switching extra usage off in the claude.ai settings.
- **Validation** (up to `MAX_VALIDATION_ATTEMPTS` = 3 tries, the same snapshot plus feedback): argument ranges, BEV extent,
  goal cell free with `GOAL_CLEARANCE_M` (0.6 m) from any occupied cell (unknown cells are rejected), a non-empty
  `/gbplanner/go_to_waypoint` path (`check_collision`) ending within 1 m of the goal, and existing node names in notes.
  Feedback names the nearest free reachable point and nearest known region. Boxes appear as occupied cells in the BEV band
  (0.3-2.5 m), so a goal must be 0.6 m from a box's edge.
- **The planner's go-to path needs explored space:** `go_to_waypoint` uses the planner's global graph, which is empty at
  start ("Global planner failed" -> validator rejects). A goto therefore follows an exploration (or look_around while the
  graph grows); the system prompt says so. Observed in the first end-to-end runs, not documented upstream.
- **Execution:** goto flies the planner's collision-checked path as `pci_to_waypoint` waypoints (about 2 m apart, yaw along the
  travel direction, z fixed at h'), because PCI flies straight lines without collision checks. `look_around` is four
  yaw-only `pci_to_waypoint` quarter turns. Exploration is `set_global_bound` (grown by `region.py` to contain the robot plus
  `RECT_ROBOT_MARGIN_M`) plus the automatic planning trigger, ended by "No frontier exists" in the launch log, a free-volume
  stall (`EXPLORE_STALL_S`) or `STEP_TIMEOUT_S`; the bound is reset afterwards.
- **z:** only frontier exploration changes the height (full 3D planner, no extra z limit). The height h' is taken at mission
  start and once the UAV hovers after each exploration; goto and look_around command exactly h'. The planner may end low.
- **PCI quirk found:** a `pci_to_waypoint` sent immediately after the `stop` service is lost (PCI is still busy with its
  hover path), so `Executor.stop` waits 1.5 sim seconds.
- **Ground truth:** `boxes.json` is read only by `scripts/generate_missions.py` and `scripts/score_mission.py`;
  `tests/test_spine_llm_client.py` asserts that the prompts contain no box name or coordinates and that no module of the
  package refers to `boxes.json`. Object nodes come only from `/omniplanner_spine/detections`.

### 8.3 Verification (2026-12-01)

Scripted backend, `cmu_indoor_boxes`, mission 24, `results/20261201_235103_uav` (single run, smoke-level evidence):

| step | action | validation | execution |
| --- | --- | --- | --- |
| 1 | look_around | valid | complete, 4 quarter turns, 12.7 s |
| 2 | goto_xy(-2, 0) (inside a wall), then explore_area [-3, -6, 22, 6] | attempt 1 rejected ("inside a wall or obstacle"), attempt 2 valid | complete ("No frontier exists"), 28.6 s, +666 m^3 |
| 3 | goto_xy(8, 0) | valid | reached, error 0.35 m, 4.5 s |
| 4 | look_around | valid | complete, 10.8 s |
| 5 | answer | valid | "The purple box is at (11.49, 0.02)." |

Purple detected at (11.49, 0.02), error 0.02 m (11,946 LiDAR points); the score says success. 66.6 sim s, 39.4 m, 5 steps,
6 scripted calls, 1 invalid attempt. z 1.23-2.09 m (hold z 1.73 m; the settling climb at the start reaches 2.0 m). The trajectory
comes within 0.1 m of a wall cell of the final grid (cell size 0.1 m; the explorer's own clearance) and passes over the purple
box 1.1 m above it, so `score_mission.py` reports wall clearance with and without detected-box cells.
That run predates the removal of the exploration height band.

### 8.4 Claude Code agent and held height (2026-12-02, single runs)

- **`results/20261202_025609_uav`**, live Sonnet 5.5 agent, mission 2 ("Find the blue box"): **failed**, 600 s budget used up. 7 steps,
  7 agent calls (2-4 s each), 0 invalid actions, 671.8 m. It chose explore_full five times, explore_area once, look_around once;
  the blue box was never seen. Memory held 6 true boxes (0.01-0.08 m error) and 2 false ones (`orange_box_2` 2.7 m and
  `yellow_box_2` 7.0 m from the nearest box of that colour). Plan usage stayed at 65%, no paid usage. Min z 0.17 m.
- **`results/20261202_030716_uav`**, scripted purple-box mission: success. Exploration ranged over z 0.06-3.43 m and ended at
  h' = 1.38 m; the following goto_xy stayed within 1.34-1.41 m and look_around within 1.38-1.40 m.

## 9. Path tracker and forward LiDAR (2026-12-02)

- **`path_tracker_node.py` / `path_tracking.py`** replace the port's follower (its launch option `controller:=false`;
  `config.FOLLOWER = None` restores it). Cause of the earlier wall and floor passes: every new path starts about 1.5 m ahead of the
  UAV, and the port follower chases PCI's target point about 1.9 m ahead, so it skips path ends and cuts corners. The tracker joins
  consecutive paths, limits speed by curvature, and removes only the motion towards obstacles (360 deg LiDAR). It sends body
  velocity to `MulticopterVelocityControl`. All values are in `config.FOLLOWER`.
- **`crop_cloud_node.py`** gives the planner the 90 x 64 deg sector of the camera (`LIDAR_FOV_DEG`).

Left wing, 300 sim s, seed 1, one flight each, mapping range 15 m. Path error is measured to the joined path; wall distance is from
the UAV centre (rotor contact at about 0.19 m). Explored volume depends mainly on when the north room is entered.

| Setting | Run | Path error median / p95 | Closest wall | Min z | Mean speed | Volume |
| --- | --- | --- | --- | --- | --- | --- |
| port follower, 1.5 m/s | `results/20261202_045212_uav` | 0.18 / 0.54 m | 0.15 m | 0.28 m | 1.18 m/s | 3,399 m3 |
| tracker, 2.0 m/s | `results/20261202_054400_uav` | 0.06 / 0.15 m | 0.17 m | 0.51 m | 0.98 m/s | 3,108 m3 |
| tracker, 2.5 m/s | `results/20261202_054946_uav` | 0.07 / 0.16 m | 0.32 m | 0.28 m | 1.08 m/s | 1,761 m3 |
| tracker, 2.5 m/s, range 20 m | `results/20261202_060842_uav` | 0.07 / 0.15 m | 0.37 m | 0.22 m | 1.03 m/s | 1,966 m3 |

Open: the 0.17 m pass and heights down to 0.22 m are below the limits of the guard. Earlier guard versions froze the UAV once for 122 s
(`20261202_050326_uav`) and once for 32 s (`20261202_053700_uav`).
