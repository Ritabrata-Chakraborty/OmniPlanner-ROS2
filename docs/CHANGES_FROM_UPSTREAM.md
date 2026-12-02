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

What `cmu_indoor.sdf` changes compared with CMU's environment:
- **Physics, GUI and lighting follow `darpa_cave_01.sdf`.** CMU's own world uses zero gravity and a kinematic vehicle.
- **Ceiling slab:** a 136 × 105 × 0.3 m box centred at (63, 20.5, 3.75). Without a roof, upward LiDAR rays never return and
  the space above the building stays unknown.
- **Ten window blockers:** 0.3 m-thick boxes, 3.5 m tall at z 2.05 m. They close the exterior window openings so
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

Active deltas (`config.UAV_V_MAX_XY_MPS = 1.5`, a modest speed-up; see §6 for its measured effect):

| file | key | upstream | new | reason |
| --- | --- | --- | --- | --- |
| `uav_path_follower.yaml` | `v_max_xy` | 1.0 | 1.5 | faster exploration in CMU Indoor |
| `gbplanner_config.yaml` | `PlanningParams.v_max` | 1.0 | 1.5 | planner speed consistent with the follower |
| `uav_path_follower.yaml` | `kp_xy` | 1.0 | 1.5 | tighter tracking at 1.5 m/s (keeps wall clearance) |
| `uav_path_follower.yaml` | `kp_z` | 1.0 | 1.5 | tighter height tracking (floor clearance) |

Measured effect (CMU Indoor left wing, 300 sim s, seed 1, single runs; wall clearance is the distance from the
drone's centre to the nearest wall of the CMU mesh, sampled from recorded odometry; the body radius is ~0.25 m):

| Setting | Run | Distance | Free volume | Mean speed | Path deviation median / p95 | Min wall clearance | Min z |
| --- | --- | --- | --- | --- | --- | --- | --- |
| upstream (1.0 m/s, kp 1) | `results/20261201_210449_uav` | 271.5 m | 3,519 m³ | 0.76 m/s* | 0.16 / 1.24 m* | 0.36 m* | — |
| 1.5 m/s, kp 1 | `results/20261201_212247_uav` | 362.4 m | 3,595 m³ | 1.15 m/s | 0.12 / 1.11 m | **0.19 m** | 0.23 m |
| 1.5 m/s, kp 1.5 (adopted) | `results/20261201_213021_uav` | 350.1 m | 3,627 m³ | 1.10 m/s | 0.17 / 1.10 m | 0.37 m | 0.16 m |

\* from a separate 90 s recorded run at upstream settings (no rect). Another 1.5 m/s, kp 1 run
(`results/20261201_211522_uav`) reached min z 0.02 m. Single runs; repeat before drawing conclusions.

## 5. Evaluation-only additions (root)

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
  volume, travelled distance and planner time per call against sim time. The planner time is the sum of the four phase times
  on the port's `/gbp_time_log`.
- **`src/omniplanner_cmu/rviz/uav.rviz`** is upstream `config/uav/gz/cave_exploration/ui.rviz` plus a Map display
  (`/omniplanner_cmu/occupancy_grid`, alpha 0.6), a Marker display for the rectangle, and two Image displays: `Front Camera`
  on `/image` and `Metrics Image`.
  The two Image docks are stacked on the right of the window. The `QMainWindow State` was generated with a PyQt5
  `QMainWindow` whose docks carry the object names RViz uses (`Displays`, `Views`, `Time`, `GbPlanner Control`,
  `Front Camera`, `Metrics Image`). `uav.launch.py` starts the upstream gbplanner launch with its RViz off and starts this
  RViz instead when `SHOULD_OPEN_RVIZ` is true.
- **`/image` is rmf_owl's upstream `camera_front`** (1440x1080, 20 Hz nominal, 120° FOV), enabled with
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
