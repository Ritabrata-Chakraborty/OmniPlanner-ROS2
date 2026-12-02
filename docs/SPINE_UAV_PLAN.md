# SPINE-style mission planning for the OmniPlanner UAV

Status: PLAN (2026-12-01). Nothing in this document is implemented yet.

Goal: an LLM, chosen later, plans missions for the UAV in CMU Indoor. Example: "find the green box near the gray one, north-east of
the start". The LLM plans over a JSON memory graph, in the style of SPINE. Each proposed action is validated against
the graph and against the LiDAR-built map before OmniPlanner (gbplanner) executes it. The LLM may restrict
exploration to an unknown region it chooses. If it chooses none, the whole map is explored.

Conventions used throughout:
- **World frame `world`:** x points east and y points north. Units are metres.
- **BEV image:** North is the top of the image and east is to the right. For CMU Indoor the image covers
  x −5…131 m and y −32…73 m at 0.1 m/px, so it is 1360 × 1050 px.
  - World to pixels: `u = (x + 5) / 0.1`, `v = (73 − y) / 0.1`.
  - The conversion lives in `scripts/region.py`.
- **SPINE coordinates:** SPINE states coordinates "west to east and south to north", which is the same as our world (x, y).
  The memory and the LLM therefore use world metres. BEV pixels are used only at the image interface.

---

## 1. What SPINE is: checking the brief

Sources:
- the paper, arXiv 2410.03035 (ICRA 2025);
- the code, `external/spine` (KumarRobotics/spine @ `e776a8a`, BSD-3), cloned unmodified.

| Your description | Verdict | What SPINE actually does |
| --- | --- | --- |
| JSON-based memory for the robot | **Correct** | A scene graph (`networkx`, serialised to JSON) holds `regions` (traversable places with `coords`), `objects` (with `coords` and attributes), `region_connections` (edges the robot can traverse), `object_connections` (object visible from region) and `robot_location`. Updates reach the LLM through an "update API": `add_nodes`, `add_connections`, `update_node_attributes`, `remove_*`, `update_robot_location` (`src/spine/prompts/api.py`, `src/spine/mapping/graph_util.py`). |
| Ask an LLM to decide an action | **Correct, with detail** | The LLM returns JSON `{primary_goal, relevant_graph, reasoning, plan}`. The plan is a list of API calls: `goto(region)`, `map_region(region)`, `extend_map(x, y)`, `explore_region(region, r)`, `inspect(object, vlm_query)`, `replan()`, `answer(text)`, `clarify(question)`. Planning is **receding horizon**: actions run until something new is discovered, then the LLM replans with the updates (`ros/spine_ros/scripts/spine_node.py::execute_plan_sequence`). |
| …and validate it against the LiDAR point cloud | **Partly** | Validation has two layers. **(a) Against the graph:** the action exists; its argument node exists; the target is reachable from the current location by graph search; the target has the right type (region versus object); the arguments parse. If not, the LLM gets **textual feedback**, including "the closest pair of nodes in the connected components", and up to 3 retries (`src/spine/spine.py::extract_plan`). **(b) Geometric:** new regions and edges are only added where a straight line is free in a **2D costmap built from LiDAR** (`frontiers.py::line_is_free`, with dilation and filtering). An infeasible `extend_map` target is replaced by the closest feasible one. The check uses the costmap, not the raw point cloud. |
| The original expects a BEV of the whole map | **Not correct** | SPINE is built for *incomplete* maps. The graph can be empty or a partial prior; in their deployment a prior graph can come from an external source, such as an aerial map. The graph grows online through `extend_map` and `explore_region` frontiers, using only a local costmap. No full-map BEV is required. |
| SPINE has its own nodes: points it moves to, and points of interest that encode information | **Correct** | **Region** nodes are places the robot moves to. **Object** nodes are points of interest, with attributes added by detections and by `inspect()` VLM answers. Regions can also be labelled by a VLM scene classifier (`classify_region`). |

What the brief left out:
1. **The receding-horizon loop and its stop conditions:** SPINE replans whenever a new node is discovered.
2. **Feedback-driven repair** of invalid plans, with up to 3 attempts and specific feedback text.
3. **Task-driven perception:** a second LLM (`class_llm.py`) chooses which object classes the open-vocabulary detector should track for the current mission (`set_detection_labels`).
4. **VLM `inspect` and region classification:** semantic attributes are attached to nodes.
5. **`answer` and `clarify` terminate the mission** or ask the operator. An `interrupt` service stops it.
6. **SPINE is ROS 1 and targets a Jackal UGV.** It uses `move_base`, a local costmap and its own graph-navigation node. Its navigation layer is replaced here, while its planning logic is reused.

---

## 2. Design for the UAV

```
 mission text ──► SpineUav planner (LLM, receding horizon) ◄── updates (JSON update API)
                     │ plan: [action(args), ...]
                     ▼
                Validator ── graph checks (SPINE) + geometric checks (occupancy / voxblox, LiDAR)
                     │ valid first action (else feedback to LLM, ≤3 retries)
                     ▼
                Executor ── gbplanner / PCI services (unchanged port)
                     │                       ▲
                     ▼                       │
   Memory graph (JSON) ◄── region builder (trajectory + frontiers on occupancy grid)
                        ◄── box detector (front camera + coloured LiDAR) ◄── colourizer
                        ◄── coloured BEV (occupancy + mean floor colour)
```

### 2.1 Memory (JSON)

This extends SPINE's schema. It is stored per mission in `results/<run>/memory/step_<k>.json`.

```json
{
  "frame": "world (x east, y north, metres); BEV north is up",
  "robot_location": "region_7",
  "regions": [{"name": "region_7", "coords": [12.4, -3.1], "z": 1.5,
               "kind": "visited|frontier|explore_area_centre", "explored_fraction": 0.8}],
  "objects": [{"name": "red_box_1", "coords": [18.2, 4.7], "z": 0.3, "color": "red",
               "class": "box", "size_m": [0.6, 0.6, 0.6], "confidence": 0.93,
               "lidar_support_points": 412, "first_seen_s": 83.2, "seen_from": ["region_7"]}],
  "region_connections": [["region_6", "region_7"]],
  "object_connections": [["red_box_1", "region_7"]],
  "explored_areas": [{"rect_world_m": [-3, -22, 36, 55], "status": "complete|partial|unreachable"}]
}
```

The `objects` entries are the points of interest. They record what the mission needs: colour, position, and which
region they were seen from. `explored_areas` tells the LLM what has already been covered.

### 2.2 LLM action API (UAV)

This is SPINE's API with exploration made explicit:

| Action | Semantics | Executed by |
| --- | --- | --- |
| `goto(region)` | fly to a known region along graph edges | PCI `pci_to_waypoint` / gbplanner `go_to_waypoint` (planned in voxblox, collision-checked) |
| `explore_area(x_min, y_min, x_max, y_max)` | frontier exploration bounded to a rectangle in world metres. **If no area is given, `explore_full()` is used** | `set_global_bound` plus a trigger, using the existing rectangle pipeline (`scripts/region.py`; grown to contain the robot plus a margin) |
| `explore_full()` | upstream unbounded exploration | `set_global_bound(reset_to_default)` plus a trigger |
| `extend_map(x, y)` | reach toward an unknown target | an `explore_area` over the robot-to-target corridor (target ± margin), then add the closest feasible region |
| `map_region(region)` | look around at a region: fly there and yaw 360° | `goto` plus a yaw sweep (PCI waypoint with yaw) |
| `inspect(object, query)` | VLM question on the front-camera view of an object | `goto` its region, then a VLM call on `/image` |
| `answer(text)` / `clarify(question)` / `replan()` | the same as SPINE | planner |

Rectangle input from an image-based model (VLM): xyxy in BEV pixels, converted with `region.py`. The memory stores world
metres.

### 2.3 Validation (before every executed action)

1. **Graph:** SPINE's `extract_plan` checks: action valid, node exists, reachable by graph search, node type, arguments.
2. **Geometric, LiDAR-based:**
   - a region target must be a free cell in the occupancy grid, with clearance ≥ robot radius + margin;
   - each new edge must pass SPINE's `line_is_free` on the dilated grid;
   - `goto` additionally needs a non-empty collision-checked path from gbplanner `go_to_waypoint` (voxblox, built from LiDAR);
   - an `explore_area` rectangle must lie inside the map extent, and its overlap with already-explored area is reported.
3. **Perception:** a detected box becomes an object node only if it has at least N LiDAR points inside its
   3D box, with a consistent depth.

On failure, the LLM gets SPINE-style feedback text and replans, up to 3 times.

### 2.4 Coloured BEV and box perception

- **Colourizer:** project LiDAR points (`/rmf_owl/lidar/points`) into the front camera (`/image`, 1440 × 1080,
  fx 1108.95, fy 1110.66, cx 729.53, cy 544.99). The camera is at x 0.18 m, z −0.025 m in `base_link`. The result is a
  coloured point cloud.
- **Coloured BEV:** per cell, keep the running mean RGB of coloured points with z ≤ 1.0 m (floor and box tops).
  - The occupancy value is unchanged.
  - The rendered BEV shows free cells in their mean colour, so a cell with a green box is greenish; walls stay black and
    unknown space grey.
  - It is published as `/omniplanner_cmu/bev_image`, plus a colour layer.
- **Box detector:**
  1. HSV colour segmentation on `/image`;
  2. take the coloured LiDAR points inside each blob mask;
  3. compute the 3D centroid and extent;
  4. track across frames;
  5. emit object nodes (`<color>_box_<k>`).

### 2.5 Missions (boxes)

The world variant `maps/cmu_indoor/cmu_indoor_boxes.sdf` places boxes: 0.6 m cubes on the floor, not blocking
corridors. The exact positions and colours are in `maps/cmu_indoor/boxes.json`, which is the ground truth used only by the scorer,
never by the LLM.

The colours are red, green, blue, yellow, gray, orange and purple. Red and gray appear twice, on purpose, to test counting and
disambiguation.

---

## 3. Valid LLM missions

Rules:
- **North (N) is the top of the BEV map,** which is +y; east is +x.
- **A mission must be decidable** from what the UAV can observe: box colours, positions, directions and distances,
  regions, and the map.
- **The answer is checked** against `boxes.json`.

| # | Category | Mission text | Expected `answer` |
| --- | --- | --- | --- |
| 1 | single target | "Find the red boxes." | positions of both red boxes |
| 2 | single target | "Find the blue box and report its position." | (x, y) within 1 m |
| 3 | direction (absolute) | "Find the yellow box located in the north-east of the building." | (x, y); search should start NE |
| 4 | direction (absolute) | "Is there a green box in the southern half? Answer yes/no and where." | yes/no + (x, y) |
| 5 | restricted area | "Explore only the left wing and list every box you find." | list of colours + positions within that wing |
| 6 | relative (from object) | "From the red box, move towards the gray one and find the green box near it." | green box (x, y) |
| 7 | relative (between) | "Find the box located between the blue and the yellow boxes." | colour + (x, y) |
| 8 | relative (nearest) | "Which box is closest to the orange box?" | colour + distance |
| 9 | relative (direction from object) | "Go to the purple box, then find the box directly north of it." | colour + (x, y) |
| 10 | counting | "How many gray boxes are in the building?" | 2 (+ positions) |
| 11 | ordering | "Visit the red, then the blue, then the green box." | visit order + positions |
| 12 | distance | "Find a box within 5 m of the start that is not red." | colour + (x, y) |
| 13 | negation / absence | "Is there a white box anywhere?" | "no" after full exploration (or a bounded search) |
| 14 | room-level | "Find which room contains both a gray and a green box." | region / rect + positions |
| 15 | conditional | "If the blue box is in the west wing, find the yellow box; otherwise find the orange box." | depends on GT |
| 16 | return | "Find the green box and return to the start." | position; end near start |
| 17 | budgeted | "Find the orange box within 3 minutes; if not found, report the explored area." | position or "not found" + explored rect |
| 18 | ambiguous (must clarify) | "Find the box." | `clarify(...)` |
| 19 | ambiguous duplicate | "Go to the red box." (two exist) | `clarify(...)` or both, with positions |
| 20 | image-region | "Explore the region [u1, v1, u2, v2] of the map image and report boxes." | boxes inside the converted rect |

**Invalid missions,** which the LLM should `clarify` or refuse:
- references to things the UAV cannot perceive, such as "the box behind the locked door" or box weight;
- targets outside the map extent;
- direction words without a reference frame for a relative object that does not exist.

**Scoring per mission:**
- success (correct colour, and position error ≤ 1.0 m);
- time and path length;
- explored volume;
- LLM calls and invalid-plan repairs;
- collisions (min clearance);
- whether the bounded search stayed inside its rectangle.

---

## 4. What to reuse, create and modify

### 4.1 Use directly (unmodified, imported from `external/spine/src`)

| Module | Use |
| --- | --- |
| `spine.mapping.graph_util.GraphHandler` | memory graph, JSON (de)serialisation, `path_exists_from_current_loc`, `get_closest_reachable_node` |
| `spine.spine.SPINE` | LLM loop, JSON parsing, plan validation, feedback retries. **Subclassed**: replace `query_llm` (provider-agnostic client) and `extract_plan` (new actions) |
| `spine.spine_util` (`UpdatePromptFormer`, update strings) | update-API messages to the LLM |
| `spine.mapping.frontiers.FrontierExtractor` (`line_is_free`, `pt_is_free`, `filter_costmap`) | geometric edge/region checks, fed by a robot-centred **crop** of our occupancy grid (its expected local-costmap form) |
| `spine.llm_logging` | logs |

Dependencies to add to the sysroot or a venv: `networkx`, `openai` (imported at module load even if another
provider is used), `scipy`, `opencv`.

### 4.2 Copy, then modify (into `src/omniplanner_spine/`, with attribution)

| From `external/spine` | Change |
| --- | --- |
| `src/spine/prompts/base.py`, `api.py` | UAV action API (§2.2); "north is the top of the BEV"; box missions; z / flight height; `explore_area` / `explore_full` advice |
| `src/spine/prompts/examples.py` | in-context examples for box missions in CMU Indoor |
| `ros/spine_ros/scripts/spine_node.py` (ROS 1) | ROS 2 node `spine_uav_node.py`: mission service, receding-horizon executor, interrupt / resume. Logic only; rospy → rclpy |
| `src/spine/viz/viz_ros.py` | ROS 2 `MarkerArray` of the memory graph in RViz |

### 4.3 Create (new)

| File | Purpose |
| --- | --- |
| `src/omniplanner_spine/` (ament_python) | the SPINE UAV package |
| `…/llm_client.py` | provider-agnostic chat client (`config.LLM_PROVIDER`, `LLM_MODEL`, endpoint, temperature) |
| `…/executor.py` | action → gbplanner / PCI services (`pci_to_waypoint`, `go_to_waypoint`, `set_global_bound`, `stop`), completion detection ("No frontier exists", timeout) |
| `…/validator.py` | geometric checks (§2.3) |
| `…/region_builder.py` | region nodes from trajectory keyframes (every ~3 m) and occupancy frontiers; edges via `line_is_free` |
| `src/omniplanner_cmu/scripts/colorize_cloud_node.py` | LiDAR → coloured point cloud |
| `src/omniplanner_cmu/scripts/box_detector_node.py` | colour segmentation + LiDAR support → object detections |
| `scripts/generate_boxes.py` | places boxes in free floor space (seeded), writes `maps/cmu_indoor/boxes.json` and `cmu_indoor_boxes.sdf` |
| `scripts/score_mission.py` | compares the final `answer` and memory with `boxes.json` |
| `missions/cmu_indoor_boxes.json` | the §3 missions with expected answers |
| `tests/` | region / validator / scorer / box-generation tests |

### 4.4 Modify (root only; `external/` stays untouched)

| File | Change |
| --- | --- |
| `config.py` | `MISSION` (text or id), `LLM_*`, `BOX_WORLD`, `COLOR_BEV_Z_MAX_M`, detector thresholds, `SPINE_MAX_REPLANS` |
| `src/omniplanner_cmu/scripts/bev_map_node.py` | add the colour layer (mean RGB per cell) to `/omniplanner_cmu/bev_image` |
| `src/omniplanner_cmu/launch/uav.launch.py` | start the colourizer, the detector and (in mission mode) the SPINE UAV node |
| `scripts/run_demo.py` | mission mode: start the mission instead of a plain trigger; save the memory, the LLM transcript and the score |
| `src/omniplanner_cmu/rviz/uav.rviz` | memory-graph markers |
| `docs/CHANGES_FROM_UPSTREAM.md` | box world, coloured BEV, SPINE reuse and attribution |
| `external.repos` | pin `spine` @ `e776a8a` (done) |

The port (`external/omniplanner`) needs **no change**. The services it already provides are `go_to_waypoint`,
`set_global_bound`, `pci_to_waypoint`, `stop` and homing.

---

## 5. Order of work and checks

1. **Box world and ground truth:** `generate_boxes.py`, the SDF variant, `boxes.json`. Check that boxes render in `/image`, and that the
   LiDAR sees them as occupied cells.
2. **Colourizer and coloured BEV.** Check that a box cell takes on the box colour, and that projection error is ≤ 2 px on a test frame.
3. **Box detector.** Check position error ≤ 0.3 m against `boxes.json` from a scripted fly-by.
4. **Memory, region builder and validator** (offline tests with recorded bags).
5. **LLM loop with a stub or scripted LLM**, so it is deterministic. Then the real provider.
6. **Missions 1–20:** 3 trials each, scored, results in `results/`.

**Risks:**
- LLM latency against sim time: pause sim time or accept the extra wall-clock time, and record which.
- Colourizer timing (camera at about 12 Hz).
- The `use_z_val` quirk in `set_global_bound`, which is handled already.
- Boxes affecting the paper-parity worlds: use a separate world variant, so `cmu_indoor.sdf` stays as is.
