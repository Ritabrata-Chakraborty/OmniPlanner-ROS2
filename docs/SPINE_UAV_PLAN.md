# SPINE-style mission planning for the OmniPlanner UAV

Status: FINAL PLAN (2026-12-01). Phase A and Phase B implemented (scripted-backend end-to-end run; the real LLM run needs credentials). Deviations and measurements: `docs/CHANGES_FROM_UPSTREAM.md` §8.

The goal: a Claude Sonnet 5.5 agent plans box-finding missions for the UAV in CMU Indoor. It decides, the UAV acts, and the
agent decides again. It works from a JSON memory of nodes, the history of its own actions, and a coloured BEV occupancy
map. It controls only **x and y**; only frontier exploration changes the height. Every action is validated against the
LiDAR-built map before OmniPlanner executes it. The agent may restrict exploration to an unknown region it picks; if
it picks none, the whole map is explored.

Conventions:
- **World frame `world`:** x points east and y points north, in metres.
- **BEV image:** north is the top and east is to the right. It covers x −5…131 m and y −32…73 m at 0.1 m/px (1360 × 1050).
  The conversion is `u = (x + 5)/0.1` and `v = (73 − y)/0.1`, implemented in `scripts/region.py`.
- **SPINE's "west to east, south to north"** coordinates are the same as world (x, y). Memory and actions use world metres.

---

## 1. SPINE, checked against the brief

Sources:
- the paper, arXiv 2410.03035 (ICRA 2025);
- the code, `external/spine` (KumarRobotics/spine @ `e776a8a`, BSD-3), unmodified.

| Brief | Verdict | SPINE in fact |
| --- | --- | --- |
| JSON memory | correct | A scene graph (`networkx` ↔ JSON) holds `regions` (places, `coords`), `objects` (points of interest + attributes), `region_connections` (traversable), `object_connections` (visible-from) and `robot_location`. Updates arrive through an update API (`prompts/api.py`, `mapping/graph_util.py`). |
| LLM decides an action | correct | JSON `{primary_goal, relevant_graph, reasoning, plan}` over `goto / map_region / extend_map / explore_region / inspect / replan / answer / clarify`, run receding-horizon: execute until something new is found, then replan. |
| validated against LiDAR | partly | Graph checks (node exists, reachable, right type, arguments parse) give text feedback with ≤3 retries (`spine.py::extract_plan`). Geometric checks use a **2D costmap from LiDAR** (`frontiers.py::line_is_free`, dilated). They do not use the raw point cloud. |
| needs a BEV of the whole map | **not correct** | SPINE is built for incomplete maps. It grows the graph online (`extend_map`, `explore_region`) from a local costmap, starting from an empty or partial prior graph. |
| own nodes: places and points of interest with information | correct | Region nodes are places. Object nodes carry attributes from detection, VLM `inspect` and region classification. |

**What the brief missed:**
- the replan-on-discovery loop;
- feedback-driven repair of invalid plans;
- an LLM choosing detector classes (`class_llm.py`);
- VLM inspect and region classification;
- `answer` and `clarify` as ending actions, and an interrupt service;
- SPINE being ROS 1 and Jackal-specific (`move_base`).

**How this design differs from SPINE:**
1. **Stateless calls instead of a chat history.** Each step is a fresh call with **zero prior context**. Continuity comes only from the
   memory JSON, the action-history JSON and the current BEV, which the code sends every time.
2. **One action per step,** not a whole plan list.
3. **Exploration is delegated to OmniPlanner** (rectangle-bounded or full) instead of SPINE's local-costmap frontiers.

---

## 2. Loop

```
config.py MISSION ─► mission_node (ROS 2, src/omniplanner_spine)
                       │ step k:
                       │  1. snapshot: BEV PNG (coloured occupancy, north up, metre grid, robot, nodes)
                       │               memory.json, actions.json, robot pose (x, y, z, yaw), last result
                       │  2. llm_client.decide(snapshot)  ── fresh Claude Code agent in a terminal, no history
                       │  3. validator.check(action)      ── graph + occupancy/voxblox (LiDAR) checks
                       │        invalid → same snapshot + feedback text, ≤ 3 attempts
                       │  4. executor.run(action)         ── gbplanner / PCI services; only exploration changes z
                       │  5. memory.update(detections, regions, notes, result)
                       └─ until answer / clarify / step or time budget
```

### 2.1 LLM client (`src/omniplanner_spine/omniplanner_spine/llm_client.py`)

- **Agent:** each step starts a new `claude -p` process (Claude Code CLI) with `claude-sonnet-5-5` at medium effort. No API
  key or SDK is used.
- **Live terminal:** the agent runs inside a terminal window (`agent_terminal.py`, xterm or gnome-terminal) that shows the
  prompt, the streamed output and the result. Closing the window ends the mission. The same text is in
  `results/<run>/llm/agent_live.log`.
- **Zero prior context:** one user message (BEV PNG, then mission, memory, action history, pose and last result or feedback).
  The agent has no tools, no settings, no CLAUDE.md (project or global), no skills, plugins, hooks or MCP servers, no saved
  session, an empty working directory and a minimal environment. Claude Code itself still adds a short environment note
  (platform, date, working directory, account email).
- **Billing:** only a claude.ai login is accepted; API-key variables are not passed on. The agent is killed if its stream
  reports an API key or paid extra usage, and no agent is started once plan usage reaches `LLM_MAX_PLAN_UTILIZATION`.
- **Backends:** `config.LLM_BACKEND` = `"claude_code"` or `"scripted"` (a JSON list of actions, for tests).
- **Logging:** `results/<run>/llm/step_<k>.json`, `step_<k>.png` and the raw `step_<k>_<attempt>.stream.jsonl`.

### 2.2 Action schema (structured output; x and y only)

```json
{
  "reasoning": "string (brief)",
  "action": "goto_xy | explore_area | explore_full | look_around | answer | clarify",
  "x": 0.0, "y": 0.0,
  "rect_world_m": [x_min, y_min, x_max, y_max],
  "answer": "string", "question": "string",
  "notes": [{"node": "string", "note": "string"}]
}
```

| Action | Execution (goto and look_around hold the height h' at which the last exploration ended) |
| --- | --- |
| `goto_xy(x, y)` | PCI `pci_to_waypoint` with `(x, y, h')`. PCI does **not** collision-check this request, so the validator must pass first |
| `explore_area(rect)` | `/gbplanner/set_global_bound` (via `region.py`, grown to contain the robot plus a margin, with the z quirk handled), then trigger PCI; done when "No frontier exists" or the step timeout hits |
| `explore_full()` | `set_global_bound(reset_to_default)` and trigger; this is the default when no area is chosen |
| `look_around()` | yaw sweep in place (PCI `rotate_180_deg` ×2, or waypoints with yaw), for detections |
| `answer` / `clarify` | end the mission and record the text |
| `notes` | attach free-text information to memory nodes (points of interest or regions) |

### 2.3 Validation

1. **Schema:** structured output guarantees the shape; the code also checks the numeric ranges.
2. **Map extent:** `(x, y)` or the rectangle must lie inside the BEV extent.
3. **Occupancy (LiDAR):** the goal cell must be free, with clearance ≥ 0.6 m (body radius 0.25 m plus margin), on the
   dilated occupancy grid. Unknown cells are rejected for `goto_xy`, which is told to use `explore_area`.
4. **Path:** `/gbplanner/go_to_waypoint` with `check_collision=true` must return a non-empty path. This is planned in voxblox,
   which is built from LiDAR.
5. **Memory consistency:** a referenced node must exist. A rectangle that overlaps an area already marked `complete` by more
   than 80% gets a warning in the feedback.

On failure, the same snapshot is sent again with SPINE-style feedback: what failed, the nearest free reachable point, and
the nearest known region. At most 3 attempts are made; after that the step is recorded as `invalid` and the loop continues.

### 2.4 Memory (`results/<run>/memory/step_<k>.json`, SPINE schema extended)

```json
{
  "frame": "world: x east, y north, metres. BEV: north is up",
  "robot": {"x": 0, "y": 0, "z": 1.5, "yaw": 0, "region": "region_3"},
  "regions": [{"name": "region_3", "coords": [x, y], "kind": "visited|frontier|explored_area_centre", "notes": []}],
  "objects": [{"name": "red_box_1", "coords": [x, y], "z": 0.3, "color": "red", "class": "box",
               "size_m": [0.6, 0.6, 0.6], "lidar_support_points": 0, "confidence": 0.0,
               "first_seen_step": 0, "seen_from": ["region_3"], "notes": []}],
  "region_connections": [["region_2", "region_3"]],
  "object_connections": [["red_box_1", "region_3"]],
  "explored_areas": [{"rect_world_m": [..], "status": "complete|partial|timeout"}]
}
```

Actions history (`actions.json`): each entry has the step, action, arguments, validation result, execution result,
duration, distance and newly found nodes.

Nodes:
- **Region nodes** are where the UAV moved to: one per executed waypoint, plus trajectory keyframes every 3 m.
  Edges are added where `line_is_free` holds on the dilated grid.
- **Object nodes** are boxes the detector found that have LiDAR support. The LLM can attach `notes` to any node, for
  example "gray box seen east of corridor; green expected nearby".

### 2.5 Perception and the coloured BEV

- **Colourizer:** project LiDAR (`/rmf_owl/lidar/points`) into the front camera (`/image`, 1440 × 1080,
  fx 1108.95, fy 1110.66, cx 729.53, cy 544.99). The camera is at (0.18, 0, −0.025) m in `base_link`, looking along +x.
  The result is published as a coloured cloud.
- **Coloured BEV:**
  - Per cell, keep the running mean RGB of coloured points with z ≤ 1.0 m, so floor and box tops are averaged and a box cell turns greenish or reddish.
  - Occupancy is unchanged. Rendering shows free cells in their mean colour, walls black and unknown space grey.
  - The LLM receives the image with a 10 m grid labelled in metres, an "N ↑" marker, the robot and the memory nodes drawn on it.
- **Box detector:**
  1. HSV segmentation on `/image`;
  2. take the coloured LiDAR points inside each mask;
  3. compute the 3D centroid and size;
  4. accept only with ≥ 30 supporting points;
  5. track and associate by colour + distance < 1 m;
  6. publish detections (JSON on `/omniplanner_spine/detections`).

### 2.6 Box world and ground truth

- `scripts/generate_boxes.py` (seeded) places 0.6 m boxes on free floor:
  - at least 1.2 m from walls, at least 2 m apart;
  - never narrowing a corridor below 1.5 m;
  - spread across the wings.
- Colours: red ×2, gray ×2, and one each of green, blue, yellow, orange and purple (9 boxes).
- It writes `maps/cmu_indoor/boxes.json` (exact positions and colours, the ground truth that is **never sent to the LLM**) and
  `maps/cmu_indoor/cmu_indoor_boxes.sdf`. That file is `cmu_indoor.sdf` plus the box models; `cmu_indoor.sdf` itself stays as it is.
- `config.MAPS["cmu_indoor_boxes"]` selects it.
- A 3D render of the world with boxes, `results/<run>/world_3d.png`, is produced **before** LLM planning starts.

---

## 3. Valid missions (north = top of the BEV = +y; east = +x)

Missions live in `missions/cmu_indoor_boxes.json` as `{id, text, expected}`, where `expected` comes from `boxes.json`.

| # | Category | Mission text | Expected `answer` |
| --- | --- | --- | --- |
| 1 | single | "Find the red boxes." | both red positions |
| 2 | single | "Find the blue box and report its position." | (x, y) within 1 m |
| 3 | absolute direction | "Find the yellow box located in the north-east part of the building." | (x, y) |
| 4 | absolute direction | "Is there a green box in the southern half? Answer yes/no and where." | yes/no + (x, y) |
| 5 | restricted area | "Explore only the left wing and list every box you find." | colours + positions in that wing |
| 6 | relative chain | "From the red box, move towards the gray one and find the green box near it." | green (x, y) |
| 7 | between | "Find the box located between the blue and the yellow boxes." | colour + (x, y) |
| 8 | nearest | "Which box is closest to the orange box?" | colour + distance |
| 9 | direction from object | "Go to the purple box, then find the box directly north of it." | colour + (x, y) |
| 10 | counting | "How many gray boxes are in the building?" | 2 + positions |
| 11 | ordering | "Visit the red, then the blue, then the green box." | visit order + positions |
| 12 | distance | "Find a box within 5 m of the start that is not red." | colour + (x, y) |
| 13 | absence | "Is there a white box anywhere?" | "no" after full exploration |
| 14 | co-location | "Find the area that contains both a gray and a green box." | rect + positions |
| 15 | conditional | "If the blue box is in the west wing, find the yellow box; otherwise the orange one." | depends on the ground truth |
| 16 | return | "Find the green box and return to the start." | position; ends near the start |
| 17 | budget | "Find the orange box within 3 minutes; if not found, report the explored area." | position or "not found" + rect |
| 18 | ambiguous | "Find the box." | `clarify` |
| 19 | ambiguous duplicate | "Go to the red box." (two exist) | `clarify`, or both with positions |
| 20 | image region | "Explore the region [u1, v1, u2, v2] of the map image and report boxes." | boxes inside the converted rect |

**Invalid missions,** which must end in `clarify`:
- properties the UAV can't perceive (weight, contents);
- targets outside the map;
- relative references to objects that don't exist.

**Score:**
- success: correct colour, and position error ≤ 1.0 m;
- time and path length;
- explored volume;
- steps, LLM calls and invalid attempts;
- minimum wall clearance and minimum z;
- for missions 5 and 20: whether the run stayed inside the rectangle.

---

## 4. Reuse, copy, create and modify

### 4.1 Reuse unmodified (import `external/spine/src/spine`)

| Module | Use |
| --- | --- |
| `spine.mapping.graph_util.GraphHandler` | memory graph storage, JSON (de)serialisation, `contains_node`, `path_exists_from_current_loc`, `get_closest_reachable_node` (validator feedback) |
| `spine.mapping.frontiers.FrontierExtractor.line_is_free` / `pt_is_free` / `filter_costmap` | edge and goal checks on a robot-centred crop of our occupancy grid |
| `spine.llm_logging` | log formatting |

`spine.spine` imports `openai` at module load, so it is **not** imported. Its feedback wording and its validation order
are reproduced in `validator.py`, with attribution.

### 4.2 Copy, then modify (into `src/omniplanner_spine/`, BSD-3 attribution kept)

| Source | Change |
| --- | --- |
| `prompts/base.py` (system instructions, advice) | rewritten for: one action per step, x/y-only control, the action table above, north-up BEV, box missions, stateless memory |
| `spine.py::extract_plan` feedback texts | adapted for the new actions and geometric reasons |
| `ros/spine_ros/scripts/spine_node.py` | logic reference for the ROS 2 `mission_node.py` (mission service, interrupt, step loop) |

### 4.3 Create

| Path | Purpose |
| --- | --- |
| `src/omniplanner_spine/` (ament_python): `llm_client.py`, `prompts.py`, `memory.py`, `validator.py`, `executor.py`, `mission_node.py` | the loop above |
| `src/omniplanner_cmu/scripts/colorize_cloud_node.py`, `box_detector_node.py` | perception |
| `scripts/generate_boxes.py`, `scripts/render_world_3d.py`, `scripts/score_mission.py` | world, 3D preview, scoring |
| `maps/cmu_indoor/boxes.json`, `cmu_indoor_boxes.sdf`; `missions/cmu_indoor_boxes.json` | data |
| `tests/test_{boxes,validator,memory,llm_client_scripted,score}.py` | deterministic tests (no network) |

### 4.4 Modify (root only; `external/` is untouched)

- `config.py`:
  - `MAPS["cmu_indoor_boxes"]`;
  - `MISSION_ID` / `MISSION_TEXT`, `LLM_BACKEND`, `LLM_MODEL = "claude-sonnet-5-5"`, `LLM_EFFORT = "medium"`;
  - `MAX_STEPS`, `STEP_TIMEOUT_S`, `GOAL_CLEARANCE_M`, `COLOR_BEV_Z_MAX_M`;
  - the detector thresholds.
- `bev_map_node.py`: colour layer and the annotated LLM image.
- `uav.launch.py`: the new nodes; the mission node only in mission mode.
- `run_demo.py`: mission mode (3D world render, then the mission loop instead of the plain trigger); score at the end.
- `uav.rviz`: memory-node markers.
- `docs/CHANGES_FROM_UPSTREAM.md`, `CLAUDE.md`.
- Dependencies: `networkx`, `scipy`, installed into `.runtime/pydeps` (on `PYTHONPATH` through `with_jazzy.sh`).

The port needs no changes. It already provides `pci_to_waypoint`, `go_to_waypoint`, `set_global_bound`, `stop` and the
rotation services.

---

## 5. Risks

- **Planning time on the wall clock.** LLM latency (seconds) passes while sim time runs. The UAV hovers in place, and the loop records sim and wall time per step.
- **Plan limits.** The agent uses the claude.ai plan quota; at the limit the mission stops.
- **Camera rate.** The camera runs at about 12 Hz, so colourizer timing uses the nearest image stamp within 100 ms.
- **`pci_to_waypoint` has no collision check,** so the validator gate is mandatory.

## 6. Phases

- **A. Box world, perception, coloured BEV and 3D preview.** Verified by:
  - boxes visible in `/image`;
  - box cells coloured in the BEV;
  - detector error ≤ 0.3 m against `boxes.json` on a scripted fly-by.
- **B. SPINE UAV loop.** Verified by:
  - unit tests;
  - an end-to-end sim run with the scripted backend (goto → explore_area → answer), with memory and actions written and scored;
  - one real Sonnet 5.5 mission.

## 7. Revision 2: unknown environments, general objects, verified answers (PROPOSED 2026-12-02)

Assumptions: no prior map; objects of any kind, at any height, possibly inside closed spaces; no interaction with the environment;
missions may be vague, incomplete or wrong. Ground truth is for scoring only. The port stays unmodified except the camera far clip
(port simulation file, approved).

### 7.1 Remove what the system currently knows in advance

| Prior knowledge today | Replace with |
| --- | --- |
| Map size in the system prompt, validator and BEV (x -5..131, y -32..73) | Map frame anchored at the start; BEV cropped to the mapped area plus 10 m, extent stated per step. The simulator may keep a large internal grid |
| Seven box colours, 0.6 m size, box top 0.45-0.75 m, known floor height | Open-vocabulary classes chosen per mission; 3D boxes of any size; floor estimated from the map |
| "left wing", "building", "x below 36" wording | Directions only relative to the start, to north, or to seen nodes; a region word is resolved when the map shows it |

### 7.2 Mission decomposition (restores SPINE's plan)

One agent call at the start, and again when a premise breaks, returns a task graph stored in `memory["mission"]`:

```json
{"interpretation": "...", "assumptions": ["..."], "problems": ["..."], "verdict": "ok | ambiguous | invalid",
 "quantity": "one | all | n",
 "targets": [{"id": "t1", "description": "green box", "classes": ["box"], "attributes": {"color": "green"},
              "relation": {"type": "near", "to": "t0"}, "cues": ["near the gray box"]}],
 "subtasks": [{"id": "s1", "kind": "find | go | compare | count | visit | report", "target": "t1", "after": ["s0"],
               "done_when": "t1 verified", "status": "open | done | failed | impossible", "evidence": []}],
 "answer_when": "s1 done"}
```

- Code checks the graph: ids exist, no cycles, every target used, `answer_when` reachable. Feedback and up to 3 repairs.
- Each later step names the subtask it serves. Code, not the LLM, marks a subtask done, from verified nodes and robot motion.
- Vague mission: state the assumption and continue if a wrong guess is cheap; otherwise `clarify`. Wrong mission: `invalid` only
  for contradictions or unobservable properties. An unseen landmark ("the piano") is not invalid until the search has failed.

### 7.3 Choosing where to explore (from cues, not from a known layout)

- Frontiers come only from the live map: clusters of free cells next to unknown cells, each with position, width, direction,
  distance and whether a path exists.
- Each frontier also stores what the camera saw there: detected objects, one image crop and a one-line description.
- The agent ranks frontiers by mission cues (direction words, landmarks, related objects), then size, then distance, and picks
  `explore_frontier(id)` or `explore_area(rect)`. `explore_full` only if there is no cue. The choice and the cue are logged.
- Image crops of at most 4 frontiers per step go to the agent, to limit plan usage.

### 7.4 Perception

- No LLM per frame and none per map update. A local open-vocabulary detector (RTX 3060, 6 GB) at 1-2 Hz with the classes of §7.2;
  first choice YOLO-World, fallback Grounding DINO tiny. Measure GPU memory next to Gazebo before adopting.
- 3D: depth from the LiDAR points inside the detection; node position, size and height. Colour comes from the pixels.
- Node states: `candidate` -> `verified` or `rejected`. No point-count threshold decides. Only `verified` nodes may be in an answer.
- **Verify (always):** choose a free viewpoint 2-3 m away with line of sight, fly there, face the object, send the camera image and
  crop to a fresh agent: "is this <description>? yes / no / unsure, with evidence". `unsure` -> one other viewpoint, then `rejected`
  with the reason kept.
- Seen map: cells the camera has viewed within 6 m, kept apart from cells the LiDAR has mapped. "Not found" needs seen, not mapped.
- Closed spaces: cupboards, drawers and closed doors become nodes with `content: unknown`. The answer says what could not be checked.

### 7.5 Stopping exploration

Today `Executor.explore` stops only on no frontier, stalled volume or timeout; it never looks at detections. Add: stop when a
candidate for an open target appears, then verify. Verified and quantity `one` -> subtask done. Rejected -> mark it, resume.
Quantity `all` or `n` -> continue until the count is reached or the search is exhausted.

### 7.6 Deciding solved, not found, stuck or invalid (no time budget)

The agent proposes a verdict; code accepts it only with evidence, else returns feedback.

| Verdict | Accepted when |
| --- | --- |
| `solved` | every required subtask is done and every reported item is a verified node |
| `not_found` | no reachable frontier is left and the camera has seen >= 95% of the reachable free area; unverifiable places are listed |
| `invalid` | a contradiction in the mission, an unobservable property, or a required reference that is `not_found` |
| `stuck` | 3 different actions in a row gave no new map, no new node and no subtask progress, and no untried reachable frontier remains |
| `clarify` | two readings lead to different answers and the map cannot decide |

- Confidence is computed from evidence (views, verification result, seen fraction) and reported; it is not a number the LLM invents.
- Time and step limits become `None`. Safety stops stay: no-motion watchdog per action, simulator failure, plan-usage guard.

### 7.7 Following the path closely

Measured: no confirmed crash in the two runs analysed, but dips to z 0.17, 0.23, 0.32 m (`20261202_025609_uav`) and 0.06 m
(`20261202_030716_uav`), all while descending at 0.2-0.8 m/s. An earlier Phase A run did fall. Contact is not recorded today.

1. Measure first: contact sensor events, commanded path, cross-track and height error, minimum clearance, all in `summary.json`.
2. New root follower (`src/omniplanner_cmu`, port follower off through its `controller` argument): track the full path PCI publishes,
   not only its moving carrot point (PCI publishes both); velocity along the path tangent plus cross-track and height correction at
   50 Hz; slow down with curvature and error; descent limit 0.5 m/s.
3. LiDAR guard: limit speed so that the stopping distance stays below the clearance; stop descending below 0.5 m above ground.
4. Upstream parameters to test through `config.py`: `yaw_tangent_correction: true` and `path_safety_enhance_enable: true` (pushes
   paths away from obstacles). Both are false in the cave config, and the planner ignores the second unless the first is true.
Accept if over 5 runs: no contact, p95 cross-track <= 0.25 m, p95 height error <= 0.15 m, min z >= 0.4 m.

### 7.8 LiDAR facing forward

Possible without touching the port: crop `/rmf_owl/lidar/points` to a sector in a root node, pass it as `pointcloud_topic`, and set
`SensorParams.OS064.fov` through `PARAM_OVERRIDES` (upstream supports partial fields of view). The camera sees 66 x 52 deg, the LiDAR
360 x 90 deg. `keep_leaf_yaw_only: true` already points the UAV along each leg; only the last waypoint
has a free heading, chosen for gain.

| Option | Map | Safety | Camera match |
| --- | --- | --- | --- |
| A. 360 deg LiDAR + seen map (recommended) | fast | full | through the seen map |
| B. forward map, 360 deg kept for the guard | slower | full (guard only) | exact |
| C. forward only | slower | blind to sides and rear | exact |

Build the crop as a config setting and compare A and B over 3 runs each.

### 7.9 Smaller fixes

- Light: replace the sun by uniform ambient light; camera far clip 20 -> 60 m (port simulation file). Retune the colour ranges.
- Window blockers gray in both world files. `world_3d.png` uses the mesh materials (orange pillars, gray furniture).
- Memory: a new region node only if none is within 4 m; short ids; compact rows. Target <= 9k tokens at step 7.
- Answer schema: `answer_items: [{node, x, y, z}]` plus free text. The scorer reads the items; text is for people.

### 7.10 Order

| Phase | Content | Gate |
| --- | --- | --- |
| C | 7.9 fixes | no light patches in the test views; scorer passes the recorded purple answer; memory size target |
| D | 7.7 follower and guard | its acceptance numbers |
| E | 7.4, 7.5 perception, verify, early stop | 9 boxes found, no false node verified; stops on first match |
| F | 7.1-7.3, 7.6 decomposition, frontiers, verdicts | unit tests on 24 recorded missions (decomposition only), then 3 live missions |
| G | 7.8 comparison | A against B over 3 runs |
| H | other objects at several heights, one closed room; all missions x 3 (later) | report |
