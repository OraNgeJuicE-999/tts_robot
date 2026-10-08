# tts_robot

Robot navigation simulation for an Ackermann-steered rover ("JetRacer" /
NVIDIA Leatherback) driving an office scene in Isaac Sim, controlled by a
custom ROS2 stack: an A* global planner feeding a Dynamic Window Approach
(DWA) local planner, localized with `slam_toolbox`/AMCL, optionally driven
by spoken commands through a separate voice/VLM service.

```
 speech ──▶ dog-client (external) ──▶ HTTP bridge :8090 ──▶ dog_bridge_adapter ──▶ /robot_command
                                                                                         │
                                                                                         ▼
                                                                                    goal_bridge
                                                                                         │
                                                                                         ▼
                                              /goal_pose ──▶ a_star_planner ──▶ /plan ──▶ dwa_controller ──▶ /ackermann_cmd
                                                                                         ▲
                                                          /scan, /tf, /map ──────────────┘
                                                          (Isaac Sim + slam_toolbox/AMCL)
```

Everything downstream of `/robot_command` also works standalone, without
the voice stack: drive with `teleop_keyboard`, send a `2D Goal Pose` in
RViz, or publish a named course (see [Running it](#running-it) below).

## Repository layout

| Path | What it is |
|---|---|
| `ttsnav_ws/` | The ROS2 (Jazzy) workspace — the actual navigation stack. See below. |
| `jetracer/jetracer.usda` | Main Isaac Sim stage: the office scene + robot payload, sensors, ROS2 OmniGraph wiring. Primary scene used for real navigation runs. |
| `jetracer/payloads/` | USD payload layers referenced by `jetracer.usda` (robot body, materials, physics). |
| `jetracer.xacro` / `jetracer.urdf` | The original custom JetRacer robot description. `robot_state_publisher` still loads the `.urdf`; the simulated body itself is the NVIDIA Leatherback sample asset, not this xacro's geometry (kept for reference/TF tree structure). |
| `Office1.usdc` | The office building model referenced into `jetracer.usda`. |
| `tester.usd` | A smaller, simplified test environment (open corridor + a few obstacles) used for isolating navigation/DWA bugs away from the full office scene's complexity. |
| `maps/` | Saved occupancy grids (`.pgm`/`.yaml`) for `nav2_map_server`: `office01` (current default, built from the office scene) and `tester` (built from `tester.usd`), plus older `office1_*` snapshots from earlier mapping passes. |
| `slam_config/` | `slam_toolbox` parameters (`mapper_params_online_async.yaml`) used while mapping. |
| `textures/` | Texture assets referenced by the USD scenes. |
| `docs/jetracer-measurements.html` | Physical reference measurements for the original JetRacer. |
| `dog-client 1/`, `dog-client-f24ab78/` | Local copies of a separate, external repo (the "Inspection Dog Client") that owns the voice pipeline: mic capture → VAD → ASR → VLM-issued commands, exposed over a local HTTP bridge on `:8090`. Not part of this project's own codebase — see [Voice/VLM integration](#voicevlm-integration). |
| `mapping_full_course*/`, `mapping_test*/`, `office_items/`, `jetracer_clean/`, `leatherback_test.usd`, `anim_test/`, `bench_bresenham.py`, `motion_pedestrian_spawn.py`, `agent_methods.txt` | Scratch/experiment scenes and one-off scripts from earlier debugging sessions — not part of the active pipeline. |
| `build/`, `install/`, `log/` | colcon build output (gitignored). |

## The ROS2 package — `ttsnav_ws/src/jetracer_navigation`

### Nodes (`jetracer_navigation/`)

| Node | Role |
|---|---|
| `a_star_planner.py` (+ `a_star.py`, `planner.py`) | Global planner. On a new `/goal_pose`, A*-searches the loaded `/map` and publishes a `nav_msgs/Path` on `/plan`. `planner.py` is a generic template-method base class; `a_star.py` is the concrete search, kept ROS-free and independently testable. |
| `dwa_controller.py` (+ `dwa.py`, `utils.py`, `primitives.py`) | Local planner. Follows `/plan` while reacting to live `/scan` obstacles, publishing `AckermannDriveStamped` on `ackermann_cmd`. Runs a genuine Dynamic Window Approach (sampled `(v, steer)` candidates scored by clearance/heading/velocity/path-alignment cost) with a bounded backup-recovery behavior for when no forward candidate is valid, plus an escalating "find any escape direction" fallback if backup itself keeps failing. `dwa.py`/`utils.py`/`primitives.py` hold the pure search/kinematics/data-structure logic with no ROS imports, so they're testable standalone; `dwa_controller.py` is the only ROS2 wrapper around them. Publishes `/dwa_local_map` (the local costmap) and `/dwa_candidates` (a `MarkerArray` of every sampled trajectory, colored by outcome) for live debugging in RViz. |
| `goal_bridge.py` | Turns named-location commands into `/goal_pose`. Subscribes `/robot_command` (JSON: `{"command_name": "navigate", "parameters": {"destination": "TOP_LEFT"}}` or a course name), looks names up via `locations.py`/`config/locations.json`, and walks multi-waypoint courses (`"survey"`, `"full_survey"`) one leg at a time as `/goal_reached` fires. |
| `locations.py` | Loads/looks up named waypoints from `config/locations.json`. |
| `teleop_keyboard.py` | Manual `wasd`-style keyboard driving, publishing directly to `/ackermann_cmd`. |
| `set_initial_pose.py` | One-shot script that reads ground-truth `/odom` and publishes it to `/initialpose`, so AMCL starts from the real position instead of a manual RViz click. |
| `vlm_bridge.py` / `vlm_client.py` | A direct ROS2↔VLM-backend bridge (transcript → parsed command), calling the same remote FastAPI server the dog-client talks to. Currently overlaps with the dog-client's own transcript→command path — see [Voice/VLM integration](#voicevlm-integration). |
| `dog_bridge_adapter.py` / `dog_bridge_client.py` | The ROS2-side integration with the external dog-client's local HTTP bridge (`:8090`). `dog_bridge_client.py` is a plain HTTP client (no ROS imports); `dog_bridge_adapter.py` polls it for navigation commands, translates them onto `/robot_command`, reports `/goal_reached` back as arrival/failure, and forwards camera frames for VLM analysis. See [Voice/VLM integration](#voicevlm-integration). |
| `nav_node.py` | Empty scaffold ("Hi from jetracer_navigation"), not wired into any launch file. |

### Launch files (`launch/`)

| File | Brings up |
|---|---|
| `mapping_launch.py` | `pointcloud_to_laserscan` + `slam_toolbox` (online async) — for building a new map. No `map_server`/`amcl`. |
| `bringup_launch.py` | `robot_state_publisher`, `map_server` (defaults to `maps/office01.yaml`), `amcl`, `pointcloud_to_laserscan` — localization against an existing map. |
| `navigation_launch.py` | `a_star_planner` + `dwa_controller` only. |
| `control_launch.py` | `a_star_planner` + `dwa_controller` + `goal_bridge` + `vlm_bridge`. |
| `full_launch.py` | `bringup_launch.py` + `control_launch.py` + RViz (`rviz/leatherback.rviz`) — the normal way to run the full office-scene stack in one command. |
| `tester_full_launch.py` | Same as `full_launch.py`, but overrides the map to `maps/tester.yaml` and RViz to `rviz/dwa_tester.rviz` — for testing against `tester.usd`. |

### RViz configs (`rviz/`)

`leatherback.rviz` (office scene, default), `dwa_tester.rviz` (tester scene),
`jetracer_nav.rviz`, `jetracer_ground_truth_office.rviz`.

## Voice/VLM integration

Voice control is split across two independently-deployed programs that
only agree on an HTTP contract, deliberately never sharing Python code:

- **The dog-client** (`dog-client 1/`, `dog-client-f24ab78/`) — an external
  project (not part of this repo's own design) that owns the microphone:
  ALSA capture → WebRTC VAD → ASR → a remote VLM/ASR backend that parses
  the transcript into a structured command. It exposes that command over a
  local FastAPI bridge on `127.0.0.1:8090` for an "independent navigation
  program" to poll — that program is us.
- **`dog_bridge_client.py` / `dog_bridge_adapter.py`** (this repo) — poll
  `:8090` for a pending navigation target, translate it onto
  `/robot_command` (which `goal_bridge.py` turns into a `/goal_pose`),
  and report arrival/failure back once `/goal_reached` fires. Also
  forwards periodic camera frames for VLM image analysis while a
  navigation command is active.

The dog-client's command vocabulary is currently just the four map
corners (`TOP_LEFT`/`TOP_RIGHT`/`BOTTOM_LEFT`/`BOTTOM_RIGHT`); the richer
named waypoints and multi-leg courses in `config/locations.json` are only
reachable directly via `/robot_command`, not yet through voice.

## Running it

All commands assume `cd ttsnav_ws && colcon build && source install/setup.bash` first.

**Build a new map** (drive around with `teleop_keyboard`, then save):
```bash
ros2 launch jetracer_navigation mapping_launch.py
ros2 run jetracer_navigation teleop_keyboard
ros2 run nav2_map_server map_saver_cli -f ~/tts_robot/maps/<name>
```

**Full stack against the office scene** (`jetracer.usda`, map `office01`):
```bash
ros2 launch jetracer_navigation full_launch.py
```

**Full stack against the small test scene** (`tester.usd`, map `tester`):
```bash
ros2 launch jetracer_navigation tester_full_launch.py
```

Then, in RViz, set a `2D Pose Estimate` if AMCL hasn't localized yet, and
either click `2D Goal Pose`, or drive by name/course over `/robot_command`:
```bash
ros2 topic pub --once /robot_command std_msgs/msg/String \
  "{data: '{\"command_name\": \"navigate\", \"parameters\": {\"destination\": \"TOP_LEFT\"}}'}"

ros2 topic pub --once /robot_command std_msgs/msg/String "{data: '{\"command_name\": \"survey\"}'}"
```

**Voice control**: start the dog-client separately (its own venv, see its
own README), then bring up `dog_bridge_adapter` alongside the stack above:
```bash
ros2 run jetracer_navigation dog_bridge_adapter
```
