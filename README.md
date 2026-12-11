# tts_robot

Simulated **factory inspection robot** in NVIDIA Isaac Sim, driven by a custom ROS 2 (Jazzy)
navigation stack. You tell it, by typing or speaking, which rooms to inspect. An AI server's
language model turns the sentence into a list of rooms, the robot drives to each room and sweeps
it, and a vision-language model (VLM) checks the camera frames for incidents (fire, smoke,
toppled equipment, fallen objects, liquid on the floor).

There are **two robot versions** in the same 12-room factory, sharing one navigation stack, one
map and one room list:

| | **Car** | **Robot dog** |
|---|---|---|
| Robot | NVIDIA Leatherback (Ackermann car, stands in for the JetRacer) | Boston Dynamics Spot (walking policy) |
| Isaac scene | `jetracer/factory.usda` | `jetracer/factory_dog.usda` |
| Run guide | **[docs/03_RUN_CAR.md](docs/03_RUN_CAR.md)** | **[docs/04_RUN_DOG.md](docs/04_RUN_DOG.md)** |
| Scripts | `start_car_*.sh`, `start_inspection_demo.sh car`, `run_test_car.py` | `start_dog_*.sh`, `start_inspection_demo.sh dog`, `run_test_dog.py` |

## Guides (read in order)

| | Guide | What it covers |
|---|---|---|
| 1 | [docs/01_SETUP.md](docs/01_SETUP.md) | Install: ROS 2 packages, Isaac Sim, building the workspace, the dog-client |
| 2 | [docs/02_BUILD_A_MAP.md](docs/02_BUILD_A_MAP.md) | Building a new factory map with SLAM and pinning the rooms on it (only needed if the layout changes) |
| 3 | [docs/03_RUN_CAR.md](docs/03_RUN_CAR.md) | Running the car: one terminal, or separate terminals with RViz + the dog-client adapter, commands, remote control |
| 4 | [docs/04_RUN_DOG.md](docs/04_RUN_DOG.md) | The same for the robot dog, and what is different about it |
| 5 | [docs/05_INSPECTION_DEMO.md](docs/05_INSPECTION_DEMO.md) | The web UI demo: sentence → rooms swept → live VLM results, screen recording |
| 6 | [docs/06_ISAAC_MCP.md](docs/06_ISAAC_MCP.md) | Optional: letting Claude Code control Isaac Sim through MCP |
| | [docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md) | Known issues and fixes |

**Quick start (car)**, after setup: open `jetracer/factory.usda` in Isaac Sim and press Play, then

```bash
~/tts_robot/start_car_nav.sh                         # map, localization, navigation, RViz
ros2 run jetracer_navigation set_initial_pose        # second terminal: localize at START
ros2 topic pub --once /robot_command std_msgs/msg/String \
  "{data: '{\"command_name\": \"sweep\", \"parameters\": {\"rooms\": [\"warehouse\"]}}'}"
```

(The second terminal needs `source /opt/ros/jazzy/setup.bash && source ~/tts_robot/ttsnav_ws/install/setup.bash` first.)

## How it fits together

```
 typed / spoken sentence
        │
        ▼
 inspection UI :8095  or  dog_bridge_adapter ◀──▶ dog-client :8090 ◀──▶ AI server (language model, VLM)
        │                     (one room at a time; camera frames go back for VLM analysis)
        ▼
 robot_client ──HTTP :8000──▶ robot_server ──┐
 RViz 2D Goal Pose / ros2 topic pub ─────────┼──▶ /robot_command ──▶ goal_bridge ──/goal_pose──▶ a_star_planner
                                             │                       (room names,            │ /plan
                                             │                        courses, sweeps)       ▼
 Isaac Sim (car or dog) ◀──── /ackermann_cmd ──────────────────────────────────────── dwa_controller
        │                                                                                    ▲
        └── /point_cloud ─▶ pointcloud_to_laserscan ─▶ /scan ─▶ AMCL (on the saved map) ─▶ /tf ┘
```

- **Localization:** AMCL on the saved factory map (`maps/factory_with_objects01`), lidar turned
  into `/scan`.
- **Global planner:** `a_star_planner`, A\* on the map → `/plan`.
- **Local planner:** `dwa_controller`, a Dynamic Window Approach that follows the plan around
  live obstacles and publishes `/ackermann_cmd`. Both robots listen on that topic.
- **Named places:** `goal_bridge` reads `/robot_command` (`navigate <ROOM>`, `sweep`, courses)
  using `config/locations_factory.json` (12 rooms, START, sweep points, courses).
- **Language + vision:** the external **dog-client** (despite the name, it works with both
  robots) and the AI server.

## Repository layout

**The Isaac Sim scenes are in the repo and open directly** (File → Open in Isaac Sim):
`jetracer/factory.usda` (car), `jetracer/factory_dog.usda` (dog), `jetracer/factory_mapping.usda`
(map building). Besides the small `jetracer/assets/` file, they load stock props and robots from
NVIDIA's asset server, so the first open needs internet.

| Path | What it is |
|---|---|
| `ttsnav_ws/src/jetracer_navigation/` | **The ROS 2 package**: nodes, launch files, room list, RViz configs. Build with `colcon build` in `ttsnav_ws/`. |
| `jetracer/factory.usda` | Car scene (main). **Generated** by `jetracer/build_factory_usda.py`: edit the script, not the `.usda`. |
| `jetracer/factory_dog.usda` | Robot dog scene, layered on `factory.usda`. **Generated** by `jetracer/build_factory_dog_usda.py`. Spot's walking: `jetracer/spot_walker.py`. |
| `jetracer/factory_mapping.usda` | Factory without movable props, for building maps. |
| `jetracer/*.py` | Map and route tools: `factory_mapping_drive.py`, `check_map.py`, `check_reachability.py`, `make_factory_locations.py`, `draw_survey_routes.py`, `factory_obstacles.py`, `where_am_i.py`, `test_dog_walk.py`. |
| `maps/` | Occupancy maps. **Current: `factory_with_objects01`** (+ its room outlines and route images). |
| `slam_config/` | slam_toolbox parameters (`mapper_params_factory.yaml` is the default). |
| `start_car_nav.sh` / `start_dog_nav.sh` | Whole nav stack + RViz in one terminal. |
| `start_car_robot_server.sh` / `start_dog_robot_server.sh` | HTTP remote-control server (port 8000). |
| `inspection_ui/` | The inspection demo web UI + recorder; `start_inspection_demo.sh car\|dog`, `stop_inspection_demo.sh`, `open_ui_window.sh`. |
| `robot_client/` | Python client + CLI for the robot server, for use from another computer. |
| `test_recordings/run_test_car.py`, `run_test_dog.py` | Fully automatic recorded demo runs. |

**Removed 2026-12-11** (unused by the factory car/dog version): the old office scene
(`jetracer.usda`, `Office1.usdc`, `payloads/`, `textures/`), the DWA tester scene, office/tester
and older factory maps, the office room list, the JetRacer URDF/xacro/measurements page and
`robot_state_publisher`, and unused launch/RViz/SLAM configs. They're in git history before that
commit if ever needed.

**Not in this repo:** the dog-client (`jopusun/dog-client`, private; set up per
[01_SETUP.md](docs/01_SETUP.md#14-dog-client-only-for-voicetext-commands-and-the-vlm)), Isaac Sim,
and run output (`logs/`, `recordings/`, test run folders), which are created locally.

## The ROS 2 package: `jetracer_navigation`

| Node | Role |
|---|---|
| `a_star_planner` | Global planner: `/goal_pose` → A\* on `/map` → `/plan`. Pure Python, single-threaded (long routes take 20-60 s). The search itself (`a_star.py`) has no ROS imports. |
| `dwa_controller` | Local planner: follows `/plan` against live `/scan`, publishes `ackermann_cmd`, reports `/goal_reached`; back-up recovery when boxed in. Debug topics `/dwa_local_map`, `/dwa_candidates`. Pure logic in `dwa.py`, `utils.py`, `primitives.py`. |
| `goal_bridge` | `/robot_command` JSON → `/goal_pose`: `navigate`, `sweep`, courses; advances on `/goal_reached`. |
| `location_markers` | Room pins, sweep points and courses as RViz markers (`/location_markers`). |
| `set_initial_pose` | One-shot: true pose from `/odom` → `/initialpose`, so AMCL starts at the right place. |
| `teleop_keyboard` | Drive by hand on `/ackermann_cmd`. |
| `dog_bridge_adapter` | Connects dog-client to the stack (room targets → `navigate`, frames → VLM). See the run guides, Option B. |
| `robot_server` | HTTP remote-control API; owns the nav launch and resets Isaac. |
| `vlm_bridge` | `/transcript` text → AI server → `/robot_command` (used by `robot_server`'s `say`). |

| Launch file | Starts |
|---|---|
| `bringup_launch.py` / `bringup_dog_launch.py` | Localization: map server, AMCL, lidar TF, lidar → `/scan` |
| `control_launch.py` / `control_dog_launch.py` | Navigation: A\*, DWA, goal_bridge, vlm_bridge, location markers |
| `full_launch.py` / `full_dog_launch.py` | Both + RViz |
| `mapping_launch.py` | SLAM (slam_toolbox) for building a map |

Defaults everywhere: map `maps/factory_with_objects01.yaml`, room list `config/locations_factory.json`.
