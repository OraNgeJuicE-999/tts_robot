# 1. Setup (do this once)

Everything below assumes **Ubuntu 24.04**, **ROS 2 Jazzy**, **NVIDIA Isaac Sim 6.0** and an
NVIDIA GPU. It was built and tested on one machine (the "sim machine") that runs Isaac Sim,
the ROS 2 navigation stack and the web UI together.

> **The repo must be cloned to `~/tts_robot`.** The helper scripts, the inspection UI and
> several tools use that path directly.

## 1.1 Clone and build

```bash
cd ~
git clone https://github.com/OraNgeJuicE-999/tts_robot.git
cd ~/tts_robot/ttsnav_ws
source /opt/ros/jazzy/setup.bash
colcon build
```

Rebuild (`colcon build` in `~/tts_robot/ttsnav_ws`) after **any** change under `ttsnav_ws/src`,
including `config/locations_factory.json`. It is not a symlink install: the launch files and
nodes run from `ttsnav_ws/install/`, so an edit does nothing until you rebuild.

Every new terminal needs both environments:

```bash
source /opt/ros/jazzy/setup.bash
source ~/tts_robot/ttsnav_ws/install/setup.bash
```

(The `start_*.sh` helper scripts source these themselves.)

## 1.2 System packages

ROS 2 packages the navigation stack uses:

```bash
sudo apt install \
  ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server ros-jazzy-nav2-amcl \
  ros-jazzy-nav2-lifecycle-manager ros-jazzy-pointcloud-to-laserscan \
  ros-jazzy-robot-state-publisher ros-jazzy-ackermann-msgs ros-jazzy-tf-transformations \
  ros-jazzy-cv-bridge ros-jazzy-simulation-interfaces ros-jazzy-rviz2
```

Python packages (the robot server, the inspection UI and the map tools):

```bash
sudo apt install python3-fastapi python3-uvicorn python3-httpx python3-numpy \
  python3-scipy python3-pil python3-yaml python3-opencv
```

For the inspection demo's recording window and screen recorder:

```bash
sudo apt install ffmpeg x11-utils     # x11-utils provides xwininfo
sudo snap install chromium            # on Ubuntu 24.04 Chromium is a snap
```

## 1.3 Isaac Sim

Isaac Sim 6.0 is expected at **`~/isaac_sim`** (start it with `~/isaac_sim/isaac-sim.sh`).
Its ROS 2 bridge publishes `/clock`, `/odom`, `/point_cloud`, the camera topics, and listens on
`/ackermann_cmd`.

Enable these extensions once (*Window → Extensions*, search, tick **Autoload**):

| Extension | Needed for |
|---|---|
| `isaacsim.ros2.bridge` | everything (usually on by default) |
| `isaacsim.ros2.sim_control` | `robot_server` resets the simulation through it (remote control only) |

**The scenes** (open with *File → Open*):

| Scene | Robot | Use it for |
|---|---|---|
| `jetracer/factory.usda` | leatherback car | **main scene**: car navigation and the inspection demo |
| `jetracer/factory_dog.usda` | Spot robot dog | the same, with the dog (see [04_RUN_DOG.md](04_RUN_DOG.md)) |
| `jetracer/factory_mapping.usda` | leatherback car | building a new map (movable props hidden), see [02_BUILD_A_MAP.md](02_BUILD_A_MAP.md) |

The scenes load some props from NVIDIA's asset server, so the **first open needs internet** and
can take several minutes.

### ROS domain

Isaac Sim and the navigation stack must use the **same `ROS_DOMAIN_ID`** (default 0, nothing
to set). If another ROS 2 project on the same network also uses domain 0, run this project on
its own domain: `export ROS_DOMAIN_ID=77` in every terminal **and** before starting Isaac Sim.

## 1.4 dog-client (only for voice/text commands and the VLM)

The **dog-client** is a separate program, not part of this repo, from the private GitHub repo
`jopusun/dog-client`. Ask its owner for access. ("dog-client" is just its name: it works with
the car *and* the robot dog.)

It takes a spoken or typed instruction, sends it to the AI server (language model →
list of rooms) and forwards camera frames for VLM analysis. Our side talks to it over its local
HTTP bridge on `http://127.0.0.1:8090`.

Install it **next to this repo, under exactly this folder name** (the scripts look for it there):

```bash
cd ~/tts_robot
git clone https://github.com/jopusun/dog-client.git dog-client-6527b3f
cd dog-client-6527b3f
git checkout 6527b3f                   # the version everything was tested with
python3 -m venv .venv
.venv/bin/pip install -e '.[test]'
cp config.example.toml config.toml
```

Then edit `config.toml`:

| Setting | Value | Why |
|---|---|---|
| `[audio] enabled` | `false` | type commands instead of using a microphone (set `true` + `device` to use a mic) |
| `[navigation] kind` | `"http"` | our program (UI or adapter) drives the robot |
| `[server] base_url` | `"https://140.96.96.16:8443"` | the AI server (already the default) |

The AI server must be running and reachable from the sim machine. Quick check:

```bash
curl --cacert ~/tts_robot/dog-client-6527b3f/certs/inspection-dog-development-ca.pem \
     https://140.96.96.16:8443/health          # -> {"status":"ok"}
```

`/health` only shows the server is up. Its vision model or language model can still be down:
then the UI shows *"vision service unavailable"* or every sentence is refused. That is fixed
on the server side.

## 1.5 Optional extras

- **Remote control from another computer**: `robot_client/` is a small Python client. Install it
  on the *other* computer, see [robot_client/README.md](../robot_client/README.md).
- **Drive Isaac Sim from Claude Code** (MCP): see [06_ISAAC_MCP.md](06_ISAAC_MCP.md).
- **Recorded test runs** (`test_recordings/run_test_*.py`) need their own venv:

  ```bash
  cd ~/tts_robot/test_recordings
  python3 -m venv .venv && .venv/bin/pip install websocket-client httpx
  ```

## Check the setup

```bash
source /opt/ros/jazzy/setup.bash && source ~/tts_robot/ttsnav_ws/install/setup.bash
ros2 pkg executables jetracer_navigation      # a_star_planner, dwa_controller, goal_bridge, ...
```

Then follow [03_RUN_CAR.md](03_RUN_CAR.md): open `jetracer/factory.usda`, press Play, run
`~/tts_robot/start_car_nav.sh`. RViz should show the factory map with the car on it.
