# 3. Running the car (leatherback)

The car drives the factory with our ROS 2 stack: **AMCL** localizes it on the saved map,
**A\*** plans a route, **DWA** follows it while dodging what the lidar sees, and **goal_bridge**
turns room names and courses into goals. For the robot dog, see [04_RUN_DOG.md](04_RUN_DOG.md);
the steps are the same with dog-named files.

Defaults (no need to pass them): map `maps/factory_with_objects01.yaml`, room list
`config/locations_factory.json`.

There are two ways to run it:

- **[Option A: one terminal](#option-a-one-terminal).** One script starts everything, RViz included.
  Use this normally.
- **[Option B: separate terminals](#option-b-separate-terminals-with-the-dog-client-adapter).**
  Localization, navigation and RViz each in their own terminal, plus dog-client and its
  adapter so typed/spoken instructions drive the car. Use this to see each part's log, restart
  one part, or use the dog-client.

For the web UI demo (rooms inspected by the VLM, screen recording) see
[05_INSPECTION_DEMO.md](05_INSPECTION_DEMO.md). For control from another computer, see
[Option C](#option-c-remote-control-from-another-computer).

---

## Before every run: start the simulation

1. Start Isaac Sim (`~/isaac_sim/isaac-sim.sh`) and open **`~/tts_robot/jetracer/factory.usda`**.
2. Press **Play**. The car is at **START** (Hall A, Assembly).

> **Every Isaac Stop → Play restarts the simulation clock at 0.** A navigation stack that was
> already running then rejects all new data (`TF_OLD_DATA`) and the car circles or stands still.
> **After every Stop → Play, stop the nav stack and start it again** (and re-localize).
> Order: Stop → wait a few seconds → Play → start the nav stack.

---

## Option A: one terminal

```bash
~/tts_robot/start_car_nav.sh
```

This starts localization (map server, AMCL, lidar → `/scan`), navigation (A\*, DWA,
goal_bridge, vlm_bridge, location markers) and RViz with `rviz/leatherback.rviz`.

**Localize** (tell AMCL the car is at START). In a second terminal:

```bash
source /opt/ros/jazzy/setup.bash && source ~/tts_robot/ttsnav_ws/install/setup.bash
ros2 run jetracer_navigation set_initial_pose
```

It copies the car's true pose from `/odom` into `/initialpose` and prints *Published initial
pose…*. Start it after the localization launch is up (it waits up to 10 s for AMCL). In RViz the
laser scan should now line up with the map walls. (Or click **2D Pose Estimate** in RViz.)

**Drive it.** Click **2D Goal Pose** in RViz anywhere on the map, or use the
[commands below](#commands). Stop everything with Ctrl+C in the first terminal.

---

## Option B: separate terminals (with the dog-client adapter)

Same nodes as Option A, split up, plus the **dog-client** (instruction → AI server → rooms)
and **`dog_bridge_adapter`**, which connects dog-client to our stack. Every terminal first
runs:

```bash
source /opt/ros/jazzy/setup.bash && source ~/tts_robot/ttsnav_ws/install/setup.bash
```

**Terminal 1: localization** (map server, AMCL, lidar TF, lidar → `/scan`):

```bash
ros2 launch jetracer_navigation bringup_launch.py
```

**Terminal 2: navigation** (A\* planner, DWA controller, goal_bridge, vlm_bridge, location markers):

```bash
ros2 launch jetracer_navigation control_launch.py
```

Restart this terminal alone when you change navigation code; localization keeps running.

**Terminal 3: RViz**

```bash
rviz2 -d ~/tts_robot/ttsnav_ws/install/jetracer_navigation/share/jetracer_navigation/rviz/leatherback.rviz \
      --ros-args -p use_sim_time:=true
```

**Terminal 4: localize** (once, after terminals 1-2 are up):

```bash
ros2 run jetracer_navigation set_initial_pose
```

At this point you can already drive with **2D Goal Pose** or the [commands](#commands). The
rest connects the dog-client.

**Terminal 5: dog-client** (installed as in [01_SETUP.md §1.4](01_SETUP.md#14-dog-client-only-for-voicetext-commands-and-the-vlm)):

```bash
cd ~/tts_robot/dog-client-6527b3f
.venv/bin/inspection-dog --config config.toml
```

**Terminal 6: the adapter** (polls dog-client's bridge at `http://127.0.0.1:8090`):

```bash
ros2 run jetracer_navigation dog_bridge_adapter
```

**Give an instruction.** Open dog-client's console at **http://127.0.0.1:8090/console/**,
type e.g. `Please go inspect the warehouse and the loading bay.` and press *送出指令*
(send). With `[audio] enabled = true` you can say it into the microphone instead.

What happens:

1. dog-client sends the sentence to the AI server; its language model returns the rooms, e.g.
   `WAREHOUSE`, `LOADING_BAY`.
2. dog-client hands the adapter **one room at a time**. The adapter publishes
   `navigate <ROOM>` on `/robot_command`, and the car drives to that room's pin.
3. While driving, the adapter sends a camera frame from `/rgb` every 4 s for VLM analysis.
4. When DWA reports `/goal_reached`, the adapter reports *arrived*. dog-client waits for the
   pending analyses, then hands out the next room. After the last one it shows a summary.

Adapter limits (it is simpler than the inspection UI):

- It drives to each room's **pin only**. It does not sweep the room (the inspection UI does).
- While the car is driving, the adapter doesn't read dog-client's queue, so **dog-client's
  stop button only takes effect after the car arrives**, and it does not halt the car. To stop
  the car right away, use the [stop command](#stop-the-robot).
- It does not send the room name with each frame (the inspection UI does).

For the full experience (room sweeps, live VLM results, map, recording) use the inspection UI
([05_INSPECTION_DEMO.md](05_INSPECTION_DEMO.md)) instead of terminals 5-6. Don't run the
adapter and the UI at the same time: both would take dog-client's commands.

---

## Commands

Send JSON on `/robot_command` (goal_bridge reads it):

```bash
# go to one room's pin
ros2 topic pub --once /robot_command std_msgs/msg/String \
  "{data: '{\"command_name\": \"navigate\", \"parameters\": {\"destination\": \"WAREHOUSE\"}}'}"

# sweep rooms: drive all over each room, starting and ending at its pin
ros2 topic pub --once /robot_command std_msgs/msg/String \
  "{data: '{\"command_name\": \"sweep\", \"parameters\": {\"rooms\": [\"warehouse\", \"office\"]}}'}"

# a named course
ros2 topic pub --once /robot_command std_msgs/msg/String "{data: '{\"command_name\": \"quick_survey\"}'}"
```

| Name | What it is |
|---|---|
| Rooms | `ASSEMBLY`, `WAREHOUSE`, `LOADING_BAY`, `STORAGE`, `OFFICE`, `BREAK_ROOM`, `MEDICAL`, `MEETING`, `PRODUCTION`, `MACHINE_SHOP`, `SHIPPING`, `HEAVY_STORES`, and `START` |
| `sweep` | `"rooms"`: a list or `"all"`; visited in an efficient order unless `"keep_order": true` |
| `quick_survey` | every room's pin once, then START (16 stops, ~15 min) |
| `sweep_<room>` | one room swept, e.g. `sweep_warehouse` |
| `full_survey` | all 12 sweeps + START (111 stops). Gets stuck in Assembly, see [TROUBLESHOOTING.md](TROUBLESHOOTING.md) |

A new `navigate` cancels a running course. In RViz, the *Locations* display shows every pin
and sweep point.

### Stop the robot

```bash
ros2 topic pub -t 3 /plan nav_msgs/msg/Path "{header: {frame_id: map}}"
```

An empty path makes DWA command zero speed. Publish it a few times (`-t 3`) in case the planner
is still sending a path.

### Long routes pause before moving

The A\* planner is single-threaded Python. A route across the building takes **20-60 s to
plan**, and the car stands still meanwhile. That's normal: don't send the goal again.

---

## Option C: remote control from another computer

`robot_server` is an HTTP API (port 8000) that runs on the sim machine. It **starts and owns
the whole navigation stack itself** (Option A's launch, RViz included), and can also reset
Isaac Sim (needs the `isaacsim.ros2.sim_control` extension, see
[01_SETUP.md §1.3](01_SETUP.md#13-isaac-sim)). Isaac must be open with `factory.usda` and
playing; don't start another nav stack.

```bash
ROBOT_SERVER_TOKEN=pick-a-secret ~/tts_robot/start_car_robot_server.sh
sudo ufw allow 8000/tcp        # once, if the firewall is on
```

On the other computer use `robot_client` (Python or CLI):
`robot-client reset`, `navigate WAREHOUSE --wait`, `sweep warehouse office --wait`,
`capture view.jpg`, `say "go to the loading bay"`. See
[robot_client/README.md](../robot_client/README.md).

`say` goes through `vlm_bridge` to the AI server's text endpoint (`http://140.96.96.16:8080`).
As of 2026-11-23 that endpoint answered *401 missing or wrong API key*, so `say` returned
`no_goal`. The other commands don't use it.

---

## Shutting down

- Option A: Ctrl+C in the terminal running `start_car_nav.sh` (closes RViz too).
- Option B: Ctrl+C in each terminal.
- Isaac Sim: press Stop. Close it last.
