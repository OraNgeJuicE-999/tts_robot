# 4. Running the robot dog (Spot)

The robot dog version swaps the car for a **Boston Dynamics Spot** in the same factory. **The
navigation stack, map, room list, commands, dog-client adapter, inspection UI and robot server
are the same as for the car.** Only the Isaac scene, the launch files and the helper scripts
have dog versions:

| | Car | **Robot dog** |
|---|---|---|
| Isaac scene | `jetracer/factory.usda` | **`jetracer/factory_dog.usda`** |
| One-terminal script | `start_car_nav.sh` | **`start_dog_nav.sh`** |
| Localization launch | `bringup_launch.py` | **`bringup_dog_launch.py`** |
| Navigation launch | `control_launch.py` | **`control_dog_launch.py`** |
| Everything + RViz launch | `full_launch.py` | **`full_dog_launch.py`** |
| Inspection demo | `start_inspection_demo.sh car` | **`start_inspection_demo.sh dog`** |
| Remote control server | `start_car_robot_server.sh` | **`start_dog_robot_server.sh`** |
| Recorded test run | `test_recordings/run_test_car.py` | **`test_recordings/run_test_dog.py`** |

**Never mix them:** the car's launch files with the dog scene, or the other way round.

## How the dog fits in

The dog uses **the car's ROS topics**, so the stack can't tell the difference:

- It listens on **`/ackermann_cmd`** like the car. `jetracer/spot_walker.py` (run by a ScriptNode
  in the scene) turns speed + steering angle into a walking command
  (`turn rate = speed × tan(steering) / 0.32`, the car's wheelbase), so the dog walks the same
  arcs the car would drive. Isaac's trained Spot walking policy turns that into leg motion.
  With no command for 0.5 s it stands still.
- It publishes `/odom`, `/point_cloud` (lidar on its back, frame `dog_lidar`), `/rgb`, `/depth`,
  `/chase_rgb` (camera behind it) and `/birdseye_rgb` (camera 15 m above it), the same topics
  as the car.
- The dog launch files differ from the car's in only two settings: the lidar's position on the
  body, and the height band of lidar points turned into `/scan` (the dog's body is higher). The
  navigation nodes are identical.

Things that are different in practice:

- **The simulation runs slower**, about 0.6-0.7× real time, because the walking policy needs
  200 Hz physics. Everything takes a bit longer in wall-clock time.
- The dog walks at about 1 m/s and sways a little, but follows routes and room sweeps like the car.
- Its lidar sits about 0.6 m up and sees ±15° vertically, so **it can't see objects lower than
  about 0.3 m within 1 m of it** (pallets, low boxes). No route in the factory has hit this so
  far.

---

## Before every run: start the simulation

1. Start Isaac Sim (`~/isaac_sim/isaac-sim.sh`) and open **`~/tts_robot/jetracer/factory_dog.usda`**.
2. Press **Play**. The dog stands up at **START** (Hall A, Assembly) after a second.

> **After every Isaac Stop → Play, restart the nav stack and re-localize**, exactly as for the
> car (the sim clock restarts at 0 and a running stack ignores the new data). Order:
> Stop → wait a few seconds → Play → start the nav stack.

---

## Option A: one terminal

```bash
~/tts_robot/start_dog_nav.sh
```

Then localize in a second terminal:

```bash
source /opt/ros/jazzy/setup.bash && source ~/tts_robot/ttsnav_ws/install/setup.bash
ros2 run jetracer_navigation set_initial_pose
```

Drive with **2D Goal Pose** in RViz or the [commands in 03_RUN_CAR.md](03_RUN_CAR.md#commands).
They are identical for the dog (`navigate`, `sweep`, `quick_survey`, the stop command).

---

## Option B: separate terminals (with the dog-client adapter)

Every terminal first runs
`source /opt/ros/jazzy/setup.bash && source ~/tts_robot/ttsnav_ws/install/setup.bash`.

```bash
# Terminal 1: localization (map server, AMCL, dog lidar TF, lidar -> /scan)
ros2 launch jetracer_navigation bringup_dog_launch.py

# Terminal 2: navigation (A*, DWA, goal_bridge, vlm_bridge, location markers)
ros2 launch jetracer_navigation control_dog_launch.py

# Terminal 3: RViz
rviz2 -d ~/tts_robot/ttsnav_ws/install/jetracer_navigation/share/jetracer_navigation/rviz/leatherback.rviz \
      --ros-args -p use_sim_time:=true

# Terminal 4: localize (once terminals 1-2 are up)
ros2 run jetracer_navigation set_initial_pose

# Terminal 5: dog-client (see 01_SETUP.md §1.4)
cd ~/tts_robot/dog-client-6527b3f && .venv/bin/inspection-dog --config config.toml

# Terminal 6: the dog-client adapter
ros2 run jetracer_navigation dog_bridge_adapter
```

Then type an instruction in dog-client's console at **http://127.0.0.1:8090/console/**, e.g.
`Please go inspect the warehouse and the loading bay.` The flow, and the adapter's limits
(drives to room pins only, stop button acts late), are described in
[03_RUN_CAR.md, Option B](03_RUN_CAR.md#option-b-separate-terminals-with-the-dog-client-adapter).

---

## Option C: remote control

```bash
ROBOT_SERVER_TOKEN=pick-a-secret ~/tts_robot/start_dog_robot_server.sh
```

Isaac must already be open with `factory_dog.usda` and playing. The server runs
`full_dog_launch.py`, and `reset(reload_scene=True)` reopens the dog scene. The client side
(`robot_client`) is unchanged. Details: [03_RUN_CAR.md, Option C](03_RUN_CAR.md#option-c-remote-control-from-another-computer).

## Inspection demo with the dog

```bash
~/tts_robot/inspection_ui/start_inspection_demo.sh dog
```

See [05_INSPECTION_DEMO.md](05_INSPECTION_DEMO.md). A recorded example run with the dog:
*Warehouse + Loading Bay*, 7.4 min, the VLM flagged the forklift fire in the Loading Bay
3 times with no false alarms.

---

## Changing the dog scene

`jetracer/factory_dog.usda` is **generated**. It layers on top of `factory.usda` (so factory
changes show up automatically), switches the car off, and adds Spot, its sensors, cameras and
ROS graphs. Edit `jetracer/build_factory_dog_usda.py`, then rebuild (headless, 1-2 min):

```bash
cd ~/tts_robot/jetracer
~/isaac_sim/bin/python3.12 -I build_factory_dog_usda.py
```

Re-run it after `factory.usda` gains new cameras or render settings: the builder re-points any
saved camera that refers to the (switched-off) car, which would otherwise crash Isaac.

To change how the dog walks (speed limits, stale-command timeout), edit `jetracer/spot_walker.py`
and press Stop → Play in Isaac. No rebuild is needed.

Headless smoke test (opens the scene without the GUI and prints the dog's position every
second; drive it from another terminal with `ros2 topic pub -r 20 /ackermann_cmd
ackermann_msgs/msg/AckermannDriveStamped "{drive: {speed: 1.0}}"`):

```bash
~/isaac_sim/bin/python3.12 -I ~/tts_robot/jetracer/test_dog_walk.py 60
```
