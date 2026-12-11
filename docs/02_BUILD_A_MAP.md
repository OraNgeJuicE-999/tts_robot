# 2. Building a map of the factory

**You only need this if the factory layout changes.** A finished map is already in the repo:
`maps/factory_with_objects01.yaml` (+ `.pgm`), with the matching room list
`ttsnav_ws/src/jetracer_navigation/config/locations_factory.json`. Both the car and the robot
dog use this same map.

A map and its room list always go together: the room positions in `locations_factory.json`
were measured on that exact map. **After making a new map you must re-run step 6.**

```
 factory_mapping.usda ──▶ slam_toolbox ──▶ map .pgm/.yaml ──▶ check ──▶ pin the rooms ──▶ rebuild ──▶ use it
   (Isaac, car drives)    (mapping_launch)   (map_saver_cli)             (make_factory_locations.py)
```

Maps are always built **with the car** (`factory_mapping.usda`). The robot dog then uses the
same map.

## Step 1: open the mapping scene in Isaac Sim

Open **`jetracer/factory_mapping.usda`** and press **Play**.

This is `factory.usda` with every movable prop (forklifts, carts, pallets, people, the fire…)
switched off, so the map holds only the permanent layout: walls, racks, conveyors, machines.
Movable things are still seen live by the lidar during navigation and avoided by DWA. They just
don't belong in the map.

The car spawns at world (0, 3) facing +Y. **That spawn pose becomes the map origin**, so the map
is rotated 90° against the Isaac world. Everything (AMCL, A*, the room list) works in this map
frame.

## Step 2: start SLAM

```bash
# terminal 1
source /opt/ros/jazzy/setup.bash && source ~/tts_robot/ttsnav_ws/install/setup.bash
ros2 launch jetracer_navigation mapping_launch.py
```

This starts `pointcloud_to_laserscan` (3D lidar → `/scan`), the lidar's static TF and
`slam_toolbox` with `slam_config/mapper_params_factory.yaml` (the default; it trusts Isaac's
almost perfect odometry more than the stock settings).

Optional, to watch the map grow:

```bash
# terminal 2
source /opt/ros/jazzy/setup.bash && source ~/tts_robot/ttsnav_ws/install/setup.bash
rviz2 -d ~/tts_robot/ttsnav_ws/install/jetracer_navigation/share/jetracer_navigation/rviz/leatherback.rviz \
      --ros-args -p use_sim_time:=true
```

## Step 3: drive through every room

**Automatic tour (recommended).** It drives a fixed route through all 12 rooms, with loop
closures, using pure pursuit on `/odom`:

```bash
# terminal 3
source /opt/ros/jazzy/setup.bash && source ~/tts_robot/ttsnav_ws/install/setup.bash
python3 ~/tts_robot/jetracer/factory_mapping_drive.py
```

The waypoints follow the layout in `jetracer/build_factory_usda.py`. If the layout changes,
update the waypoints in `factory_mapping_drive.py` too.

**Or drive by hand** with the keyboard (`w`/`s` faster/slower, `a`/`d` steer left/right,
`space` stop, `q` quit):

```bash
ros2 run jetracer_navigation teleop_keyboard
```

Drive slowly through every room and back through a few doors you already passed, so
slam_toolbox can close loops. Turn slowly: fast turns smear the walls.

## Step 4: save the map

When the tour is done (all rooms visible in RViz), keep SLAM running and save:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/tts_robot/maps/factory_new
```

This writes `maps/factory_new.pgm` and `maps/factory_new.yaml`. Then stop SLAM (Ctrl+C in
terminal 1).

## Step 5: check the map

```bash
cd ~/tts_robot/jetracer
python3 check_map.py ~/tts_robot/maps/factory_new.yaml
python3 check_reachability.py ~/tts_robot/maps/factory_new.yaml
```

- `check_map.py` compares the mapped walls with the true walls from the scene generator,
  printing the error per room and writing `maps/factory_new_check.png` (true walls in red).
  A good map has a median error of about **0.1 m**. Warped far halls (over 0.5 m) mean the tour
  needs more loop closures or slower turns.
- `check_reachability.py` runs the navigation stack's own A* from START to every room. Every
  room must say `found`.

## Step 6: pin the rooms on the new map

```bash
cd ~/tts_robot/jetracer
python3 make_factory_locations.py ~/tts_robot/maps/factory_new.yaml
```

For every room it lines the true walls up with the mapped walls, then picks the room's pin
(the point `navigate ROOM` drives to) and its sweep points. It writes
`ttsnav_ws/src/jetracer_navigation/config/locations_factory.json` (12 rooms, START, the sweep
points, and the courses `quick_survey`, `sweep_<room>`, `full_survey`), plus
`maps/factory_new_locations.png` for checking.

The script also holds hand-made route fixes (`ROUTE_FIXES`, `WAYPOINTS`, `TRANSIT`) that
steer routes away from conveyor belts. The 2D map only shows a belt's legs, so A* would
otherwise plan underneath belts and the robot gets stuck. To see the real routes and any leg
that still passes under a belt (listed in red):

```bash
python3 draw_survey_routes.py ~/tts_robot/maps/factory_new.yaml   # -> maps/factory_new_quick_survey_routes.png
```

**Then rebuild**, because the launch files read the *installed* copy of the room list:

```bash
cd ~/tts_robot/ttsnav_ws && colcon build
```

## Step 7: switch everything to the new map

The default map is `maps/factory_with_objects01.yaml`. To use a new one:

| Where | What to change |
|---|---|
| Helper scripts (`start_car_nav.sh`, `start_dog_nav.sh`, `start_*_robot_server.sh`) | run them with `MAP_YAML=~/tts_robot/maps/factory_new.yaml` in front, or edit the default inside |
| Separate-terminal launches | `ros2 launch jetracer_navigation bringup_launch.py map_yaml_file:=$HOME/tts_robot/maps/factory_new.yaml` |
| Launch file default | `default_value` of `map_yaml_file` in `launch/bringup_launch.py` and `bringup_dog_launch.py` (then `colcon build`) |
| Inspection UI | `MAP_YAML` near the top of `inspection_ui/inspection_ui.py`. The room/hallway outlines (`maps/room_boundaries_<map>.json`) are rebuilt automatically the first time. |

Then run the stack ([03_RUN_CAR.md](03_RUN_CAR.md)) and try `quick_survey`. It visits every
room once and is the quickest full check of a new map + room list.

## If the scene layout itself changes

`jetracer/factory.usda` is **generated**. Edit `jetracer/build_factory_usda.py`, not the
`.usda`, then regenerate:

```bash
cd ~/tts_robot/jetracer
python3 build_factory_usda.py                              # writes factory.usda (plain Python, seconds)
~/isaac_sim/bin/python3.12 -I build_factory_dog_usda.py    # rebuilds factory_dog.usda on top of it (headless Isaac, 1-2 min)
```

If you edited `factory.usda` by hand in Isaac and saved it, fold those edits into
`build_factory_usda.py` before regenerating, or they are lost.

After a layout change, build a new map (this whole page), and update `factory_mapping_drive.py`'s
waypoints if rooms or doors moved.
