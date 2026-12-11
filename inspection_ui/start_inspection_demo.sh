#!/usr/bin/env bash
# Start everything for the VLM room-inspection demo, except Isaac Sim itself.
#
#   ~/tts_robot/inspection_ui/start_inspection_demo.sh car    # leatherback car  (jetracer/factory.usda)
#   ~/tts_robot/inspection_ui/start_inspection_demo.sh dog    # Spot robot dog   (jetracer/factory_dog.usda)
#   -> open http://127.0.0.1:8095   (or run open_ui_window.sh for the recording window)
#
# Before running: Isaac Sim is open with the matching scene and playing
# (press Stop, then Play, to put the robot back at START).
#
# Each part is started only if it is not already running; logs go to
# ~/tts_robot/logs/. Stop them with  stop_inspection_demo.sh.
set -e
ROBOT="${1:-}"
case "$ROBOT" in
    car) NAV_SCRIPT="$HOME/tts_robot/start_car_nav.sh" ;;
    dog) NAV_SCRIPT="$HOME/tts_robot/start_dog_nav.sh" ;;
    *)   echo "usage: $0 car|dog" >&2; exit 2 ;;
esac
source /opt/ros/jazzy/setup.bash
source "$HOME/tts_robot/ttsnav_ws/install/setup.bash"
LOGS="$HOME/tts_robot/logs"; mkdir -p "$LOGS"
STAMP=$(date +%Y%m%d_%H%M)
DOG_CLIENT="$HOME/tts_robot/dog-client-6527b3f"   # upstream main 2026-10-16 (location field built in)

# 1. dog-client (edge side: console :8090, talks to the AI server)
if curl -s -m 2 http://127.0.0.1:8090/bridge/v1/status >/dev/null; then
    echo "dog-client     already running  (http://127.0.0.1:8090/console/)"
else
    (cd "$DOG_CLIENT" && setsid nohup .venv/bin/inspection-dog --config config.toml \
        > "$LOGS/dog_client_$STAMP.log" 2>&1 < /dev/null &)
    until curl -s -m 2 http://127.0.0.1:8090/bridge/v1/status >/dev/null; do sleep 1; done
    echo "dog-client     started          (log $LOGS/dog_client_$STAMP.log)"
fi

# 2. navigation stack (map, AMCL, A*, DWA, goal_bridge, RViz)
# (check the process: `ros2 node list` can still show nodes of a stack that just stopped)
if pgrep -f "^/usr/bin/python3 [^ ]*lib/jetracer_navigation/goal_bridge" > /dev/null; then
    echo "nav stack      already running"
else
    setsid nohup bash "$NAV_SCRIPT" > "$LOGS/nav_$STAMP.log" 2>&1 < /dev/null &
    echo -n "nav stack      starting"
    until pgrep -f "^/usr/bin/python3 [^ ]*lib/jetracer_navigation/goal_bridge" > /dev/null \
          && pgrep -f "^/opt/ros/jazzy/lib/nav2_amcl/amcl" > /dev/null; do sleep 2; echo -n .; done
    sleep 8
    echo " started (log $LOGS/nav_$STAMP.log)"
fi

# 3. tell AMCL the robot is at START (it must be at START: Stop + Play in Isaac)
pose=""
for attempt in 1 2 3 4 5 6; do
    timeout 15 ros2 run jetracer_navigation set_initial_pose > /dev/null 2>&1 || true
    sleep 3
    pose=$(timeout 8 ros2 run tf2_ros tf2_echo map base_link 2>/dev/null | grep -m1 Translation) && break
    sleep 5
done
echo "robot pose     ${pose:-NOT LOCALIZED -- is Isaac playing? (Stop + Play, then run this again)}"

# 4. inspection UI (control + camera program for dog-client)
if curl -s -m 2 http://127.0.0.1:8095/api/state >/dev/null; then
    echo "inspection UI  already running"
else
    setsid nohup bash -c "export PYTHONUNBUFFERED=1; exec python3 '$HOME/tts_robot/inspection_ui/inspection_ui.py'" \
        > "$LOGS/inspection_ui_$STAMP.log" 2>&1 < /dev/null &
    until curl -s -m 2 http://127.0.0.1:8095/api/state >/dev/null; do sleep 1; done
    echo "inspection UI  started          (log $LOGS/inspection_ui_$STAMP.log)"
fi
echo
echo "Open http://127.0.0.1:8095"
