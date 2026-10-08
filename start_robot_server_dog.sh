#!/usr/bin/env bash
# Robot-DOG version of start_robot_server.sh (experimental): same server, but
# the scene is jetracer/factory_dog.usda (Spot instead of the leatherback) and
# the navigation launch is full_dog_launch.py. The client side is unchanged.
#
# Start the robot server on THIS (simulator) computer so robot_client can
# connect from another computer.  Before running:
#   - Isaac Sim is open with factory_dog.usda loaded (allow its script node
#     when Isaac asks -- it runs the dog's walking controller), and the extension
#     isaacsim.ros2.sim_control is enabled (Window > Extensions, tick Autoload)
#   - no other navigation stack is running on the same ROS network
#     (e.g. the jetracer_nav hallway launch) -- they would share topics
#   - port 8000 is open:  sudo ufw allow 8000/tcp
#
# Usage:  ROBOT_SERVER_TOKEN=yourtoken ./start_robot_server_dog.sh [extra robot_server options]
#
# The map and the named locations must belong together: the waypoints in
# locations_factory.json were pinned on factory_with_objects01 by
# jetracer/make_factory_locations.py. After making a new map, re-run that
# script on it and point MAP_YAML at the new map.
set -e
: "${ROBOT_SERVER_TOKEN:?set ROBOT_SERVER_TOKEN to the token you gave the other person}"
source /opt/ros/jazzy/setup.bash
source "$HOME/tts_robot/ttsnav_ws/install/setup.bash"
exec ros2 run jetracer_navigation robot_server -- \
    --port 8000 \
    --scene "$HOME/tts_robot/jetracer/factory_dog.usda" --launch "jetracer_navigation full_dog_launch.py" \
    --launch-arg "map_yaml_file:=${MAP_YAML:-$HOME/tts_robot/maps/factory_with_objects01.yaml}" \
    --launch-arg "location_file:=${LOCATIONS:-$HOME/tts_robot/ttsnav_ws/install/jetracer_navigation/share/jetracer_navigation/config/locations_factory.json}" \
    "$@"
