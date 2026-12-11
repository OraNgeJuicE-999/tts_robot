#!/usr/bin/env bash
# Full navigation stack (bringup + control + RViz) for the Spot dog in jetracer/factory_dog.usda
# (copy of start_car_nav.sh with full_dog_launch.py).
# Isaac Sim must be playing factory_dog.usda first. Override the map/locations with
#   MAP_YAML=... LOCATIONS=... ./start_dog_nav.sh
set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/tts_robot/ttsnav_ws/install/setup.bash"
MAP_YAML="${MAP_YAML:-$HOME/tts_robot/maps/factory_with_objects01.yaml}"
LOCATIONS="${LOCATIONS:-$HOME/tts_robot/ttsnav_ws/install/jetracer_navigation/share/jetracer_navigation/config/locations_factory.json}"
for f in "$MAP_YAML" "$LOCATIONS"; do
    [ -f "$f" ] || { echo "missing: $f" >&2; exit 1; }
done
echo "map:       $MAP_YAML"
echo "locations: $LOCATIONS"
exec ros2 launch jetracer_navigation full_dog_launch.py map_yaml_file:="$MAP_YAML" location_file:="$LOCATIONS" "$@"
