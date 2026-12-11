#!/usr/bin/env bash
# Full navigation stack (bringup + control + RViz) for jetracer/factory.usda.
# Isaac Sim must be playing factory.usda first. Override the map/locations with
#   MAP_YAML=... LOCATIONS=... ./launch_factory_nav.sh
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
exec ros2 launch jetracer_navigation full_launch.py map_yaml_file:="$MAP_YAML" location_file:="$LOCATIONS" "$@"
