"""Control stack for the Spot dog (factory_dog.usda): control_launch.py with
dwa_controller swapped for dwa_controller_dog (see jetracer_navigation/dwa_controller_dog.py).
Everything else is identical. Used by full_dog_launch.py.

Original description:
Launches the app-layer nodes together: a_star_planner, dwa_controller,
goal_bridge, vlm_bridge, and location_markers (named places + courses shown
in RViz). Kept separate from bringup_launch.py (which covers the
rarely-restarted infrastructure: robot_state_publisher, map_server, amcl,
pointcloud_to_laserscan) so this whole group can be killed/relaunched on its
own while iterating, without tearing down localization.

location_file:=... picks the named locations (and courses) for the scene --
config/locations.json (office, default) or config/locations_factory.json.
It must match the map being used.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    location_file = LaunchConfiguration('location_file')
    declare_location_file = DeclareLaunchArgument(
        'location_file',
        default_value=os.path.join(get_package_share_directory('jetracer_navigation'), 'config', 'locations.json'),
        description='Named locations (+ optional courses) for goal_bridge; must match the map',
    )

    return LaunchDescription([
        declare_location_file,
        Node(
            package='jetracer_navigation',
            executable='a_star_planner',
            name='a_star_planner',
            output='screen',
        ),
        # the dog uses dwa_controller_dog: the unchanged DWA plus the
        # robot-own-cell fix (see that module) -- run as a module so no new
        # console entry point is needed in setup.py
        ExecuteProcess(
            cmd=['python3', '-m', 'jetracer_navigation.dwa_controller_dog',
                 '--ros-args', '-r', '__node:=dwa_controller'],
            name='dwa_controller',
            output='screen',
        ),
        Node(
            package='jetracer_navigation',
            executable='goal_bridge',
            name='goal_bridge',
            output='screen',
            parameters=[{'location_file': location_file}],
        ),
        Node(
            package='jetracer_navigation',
            executable='vlm_bridge',
            name='vlm_bridge',
            output='screen',
        ),
        Node(
            package='jetracer_navigation',
            executable='location_markers',
            name='location_markers',
            output='screen',
            parameters=[{'location_file': location_file}],
        ),
    ])
