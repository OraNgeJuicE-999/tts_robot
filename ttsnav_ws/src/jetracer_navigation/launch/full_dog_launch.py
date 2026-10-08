"""Full stack for the Spot robot dog (factory_dog.usda): bringup_dog_launch.py +
control_dog_launch.py + RViz. The dog speaks the car's topics, so control (A*,
goal_bridge, vlm_bridge, location markers) is the car stack; DWA runs with one fix
(dwa_controller_dog).

    ros2 launch jetracer_navigation full_dog_launch.py \
        map_yaml_file:=$HOME/tts_robot/maps/factory_with_objects01.yaml \
        location_file:=<share>/config/locations_factory.json
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('jetracer_navigation')

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'bringup_dog_launch.py'))
    )

    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'control_dog_launch.py'))
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_share, 'rviz', 'leatherback.rviz')],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        bringup,
        control,
        rviz,
    ])
