"""Bringup for the Spot robot dog in factory_dog.usda (localization mode).

Copy of bringup_launch.py with the two things that differ for the dog:
  - lidar TF: the dog's lidar (frame dog_lidar) sits on top of its body
    (0.20, 0, 0.14 from base_link = the body, ~0.65 m above the floor)
  - scan height window: base_link is ~0.5 m above the floor (the car's is
    ~0.1 m), so keep points from 0.15 m above the floor up to 1.5 m
Everything else (map_server, AMCL, ...) is unchanged. Used by full_dog_launch.py.

Starts the "general infrastructure" nodes together: map_server + amcl
(with their lifecycle transitions handled automatically),
and pointcloud_to_laserscan. a_star_planner and rviz2 are intentionally left
out — run those manually so you can rebuild/restart them independently
without tearing down everything else.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml_file = LaunchConfiguration('map_yaml_file')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use the /clock topic (Isaac Sim) instead of the system clock',
    )

    declare_map_yaml_file_cmd = DeclareLaunchArgument(
        'map_yaml_file',
        # Previous default was ~/tts_robot/maps/tester.yaml (the tester.usd
        # SLAM map, built 2026-09-18, used while debugging DWA) -- switch
        # back to that with map_yaml_file:=~/tts_robot/maps/tester.yaml if
        # you need the tester environment again.
        # 2026-12: default switched to the factory map (the main scene).
        # 2026-12-11: the tester/office maps were removed from the repo (in git
        # history before the cleanup commit).
        default_value=os.path.expanduser('~/tts_robot/maps/factory_with_objects01.yaml'),
        description=(
            'Map yaml to load. Defaults to the factory map (factory_with_objects01, '
            'paired with config/locations_factory.json).'
        ),
    )

    # 2026-12-11: robot_state_publisher (+ ~/tts_robot/jetracer.urdf) removed --
    # nothing used its wheel/camera frames: Isaac publishes odom->base_link and
    # the static lidar TF below gives the lidar frame.

    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': map_yaml_file,
            'use_sim_time': use_sim_time,
        }],
    )

    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[{
            'base_frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'global_frame_id': 'map',
            'scan_topic': '/scan',
            'use_sim_time': use_sim_time,
            # Defaults are light for a repetitive/symmetric office layout
            # (many near-identical cubicle rows), which is exactly the kind
            # of environment where the particle filter can suddenly favor a
            # wrong-but-similar-looking hypothesis instead of gradually
            # losing confidence. More particles keep a richer set of
            # competing hypotheses alive so a plausible-but-wrong one is
            # less likely to dominate via resampling noise alone; tighter
            # update thresholds mean corrections happen more often instead
            # of letting motion (e.g. a sharp turn at a waypoint transition)
            # accumulate before AMCL gets a chance to catch a divergence.
            'min_particles': 500,
            'max_particles': 5000,
            'update_min_d': 0.1,
            'update_min_a': 0.1,
        }],
    )

    # factory_dog.usda: the lidar on top of Spot's body (LIDAR_MOUNT in
    # jetracer/build_factory_dog_usda.py), frame dog_lidar
    lidar_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='dog_lidar_tf',
        arguments=[
            '--x', '0.20', '--y', '0.0', '--z', '0.14',
            '--frame-id', 'base_link', '--child-frame-id', 'dog_lidar',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    pointcloud_to_laserscan_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        output='screen',
        remappings=[
            ('cloud_in', '/point_cloud'),
            ('scan', '/scan'),
        ],
        parameters=[{
            'target_frame': 'base_link',
            'transform_tolerance': 0.1,
            # base_link (Spot's body) is ~0.5 m up: -0.35 = 0.15 m above the
            # floor, so the floor itself (and the body bobbing while walking)
            # doesn't show up as obstacles
            'min_height': -0.35,
            'max_height': 1.0,
            'angle_min': -3.14159,
            'angle_max': 3.14159,
            'range_min': 0.1,
            'range_max': 12.0,
            'use_sim_time': use_sim_time,
        }],
    )

    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': ['map_server', 'amcl'],
        }],
    )

    return LaunchDescription([
        declare_use_sim_time_cmd,
        declare_map_yaml_file_cmd,
        map_server_node,
        amcl_node,
        lidar_tf_node,
        pointcloud_to_laserscan_node,
        lifecycle_manager_node,
    ])
