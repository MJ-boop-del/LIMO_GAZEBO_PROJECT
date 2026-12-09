#!/usr/bin/env python3
"""ROS 2 Humble: static occupancy map + AMCL localization for LIMO.

DO NOT launch alongside slam_toolbox localization or any other map->odom broadcaster.
Requires nav2_map_server, nav2_amcl, nav2_lifecycle_manager.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import os


def generate_launch_description():
    here = os.path.dirname(os.path.abspath(__file__))
    map_arg = LaunchConfiguration('map')
    sim_time = LaunchConfiguration('use_sim_time')
    sim_bool = ParameterValue(sim_time, value_type=bool)
    params = os.path.join(here, 'amcl_limo.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='/root/maps/limo_map.yaml'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='nav2_map_server', executable='map_server', name='map_server',
            output='screen', parameters=[params, {
                'use_sim_time': sim_bool,
                'yaml_filename': map_arg,
            }],
        ),
        Node(
            package='nav2_amcl', executable='amcl', name='amcl', output='screen',
            parameters=[params, {'use_sim_time': sim_bool}],
        ),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_localization', output='screen',
            parameters=[{
                'use_sim_time': sim_bool,
                'autostart': True,
                'bond_timeout': 0.0,
                'node_names': ['map_server', 'amcl'],
            }],
        ),
    ])
