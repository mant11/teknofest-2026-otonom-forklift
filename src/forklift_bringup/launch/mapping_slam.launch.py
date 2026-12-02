#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TEKNOFEST 2026 Otonom Forklift - 1. Aşama: Canlı 2B LiDAR Haritalama, RFID Harita Katmanı ve RViz2 Başlatıcı
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory('forklift_bringup')
    pkg_desc = get_package_share_directory('forklift_description')

    params_file = os.path.join(pkg_bringup, 'config', 'params.yaml')
    rviz_file = os.path.join(pkg_desc, 'rviz', 'forklift.rviz')

    arg_use_slam = DeclareLaunchArgument(
        'use_slam_toolbox',
        default_value='false',
        description='true ise slam_toolbox, false ise dünya-ekseni canlı LiDAR haritalayıcı kullanılır.'
    )
    use_slam = LaunchConfiguration('use_slam_toolbox')

    node_live_map = Node(
        package='forklift_perception',
        executable='live_map_builder_node',
        name='live_map_builder_node',
        output='screen',
        parameters=[params_file],
        condition=UnlessCondition(use_slam),
    )

    node_slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[params_file, {'use_sim_time': True}],
        condition=IfCondition(use_slam),
    )

    node_rfid = Node(
        package='forklift_perception',
        executable='rfid_mapper_node',
        name='rfid_mapper_node',
        output='screen',
        parameters=[params_file],
    )

    node_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        arg_use_slam,
        node_live_map,
        node_slam,
        node_rfid,
        node_rviz,
    ])
