#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TEKNOFEST 2026 Otonom Forklift - 1. Aşama: 2D LiDAR Haritalama (SLAM Toolbox) ve RViz2 Başlatıcı
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory('forklift_bringup')
    pkg_desc = get_package_share_directory('forklift_description')

    params_file = os.path.join(pkg_bringup, 'config', 'params.yaml')
    rviz_file = os.path.join(pkg_desc, 'rviz', 'forklift.rviz')

    node_slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[params_file, {'use_sim_time': True}],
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
        node_slam,
        node_rviz,
    ])
