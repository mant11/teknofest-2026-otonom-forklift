#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TEKNOFEST 2026 Otonom Forklift - 2. Aşama: Tam Otonom Görev, Algılama, PLC ve Kullanıcı Arayüzü Başlatıcı
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory('forklift_bringup')
    params_file = os.path.join(pkg_bringup, 'config', 'params.yaml')

    node_qr_line = Node(
        package='forklift_perception',
        executable='qr_and_line_node',
        name='qr_and_line_node',
        output='screen',
        parameters=[params_file],
    )

    node_obstacle = Node(
        package='forklift_perception',
        executable='obstacle_monitor_node',
        name='obstacle_monitor_node',
        output='screen',
        parameters=[params_file],
    )

    node_plc = Node(
        package='forklift_control',
        executable='plc_server_sim_node',
        name='plc_server_sim_node',
        output='screen',
        parameters=[params_file],
    )

    node_mission = Node(
        package='forklift_control',
        executable='hybrid_mission_node',
        name='hybrid_mission_node',
        output='screen',
        parameters=[params_file],
    )

    node_gui = Node(
        package='forklift_control',
        executable='operator_gui_node',
        name='operator_gui_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        node_qr_line,
        node_obstacle,
        node_plc,
        node_mission,
        node_gui,
    ])
