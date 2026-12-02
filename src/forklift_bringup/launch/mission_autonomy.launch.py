#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TEKNOFEST 2026 Otonom Forklift - 2. Aşama: Tam Otonom Görev, Haritalama, RFID, PLC ve Web Kontrol Paneli Başlatıcı
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory('forklift_bringup')
    params_file = os.path.join(pkg_bringup, 'config', 'params.yaml')

    arg_tk_gui = DeclareLaunchArgument(
        'enable_tk_gui',
        default_value='false',
        description='true ise masaüstü Tkinter operatör GUI penceresini de açar.'
    )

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

    node_live_map = Node(
        package='forklift_perception',
        executable='live_map_builder_node',
        name='live_map_builder_node',
        output='screen',
        parameters=[params_file],
    )

    node_rfid = Node(
        package='forklift_perception',
        executable='rfid_mapper_node',
        name='rfid_mapper_node',
        output='screen',
        parameters=[params_file],
    )

    node_auditor = Node(
        package='forklift_perception',
        executable='safety_auditor_node',
        name='safety_auditor_node',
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

    node_web_dashboard = Node(
        package='forklift_control',
        executable='dashboard_web_node',
        name='dashboard_web_node',
        output='screen',
        parameters=[params_file],
    )

    node_gui = Node(
        package='forklift_control',
        executable='operator_gui_node',
        name='operator_gui_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('enable_tk_gui')),
    )

    return LaunchDescription([
        arg_tk_gui,
        node_qr_line,
        node_obstacle,
        node_live_map,
        node_rfid,
        node_auditor,
        node_plc,
        node_mission,
        node_web_dashboard,
        node_gui,
    ])
