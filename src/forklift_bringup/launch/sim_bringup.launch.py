#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TEKNOFEST 2026 Otonom Forklift - Gazebo Fortress Simülasyon, ros_gz_bridge ve ros2_control Başlatıcı
"""

import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from forklift_control.station_randomizer import (
    ACTIVE_WORLD_SDF_PATH,
    format_layout_summary,
    generate_and_write_random_layout,
)


def generate_launch_description():
    pkg_desc = get_package_share_directory('forklift_description')
    pkg_gz = get_package_share_directory('forklift_gazebo')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(pkg_desc, 'urdf', 'forklift.urdf.xacro')
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    template_world_file = os.path.join(pkg_gz, 'worlds', 'teknofest_factory.sdf')
    layout = generate_and_write_random_layout(template_sdf_path=template_world_file)
    world_file = ACTIVE_WORLD_SDF_PATH if os.path.isfile(ACTIVE_WORLD_SDF_PATH) else template_world_file
    print(
        f'[SIM_BRINGUP] Gizli A-F rastgele ataması üretildi (Seed={layout.get("seed")}); '
        'istasyon harfleri ve hedef eşleşmeleri boş RF keşif taramasıyla açığa çıkacak.'
    )
    bridge_config = os.path.join(pkg_gz, 'config', 'ros_gz_bridge.yaml')

    # 1) Gazebo Fortress (Ignition Gazebo) Başlatma
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )

    # 2) Robot State Publisher
    node_rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_raw,
            'use_sim_time': True,
        }],
    )

    # 3) Forklifti başlangıç alanına (-5.2, -2.15, yaw=90 deg) yerleştir
    node_spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'teknofest_forklift',
            '-x', '-5.2',
            '-y', '-2.15',
            '-z', '0.05',
            '-Y', '1.57079632679',
        ],
    )

    # 4) ROS 2 <-> Gazebo Fortress Topic Köprüsü (ros_gz_bridge)
    node_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{
            'config_file': bridge_config,
            'use_sim_time': True,
        }],
    )

    # 5) ros2_control Controller Spawner'ları (sıralı ve yeterli timeout ile)
    spawner_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '60',
        ],
        output='screen',
    )

    spawner_diff = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '60',
        ],
        output='screen',
    )

    spawner_fork = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'fork_lift_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '60',
        ],
        output='screen',
    )

    # Gazebo dünyası yüklendikten sonra robotu spawn et
    delayed_spawn = TimerAction(period=3.0, actions=[node_spawn])

    delay_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=node_spawn,
            on_exit=[spawner_jsb],
        )
    )

    delay_motion_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawner_jsb,
            on_exit=[spawner_diff, spawner_fork],
        )
    )

    return LaunchDescription([
        gz_sim,
        node_rsp,
        delayed_spawn,
        node_bridge,
        delay_jsb,
        delay_motion_controllers,
    ])
