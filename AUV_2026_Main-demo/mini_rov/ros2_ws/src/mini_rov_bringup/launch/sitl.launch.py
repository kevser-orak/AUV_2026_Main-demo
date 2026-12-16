# Copyright 2026 Huma AUV
"""
Software-in-the-loop bringup: the whole Mini ROV stack, zero hardware.

Starts the STM32F103 simulator on a pseudo-terminal, then brings up the real
nodes pointed at it with a mock IMU and the camera pipeline in dry-run mode.
Everything except the physical sensors and ESCs is the production code path.

    ros2 launch mini_rov_bringup sitl.launch.py

Then, in another terminal:

    ros2 topic pub -1 /mini_rov/arm std_msgs/msg/Bool '{data: true}'
    ros2 run mini_rov_bringup keyboard_teleop.py
    ros2 topic echo /mini_rov/status
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    bringup_share = get_package_share_directory('mini_rov_bringup')
    simulator = os.path.join(bringup_share, 'tools', 'stm32_simulator.py')

    args = [
        DeclareLaunchArgument(
            'port_link', default_value='/tmp/ttyMiniRovStm32',
            description='Symlink the simulator creates for its pseudo-terminal'),
        DeclareLaunchArgument(
            'sim_verbose', default_value='true',
            description='Log every frame the simulator receives'),
        DeclareLaunchArgument(
            'boot_arming_time', default_value='0.0',
            description='Emulated ESC arming window; 0 keeps test startup quick'),
    ]

    port_link = LaunchConfiguration('port_link')

    stm32_sim = ExecuteProcess(
        cmd=[
            'python3', simulator,
            '--link', port_link,
            '--boot-arming-time', LaunchConfiguration('boot_arming_time'),
            '--verbose',
        ],
        output='screen',
        name='stm32_simulator',
    )

    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'bringup.launch.py')),
        launch_arguments={
            'stm32_port': port_link,
            'use_mock_imu': 'true',
            'camera_dry_run': 'true',
            'start_camera': 'true',
        }.items(),
    )

    # Give the simulator a moment to create its symlink. The bridge retries on a
    # 1 s timer anyway, so this only keeps the startup logs clean.
    return LaunchDescription(args + [stm32_sim, TimerAction(period=1.0, actions=[stack])])
