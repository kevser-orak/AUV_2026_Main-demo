# Copyright 2026 Huma AUV
"""
Bring up the whole Mini ROV stack on the Raspberry Pi Zero 2W.

Every C++ node is loaded as a component into a SINGLE container process. On a
512 MB board that is the difference between ~50 MB total and ~50 MB *per node*,
and it lets the control chain (supervisor -> PID -> allocator -> UART) pass
messages intra-process instead of serialising them through the loopback.

The camera supervisor stays a separate Python process on purpose: it only wakes
once a second, and if a GStreamer restart ever wedges it, the control loop must
not go down with it.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description() -> LaunchDescription:
    default_config = os.path.join(
        get_package_share_directory('mini_rov_bringup'), 'config', 'mini_rov.yaml')

    args = [
        DeclareLaunchArgument(
            'config_file', default_value=default_config,
            description='Parameter YAML for every Mini ROV node'),
        DeclareLaunchArgument(
            'namespace', default_value='mini_rov',
            description='Namespace for all Mini ROV nodes'),
        DeclareLaunchArgument(
            'stm32_port', default_value='/dev/ttyAMA0',
            description='Serial device for the STM32F103 (a simulator symlink also works)'),
        DeclareLaunchArgument(
            'use_mock_imu', default_value='false',
            description='Publish synthetic IMU data instead of reading the MPU9250'),
        DeclareLaunchArgument(
            'start_camera', default_value='true',
            description='Launch the GStreamer video supervisor'),
        DeclareLaunchArgument(
            'camera_dry_run', default_value='false',
            description='Build the GStreamer pipeline but do not spawn it'),
        DeclareLaunchArgument(
            'log_level', default_value='info',
            description='ROS logging level for every node'),
    ]

    config_file = LaunchConfiguration('config_file')
    namespace = LaunchConfiguration('namespace')
    log_level = LaunchConfiguration('log_level')

    # Launch arguments must win over the YAML, so they are listed after it.
    overrides = [
        config_file,
        {'port': LaunchConfiguration('stm32_port')},
    ]
    imu_overrides = [
        config_file,
        {'use_mock': LaunchConfiguration('use_mock_imu')},
    ]

    container = ComposableNodeContainer(
        name='mini_rov_container',
        namespace=namespace,
        package='rclcpp_components',
        # _mt so the 200 Hz UART poll cannot be blocked behind the 50 Hz control
        # tick; the Pi Zero 2W has four cores to spread them across.
        executable='component_container_mt',
        composable_node_descriptions=[
            ComposableNode(
                package='mini_rov_control',
                plugin='mini_rov_control::SafetySupervisorNode',
                name='safety_supervisor',
                namespace=namespace,
                parameters=[config_file],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='mini_rov_control',
                plugin='mini_rov_control::PidControllerNode',
                name='pid_controller',
                namespace=namespace,
                parameters=[config_file],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='mini_rov_control',
                plugin='mini_rov_control::ThrusterAllocatorNode',
                name='thruster_allocator',
                namespace=namespace,
                parameters=[config_file],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='mini_rov_hw',
                plugin='mini_rov_hw::Stm32BridgeNode',
                name='stm32_bridge',
                namespace=namespace,
                parameters=overrides,
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='mini_rov_hw',
                plugin='mini_rov_hw::Mpu9250Node',
                name='mpu9250',
                namespace=namespace,
                parameters=imu_overrides,
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
        ],
        output='screen',
        arguments=['--ros-args', '--log-level', log_level],
    )

    camera = Node(
        package='mini_rov_camera',
        executable='camera_streamer_node',
        name='camera_streamer',
        namespace=namespace,
        parameters=[
            config_file,
            {'dry_run': LaunchConfiguration('camera_dry_run')},
        ],
        output='screen',
        arguments=['--ros-args', '--log-level', log_level],
        condition=IfCondition(
            PythonExpression(["'", LaunchConfiguration('start_camera'), "' == 'true'"])),
    )

    return LaunchDescription(args + [GroupAction([container, camera])])
