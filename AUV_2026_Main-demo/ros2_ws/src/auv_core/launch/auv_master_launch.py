"""
AUV 2026 — Single master launch for the Jetson.

Brings up the ENTIRE vehicle with one command, in one terminal:

    ros2 launch auv_core auv_master_launch.py gcs_ip:=192.168.1.50

  hardware bridge · state estimator · thruster allocator · waypoint tracker
  · RealSense camera (IMU + H.264 video) · line follower mission · command mux
  · comms bridge to the ground station · miniROV solenoid release
  · and the Mini ROV stack on the Pi, activated remotely.

The Mini ROV's nodes run on the Raspberry Pi, not here, so `start_mini_rov`
activates them through the agent service the Pi already runs — no SSH, no
second terminal. For bench work with everything on one machine, use
`mini_rov_local:=true` to launch the ROV stack in this process instead.

Common variations
    use_mock:=true              no STM32 attached
    enable_video:=false         IMU only, no camera stream
    start_mini_rov:=false       AUV alone
    mission:=timed              run the old time-based mission_planner_node
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _if(argument: str, value: str = 'true'):
    """IfCondition for `argument == value`, written once instead of six times."""
    return IfCondition(
        PythonExpression(["'", LaunchConfiguration(argument), "' == '", value, "'"]))


def generate_launch_description() -> LaunchDescription:
    auv_core_share = get_package_share_directory('auv_core')
    realsense_share = get_package_share_directory('realsense_imu')

    default_config = os.path.join(auv_core_share, 'config', 'auv_system.yaml')
    camera_config = os.path.join(realsense_share, 'config', 'imu_params.yaml')

    args = [
        DeclareLaunchArgument(
            'config_file', default_value=default_config,
            description='Centralised parameter YAML for the whole AUV stack'),
        DeclareLaunchArgument(
            'camera_config', default_value=camera_config,
            description='Parameter YAML for the RealSense camera node'),
        DeclareLaunchArgument(
            'gcs_ip', default_value='192.168.1.50',
            description='Ground station address — telemetry and video are sent here'),
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyACM0',
            description='STM32F401 serial device'),
        DeclareLaunchArgument(
            'use_mock', default_value='false',
            description='Simulate the STM32 instead of talking to real hardware'),
        DeclareLaunchArgument(
            'enable_video', default_value='true',
            description='Stream the RealSense colour image to the ground'),
        DeclareLaunchArgument(
            'mission', default_value='line',
            description="'line' = line follower state machine, "
                        "'visual' = OpenCV visual servo with its own yaw PID, "
                        "'timed' = the old YAML mission planner, "
                        "'none' = no mission node (manual only)"),
        DeclareLaunchArgument(
            'start_mini_rov', default_value='true',
            description='Activate the Mini ROV stack on the Pi via its agent service'),
        DeclareLaunchArgument(
            'mini_rov_local', default_value='false',
            description='Launch the Mini ROV stack in THIS process (bench testing only)'),
        DeclareLaunchArgument(
            'log_level', default_value='info',
            description='ROS logging level for every node'),
    ]

    config_file = LaunchConfiguration('config_file')
    log_level = LaunchConfiguration('log_level')
    ros_args = ['--ros-args', '--log-level', log_level]

    # Launch arguments must beat the YAML, so they are listed after it.
    def params(*overrides):
        return [config_file, *overrides]

    # ---------------------------------------------------------------- hardware

    hw_bridge = Node(
        package='auv_hw_bridge', executable='hw_bridge_node', name='hw_bridge_node',
        output='screen', arguments=ros_args,
        parameters=params({
            'port': LaunchConfiguration('serial_port'),
            'use_mock': LaunchConfiguration('use_mock'),
        }),
    )

    state_estimator = Node(
        package='auv_core', executable='state_estimator_node',
        name='state_estimator_node', output='screen', arguments=ros_args,
        parameters=params(),
    )

    # The RealSense owns the IMU *and* the video: only one process may open the
    # device, so these can never be split into two nodes.
    camera = Node(
        package='realsense_imu', executable='realsense_camera_node',
        name='realsense_camera_node', output='screen', emulate_tty=True,
        arguments=ros_args,
        parameters=[
            LaunchConfiguration('camera_config'),
            {
                'enable_video': LaunchConfiguration('enable_video'),
                'video_host': LaunchConfiguration('gcs_ip'),
            },
        ],
    )

    # ----------------------------------------------------------------- control

    waypoint_tracker = Node(
        package='auv_core', executable='waypoint_tracker_node',
        name='waypoint_tracker_node', output='screen', arguments=ros_args,
        parameters=params(),
    )

    cmd_mux = Node(
        package='auv_core', executable='cmd_mux_node', name='cmd_mux',
        output='screen', arguments=ros_args, parameters=params(),
    )

    thruster_allocator = Node(
        package='auv_core', executable='thruster_allocator_node',
        name='thruster_allocator_node', output='screen', arguments=ros_args,
        parameters=params(),
    )

    # ----------------------------------------------------------------- mission

    line_mission = Node(
        package='auv_core', executable='line_follower_mission_node',
        name='line_follower_mission', output='screen', arguments=ros_args,
        parameters=params(), condition=_if('mission', 'line'),
    )

    # The visual servo owns its own yaw PID and publishes a wrench directly, so
    # it does NOT run alongside the line follower — they would both be steering.
    # Selecting mission:=visual also wants cmd_mux initial_mode:=VISUAL, or a
    # /control/mode publish, before the mux will listen to it.
    visual_servo = Node(
        package='auv_core', executable='visual_servo_node',
        name='visual_servo_node', output='screen', arguments=ros_args,
        parameters=params(), condition=_if('mission', 'visual'),
    )

    timed_mission = Node(
        package='auv_core', executable='mission_planner_node',
        name='mission_planner_node', output='screen', arguments=ros_args,
        parameters=[{
            'mission_config': os.path.join(
                auv_core_share, 'config', 'mission_config.yaml'),
        }],
        condition=_if('mission', 'timed'),
    )

    # ------------------------------------------------------------ comms / rov

    comms_bridge = Node(
        package='auv_comms', executable='comms_bridge_node', name='comms_bridge',
        output='screen', arguments=ros_args,
        parameters=params({'gcs_ip': LaunchConfiguration('gcs_ip')}),
    )

    minirov_release = Node(
        package='auv_core', executable='minirov_release_node',
        name='minirov_release_node', output='screen', arguments=ros_args,
        parameters=params(),
    )

    # The Pi runs mini_rov.service under its own agent. Give DDS a few seconds
    # to discover the agent before calling it, or the service will not be there.
    activate_mini_rov = TimerAction(
        period=8.0,
        actions=[
            LogInfo(msg='Activating the Mini ROV stack on the Pi...'),
            ExecuteProcess(
                cmd=['ros2', 'service', 'call', '/mini_rov/agent/activate',
                     'std_srvs/srv/SetBool', '{data: true}'],
                output='screen',
            ),
        ],
        condition=_if('start_mini_rov'),
    )

    # Bench alternative: run the ROV stack here instead of on the Pi.
    mini_rov_local = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                os.path.dirname(auv_core_share), 'mini_rov_bringup',
                'launch', 'bringup.launch.py')),
        condition=_if('mini_rov_local'),
    )

    return LaunchDescription(args + [
        LogInfo(msg=['AUV 2026 master launch — GCS at ',
                     LaunchConfiguration('gcs_ip'),
                     ', mission=', LaunchConfiguration('mission')]),
        hw_bridge,
        state_estimator,
        camera,
        waypoint_tracker,
        cmd_mux,
        thruster_allocator,
        line_mission,
        visual_servo,
        timed_mission,
        comms_bridge,
        minirov_release,
        activate_mini_rov,
        mini_rov_local,
    ])
