"""ROS 2 launch file for the RealSense D435i camera node (IMU + video)."""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Path to the default parameter YAML
    pkg_share = get_package_share_directory('realsense_imu')
    default_params = os.path.join(pkg_share, 'config', 'imu_params.yaml')

    return LaunchDescription([
        # ── Launch Arguments ────────────────────────────────────────
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Full path to the ROS 2 parameter file for the IMU node',
        ),

        # ── IMU Node ────────────────────────────────────────────────
        Node(
            package='realsense_imu',
            executable='realsense_camera_node',
            name='realsense_camera_node',
            output='screen',
            emulate_tty=True,
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
