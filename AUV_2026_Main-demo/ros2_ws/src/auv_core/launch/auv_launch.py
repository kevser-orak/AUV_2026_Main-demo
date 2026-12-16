import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    realsense_imu_share = get_package_share_directory('realsense_imu')
    imu_params_file = os.path.join(realsense_imu_share, 'config', 'imu_params.yaml')

    return LaunchDescription([
        # 1. Hardware Bridge Node
        Node(
            package='auv_hw_bridge',
            executable='hw_bridge_node',
            name='hw_bridge_node',
            output='screen',
            parameters=[{
                'port': '/dev/ttyACM0',
                'baudrate': 115200,
                'use_mock': False,  # Set to True for testing without hardware
                'elevator_offset': 0.0
            }]
        ),
        
        # 2. State Estimator Node
        Node(
            package='auv_core',
            executable='state_estimator_node',
            name='state_estimator_node',
            output='screen',
            parameters=[{
                'rho': 1000.0,
                'g': 9.80665,
                'mass': 15.0,
                'cd': 0.25,
                'frontal_area': 0.08,
                'max_thrust_n': 35.0,
                'filter_alpha': 0.98,
            }]
        ),
        
        # 3. Thruster Allocator Node
        Node(
            package='auv_core',
            executable='thruster_allocator_node',
            name='thruster_allocator_node',
            output='screen',
            parameters=[{
                'max_force_newtons': 30.0,
                'min_force_newtons': -30.0,
            }]
        ),
        
        # 4. Waypoint Tracker Node
        Node(
            package='auv_core',
            executable='waypoint_tracker_node',
            name='waypoint_tracker_node',
            output='screen',
            parameters=[{
                'max_force_newtons': 30.0,
                'min_force_newtons': -30.0,
                
                # 'pid_depth_kp': 15.0,
                # 'pid_depth_ki': 1.0,
                # 'pid_depth_kd': 5.0,
                # 'buoyancy_comp': -5.0,
                
                'pid_yaw_kp': 5.0,
                'pid_yaw_ki': 0.12,
                'pid_yaw_kd': 0.1,
                'pid_yaw_deadzone': 0.0349,
                'pid_yaw_ff_gain': 10.0,
                

                'pid_roll_kp': 0.0,
                'pid_roll_ki': 0.00,
                'pid_roll_kd': 0.0,
                'pid_roll_deadzone': 0.087266,

                'pid_pitch_kp': 1.0,
                'pid_pitch_ki': 0.0,
                'pid_pitch_kd': 0.0,
                'pid_pitch_deadzone': 0.087266,
            }]
        ),
        
        # 5. Mission Planner Node
        Node(
            package='auv_core',
            executable='mission_planner_node',
            name='mission_planner_node',
            output='screen',
            parameters=[{
                'mission_config': os.path.join(
                    get_package_share_directory('auv_core'),
                    'config', 'mission_config.yaml'
                ),
            }]
        ),

        # 6. RealSense D435i Camera Node — IMU (replaces the STM32 MPU9250)
        #    and, when enable_video is set in imu_params.yaml, the H.264 stream.
        #    Video is off here: this legacy launch has no ground station to
        #    send it to. Use auv_master_launch.py for the full stack.
        Node(
            package='realsense_imu',
            executable='realsense_camera_node',
            name='realsense_camera_node',
            output='screen',
            parameters=[imu_params_file, {'enable_video': False}]
        ),
    ])

