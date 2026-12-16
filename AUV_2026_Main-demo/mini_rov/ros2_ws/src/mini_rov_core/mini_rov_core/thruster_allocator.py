#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray

class ThrusterAllocatorNode(Node):
    def __init__(self):
        super().__init__('mini_rov_thruster_allocator')
        
        self.declare_parameter('max_force_newtons', 30.0)
        self.declare_parameter('min_force_newtons', -30.0)
        
        # Mini ROV has 4 motors.
        # TAM (Thruster Allocation Matrix) of size 6x4 (6 DOF x 4 Motors)
        # Each column corresponds to a motor and shows its contribution to:
        # [Force_X, Force_Y, Force_Z, Moment_Roll, Moment_Pitch, Moment_Yaw]
        # 
        # TODO: Define the physical locations and angles for the 4 motors.
        # Motor 0 (M0): Describe location (e.g. Front-Left, Horizontal/Vertical)
        # Motor 1 (M1): Describe location 
        # Motor 2 (M2): Describe location 
        # Motor 3 (M3): Describe location 
        
        # Example Dummy TAM for a 4-motor ROV (2 horizontal, 2 vertical)
        default_tam = [
            # M0(Port-H) M1(Stbd-H) M2(Port-V) M3(Stbd-V)
            1.0,         1.0,         0.0,         0.0,         # Force_X (Surge)
            0.0,         0.0,         0.0,         0.0,         # Force_Y (Sway)
            0.0,         0.0,         1.0,         1.0,         # Force_Z (Heave)
            0.0,         0.0,         1.0,        -1.0,         # Moment_Roll
            0.0,         0.0,         1.0,         1.0,         # Moment_Pitch
            1.0,        -1.0,         0.0,         0.0          # Moment_Yaw
        ]
        
        self.declare_parameter('tam', default_tam)
        
        self.max_force = self.get_parameter('max_force_newtons').value
        self.min_force = self.get_parameter('min_force_newtons').value
        
        tam_flat = self.get_parameter('tam').value
        self.tam = np.array(tam_flat).reshape(6, 4)
        
        # Pseudo-inverse of TAM to map 6DOF Wrench/Twist -> 4 Motors
        self.tam_pinv = np.linalg.pinv(self.tam)
        
        # Subscribes to the target velocities/forces from the station/Jetson over DDS
        self.subscription = self.create_subscription(
            Twist,
            '/mini_rov/cmd_vel',
            self.cmd_vel_callback,
            10)
            
        self.publisher_ = self.create_publisher(Float64MultiArray, '/mini_rov/motor_pwm', 10)
        self.get_logger().info("Mini ROV Thruster Allocator Node initialized with 4-motor config.")

    def cmd_vel_callback(self, msg):
        # Interpret Twist as desired forces/torques (tau)
        tau = np.array([
            msg.linear.x,
            msg.linear.y,
            msg.linear.z,
            msg.angular.x,
            msg.angular.y,
            msg.angular.z
        ])
        
        # 1. Allocate forces to each motor: u = T_pinv * tau
        allocated_forces = self.tam_pinv.dot(tau)
        
        # 2. Prevent saturation distortion by scaling proportionally
        max_ratio = 1.0
        for force in allocated_forces:
            if force > 0 and self.max_force > 0:
                max_ratio = max(max_ratio, force / self.max_force)
            elif force < 0 and self.min_force < 0:
                max_ratio = max(max_ratio, force / self.min_force)

        scaled_forces = allocated_forces / max_ratio
        
        # Safety clip
        clamped_forces = np.clip(scaled_forces, self.min_force, self.max_force)
        
        # 3. Convert Force (N) to Normalized Control Command [-1.0, 1.0]
        normalized_cmds = []
        for force in clamped_forces:
            if force >= 0.0:
                cmd = force / self.max_force if self.max_force > 0.0 else 0.0
            else:
                cmd = force / abs(self.min_force) if abs(self.min_force) > 0.0 else 0.0
            normalized_cmds.append(cmd)
            
        # 4. Publish commands to PWM driver
        out_msg = Float64MultiArray()
        out_msg.data = normalized_cmds
        self.publisher_.publish(out_msg)

def main(args=None):
    rclpy.init(args=args)
    node = ThrusterAllocatorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
