#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import Wrench
from std_msgs.msg import Float64MultiArray

class ThrusterAllocatorNode(Node):
    def __init__(self):
        super().__init__('thruster_allocator_node')
        
        # Declare Parameters
        self.declare_parameter('max_force_newtons', 30.0) # Maximum thrust of a single motor
        self.declare_parameter('min_force_newtons', -30.0) # Maximum reverse thrust
        self.declare_parameter('command_delay_sec', 0.0) # Delay before applying wrench commands (0.0 to disable)
        
        # Default Thruster Allocation Matrix (T) of size 6x6 (6 DOF x 6 Motors)
        # Each column corresponds to a motor and shows its contribution to:
        # [Force_X, Force_Y, Force_Z, Moment_Roll, Moment_Pitch, Moment_Yaw]
        # This default matrix corresponds to 4 vector horizontal thrusters at 45 degree angles 
        # and 2 vertical thrusters.
        # Horizontal angles: M0 at +45, M1 at -45, M2 at -135, M3 at +135
        # Vertical: M4 (port), M5 (starboard)
        # Cos(45) = Sin(45) = 0.707
        
        # Coordinates in meters relative to center of gravity (for torque calculation)
        # M0: x=0.3, y=0.2, z=0.0
        # M1: x=0.3, y=-0.2, z=0.0
        # M2: x=-0.3, y=0.2, z=0.0
        # M3: x=-0.3, y=-0.2, z=0.0
        # M4: x=0.0, y=0.15, z=0.0
        # M5: x=0.0, y=-0.15, z=0.0
        
        # We declare the matrix as a flattened parameter list
        # Old mechanical design TAM:
        # default_tam = [
        #     # M0       M1       M2       M3       M4       M5
        #      0.61,    0.61,    0.61,    0.61,    0.0,     0.0,    # Force_X (Surge)
        #     -0.61,    0.61,   -0.61,    0.61,    0.0,     0.0,    # Force_Y (Sway)
        #     -0.5,    -0.5,    -0.5,    -0.5,     1.0,     1.0,    # Force_Z (Heave)
        #    -0.11755, -0.05045, 0.05045, 0.11755, -0.152,  0.152,  # Moment_Roll
        #      0.04545,-0.11255,-0.11255, 0.04545,  0.0,     0.0,   # Moment_Pitch
        #    -0.19886, -0.19886, 0.19886, 0.19886,  0.0,     0.0    # Moment_Yaw
        # ]bouyo

        # New mechanical design TAM (Decoupled Torques for perfect inversion):
        default_tam = [
            # M0        M1        M2        M3        M4        M5s
             0.6118,  -0.6118,  -0.6118,   0.6118,   0.0000,   0.0000,  # Force_X (Surge)
             -0.6118,   -0.6118,   -0.6118,   -0.6118,   0.0000,   0.0000,  # Force_Y (Sway)
            -0.5015,   0.5015,   0.5015,  -0.5015,   1.0000,  -1.0000,  # Force_Z (Heave)
             0.000000, 0.000000, 0.000000, 0.000000,0.187320,0.187320, # Moment_Roll (Only M4, M5)
             0.105322,-0.105322, 0.054862,-0.054862, 0.000000, 0.000000, # Moment_Pitch (Only M0-M3)
             -0.206140, -0.206140,0.236907,0.236907, 0.000000, 0.000000  # Moment_Yaw (Only M0-M3)
        ]
        
        self.declare_parameter('tam', default_tam)
        
        self.max_force = self.get_parameter('max_force_newtons').value
        self.min_force = self.get_parameter('min_force_newtons').value
        
        # Load and reshape TAM
        tam_flat = self.get_parameter('tam').value
        self.tam = np.array(tam_flat).reshape(6, 6)
        
        # Calculate Pseudo-Inverse of TAM to map Wrench (6x1) -> Motors (6x1)
        self.tam_pinv = np.linalg.pinv(self.tam)
        
        # Subscriptions
        self.wrench_sub = self.create_subscription(
            Wrench,
            '/control/wrench',
            self.wrench_callback,
            10
        )
        
        # Publishers
        self.thruster_pub = self.create_publisher(
            Float64MultiArray,
            '/control/thrusters',
            10
        )
        
        self.delay_timer = None
        self.delayed_tau = None
        self.motors_active = False
        self.was_stopped = False
        
        self.get_logger().info("Thruster Allocator Node Initialized. TAM loaded successfully.")

    def wrench_callback(self, msg):
        # Desired Body Wrench vector (tau)
        tau = np.array([
            msg.force.x,
            msg.force.y,
            msg.force.z,
            msg.torque.x,
            msg.torque.y,
            msg.torque.z
        ])

        # A NaN anywhere in the wrench propagates through the pseudo-inverse
        # into every one of the six motor commands -- np.clip does not filter
        # it, so it would be published as-is and cross the wire to the STM32.
        # A broken controller must produce no thrust, not undefined thrust.
        if not np.all(np.isfinite(tau)):
            self.get_logger().error(
                'Non-finite wrench received; commanding zero thrust.',
                throttle_duration_sec=2.0)
            self.apply_wrench(np.zeros(6))
            return

        # If it's a stop command, apply immediately
        if np.allclose(tau, 0.0):
            if self.delay_timer is not None:
                self.delay_timer.cancel()
                self.delay_timer = None
            self.motors_active = False
            self.apply_wrench(tau)
            if not self.was_stopped:
                self.get_logger().info("STOP command applied immediately.")
                self.was_stopped = True
            return
            
        self.was_stopped = False
        delay_sec = self.get_parameter('command_delay_sec').value
        
        if delay_sec <= 0.0:
            self.apply_wrench(tau)
            return

        if self.motors_active:
            # Safety delay already passed, apply commands immediately for smooth continuous control
            self.apply_wrench(tau)
            return

        self.delayed_tau = tau

        if self.delay_timer is None:
            self.get_logger().info(f"Received non-zero wrench command. Waiting {delay_sec} seconds before applying...")
            self.delay_timer = self.create_timer(delay_sec, self.timer_callback)
        # Intentionally not logging "Timer is already running" here to prevent log spam during continuous input streams.

    def timer_callback(self):
        if self.delay_timer is not None:
            self.delay_timer.cancel()
            self.delay_timer = None
            
        self.motors_active = True
            
        if self.delayed_tau is not None:
            delay_sec = self.get_parameter('command_delay_sec').value
            self.get_logger().info(f"{delay_sec} seconds passed. Motors are now active. Applying wrench command.")
            self.apply_wrench(self.delayed_tau)

    def apply_wrench(self, tau):
        # 1. Allocate forces to each motor: u = T_pinv * tau
        allocated_forces = self.tam_pinv.dot(tau)
        
        # 2. Prevent saturation distortion by scaling all forces proportionally
        max_ratio = 1.0
        for force in allocated_forces:
            if force > 0 and self.max_force > 0:
                max_ratio = max(max_ratio, force / self.max_force)
            elif force < 0 and self.min_force < 0:
                max_ratio = max(max_ratio, force / self.min_force)

        scaled_forces = allocated_forces / max_ratio
        
        # Safety clip in case of any floating point issues
        clamped_forces = np.clip(scaled_forces, self.min_force, self.max_force)
        
        # Convert Force (N) to Normalized Control Command [-1.0, 1.0]
        # Using linear mapping. If your ESC or STM32 handles the quadratic thrust curve, 
        # doing sqrt() here causes a double-scaling error (making magnitudes wrong).
        normalized_cmds = []
        for force in clamped_forces:
            if force >= 0.0:
                if self.max_force > 0.0:
                    cmd = force / self.max_force
                else:
                    cmd = 0.0
            else:
                if abs(self.min_force) > 0.0:
                    cmd = force / abs(self.min_force) # force is negative, so cmd is negative
                else:
                    cmd = 0.0
            normalized_cmds.append(cmd)
            
        # 4. Publish commands
        out_msg = Float64MultiArray()
        out_msg.data = normalized_cmds
        self.thruster_pub.publish(out_msg)

def main(args=None):
    rclpy.init(args=args)
    node = ThrusterAllocatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
