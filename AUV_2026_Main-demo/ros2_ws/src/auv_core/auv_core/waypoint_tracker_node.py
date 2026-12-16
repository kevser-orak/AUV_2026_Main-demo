#!/usr/bin/env python3
"""
Waypoint Tracker — the IMU-referenced control cascade.

Holds an absolute heading, stabilises roll and pitch, and passes through
open-loop surge and heave. The PID implementation lives in auv_core.pid and is
shared with the visual servo; each controller here owns a separate instance, so
the visual yaw loop and this heading loop never share integral state.
"""
import rclpy
from rclpy.node import Node
import math
from geometry_msgs.msg import Wrench
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64

from auv_core.pid import PIDController


class WaypointTrackerNode(Node):
    def __init__(self):
        super().__init__('waypoint_tracker_node')
        
        # Declare PID parameters
        # Depth (Z) PID parameters
        # self.declare_parameter('pid_depth_kp', 3.0)
        # self.declare_parameter('pid_depth_ki', 0.2)
        # self.declare_parameter('pid_depth_kd', 1.0)
        # self.declare_parameter('buoyancy_comp', 0.0) # Feed-forward buoyancy compensation force (N)
        
        self.declare_parameter('pid_yaw_kp', 0.06)
        self.declare_parameter('pid_yaw_ki', 0.001)
        self.declare_parameter('pid_yaw_kd', 0.02)
        self.declare_parameter('pid_yaw_deadzone', 0.0349) # 2 degrees deadzone
        self.declare_parameter('pid_yaw_ff_gain', 10.0) # Feed-forward gain for yaw rate
        
        # Forward speed PID parameters
        # self.declare_parameter('pid_speed_kp', 1.6)
        # self.declare_parameter('pid_speed_ki', 0.04)
        # self.declare_parameter('pid_speed_kd', 0.2)

        # Roll stabilization PID parameters
        self.declare_parameter('pid_roll_kp', 0.05)
        self.declare_parameter('pid_roll_ki', 0.00025)
        self.declare_parameter('pid_roll_kd', 0.01)
        self.declare_parameter('pid_roll_deadzone', 0.087266) # 5 degrees deadzone

        # Pitch stabilization PID parameters
        self.declare_parameter('pid_pitch_kp', 0.06)
        self.declare_parameter('pid_pitch_ki', 0.00025)
        self.declare_parameter('pid_pitch_kd', 0.01)
        self.declare_parameter('pid_pitch_deadzone', 0.087266) # 5 degrees deadzone
        
        self.declare_parameter('max_force_newtons', 30.0) # Used to scale percentage force commands
        self.declare_parameter('min_force_newtons', -20.0)

        # Attitude older than this is not worth acting on. Without this the
        # node would keep commanding torque from the last quaternion it ever
        # saw, which is indistinguishable from "the vehicle is perfectly level"
        # right up until it isn't.
        self.declare_parameter('odom_timeout_sec', 1.0)

        # Output topics. The autonomous wrench no longer goes straight to the
        # allocator — cmd_mux_node arbitrates between it and the pilot.
        self.declare_parameter('wrench_topic', '/control/wrench_auto')
        self.declare_parameter('stab_wrench_topic', '/control/wrench_stab')

        self.target_vertical_force = 0.0
        self.target_yaw = 0.0
        self.target_yaw_rate = 0.0
        self.target_forward_force = 0.0 # Default force to go straight forward
        
        # Current states from Odometry
        self.curr_x = 0.0
        self.curr_y = 0.0
        # self.curr_z = 0.0
        self.curr_roll = 0.0
        self.curr_pitch = 0.0
        self.curr_yaw = 0.0
        # self.curr_u = 0.0 # forward velocity
        
        self.odom_received = False
        self.last_update_time = None
        self.last_odom_time = None
        self._odom_stale = False
        
        # Initialize PID controllers
        # self.depth_pid = ...
        
        self.yaw_pid = PIDController(
            kp=self.get_parameter('pid_yaw_kp').value,
            ki=self.get_parameter('pid_yaw_ki').value,
            kd=self.get_parameter('pid_yaw_kd').value,
            max_out=15.0, min_out=-15.0,
            deadzone=self.get_parameter('pid_yaw_deadzone').value,
            is_angular=True
        )
        
        # self.speed_pid = PIDController(...)

        self.roll_pid = PIDController(
            kp=self.get_parameter('pid_roll_kp').value,
            ki=self.get_parameter('pid_roll_ki').value,
            kd=self.get_parameter('pid_roll_kd').value,
            max_out=15.0, min_out=-15.0,
            deadzone=self.get_parameter('pid_roll_deadzone').value,
            is_angular=True
        )

        self.pitch_pid = PIDController(
            kp=self.get_parameter('pid_pitch_kp').value,
            ki=self.get_parameter('pid_pitch_ki').value,
            kd=self.get_parameter('pid_pitch_kd').value,
            max_out=15.0, min_out=-15.0,
            deadzone=self.get_parameter('pid_pitch_deadzone').value,
            is_angular=True
        )
        
        # Subscriptions
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )
        self.target_vertical_force_sub = self.create_subscription(
            Float64,
            '/control/target_vertical_force',
            self.target_vertical_force_callback,
            10
        )
        self.target_yaw_sub = self.create_subscription(
            Float64,
            '/control/target_yaw',
            self.target_yaw_callback,
            10
        )
        self.target_yaw_rate_sub = self.create_subscription(
            Float64,
            '/control/target_yaw_rate',
            self.target_yaw_rate_callback,
            10
        )
        self.target_force_sub = self.create_subscription(
            Float64,
            '/control/target_forward_force',
            self.target_force_callback,
            10
        )
        
        # Publishers
        self.wrench_pub = self.create_publisher(
            Wrench,
            self.get_parameter('wrench_topic').value,
            10
        )
        # Roll/pitch stabilization only. The mux sums this into the pilot's
        # wrench so manual flying keeps active attitude stabilization.
        self.stab_wrench_pub = self.create_publisher(
            Wrench,
            self.get_parameter('stab_wrench_topic').value,
            10
        )
        
        # Timer to run controller loop (e.g. 50 Hz)
        self.control_timer = self.create_timer(0.02, self.control_loop)
        self.get_logger().info("Waypoint Tracker Node Initialized.")

    def odom_callback(self, msg):
        self.curr_x = msg.pose.pose.position.x
        self.curr_y = msg.pose.pose.position.y
        # self.curr_z = -msg.pose.pose.position.z # depth is positive Z down
        
        # Extract roll, pitch, yaw from quaternion
        q = msg.pose.pose.orientation
        self.curr_roll, self.curr_pitch, self.curr_yaw = self.quaternion_to_euler(q)
        
        # Extract forward velocity
        # self.curr_u = msg.twist.twist.linear.x

        self.odom_received = True
        self.last_odom_time = self.get_clock().now()

    def target_vertical_force_callback(self, msg):
        self.target_vertical_force = msg.data
        
    def target_yaw_callback(self, msg):
        # Bound target yaw between -pi and pi
        self.target_yaw = (msg.data + math.pi) % (2 * math.pi) - math.pi
        
    def target_yaw_rate_callback(self, msg):
        self.target_yaw_rate = msg.data
        
    def target_force_callback(self, msg):
        self.target_forward_force = msg.data

    def control_loop(self):
        if not self.odom_received:
            # Wait for valid state data before attempting to control
            return

        now = self.get_clock().now()

        # Attitude that has stopped arriving is worse than no attitude: every
        # PID here would keep driving torque from a frozen quaternion. Zero the
        # wrench, drop the accumulated terms, and wait for the estimator.
        odom_age = (now - self.last_odom_time).nanoseconds / 1e9
        if odom_age > float(self.get_parameter('odom_timeout_sec').value):
            if not self._odom_stale:
                self.get_logger().error(
                    f'Odometry stale for {odom_age:.2f}s — zeroing the autonomous '
                    f'wrench and resetting the PIDs.')
                self._odom_stale = True
            self.yaw_pid.reset()
            self.roll_pid.reset()
            self.pitch_pid.reset()
            self.last_update_time = now
            self.wrench_pub.publish(Wrench())
            self.stab_wrench_pub.publish(Wrench())
            return

        if self._odom_stale:
            self.get_logger().info('Odometry recovered. Resuming control.')
            self._odom_stale = False
            # The gap counts as a discontinuity: start the derivative fresh.
            self.last_update_time = now
            return

        if self.last_update_time is None:
            self.last_update_time = now
            return

        dt = (now - self.last_update_time).nanoseconds / 1e9
        self.last_update_time = now

        if dt <= 0.0:
            return
            
        # Update PID parameters dynamically at runtime
        # self.depth_pid.kp = self.get_parameter('pid_depth_kp').value
        # self.depth_pid.ki = self.get_parameter('pid_depth_ki').value
        # self.depth_pid.kd = self.get_parameter('pid_depth_kd').value
        # self.depth_pid.feed_forward = self.get_parameter('buoyancy_comp').value

        self.yaw_pid.kp = self.get_parameter('pid_yaw_kp').value
        self.yaw_pid.ki = self.get_parameter('pid_yaw_ki').value
        self.yaw_pid.kd = self.get_parameter('pid_yaw_kd').value
        self.yaw_pid.deadzone = self.get_parameter('pid_yaw_deadzone').value
        self.yaw_pid.feed_forward = self.target_yaw_rate * self.get_parameter('pid_yaw_ff_gain').value

        # self.speed_pid.kp = self.get_parameter('pid_speed_kp').value
        # self.speed_pid.ki = self.get_parameter('pid_speed_ki').value
        # self.speed_pid.kd = self.get_parameter('pid_speed_kd').value

        self.roll_pid.kp = self.get_parameter('pid_roll_kp').value
        self.roll_pid.ki = self.get_parameter('pid_roll_ki').value
        self.roll_pid.kd = self.get_parameter('pid_roll_kd').value
        self.roll_pid.deadzone = self.get_parameter('pid_roll_deadzone').value

        self.pitch_pid.kp = self.get_parameter('pid_pitch_kp').value
        self.pitch_pid.ki = self.get_parameter('pid_pitch_ki').value
        self.pitch_pid.kd = self.get_parameter('pid_pitch_kd').value
        self.pitch_pid.deadzone = self.get_parameter('pid_pitch_deadzone').value
        
        max_force = self.get_parameter('max_force_newtons').value
        min_force = self.get_parameter('min_force_newtons').value
            
        # 1. Depth (Z) Control Loop
        # depth_error = self.target_depth - self.curr_z
        # z_force = self.depth_pid.compute(depth_error, dt)
        
        # 2. Heading (Yaw) Control Loop
        yaw_error = self.target_yaw - self.curr_yaw
        yaw_error = (yaw_error + math.pi) % (2 * math.pi) - math.pi
        yaw_torque = self.yaw_pid.compute(yaw_error, dt)
        
        # 3. Forward Force (X) Open Loop
        if self.target_forward_force >= 0:
            x_force = self.target_forward_force * max_force
        else:
            x_force = self.target_forward_force * abs(min_force)

        # 4. Active Roll Stabilization
        target_roll = 0.0
        roll_error = target_roll - self.curr_roll
        roll_error = (roll_error + math.pi) % (2 * math.pi) - math.pi
        roll_torque = self.roll_pid.compute(roll_error, dt)

        # 5. Active Pitch Stabilization
        target_pitch = 0.0
        pitch_error = target_pitch - self.curr_pitch
        pitch_error = (pitch_error + math.pi) % (2 * math.pi) - math.pi
        pitch_torque = self.pitch_pid.compute(pitch_error, dt)
        
        # 6. Package and publish Wrench command
        wrench = Wrench()
        wrench.force.x = x_force
        wrench.force.y = 0.0
        
        if self.target_vertical_force >= 0:
            z_force = self.target_vertical_force * max_force
        else:
            z_force = self.target_vertical_force * abs(min_force)
        wrench.force.z = z_force # Open-loop vertical force scaled by max/min_force
        
        # Moments
        wrench.torque.x = roll_torque   # Active roll stabilization
        wrench.torque.y = pitch_torque  # Active pitch stabilization
        wrench.torque.z = yaw_torque    # Active yaw control
        
        self.wrench_pub.publish(wrench)

        # 7. Stabilization-only wrench for the manual path
        stab = Wrench()
        stab.torque.x = roll_torque
        stab.torque.y = pitch_torque
        self.stab_wrench_pub.publish(stab)

    def quaternion_to_euler(self, q):
        # Roll (x-axis rotation)
        sinr_cosp = 2 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        # Pitch (y-axis rotation)
        sinp = 2 * (q.w * q.y - q.z * q.x)
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi / 2, sinp)
        else:
            pitch = math.asin(sinp)

        # Yaw (z-axis rotation)
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return roll, pitch, yaw

def main(args=None):
    rclpy.init(args=args)
    node = WaypointTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
