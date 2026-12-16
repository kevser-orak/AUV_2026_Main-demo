#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu

class PIDController:
    def __init__(self, kp, ki, kd, max_out, min_out, feed_forward=0.0, deadzone=0.0, is_angular=False):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_out = max_out
        self.min_out = min_out
        self.feed_forward = feed_forward
        self.deadzone = deadzone
        self.is_angular = is_angular
        
        self.integral = 0.0
        self.prev_error = 0.0
        self.has_prev = False

    def compute(self, error, dt):
        if dt <= 0.0:
            return 0.0
            
        if error > self.deadzone:
            error -= self.deadzone
        elif error < -self.deadzone:
            error += self.deadzone
        else:
            error = 0.0
            self.integral = 0.0 # Clear integral when inside deadzone
            
        p = self.kp * error
        self.integral += error * dt
        
        if self.ki > 0:
            int_limit = self.max_out / self.ki
            self.integral = max(-int_limit, min(int_limit, self.integral))
            
        i = self.ki * self.integral
        
        if self.has_prev:
            err_diff = error - self.prev_error
            if self.is_angular:
                err_diff = (err_diff + math.pi) % (2 * math.pi) - math.pi
            d = self.kd * err_diff / dt
        else:
            d = 0.0
            self.has_prev = True
            
        self.prev_error = error
        
        output = p + i + d + self.feed_forward
        return max(self.min_out, min(self.max_out, output))

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0
        self.has_prev = False

class PIDControllerNode(Node):
    def __init__(self):
        super().__init__('mini_rov_pid_controller')
        self.get_logger().info("Mini ROV PID Controller initialized on Pi Zero.")
        
        # Typical mini ROV stabilization (Roll/Pitch auto-leveling)
        self.declare_parameter('pid_roll_kp', 0.5)
        self.declare_parameter('pid_roll_ki', 0.01)
        self.declare_parameter('pid_roll_kd', 0.1)
        
        self.declare_parameter('pid_pitch_kp', 0.5)
        self.declare_parameter('pid_pitch_ki', 0.01)
        self.declare_parameter('pid_pitch_kd', 0.1)
        
        self.roll_pid = PIDController(
            kp=self.get_parameter('pid_roll_kp').value,
            ki=self.get_parameter('pid_roll_ki').value,
            kd=self.get_parameter('pid_roll_kd').value,
            max_out=15.0, min_out=-15.0, is_angular=True
        )
        
        self.pitch_pid = PIDController(
            kp=self.get_parameter('pid_pitch_kp').value,
            ki=self.get_parameter('pid_pitch_ki').value,
            kd=self.get_parameter('pid_pitch_kd').value,
            max_out=15.0, min_out=-15.0, is_angular=True
        )
        
        self.imu_sub = self.create_subscription(Imu, '/mini_rov/imu', self.imu_callback, 10)
        # Note: Depending on your system design, the PID might publish to an internal topic 
        # which is then merged with joystick commands before the allocator. 
        # Here we just publish to cmd_vel_pid.
        self.cmd_vel_pub = self.create_publisher(Twist, '/mini_rov/cmd_vel_pid', 10)
        
        self.last_update_time = None

    def quaternion_to_euler(self, q):
        sinr_cosp = 2 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2 * (q.w * q.y - q.z * q.x)
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi / 2, sinp)
        else:
            pitch = math.asin(sinp)

        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return roll, pitch, yaw

    def imu_callback(self, msg):
        now = self.get_clock().now()
        if self.last_update_time is None:
            self.last_update_time = now
            return
            
        dt = (now - self.last_update_time).nanoseconds / 1e9
        self.last_update_time = now
        
        if dt <= 0.0:
            return
            
        q = msg.orientation
        curr_roll, curr_pitch, _ = self.quaternion_to_euler(q)
        
        # Assume target roll and pitch is 0 (auto-leveling mode)
        target_roll = 0.0
        target_pitch = 0.0
        
        roll_error = (target_roll - curr_roll + math.pi) % (2 * math.pi) - math.pi
        pitch_error = (target_pitch - curr_pitch + math.pi) % (2 * math.pi) - math.pi
        
        roll_cmd = self.roll_pid.compute(roll_error, dt)
        pitch_cmd = self.pitch_pid.compute(pitch_error, dt)
        
        out_msg = Twist()
        # Publish correction on angular axes
        out_msg.angular.x = roll_cmd
        out_msg.angular.y = pitch_cmd
        
        self.cmd_vel_pub.publish(out_msg)

def main(args=None):
    rclpy.init(args=args)
    node = PIDControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
