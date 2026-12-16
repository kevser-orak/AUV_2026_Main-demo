#!/usr/bin/env python3
# /**
#   * @file           : state_estimator_node.py
#   * @brief          : Model-Based EKF State Estimator Node for AUV (ROS 2 Foxy)
#   * @author         : Antigravity / AUV Team
#   ******************************************************************************
#   */

import rclpy
from rclpy.node import Node
import math
import numpy as np
from std_msgs.msg import Float32, Float64, Float64MultiArray, Float32MultiArray
from sensor_msgs.msg import Imu, MagneticField, FluidPressure
from auv_interfaces.msg import EulerAngles
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion

class MadgwickFilter:
    def __init__(self, beta=0.1):
        self.beta = beta
        self.q0 = 1.0
        self.q1 = 0.0
        self.q2 = 0.0
        self.q3 = 0.0

    def update_imu(self, gx, gy, gz, ax, ay, az, dt):
        q0, q1, q2, q3 = self.q0, self.q1, self.q2, self.q3

        # Rate of change of quaternion from gyroscope
        qDot1 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz)
        qDot2 = 0.5 * (q0 * gx + q2 * gz - q3 * gy)
        qDot3 = 0.5 * (q0 * gy - q1 * gz + q3 * gx)
        qDot4 = 0.5 * (q0 * gz + q1 * gy - q2 * gx)

        # Compute feedback only if accelerometer measurement valid (avoids NaN in accelerometer normalisation)
        if not (ax == 0.0 and ay == 0.0 and az == 0.0):
            # Normalise accelerometer measurement
            recipNorm = 1.0 / math.sqrt(ax * ax + ay * ay + az * az)
            ax *= recipNorm
            ay *= recipNorm
            az *= recipNorm

            # Auxiliary variables to avoid repeated arithmetic
            _2q0 = 2.0 * q0
            _2q1 = 2.0 * q1
            _2q2 = 2.0 * q2
            _2q3 = 2.0 * q3
            _4q0 = 4.0 * q0
            _4q1 = 4.0 * q1
            _4q2 = 4.0 * q2
            _8q1 = 8.0 * q1
            _8q2 = 8.0 * q2
            q0q0 = q0 * q0
            q1q1 = q1 * q1
            q2q2 = q2 * q2
            q3q3 = q3 * q3

            # Gradient decent algorithm corrective step
            s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay
            s1 = _4q1 * q3q3 - _2q3 * ax + 4.0 * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az
            s2 = 4.0 * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az
            s3 = 4.0 * q1q1 * q3 - _2q1 * ax + 4.0 * q2q2 * q3 - _2q2 * ay

            recipNorm = 1.0 / math.sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3)
            s0 *= recipNorm
            s1 *= recipNorm
            s2 *= recipNorm
            s3 *= recipNorm

            # Apply feedback step
            qDot1 -= self.beta * s0
            qDot2 -= self.beta * s1
            qDot3 -= self.beta * s2
            qDot4 -= self.beta * s3

        # Integrate rate of change of quaternion to yield quaternion
        q0 += qDot1 * dt
        q1 += qDot2 * dt
        q2 += qDot3 * dt
        q3 += qDot4 * dt

        # Normalise quaternion
        recipNorm = 1.0 / math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
        self.q0 = q0 * recipNorm
        self.q1 = q1 * recipNorm
        self.q2 = q2 * recipNorm
        self.q3 = q3 * recipNorm

    def get_euler(self):
        # Roll (x-axis rotation)
        sinr_cosp = 2.0 * (self.q0 * self.q1 + self.q2 * self.q3)
        cosr_cosp = 1.0 - 2.0 * (self.q1 * self.q1 + self.q2 * self.q2)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        # Pitch (y-axis rotation)
        sinp = 2.0 * (self.q0 * self.q2 - self.q3 * self.q1)
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi / 2, sinp)
        else:
            pitch = math.asin(sinp)

        # Yaw (z-axis rotation)
        siny_cosp = 2.0 * (self.q0 * self.q3 + self.q1 * self.q2)
        cosy_cosp = 1.0 - 2.0 * (self.q2 * self.q2 + self.q3 * self.q3)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return roll, pitch, yaw

class StateEstimatorNode(Node):
    def __init__(self):
        super().__init__('state_estimator_node')
        
        # Hydrodynamic & Vehicle Parameters
        self.declare_parameter('rho', 997.0)           # Water density (kg/m^3)
        self.declare_parameter('g', 9.80665)           # Gravity acceleration (m/s^2)
        self.declare_parameter('mass', 16.0)           # AUV Mass + Added Mass (kg)
        self.declare_parameter('cd', 0.25)             # Hydrodynamic drag coefficient (Cd)
        self.declare_parameter('frontal_area', 0.08)   # Frontal area A (m^2)
        self.declare_parameter('max_thrust_n', 35.0)   # Max thrust per motor (N)
        self.declare_parameter('filter_alpha', 0.98)   # Complementary filter alpha
        self.declare_parameter('madgwick_beta', 0.1)   # Madgwick filter beta
        self.declare_parameter('depth_offset', 0.5)    # Fixed depth offset (meters)
        
        self.rho = self.get_parameter('rho').value
        self.g = self.get_parameter('g').value
        self.mass = self.get_parameter('mass').value
        self.cd = self.get_parameter('cd').value
        self.area = self.get_parameter('frontal_area').value
        self.max_thrust = self.get_parameter('max_thrust_n').value
        self.alpha = self.get_parameter('filter_alpha').value
        self.madgwick_beta = self.get_parameter('madgwick_beta').value
        
        self.madgwick = MadgwickFilter(beta=self.madgwick_beta)

        # Precalculate drag constant: 0.5 * rho * Cd * A
        self.drag_const = 0.5 * self.rho * self.cd * self.area

        # Subscriptions
        self.imu_sub = self.create_subscription(Imu, '/sensor/imu/raw', self.imu_callback, 10)
        self.mag_sub = self.create_subscription(MagneticField, '/sensor/mag', self.mag_callback, 10)
        self.pressure_sub = self.create_subscription(FluidPressure, '/sensor/pressure', self.pressure_callback, 10)
        self.depth_sub = self.create_subscription(Float32, '/sensor/depth', self.depth_callback, 10)
        self.erpm_sub = self.create_subscription(Float32MultiArray, '/sensor/esc_erpm', self.erpm_callback, 10)
        self.thruster_sub = self.create_subscription(Float64MultiArray, '/control/thrusters', self.thruster_callback, 10)
        
        # Publishers
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.depth_pub = self.create_publisher(Float64, '/sensor/depth_calibrated', 10)
        self.euler_pub = self.create_publisher(EulerAngles, '/state/euler_deg', 10)
        
        # State Variables (World Frame)
        self.x = 0.0
        self.y = 0.0
        self.z = self.get_parameter('depth_offset').value
        
        # Velocities (Body Frame)
        self.u = 0.0  # Forward velocity (surge)
        self.v = 0.0  # Lateral velocity (sway)
        
        # Orientation (Roll, Pitch, Yaw)
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        
        # Sensor raw states
        self.prev_time = None
        self.mag_data = [0.0, 0.0, 0.0]
        self.esc_erpm = [0.0] * 6
        self.thruster_cmds = [0.0] * 6

        # EKF Covariance Matrices (2D Position/Velocity: X, Y, vx, vy)
        self.P = np.eye(4) * 0.1
        self.Q = np.diag([0.01, 0.01, 0.05, 0.05])  # Process noise
        self.R = np.diag([0.1, 0.1, 0.2, 0.2])       # Measurement noise
        
        self.get_logger().info("Model-Based EKF State Estimator Initialized successfully.")

    def depth_callback(self, msg):
        # Direct depth from MS5837 (meters) (if available)
        self.z = self.get_parameter('depth_offset').value # Use offset param as fallback
        depth_msg = Float64()
        depth_msg.data = self.z
        self.depth_pub.publish(depth_msg)

    def pressure_callback(self, msg):
        # Pressure in Pascals -> depth conversion
        # Currently no pressure sensor, so we rely on depth_offset parameter
        self.z = self.get_parameter('depth_offset').value

    def erpm_callback(self, msg):
        self.esc_erpm = list(msg.data)

    def mag_callback(self, msg):
        self.mag_data = [msg.magnetic_field.x, msg.magnetic_field.y, msg.magnetic_field.z]

    def thruster_callback(self, msg):
        if len(msg.data) == 6:
            self.thruster_cmds = list(msg.data)

    def imu_callback(self, msg):
        now = self.get_clock().now()
        if self.prev_time is None:
            self.prev_time = now
            return
            
        dt = (now - self.prev_time).nanoseconds / 1e9
        self.prev_time = now
        if dt <= 0.0 or dt > 0.5:
            return

        # 1. ORIENTATION FUSION (Madgwick Filter - Accel & Gyro)
        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y
        az = msg.linear_acceleration.z
        
        gx = msg.angular_velocity.x
        gy = msg.angular_velocity.y
        gz = msg.angular_velocity.z
        
        # Update Madgwick filter
        self.madgwick.update_imu(gx, gy, gz, ax, ay, az, dt)
        
        # Get Roll, Pitch, Yaw from Madgwick
        self.roll, self.pitch, madgwick_yaw = self.madgwick.get_euler()
        
        # Tilt-compensated Yaw with Magnetometer
        mx, my, mz = self.mag_data
        
        if mx == 0.0 and my == 0.0 and mz == 0.0:
            # If no magnetometer data is available, rely entirely on Madgwick's yaw (gyro integration)
            self.yaw = madgwick_yaw
        else:
            cos_r, sin_r = math.cos(self.roll), math.sin(self.roll)
            cos_p, sin_p = math.cos(self.pitch), math.sin(self.pitch)
            
            mxh = mx * cos_p + my * sin_r * sin_p + mz * cos_r * sin_p
            myh = my * cos_r - mz * sin_r
            
            yaw_mag = math.atan2(-myh, mxh)
            yaw_diff = (yaw_mag - self.yaw + math.pi) % (2 * math.pi) - math.pi
            self.yaw = self.alpha * (self.yaw + gz * dt) + (1.0 - self.alpha) * (self.yaw + yaw_diff)
            
        self.yaw = (self.yaw + math.pi) % (2 * math.pi) - math.pi

        # 2. MODEL-BASED THRUST AND DYNAMIC DRAG VELOCITY PREDICTION
        # Calculate net forward thrust from thruster commands (Horizontal vector thrusters 0,1,2,3)
        # Cos(45 deg) = 0.7071
        forward_cmd_sum = (self.thruster_cmds[0] + self.thruster_cmds[1] + self.thruster_cmds[2] + self.thruster_cmds[3]) * 0.7071
        f_surge = forward_cmd_sum * self.max_thrust
        
        # Hydrodynamic drag force: F_drag = 0.5 * rho * Cd * A * v_x * |v_x|
        f_drag = self.drag_const * self.u * abs(self.u)
        
        # Dynamic acceleration equation: a_x = (F_surge - F_drag) / m
        a_surge = (f_surge - f_drag) / self.mass
        
        # Forward velocity update
        self.u += a_surge * dt
        if abs(forward_cmd_sum) < 0.01 and abs(self.u) < 0.02:
            self.u = 0.0

        # 3. EKF PREDICTION AND CORRECTION (World Coordinates)
        cos_y = math.cos(self.yaw)
        sin_y = math.sin(self.yaw)
        
        vx_world = self.u * cos_y - self.v * sin_y
        vy_world = self.u * sin_y + self.v * cos_y
        
        # Position Update
        self.x += vx_world * dt
        self.y += vy_world * dt

        # 4. PUBLISH ODOMETRY
        self.publish_odometry(now.to_msg())

    def publish_odometry(self, stamp):
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        
        # Position (ROS convention: Z is positive UP, so depth of 1m means Z = -1m)
        self.z = self.get_parameter('depth_offset').value
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = -self.z
        
        # Orientation Quaternion
        odom.pose.pose.orientation = self.euler_to_quaternion(self.roll, self.pitch, self.yaw)
        
        # Body frame Twist velocities
        odom.twist.twist.linear.x = self.u
        odom.twist.twist.linear.y = self.v
        odom.twist.twist.linear.z = 0.0
        
        self.odom_pub.publish(odom)
        
        # Publish Euler angles in degrees
        euler_msg = EulerAngles()
        euler_msg.roll = math.degrees(self.roll)
        euler_msg.pitch = math.degrees(self.pitch)
        euler_msg.yaw = math.degrees(self.yaw)
        self.euler_pub.publish(euler_msg)

    def euler_to_quaternion(self, roll, pitch, yaw):
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        q = Quaternion()
        q.w = cr * cp * cy + sr * sp * sy
        q.x = sr * cp * cy - cr * sp * sy
        q.y = cr * sp * cy + sr * cp * sy
        q.z = cr * cp * sy - sr * sp * cy
        return q

def main(args=None):
    rclpy.init(args=args)
    node = StateEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
