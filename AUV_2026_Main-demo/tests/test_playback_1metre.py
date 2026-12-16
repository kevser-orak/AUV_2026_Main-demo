import numpy as np
import math
import os

# 1. PID Controller Implementation
class PIDController:
    def __init__(self, kp, ki, kd, max_out, min_out, feed_forward=0.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_out = max_out
        self.min_out = min_out
        self.feed_forward = feed_forward
        
        self.integral = 0.0
        self.prev_error = 0.0
        
    def compute(self, error, dt):
        if dt <= 0.0:
            return 0.0
        self.integral += error * dt
        derivative = (error - self.prev_error) / dt
        self.prev_error = error
        
        output = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative) + self.feed_forward
        return np.clip(output, self.min_out, self.max_out)

# 2. TAM Matrix from thruster_allocator_node
# Old mechanical design TAM:
# TAM = np.array([
    [  0.6118,  -0.6118,   0.6118,   0.6118,   0.0000,   0.0000],  # Force_X (Surge)
    [  0.6118,   0.6118,  -0.6118,   0.6118,   0.0000,   0.0000],  # Force_Y (Sway)
    [ -0.5015,   0.5015,  -0.5015,  -0.5015,   1.0000,  -1.0000],  # Force_Z (Heave)
    [  6.3654,   6.3654,  13.9333, -13.9333, -18.7320, -18.7320],  # Moment_Roll
    [ 10.5322, -10.5322,  -5.4862,  -5.4862,   2.5140,  -2.5140],  # Moment_Pitch
    [ 20.6140,  20.6140,  23.6907, -23.6907,   0.0000,   0.0000]   # Moment_Yaw
])

# New mechanical design TAM:
TAM = np.array([
    [  0.6118,  -0.6118,   0.6118,   0.6118,   0.0000,   0.0000],  # Force_X (Surge)
    [  0.6118,   0.6118,  -0.6118,   0.6118,   0.0000,   0.0000],  # Force_Y (Sway)
    [ -0.5015,   0.5015,  -0.5015,  -0.5015,   1.0000,  -1.0000],  # Force_Z (Heave)
    [  6.3654,   6.3654,  13.9333, -13.9333, -18.7320, -18.7320],  # Moment_Roll
    [ 10.5322, -10.5322,  -5.4862,  -5.4862,   2.5140,  -2.5140],  # Moment_Pitch
    [ 20.6140,  20.6140,  23.6907, -23.6907,   0.0000,   0.0000]   # Moment_Yaw
])

TAM_PINV = np.linalg.pinv(TAM)

def allocate_thrusters(wrench):
    forces = np.dot(TAM_PINV, wrench)
    cmds = []
    for f in forces:
        norm_f = np.clip(f / 5.0, -1.0, 1.0)
        sign = np.sign(norm_f)
        cmd = sign * np.sqrt(np.abs(norm_f))
        cmds.append(cmd)
    return cmds

# 3. Load and parse raw IMU data (imuraw_1metre.txt)
data_path = "/workspace/tests/data/imuraw_1metre.txt"
if not os.path.exists(data_path):
    data_path = "tests/data/imuraw_1metre.txt"

print(f"Reading 1-Meter IMU raw playback data: {data_path}")

imu_data = []
with open(data_path, 'r') as f:
    for line in f:
        parts = line.strip().split(',')
        if len(parts) != 7:
            continue
        imu_data.append([float(x) for x in parts])

imu_data = np.array(imu_data)
N = len(imu_data)

# Process to units
time_raw = imu_data[:, 0]
start_time = time_raw[0]
time_s = (time_raw - start_time) / 1000000.0  # microseconds to seconds

# Process accelerometer to m/s^2 (G_TO_MS2 = 9.81, ACCEL_SCALE = 16384)
acc_x = (imu_data[:, 1] / 16384.0) * 9.81
acc_y = (imu_data[:, 2] / 16384.0) * 9.81
acc_z = ((imu_data[:, 3] - 16384.0) / 16384.0) * 9.81 # Subtract gravity offset

# Process gyroscope to rad/s (GYRO_SCALE = 131.0, DEG_TO_RAD = pi/180)
gyro_x = (imu_data[:, 4] / 131.0) * (np.pi / 180.0)
gyro_y = (imu_data[:, 5] / 131.0) * (np.pi / 180.0)
gyro_z = (imu_data[:, 6] / 131.0) * (np.pi / 180.0)

# 4. Instantiate PID Controllers
depth_pid = PIDController(kp=40.0, ki=2.0, kd=15.0, max_out=40.0, min_out=-40.0, feed_forward=0.0)
speed_pid = PIDController(kp=15.0, ki=0.5, kd=2.0, max_out=25.0, min_out=-25.0)
roll_pid = PIDController(kp=20.0, ki=0.1, kd=5.0, max_out=15.0, min_out=-15.0)
pitch_pid = PIDController(kp=25.0, ki=0.1, kd=5.0, max_out=15.0, min_out=-15.0)
yaw_pid = PIDController(kp=25.0, ki=0.5, kd=8.0, max_out=15.0, min_out=-15.0)

# Setpoints
target_depth = 0.0
target_speed = 0.3
target_roll = 0.0
target_pitch = 0.0
target_yaw = 0.0

# Estimated States
curr_x = 0.0
curr_u = 0.0
curr_z = 0.0

# Euler state estimation from Complementary Filter
curr_roll = 0.0
curr_pitch = 0.0
curr_yaw = 0.0

print(f"Starting simulation over {N} time steps ({time_s[-1]:.2f} seconds)...")

print(f"\n{'Time (s)':<10} {'PosX (m)':<10} {'VelX (m/s)':<12} {'Roll (deg)':<12} {'Pitch (deg)':<12} {'M0 (FL)':<8} {'M1 (RL)':<8} {'M4 (VertR)':<10} {'M5 (VertL)':<10}")
print("-" * 96)

last_t = 0.0
last_printed_t = 0.0
for i in range(1, N):
    t = time_s[i]
    dt = t - last_t
    last_t = t
    
    if dt <= 0.0:
        continue
        
    # 1. COMPLEMENTARY FILTER FOR ROLL & PITCH
    ax = acc_x[i]
    ay = acc_y[i]
    az = acc_z[i] + 9.81  # Add gravity back for orientation estimation
    
    acc_norm = math.sqrt(ax*ax + ay*ay + az*az)
    if acc_norm > 0.01:
        roll_acc = math.atan2(ay, az)
        pitch_acc = math.atan2(-ax, math.sqrt(ay*ay + az*az))
    else:
        roll_acc = curr_roll
        pitch_acc = curr_pitch
        
    # Fuse gyroscope and accelerometer orientations (alpha = 0.98)
    alpha = 0.98
    curr_roll = alpha * (curr_roll + gyro_x[i] * dt) + (1.0 - alpha) * roll_acc
    curr_pitch = alpha * (curr_pitch + gyro_y[i] * dt) + (1.0 - alpha) * pitch_acc
    
    # Integrate yaw gyroscope rate
    curr_yaw += gyro_z[i] * dt
    
    # 2. POSITION INTEGRATION
    curr_u += acc_x[i] * dt
    curr_x += curr_u * dt
    
    if curr_z < target_depth:
        curr_z += 0.05 * dt
        
    # 3. RUN PID LOOPS
    depth_err = target_depth - curr_z
    z_force = depth_pid.compute(depth_err, dt)
    
    speed_err = target_speed - curr_u
    x_force = speed_pid.compute(speed_err, dt)
    
    yaw_err = target_yaw - curr_yaw
    yaw_err = (yaw_err + math.pi) % (2 * math.pi) - math.pi
    yaw_torque = yaw_pid.compute(yaw_err, dt)
    
    roll_err = target_roll - curr_roll
    roll_err = (roll_err + math.pi) % (2 * math.pi) - math.pi
    roll_torque = roll_pid.compute(roll_err, dt)
    
    pitch_err = target_pitch - curr_pitch
    pitch_err = (pitch_err + math.pi) % (2 * math.pi) - math.pi
    pitch_torque = pitch_pid.compute(pitch_err, dt)
    
    # 4. THRUSTER ALLOCATION
    wrench = [x_force, 0.0, -z_force, roll_torque, pitch_torque, yaw_torque]
    cmds = allocate_thrusters(wrench)
    
    # Print progress exactly every 0.25s
    if t >= last_printed_t + 0.25 or i == N - 1:
        last_printed_t = t
        roll_deg = math.degrees(curr_roll)
        pitch_deg = math.degrees(curr_pitch)
        print(f"{t:<10.2f} {curr_x:<10.3f} {curr_u:<12.3f} {roll_deg:<12.2f} {pitch_deg:<12.2f} {cmds[0]:<8.3f} {cmds[1]:<8.3f} {cmds[4]:<10.3f} {cmds[5]:<10.3f}")

print("\nTrajectory simulation complete.")

# 5. DIAGNOSTIC PRINT AROUND T=2.49s
print("\n=== DIAGNOSTIC INSPECTION AROUND t=2.49s ===")
print(f"{'Time (s)':<10} {'Raw Accel X':<15} {'Raw Accel Y':<15} {'Raw Accel Z':<15} {'Raw Gyro X':<15} {'Raw Gyro Y':<15} {'Raw Gyro Z':<15}")
print("-" * 105)
for i in range(1, N):
    t = time_s[i]
    if 2.47 <= t <= 2.51:
        print(f"{t:<10.3f} {imu_data[i, 1]:<15.1f} {imu_data[i, 2]:<15.1f} {imu_data[i, 3]:<15.1f} {imu_data[i, 4]:<15.1f} {imu_data[i, 5]:<15.1f} {imu_data[i, 6]:<15.1f}")
