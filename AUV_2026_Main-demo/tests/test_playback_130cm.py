import numpy as np
import math
import os

# 1. PID Controller Implementation matching waypoint_tracker_node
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
    # wrench: [Fx, Fy, Fz, Tx, Ty, Tz]
    forces = np.dot(TAM_PINV, wrench)
    cmds = []
    # Normalize and apply square root scaling for propeller thrust non-linearity
    for f in forces:
        norm_f = np.clip(f / 5.0, -1.0, 1.0)
        sign = np.sign(norm_f)
        cmd = sign * np.sqrt(np.abs(norm_f))
        cmds.append(cmd)
    return cmds

# 3. Load and parse raw IMU data from localization_demos
data_path = "/workspace/tests/data/video130cm.txt"
if not os.path.exists(data_path):
    data_path = "tests/data/video130cm.txt"

print(f"Reading IMU raw playback data: {data_path}")

# Load two IMUs matching integration.py read_2_imu
imu1, imu2 = [], []
with open(data_path, 'r') as f:
    for line in f:
        parts = line.strip().split(',')
        if len(parts) != 5:
            continue
        p = [int(x) for x in parts]
        if p[0] == 1:
            imu1.append(p[1:])
        elif p[0] == 2:
            imu2.append(p[1:])

imu1 = np.array(imu1, dtype=np.float64)
imu2 = np.array(imu2, dtype=np.float64)

# Trim to same length
N = min(len(imu1), len(imu2))
imu1 = imu1[:N]
imu2 = imu2[:N]

# Merge data by averaging
merged = (imu1 + imu2) / 2.0

# Process to units
time_raw = merged[:, 0]
start_time = time_raw[0]
time_s = (time_raw - start_time) / 1000000.0  # microseconds to seconds

# Process accelerometer to m/s^2 (G_TO_MS2 = 9.81, ACCEL_SCALE = 16384)
acc_x = (merged[:, 1] / 16384.0) * 9.81
acc_y = (merged[:, 2] / 16384.0) * 9.81
acc_z = ((merged[:, 3] - 16384.0) / 16384.0) * 9.81 # Subtract gravity offset

# 4. Instantiate PID Controllers
depth_pid = PIDController(kp=40.0, ki=2.0, kd=15.0, max_out=40.0, min_out=-40.0, feed_forward=-5.0)
speed_pid = PIDController(kp=15.0, ki=0.5, kd=2.0, max_out=25.0, min_out=-25.0)
roll_pid = PIDController(kp=20.0, ki=0.1, kd=5.0, max_out=15.0, min_out=-15.0)
pitch_pid = PIDController(kp=25.0, ki=0.1, kd=5.0, max_out=15.0, min_out=-15.0)
yaw_pid = PIDController(kp=25.0, ki=0.5, kd=8.0, max_out=15.0, min_out=-15.0)

# Setpoints
target_depth = 0.5            # 50cm depth
target_speed = 0.3            # 0.3 m/s forward
target_roll = 0.0
target_pitch = 0.0
target_yaw = 0.0

# Estimated States
curr_x = 0.0
curr_u = 0.0  # forward velocity
curr_z = 0.0  # simulated depth starts at surface

print(f"Starting simulation over {N} time steps ({time_s[-1]:.2f} seconds)...")

# We will record the output commands at intervals
print(f"\n{'Time (s)':<10} {'PosX (m)':<10} {'VelX (m/s)':<12} {'M0 (FL)':<8} {'M1 (RL)':<8} {'M2 (RR)':<8} {'M3 (FR)':<8} {'M4 (VertR)':<10} {'M5 (VertL)':<10}")
print("-" * 92)

last_t = 0.0
for i in range(1, N):
    t = time_s[i]
    dt = t - last_t
    last_t = t
    
    # 1. STATE ESTIMATION INTEGRATION (Simpson/Trapezoidal integration of acceleration)
    # Accelerometer X represents body forward acceleration (acc_x)
    # Velocity (u) integration
    curr_u += acc_x[i] * dt
    # Position (x) integration
    curr_x += curr_u * dt
    
    # Let's simulate a slow dive depth change matching the pressure sensor callback
    # For testing, we assume depth converges towards target to see controller behavior
    if curr_z < target_depth:
        curr_z += 0.05 * dt
        
    # 2. RUN PID LOOPS
    depth_err = target_depth - curr_z
    z_force = depth_pid.compute(depth_err, dt)
    
    speed_err = target_speed - curr_u
    x_force = speed_pid.compute(speed_err, dt)
    
    # Raw IMU yaw is simulated as 0.0 (straight trajectory)
    yaw_err = target_yaw - 0.0
    yaw_torque = yaw_pid.compute(yaw_err, dt)
    
    # Simulate a small roll/pitch deviation from gravity to test active stabilization
    sim_roll = 0.05 * math.sin(t)
    sim_pitch = 0.03 * math.cos(t)
    
    roll_err = target_roll - sim_roll
    roll_torque = roll_pid.compute(roll_err, dt)
    
    pitch_err = target_pitch - sim_pitch
    pitch_torque = pitch_pid.compute(pitch_err, dt)
    
    # 3. THRUSTER ALLOCATION
    # Pack wrench: [Fx, Fy, Fz, Tx, Ty, Tz]
    wrench = [x_force, 0.0, -z_force, roll_torque, pitch_torque, yaw_torque]
    cmds = allocate_thrusters(wrench)
    
    # Print progress every ~0.5 seconds
    if i % 100 == 0 or i == N - 1:
        print(f"{t:<10.2f} {curr_x:<10.3f} {curr_u:<12.3f} {cmds[0]:<8.3f} {cmds[1]:<8.3f} {cmds[2]:<8.3f} {cmds[3]:<8.3f} {cmds[4]:<10.3f} {cmds[5]:<10.3f}")

print("\nTrajectory simulation complete.")
