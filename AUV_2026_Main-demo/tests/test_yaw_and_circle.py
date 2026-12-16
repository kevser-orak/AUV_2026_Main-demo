import numpy as np
import math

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
#     [  0.6118,  -0.6118,   0.6118,   0.6118,   0.0000,   0.0000],  # Force_X (Surge)
#     [  0.6118,   0.6118,  -0.6118,   0.6118,   0.0000,   0.0000],  # Force_Y (Sway)
#     [ -0.5015,   0.5015,  -0.5015,  -0.5015,   1.0000,  -1.0000],  # Force_Z (Heave)
#     [  6.3654,   6.3654,  13.9333, -13.9333, -18.7320, -18.7320],  # Moment_Roll
#     [ 10.5322, -10.5322,  -5.4862,  -5.4862,   2.5140,  -2.5140],  # Moment_Pitch
#     [ 20.6140,  20.6140,  23.6907, -23.6907,   0.0000,   0.0000]   # Moment_Yaw
# ])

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

# 3. Closed-Loop Simulation Setup
# AUV physical properties
mass = 15.0          # kg
inertia_z = 2.5     # kg*m^2 (yaw inertia)
drag_x = 30.0        # linear drag forward (kg/m)
drag_yaw = 8.0       # angular drag yaw (N*m*s/rad)

# Controllers
speed_pid = PIDController(kp=15.0, ki=0.5, kd=2.0, max_out=25.0, min_out=-25.0)
yaw_pid = PIDController(kp=25.0, ki=0.5, kd=8.0, max_out=15.0, min_out=-15.0)

# States
x, y = 0.0, 0.0      # world position
yaw = 0.0            # world yaw orientation
u = 0.0              # body forward velocity
r = 0.0              # body yaw velocity (rad/s)

dt = 0.05            # 20 Hz simulation rate
sim_time = 0.0

# Phase 1: Turn Right to -90 degrees (-1.57 rad) over 5 seconds
print("=== PHASE 1: TURN RIGHT TO -90 DEGREES (-1.57 RAD) ===")
print(f"{'Time (s)':<10} {'Yaw (deg)':<12} {'YawRate':<10} {'M0 (FL)':<8} {'M1 (RL)':<8} {'M2 (RR)':<8} {'M3 (FR)':<8}")
print("-" * 76)

target_yaw = -math.pi / 2.0  # -90 deg
target_speed = 0.0

last_print_t = -0.25
for step in range(int(5.0 / dt)):
    sim_time = step * dt
    
    # PID control loops
    yaw_err = target_yaw - yaw
    # Wrap to [-pi, pi]
    yaw_err = (yaw_err + math.pi) % (2 * math.pi) - math.pi
    yaw_torque = yaw_pid.compute(yaw_err, dt)
    
    speed_err = target_speed - u
    x_force = speed_pid.compute(speed_err, dt)
    
    # Solve allocation (zero roll/pitch/heave for simplicity)
    wrench = [x_force, 0.0, 0.0, 0.0, 0.0, yaw_torque]
    cmds = allocate_thrusters(wrench)
    
    # Physics Integration (AUV dynamic model)
    # Forward acceleration: F_x = mass * du/dt + drag * u * |u|
    du = (x_force - drag_x * u * abs(u)) / mass
    u += du * dt
    
    # Yaw acceleration: T_z = inertia * dr/dt + drag_yaw * r
    dr = (yaw_torque - drag_yaw * r) / inertia_z
    r += dr * dt
    yaw += r * dt
    
    # Print progress
    if sim_time >= last_print_t + 0.5:
        last_print_t = sim_time
        print(f"{sim_time:<10.2f} {math.degrees(yaw):<12.1f} {math.degrees(r):<10.1f} {cmds[0]:<8.3f} {cmds[1]:<8.3f} {cmds[2]:<8.3f} {cmds[3]:<8.3f}")

# Phase 2: Circle Tracing over 20 seconds
print("\n=== PHASE 2: TRACING A 1.9m DIAMETER CIRCLE AT 0.3m/s ===")
print(f"{'Time (s)':<10} {'PosX (m)':<10} {'PosY (m)':<10} {'Yaw (deg)':<12} {'TargetYaw':<12} {'M0 (FL)':<8} {'M1 (RL)':<8} {'M2 (RR)':<8} {'M3 (FR)':<8}")
print("-" * 92)

start_time = 5.0
circle_duration = 20.0
target_speed = 0.3
circle_start_yaw = yaw  # Should be close to -pi/2

last_print_t = 4.75
for step in range(int(circle_duration / dt)):
    sim_time = start_time + step * dt
    
    # Ramp target yaw continuously by -360 degrees (-2*pi rad) over 20s
    progress = step * dt / circle_duration
    current_target_yaw = circle_start_yaw - progress * (2.0 * math.pi)
    
    # PID control loops
    yaw_err = current_target_yaw - yaw
    yaw_err = (yaw_err + math.pi) % (2 * math.pi) - math.pi
    yaw_torque = yaw_pid.compute(yaw_err, dt)
    
    speed_err = target_speed - u
    x_force = speed_pid.compute(speed_err, dt)
    
    # Solve allocation
    wrench = [x_force, 0.0, 0.0, 0.0, 0.0, yaw_torque]
    cmds = allocate_thrusters(wrench)
    
    # Physics Integration
    du = (x_force - drag_x * u * abs(u)) / mass
    u += du * dt
    
    dr = (yaw_torque - drag_yaw * r) / inertia_z
    r += dr * dt
    yaw += r * dt
    
    # Position integration in world frame
    x += u * math.cos(yaw) * dt
    y += u * math.sin(yaw) * dt
    
    # Print progress
    if sim_time >= last_print_t + 1.0:
        last_print_t = sim_time
        print(f"{sim_time:<10.2f} {x:<10.3f} {y:<10.3f} {math.degrees(yaw):<12.1f} {math.degrees(current_target_yaw):<12.1f} {cmds[0]:<8.3f} {cmds[1]:<8.3f} {cmds[2]:<8.3f} {cmds[3]:<8.3f}")

print(f"\nFinal circle radius achieved: {math.sqrt(x**2 + y**2):.3f} meters (Target: ~0.95m)")
