import numpy as np
import math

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

# TAM Matrix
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

mass = 15.0
inertia_z = 2.5
drag_x = 30.0
drag_y = 45.0
drag_yaw = 8.0

depth_pid = PIDController(kp=15.0, ki=1.0, kd=5.0, max_out=40.0, min_out=-40.0, feed_forward=-5.0)
speed_pid = PIDController(kp=8.0, ki=0.2, kd=1.0, max_out=25.0, min_out=-25.0)
yaw_pid = PIDController(kp=12.0, ki=0.2, kd=4.0, max_out=15.0, min_out=-15.0)
roll_pid = PIDController(kp=10.0, ki=0.05, kd=2.0, max_out=15.0, min_out=-15.0)
pitch_pid = PIDController(kp=12.0, ki=0.05, kd=2.0, max_out=15.0, min_out=-15.0)

x, y, z = 0.0, 0.0, 0.0
yaw = 0.0
roll, pitch = 0.0, 0.0
u, v = 0.0, 0.0
r = 0.0

dt = 0.05
sim_time = 0.0

# States
STATE_DIVE = "DIVE"
STATE_STRAIGHT_1 = "STRAIGHT_1"
STATE_TURN_1 = "TURN_1"
STATE_STRAIGHT_2 = "STATE_2"
STATE_CIRCLE = "CIRCLE"
STATE_STRAIGHT_3 = "STATE_3"
STATE_TURN_2 = "TURN_2"
STATE_STRAIGHT_4 = "STATE_4"
STATE_RETURN_HOME = "RET_HOME"
STATE_STOP = "STOP"

current_state = STATE_DIVE
state_start_time = 0.0
circle_start_yaw = 0.0

print("Closed-loop simulation with all 6 motor outputs...")
# Output header
print(f"{'Time (s)':<8} {'State':<12} {'PosX':<6} {'PosY':<6} {'PosZ':<6} {'Yaw':<6} {'M0 (FL)':<8} {'M1 (RL)':<8} {'M2 (RR)':<8} {'M3 (FR)':<8} {'M4 (VR)':<8} {'M5 (VL)':<8}")
print("-" * 102)

last_print_t = -0.25
while current_state != STATE_STOP and sim_time < 120.0:
    elapsed_time = sim_time - state_start_time
    
    # State transitions
    if current_state == STATE_DIVE:
        target_depth = 0.5
        target_yaw = 0.0
        target_speed = 0.0
        if elapsed_time > 10.0:
            current_state = STATE_STRAIGHT_1
            state_start_time = sim_time
            print(">>> Transitioning to STRAIGHT_1")
            
    elif current_state == STATE_STRAIGHT_1:
        target_depth = 0.5
        target_yaw = 0.0
        target_speed = 0.3
        if elapsed_time > 15.0:
            current_state = STATE_TURN_1
            state_start_time = sim_time
            print(">>> Transitioning to TURN_1")
            
    elif current_state == STATE_TURN_1:
        target_depth = 0.5
        target_yaw = -math.pi / 2.0
        target_speed = 0.0
        yaw_err = (target_yaw - yaw + math.pi) % (2 * math.pi) - math.pi
        if elapsed_time > 5.0 and abs(yaw_err) < 0.15:
            current_state = STATE_STRAIGHT_2
            state_start_time = sim_time
            print(">>> Transitioning to STRAIGHT_2")
            
    elif current_state == STATE_STRAIGHT_2:
        target_depth = 0.5
        target_yaw = -math.pi / 2.0
        target_speed = 0.3
        if elapsed_time > 15.0:
            current_state = STATE_CIRCLE
            circle_start_yaw = yaw
            state_start_time = sim_time
            print(">>> Transitioning to CIRCLE")
            
    elif current_state == STATE_CIRCLE:
        target_depth = 0.5
        target_speed = 0.3
        progress = min(1.0, elapsed_time / 20.0)
        target_yaw = circle_start_yaw - progress * (2.0 * math.pi)
        if elapsed_time > 20.0:
            current_state = STATE_STRAIGHT_3
            state_start_time = sim_time
            print(">>> Transitioning to STRAIGHT_3")
            
    elif current_state == STATE_STRAIGHT_3:
        target_depth = 0.5
        target_yaw = -math.pi / 2.0
        target_speed = 0.3
        if elapsed_time > 15.0:
            current_state = STATE_TURN_2
            state_start_time = sim_time
            print(">>> Transitioning to TURN_2")
            
    elif current_state == STATE_TURN_2:
        target_depth = 0.5
        target_yaw = math.pi
        target_speed = 0.0
        yaw_err = (target_yaw - yaw + math.pi) % (2 * math.pi) - math.pi
        if elapsed_time > 5.0 and abs(yaw_err) < 0.15:
            current_state = STATE_STRAIGHT_4
            state_start_time = sim_time
            print(">>> Transitioning to STRAIGHT_4")
            
    elif current_state == STATE_STRAIGHT_4:
        target_depth = 0.5
        target_yaw = math.pi
        target_speed = 0.3
        if elapsed_time > 15.0:
            current_state = STATE_RETURN_HOME
            state_start_time = sim_time
            print(">>> Transitioning to RETURN_HOME")
            
    elif current_state == STATE_RETURN_HOME:
        target_depth = 0.5
        target_speed = 0.3
        dist = math.sqrt(x**2 + y**2)
        if dist < 0.25:
            current_state = STATE_STOP
            state_start_time = sim_time
            print(">>> Transitioning to STOP")
        else:
            target_yaw = math.atan2(-y, -x)
            
    # PID loops
    depth_error = target_depth - z
    z_force = depth_pid.compute(depth_error, dt)
    
    speed_error = target_speed - u
    x_force = speed_pid.compute(speed_error, dt)
    
    yaw_error = target_yaw - yaw
    yaw_error = (yaw_error + math.pi) % (2 * math.pi) - math.pi
    yaw_torque = yaw_pid.compute(yaw_error, dt)
    
    roll_torque = roll_pid.compute(0.0 - roll, dt)
    pitch_torque = pitch_pid.compute(0.0 - pitch, dt)
    
    # Allocation
    wrench = [x_force, 0.0, -z_force, roll_torque, pitch_torque, yaw_torque]
    cmds = allocate_thrusters(wrench)
    
    # Physics Integration
    du = (x_force - drag_x * u * abs(u)) / mass
    u += du * dt
    
    dr = (yaw_torque - drag_yaw * r) / inertia_z
    r += dr * dt
    yaw += r * dt
    
    dz = (z_force / mass) * dt
    z = np.clip(z + dz, 0.0, 10.0)
    
    x += u * math.cos(yaw) * dt
    y += u * math.sin(yaw) * dt
    
    # Print condition: 
    # Print every 0.25 seconds for the first 3 seconds to show details of the dive,
    # and then print every 5 seconds for the rest of the mission.
    should_print = False
    if sim_time < 3.0:
        if sim_time >= last_print_t + 0.25:
            should_print = True
    else:
        if sim_time >= last_print_t + 5.0 or current_state == STATE_STOP:
            should_print = True
            
    if should_print:
        last_print_t = sim_time
        yaw_deg = math.degrees(yaw)
        print(f"{sim_time:<8.2f} {current_state:<12} {x:<6.2f} {y:<6.2f} {z:<6.2f} {yaw_deg:<6.1f} {cmds[0]:<8.3f} {cmds[1]:<8.3f} {cmds[2]:<8.3f} {cmds[3]:<8.3f} {cmds[4]:<8.3f} {cmds[5]:<8.3f}")
        
    sim_time += dt

print("Task simulation complete.")
