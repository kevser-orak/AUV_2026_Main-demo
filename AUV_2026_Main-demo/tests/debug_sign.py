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

mass = 15.0
depth_pid = PIDController(kp=40.0, ki=2.0, kd=15.0, max_out=40.0, min_out=-40.0, feed_forward=-5.0)

z = 0.0
dt = 0.05
sim_time = 0.0

for step in range(81):
    sim_time = step * dt
    depth_error = 0.5 - z
    z_force = depth_pid.compute(depth_error, dt)
    wrench = [0.0, 0.0, -z_force, 0.0, 0.0, 0.0]
    cmds = allocate_thrusters(wrench)
    dz = (z_force / mass) * dt
    z = np.clip(z + dz, 0.0, 10.0)
    
    if step == 80: # 4.0 seconds
        print("At t = 4.0s:")
        print("depth:", z)
        print("depth_error:", depth_error)
        print("z_force (PID output):", z_force)
        print("wrench:", wrench)
        print("allocated commands (M0 to M5):", cmds)
