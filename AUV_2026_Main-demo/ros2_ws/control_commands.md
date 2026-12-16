# AUV Motor Control Commands

Use these commands to manually drive the AUV motors from the terminal. 

**IMPORTANT: Running the Correct Nodes**
To prevent the autonomous systems from instantly overwriting your manual commands, **do not** run the full `auv_launch.py` during manual testing. Instead, start only the specific nodes required:

1. **Hardware Bridge Node:** (Required for ALL motor commands)
   ```bash
   ros2 run auv_hw_bridge hw_bridge_node --ros-args -p use_mock:=False -p port:=/dev/ttyACM1
   ```

2. **Thruster Allocator Node:** (Required ONLY if you are using High-Level Wrench Control below)
   ```bash
   ros2 run auv_core thruster_allocator_node
   ```
*(Run these in separate terminal windows, or launch them together in a custom test launch file).*

---

## 1. Arm the AUV
Before the motors will respond to any commands, you must arm the vehicle.

```bash
ros2 topic pub -1 /control/arm std_msgs/msg/Bool "{data: true}"
```

*(To disarm, send the same command but with `data: false`)*

---

## 2. Send Motor Commands

You can drive the AUV using either High-Level forces (Wrench) or Low-Level raw motor speeds.

### Option A: High-Level Wrench Control (Recommended)
This sends a desired physical force/torque to the AUV. The `thruster_allocator_node` automatically calculates how fast to spin each motor to achieve this movement based on the thruster configuration. **You must have the `thruster_allocator_node` running for this to work.**

> **Note:** By default, wrench commands are applied **immediately** (0-second delay). If you want to add a 10-second safety delay before the motors spin to allow you time to step back, you can configure it. A stop command (all zeros) will always apply immediately regardless of this delay.
> 
> To enable a 10-second delay on startup:
> ```bash
> ros2 run auv_core thruster_allocator_node --ros-args -p command_delay_sec:=10.0
> ```
> 
> To enable the delay dynamically while running:
> ```bash
> ros2 param set /thruster_allocator_node command_delay_sec 10.0
> ```
**Move Forward (Surge):** (10 Newtons forward)
```bash
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: 10.0, y: 0.0, z: 0.0}, torque: {x: 0.0, y: 0.0, z: 0.0}}"
```

**Move Backward:** (-10 Newtons)
```bash
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: -10.0, y: 0.0, z: 0.0}, torque: {x: 0.0, y: 0.0, z: 0.0}}"
```

**Move Down / Dive (Heave):** (Apply 10 Newtons downward)
```bash
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: 0.0, y: 0.0, z: -10.0}, torque: {x: 0.0, y: 0.0, z: 0.0}}"
```

**Turn Right (Yaw):** (Apply 5 Nm torque)
```bash
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: 0.0, y: 0.0, z: 0.0}, torque: {x: 0.0, y: 0.0, z: 5.0}}"
```

**Stop all movement:**
```bash
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: 0.0, y: 0.0, z: 0.0}, torque: {x: 0.0, y: 0.0, z: 0.0}}"
```

---

### Option B: Low-Level Raw Motor Control
Bypass the allocator and set the exact speed of all 6 motors manually. The values range from `-1.0` (full reverse) to `1.0` (full forward).

**Run all motors at 10% forward speed:**
```bash
ros2 topic pub -1 /control/thrusters std_msgs/msg/Float64MultiArray "{layout: {dim: [], data_offset: 0}, data: [0.1, 0.1, 0.1, 0.1, 0.1, 0.1]}"
```

**Stop all motors immediately:**
```bash
ros2 topic pub -1 /control/thrusters std_msgs/msg/Float64MultiArray "{layout: {dim: [], data_offset: 0}, data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```
