# AUV and MiniROV Integration Implementation Plan

This plan details the implementation steps required to finalize the AUV and miniROV communication, hardware integration, and manual control options.

## Hardware Notes

- **Cable Info**: The cable specified is `Birtaş kablo bırtflex 5111-PUR-PUR-JB 4x0.75mm^2`. It contains 4 wires. This means it can support a 10/100 Mbps Fast Ethernet connection (which requires 4 wires: TX+, TX-, RX+, RX- mapped to pins 1, 2, 3, and 6 of an RJ45 connector) rather than Gigabit Ethernet (which requires 8 wires). Over reasonable distances, this will provide sufficient bandwidth for a compressed Pi Camera video stream and TCP telemetry.

## Proposed Changes

---

### MiniROV Hardware Code (Raspberry Pi & STM)
Establish the base logic for the Raspberry Pi to communicate with its STM.

#### [NEW] `mini_rov/ros2_ws/src/mini_rov_hw_bridge/`
Create a new ROS2 package to act as the hardware bridge for the miniROV's STM.
- **`stm_bridge_node.py`**: Node to handle serial communication with the miniROV STM (reads sensor data, writes PWM motor commands).
- **STM Code**: We will need to initialize an STM32 project for the miniROV (similar to `stm/auv_stm32f401`) to handle I2C/SPI sensors and PWM generation for the 4 motors.

---

### Jetson to Raspberry Pi Hybrid Network Integration
Utilize a hybrid approach for optimal performance over the 100 Mbps tether.

#### [NEW] ROS 2 Namespace & Networking (Control/Telemetry)
- Configure the Jetson and Raspberry Pi to share the same `ROS_DOMAIN_ID` and subnet.
- Motor control topics from the Tower Relay can be mapped directly to the Pi's `/mini_rov/cmd_vel_joy` topic. This ensures low-latency delivery of critical `Twist` messages without custom bridge nodes.

#### [NEW] `mini_rov/scripts/start_video_stream.sh` (Video)
- Instead of using ROS 2 for video (which introduces overhead and jitter), we will use a GStreamer pipeline.
- This bash script will hardware-encode the Pi Camera feed into a low-bandwidth H.264 stream (2-5 Mbps) and shoot it directly up the tether to the Jetson/Tower via raw UDP, bypassing the ROS network entirely to protect motor control latency.

---

### Solenoid Release Node
Add an internal ROS node in the AUV to trigger the physical release of the miniROV.

#### [NEW] `ros2_ws/src/auv_core/auv_core/minirov_release_node.py`
- Exposes a ROS Action or Service (e.g., `/auv/release_minirov`).
- When triggered, it publishes a release command or calls a service on the AUV's hardware bridge (`auv_hw_bridge`), instructing the STM to trigger the solenoid pin for 2-3 seconds. The specific STM pin will be configured in the STM firmware.

---

### Tower -> AUV -> MiniROV Communication Relay
Ensure commands from the surface reach the miniROV and vice versa.

#### [NEW] `ros2_ws/src/auv_core/auv_core/tower_relay_node.py`
- Serves as the endpoint for the Control Tower.
- Demultiplexes incoming commands:
  - If target is AUV: Sends to AUV manual control topics.
  - If target is miniROV: Forwards to `minirov_tcp_bridge` to be sent to the Pi.
- Multiplexes outgoing data (AUV telemetry + miniROV video) to send back to the tower.

---

### AUV Manual Control
Update the AUV control algorithm to gracefully switch to manual control.

#### [NEW] `ros2_ws/src/auv_core/auv_core/cmd_mux_node.py`
- Creates a multiplexer for the AUV, similar to the miniROV.
- Subscribes to `/control/wrench_auto` (from `waypoint_tracker_node`) and `/control/wrench_manual` (from the manual joystick).
- Uses a service or a dead-man's switch topic to select the active input and publishes the final result to `/control/wrench` for the `thruster_allocator_node`.

#### [MODIFY] `ros2_ws/src/auv_core/auv_core/waypoint_tracker_node.py`
- Change the publisher topic from `/control/wrench` to `/control/wrench_auto`.

## Verification Plan

### Automated Tests
- Run `colcon test` in both workspaces to ensure the new nodes build and don't introduce Python syntax errors.

### Manual Verification
1. **Network Testing**: Run the TCP server on the AUV and the TCP client on a test machine (representing the Pi) to verify command latency and video stream integrity.
2. **Relay Verification**: Send mock tower commands and verify they arrive at the appropriate `/control/wrench_manual` (AUV) or are relayed via TCP (miniROV).
3. **Mux Testing**: Toggle between manual and auto modes on the AUV and verify that `thruster_allocator_node` receives the correct output.
4. **Solenoid Test**: Call the release service and verify the command propagates to the `auv_hw_bridge`.
