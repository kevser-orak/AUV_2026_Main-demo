# AUV 2026 Main - To Do List

- [ ] ESP32 implementation
- [x] Mini Rov Control Algorithms (PID + thruster allocator + safety supervisor, C++ components; see `mini_rov/README.md`)
- [x] New Auv Mission planner — `auv_core/line_follower_mission_node.py`, an explicit 8-state machine
      (SEARCHING_LINE / FOLLOWING_LINE / GO_STRAIGHT / TURN_LEFT / TURN_RIGHT / STOP / PIPE_DETECTED /
      MANUAL_OVERRIDE) with a line-loss failsafe. Motion is strictly sequential — turns hold zero forward
      force. Tuned entirely from `auv_core/config/auv_system.yaml`.
- [ ] **Line detection node — NOT WRITTEN YET.** The mission already consumes its contract:
      publish `std_msgs/String` on `/perception/line_command` with one of
      `GO_STRAIGHT` · `TURN_LEFT` · `TURN_RIGHT` · `STOP` · `LINE_LOST` · `PIPE_DETECTED`.
      Anything else is logged and ignored. Publish at >= 1 Hz or the failsafe will hover the vehicle
      (`line_timeout_sec`, default 2.0 s). Note the mission does **not** police the watchdog during a
      turn, so the detector may legitimately lose the line while the vehicle rotates.
- [ ] SLAM and Localization
- [x] User interface — PyQt5 GCS in `gcs/`. Two video panes, live telemetry, AUTO/MANUAL toggle,
      arm, e-stop, and a miniROV release button gated on `PIPE_DETECTED`. Runs on a laptop with
      **no ROS installed**: `./gcs/run_gcs.sh <jetson-ip>`.
- [x] Tower Relay Node — superseded by `auv_comms/comms_bridge_node.py` (UDP protocol, telemetry
      downlink + control uplink, forwards miniROV commands onto the shared DDS domain).
- [x] AUV Manual Control (`auv_core/cmd_mux_node.py`) — AUTO passes `wrench_auto` through, MANUAL sums
      pilot input with `wrench_stab` so manual flying keeps roll/pitch stabilisation.
- [x] Update waypoint_tracker_node to publish to /control/wrench_auto (plus the new `/control/wrench_stab`)
- [ ] AUV STM32 Firmware: Update to parse 26-byte serial payload and read `payload[25]` to toggle solenoid GPIO pin
- [/] MiniROV STM32 Firmware — exists at `mini_rov/stm32f103/` and generates DShot300 for 4 motors. Audited 2026-08-16 and re-audited 2026-08-17; **9 bugs fixed** (see `log/DEVELOPMENT_LOG.md` and `mini_rov/system_architecture.md` §5.1). Builds and links warning-free (14.8 kB flash / 3.7 kB RAM). Note it reads no I2C/SPI sensors — the MPU9250 hangs off the Pi instead.
- [ ] **Flash and bench-test the patched F103 firmware — HIGHEST PRIORITY.** All 9 fixes are compile-verified only, never run on hardware:
  - [ ] Scope PA8-PA11: the DShot line must idle **HIGH** and pulse **LOW** (bidirectional/inverted). If it idles LOW the polarity fix did not take.
  - [ ] Confirm the motors actually respond to `/mini_rov/cmd_vel` (before the fix they would not have moved at all).
  - [ ] Pull the UART cable mid-command, reconnect, and confirm the link **recovers** (was previously a permanent failure).
  - [ ] Confirm `/mini_rov/battery` reports real cell voltages, not 0 V — and that they are plausible now that the ADC is calibrated (fix 7).
  - [ ] Confirm `/mini_rov/stm32_bridge/telemetry` now carries non-zero `esc_erpm`. **This is the key end-to-end check for the DMA-wait fix (§5.1/6).** If it is still zero, suspect the sampling loop's 24-cycle-per-sample budget next, and scope the gap between the end of the DShot frame and the pins going to input — it should be ~80 µs, not ~220 µs.
  - [ ] Confirm `telemetry.armed` goes false when the Pi sends an explicit disarm while still streaming commands (fix 8) — it previously stayed true.
  - [ ] Verify the motors are 14-pole; otherwise the reported RPM is scaled wrong (pole pairs are hardcoded to 7 in `decode_gcr()`).
- [ ] `sudo chown -R $USER mini_rov/ros2_ws/{build,install,log}` — these are root-owned from an earlier sudo run, so `colcon build` fails as the normal user
- [ ] Re-check the DShot bit timings (79/160 @ ARR 239) on a scope — they match the team's proven F4 values but deviate from the 37.5 %/75 % spec
- [x] Pi-STM serial communication — implemented as C++ `Stm32BridgeNode` in `mini_rov_hw` (not Python, and not `mini_rov_hw_bridge`: the UART poll runs at 200 Hz and is composed into the same container as the control chain). Matches the `auv_stm` F103 protocol byte-for-byte, verified by `test_stm32_protocol`.
- [ ] Mini ROV: verify the thruster allocation matrix (`mini_rov/.../config/mini_rov.yaml` → `tam`) against the real mechanical layout **before the first wet test**
- [ ] Mini ROV: verify `cells_are_cumulative` against how the 6 battery ADC dividers are wired
- [ ] Mini ROV: set real IPs in `cyclonedds.xml` `<Peers>` and `camera_streamer.host`
- [ ] Build `mini_rov_msgs` on the Jetson as well (DDS type hashes must match on both machines)
- [ ] `git rm -r mini_rov/ros2_ws/src/mini_rov_core` (superseded stubs). **Note:** its `COLCON_IGNORE` and `DEPRECATED.md` are now unstaged deletions, so the package is being compiled again — either finish the removal or restore those two markers
- [ ] `git add log/` — `log/DEVELOPMENT_LOG.md` is untracked, so the development log is not in version control
- [ ] Run `sudo ./mini_rov/scripts/install_services.sh` on the Pi, then confirm from the Jetson that `/mini_rov/agent/status` publishes and `/mini_rov/agent/activate` works (no more SSH)
- [ ] Whenever the F103 `.ioc` is regenerated in CubeMX, re-check `tim.c` OCPolarity — CubeMX does not store this setting and reverts it to HIGH (`DSHOT_Init()` re-forces it, but keep both in sync)

## Line Follower + GCS — before the first wet test

- [ ] Set the real IPs everywhere they appear: `gcs/config/gcs.yaml` (`jetson_ip`),
      `auv_core/config/auv_system.yaml` (`comms_bridge.gcs_ip`),
      `mini_rov_bringup/config/mini_rov.yaml` (`camera_streamer.host`), and
      `cyclonedds.xml` `<Peers>`. Then run `sudo ./scripts/setup_jetson_network.sh`.
- [ ] Map the 8BitDo. Run `python3 -m auv_gcs.joystick` from `gcs/`, note the live axis/button
      indices for the mode the pad is actually in, and write them into `gcs/config/gcs.yaml`.
      **Never edit `joystick.py` for this.** Verify each stick moves the axis you expect, in the
      direction you expect, before the vehicle is in the water.
- [ ] Confirm `video_encoder: nvv4l2h264enc` actually runs on the Jetson (it is the hardware
      encoder; `x264enc` / `openh264enc` are desktop fallbacks and will eat CPU on the vehicle).
- [ ] Tune `forward_force`, `turn_step_deg` and `line_timeout_sec` in the pool. The defaults are
      conservative starting points, not measured values.
- [ ] Decide `stop_disarms`. It is `false` by default so a STOP still holds attitude; set it `true`
      if you want STOP to cut thrust completely.
- [ ] Build `auv_comms` on the Jetson and confirm `/auv/release_minirov` is reachable from the
      bridge — the GCS release button calls it through the comms bridge.
