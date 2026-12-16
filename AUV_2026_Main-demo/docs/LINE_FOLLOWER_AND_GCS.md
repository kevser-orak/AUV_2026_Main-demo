# Line Follower Mission & Ground Control Station

How to run the vehicle and the ground station, and what every piece does.

---

## 1. Start everything

**Jetson — one command, one terminal:**

```bash
sudo ./scripts/setup_jetson_network.sh          # once per boot
ros2 launch auv_core auv_master_launch.py gcs_ip:=192.168.1.50
```

That brings up the hardware bridge, state estimator, RealSense (IMU **and** video),
waypoint tracker, command mux, thruster allocator, the line follower mission, the comms
bridge, the solenoid release node, and it activates the Mini ROV stack on the Pi through
its agent service.

**Ground laptop:**

```bash
./gcs/run_gcs.sh 192.168.1.10
```

The GCS needs no ROS — only `PyQt5`, `pygame`, `PyYAML` and a system GStreamer.

### Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `gcs_ip` | `192.168.1.50` | where telemetry and the AUV video stream are sent |
| `use_mock` | `false` | simulate the STM32 instead of opening the serial port |
| `enable_video` | `true` | `false` = IMU only, no camera stream |
| `mission` | `line` | `line` \| `timed` (the old YAML planner) \| `none` |
| `start_mini_rov` | `true` | activate the ROV stack on the Pi via its agent |
| `mini_rov_local` | `false` | run the ROV stack on the Jetson instead (bench only) |
| `serial_port` | `/dev/ttyACM0` | STM32F401 device |

Bench run with nothing plugged in:

```bash
ros2 launch auv_core auv_master_launch.py use_mock:=true enable_video:=false start_mini_rov:=false
```

---

## 2. The state machine

The mission starts **autonomously** in `SEARCHING_LINE` and publishes its state on
`/mission/state`.

```
                    ┌──────────── MANUAL_OVERRIDE ◀── /control/mode == MANUAL (from any state)
                    │                    │ (mode → AUTO)
                    ▼                    ▼
   start ──▶ SEARCHING_LINE ──cmd──▶ FOLLOWING_LINE ──┬─▶ GO_STRAIGHT ──┐
                    ▲                    ▲            ├─▶ TURN_LEFT   ──┤
                    │                    │            └─▶ TURN_RIGHT  ──┘
                    │                    │                              │
                    └── line_timeout ◀───┴──── PIPE_DETECTED ◀── cmd ───┘
                         (hover)                (hold, await GCS release)
                    │
   lost > line_lost_abort_sec ──▶ STOP
```

`FOLLOWING_LINE` is supervisory — it dispatches one command into one motion sub-state at a
time. **A turn drives forward force to exactly zero and holds until the heading settles**
before any new command is accepted. That is the no-compound-motion rule, and it is
verifiable: watch `/control/target_forward_force` stay at 0.00 for the whole turn.

### What the detector must publish

`std_msgs/String` on `/perception/line_command`, one of:

`GO_STRAIGHT` · `TURN_LEFT` · `TURN_RIGHT` · `STOP` · `LINE_LOST` · `PIPE_DETECTED`

Anything else is logged once and ignored — perception cannot invent a state.

Two things worth knowing when you write the detector:

- `LINE_LOST` does **not** feed the watchdog. A detector that keeps shouting `LINE_LOST`
  will still trip the failsafe, which is the point.
- The watchdog is **not** enforced during `TURN_LEFT` / `TURN_RIGHT`. The vehicle is
  mid-maneuver and losing the line while rotating is expected. Turns are bounded by
  `turn_timeout_sec` instead, and get a fresh watchdog window when they finish.

### Failsafe

| Silence | Behaviour |
|---|---|
| < `line_timeout_sec` (2.0 s) | keep going |
| ≥ `line_timeout_sec` | stop, hover, drop to `SEARCHING_LINE` |
| ≥ `line_lost_abort_sec` (15 s) | `STOP` |

`STOP` holds attitude and stays armed unless `stop_disarms: true`.

---

## 3. Manual override

Press **X** on the 8BitDo (or the UI button) at any moment. The mission immediately enters
`MANUAL_OVERRIDE` and stops publishing entirely, so the mux has exactly one source of
truth. Press again to return — the mission always re-enters `SEARCHING_LINE` rather than
resuming a half-finished turn.

Two independent safety layers sit under this:

- **Dead-man (LB).** Manual authority exists only while it is held. Let go and the pilot
  wrench goes to zero without needing a mode round-trip. Set `require_deadman: false` if
  you would rather not hold it.
- **Stabilisation is never lost.** The waypoint tracker publishes roll/pitch torques on
  `/control/wrench_stab` continuously; in MANUAL the mux emits `pilot + stabiliser`. The
  pilot is never handed a bare vehicle.

```
/control/wrench_auto ──┐
/control/wrench_stab ──┼─▶ cmd_mux ─▶ /control/wrench ─▶ allocator ─▶ hw_bridge
/control/wrench_manual ┘   AUTO: auto        MANUAL: manual + stab
```

### Controls

**8BitDo → main AUV** (indices in `gcs/config/gcs.yaml`; run `python3 -m auv_gcs.joystick`
to discover them for your pad's mode):

| Input | Action |
|---|---|
| Left stick | surge / sway |
| Right stick | heave / yaw |
| LB (hold) | dead-man |
| RB | boost (×`boost_gain`) |
| A / B | arm / disarm |
| X | toggle AUTO ↔ MANUAL |
| START | release Mini ROV (asks for confirmation) |
| SELECT | clear e-stop |
| RB + B | **emergency stop** (also the UI button and `Space`) |

**Keyboard → Mini ROV** — same map as the ROV's own `keyboard_teleop.py`:
`w`/`s` surge · `a`/`d` yaw · `j`/`l` sway · `i`/`k` heave · `space` zero · `r` arm ·
`f` disarm · `x` e-stop · `-`/`=` gain.

Both travel in the **same** control packet as independent fields, so the joystick keeps
stabilising the AUV while the keyboard flies the ROV. Losing window focus releases every
held key — a thruster is never left latched.

---

## 4. Mini ROV release

The release button is enabled **only** when `/mission/state` is `PIPE_DETECTED`, and it
asks for confirmation. It sends `RELEASE_MINIROV` to the comms bridge, which calls the
existing `/auv/release_minirov` service; `minirov_release_node` energises
`/control/solenoid` for `hold_duration_sec` and auto-retracts.

The mission sees the solenoid fire, holds station for `post_release_hold_sec`, then either
resumes the line or stops (`resume_after_release`).

---

## 5. Communication

| Path | Transport | Port |
|---|---|---|
| GCS → Jetson | UDP, packed struct, 50 Hz | 9000 |
| Jetson → GCS | UDP, JSON telemetry, 20 Hz | 9001 |
| AUV camera → GCS | H.264 / RTP | 5600 |
| Mini ROV camera → GCS | H.264 / RTP (forwarded by the Jetson) | 5000 |
| Jetson ↔ Pi | ROS 2 DDS (Cyclone, static peers) | — |

Framing is `[20-byte header][payload][CRC32]`. Sequence numbers reject stale and
duplicated datagrams — UDP reorders, and acting on a control frame that predates one
already applied would make the vehicle twitch backwards in time. CRC32 rejects corruption.

The protocol lives in **one** file, `ros2_ws/src/auv_comms/auv_comms/protocol.py`, which is
pure standard library and is imported by both ends. The GCS finds it through the repo
checkout, so the two sides cannot drift apart.

**Link failsafe:** no control packet for `gcs_timeout_sec` (0.5 s) and the bridge zeroes
the manual wrench and the ROV command, then forces `failsafe_mode`. The mission's own line
failsafe hovers the vehicle from there.

---

## 6. Tuning

Everything lives in `ros2_ws/src/auv_core/config/auv_system.yaml` (plus
`realsense_imu/config/imu_params.yaml` for the camera). Nothing needs recompiling. Live
values can also be poked:

```bash
ros2 param set /line_follower_mission forward_force 0.35
```

---

## 7. Checks

```bash
# state machine, by hand — the detector does not need to exist yet
ros2 topic pub -1 /perception/line_command std_msgs/msg/String "{data: 'TURN_LEFT'}"
ros2 topic echo /mission/state

# the no-compound-motion rule: must read 0.0 for the whole turn
ros2 topic echo /control/target_forward_force

# who currently owns the vehicle
ros2 topic echo /control/active_source     # AUTO | MANUAL | ESTOP | *_STALE

# the RealSense IMU must not regress when video is on
ros2 topic hz /sensor/imu/raw

# each video feed, before bothering with the UI
gst-launch-1.0 -v udpsrc port=5600 ! application/x-rtp,encoding-name=H264,payload=96 \
  ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! autovideosink sync=false
```

---

## 8. Files

| Path | What |
|---|---|
| `auv_core/line_follower_mission_node.py` | the state machine |
| `auv_core/cmd_mux_node.py` | auto/manual arbitration |
| `auv_core/config/auv_system.yaml` | every Jetson tunable |
| `auv_core/launch/auv_master_launch.py` | the single master launch |
| `auv_comms/protocol.py` | wire format — shared by both ends |
| `auv_comms/comms_bridge_node.py` | Jetson side of the link |
| `realsense_imu/realsense_camera_node.py` | IMU + H.264 video, one owner of the camera |
| `gcs/auv_gcs/gcs_app.py` | the ground station window |
| `gcs/config/gcs.yaml` | IPs, ports, joystick mapping |
| `scripts/setup_jetson_network.sh` | tether addressing and forwarding |
