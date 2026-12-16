# Visual Servoing Integration

How the OpenCV track detector drives the vehicle, and what was fixed in the
control and comms stack along the way.

---

## 1. Data flow

```
 companion computer                                  ROS 2 (Jetson)
┌────────────────────────────┐          ┌──────────────────────────────────────┐
│ run_vision.py              │  UDP     │ visual_servo_node                    │
│   UnderwaterTrackDetector  │ :9100    │   decode -> state machine            │
│   -> decision, path_angle  │ ───────▶ │   -> DEDICATED yaw PID (setpoint 0)  │
└────────────────────────────┘          └───────────────┬──────────────────────┘
                                                        │
                        /control/wrench_visual          │ /control/visual_override
                                                        ▼
                                        ┌──────────────────────────────────────┐
                                        │ cmd_mux  (sole owner of              │
                                        │          /control/wrench)            │
                                        └───────────────┬──────────────────────┘
                                                        ▼
                            thruster_allocator -> hw_bridge -> STM32F401 -> DShot
```

The detector stays a plain script — no ROS. The two processes agree on one
module, `auv_core/vision_telemetry.py`, which `opencv_line_detection/` carries
as a symlink so there is exactly one implementation of the wire format.

## 2. Running it

```bash
python3 opencv_line_detection/run_vision.py --source 0
```

```bash
ros2 launch auv_core auv_master_launch.py mission:=visual
```

Then hand the mux to the vision loop:

```bash
ros2 topic pub -1 /control/mode std_msgs/String "{data: VISUAL}"
```

## 3. The state machine

| State | Entered when | Surge | Yaw | Override |
|---|---|---|---|---|
| `IDLE` | startup, or pilot took over | 0 | 0 | no |
| `TRACKING` | `decision == "TAKIP"` and the angle is usable | `surge_force_n` | dedicated PID | no |
| `STOPPED` | `decision == "DUR"` | **0** | **0** | **yes** |
| `LOST` | no telemetry for `vision_timeout_sec`, or `valid=false`, or an unrecognised decision | **0** | **0** | **yes** |

`STOPPED` latches — end of track is terminal until `/mission/resume`. `LOST`
clears itself when good telemetry returns (`lost_latches: false`).

Beyond `max_angle_for_surge_deg` (35°) surge drops to zero and the vehicle
rotates in place: driving forward while the track is far off to one side grows
the cross-track error faster than the yaw loop can remove it.

## 4. Why a wrench and not a heading target

Publishing `/control/target_yaw` would route the vision error through the
waypoint tracker's **IMU heading PID**, which is what the requirement rules out.

`path_angle` is already measured *relative to the vehicle's nose* — a body-frame
quantity with no absolute heading in it. Feeding it to an absolute-heading
controller would mean converting it to absolute yaw via the IMU, re-importing
every IMU bias the vision loop exists to sidestep.

So `visual_servo_node` runs its own `PIDController` instance and publishes
torque directly. Both loops share code (`auv_core.pid`) but not one byte of
state — `test_pid.py::test_controllers_do_not_share_state` and
`test_visual_servo.py::test_pid_is_isolated_from_the_heading_loop` pin that.

**Units trap:** the visual gains are **N·m per DEGREE**; the heading gains are
per radian. The visual PID sets `is_angular=False` deliberately — that flag
wraps the derivative's error difference to ±π, which is right for radians and
nonsense for degrees (it would wrap any frame-to-frame change beyond 3.14°).
Never copy gains between the two loops.

## 5. Sign convention

`path_angle > 0` ⇒ the track centre is to **starboard** ⇒ the vehicle must yaw
**right** ⇒ **negative** `torque.z` in REP-103 body axes (x fwd, y port, z up).

The PID error is `0 - path_angle`, so positive gains give this for free. The
`yaw_sign` parameter flips it wholesale if the hull's thruster wiring turns out
mirrored. **Verify on blocks before open water.**

## 6. Why the override goes through cmd_mux

Zeroing the visual wrench is not enough on its own: the waypoint tracker keeps
publishing a perfectly valid `/control/wrench_auto` the entire time, and
something has to throw it away. `/control/visual_override` is what makes the mux
discard both autonomous sources.

Two deliberate asymmetries:

- **It fails closed.** If the visual servo crashes while holding the stop, the
  mux keeps the stop asserted (`override_timeout_sec`). A latch that releases
  itself when its owner dies is not a safety feature.
- **MANUAL is exempt.** A pilot who has taken the vehicle must not lose thrust
  because the vision box died. The human is the last failsafe, not a client of
  the failing subsystem.

## 7. Bugs found and fixed

### 7.1 The STM32 rejected every control packet (critical)

`hw_bridge_node.cpp` has always sent a **26-byte** control payload (flags +
6 floats + solenoid, a 31-byte frame). `comm_protocol.h` declared a **25-byte**
one, so `Comm_ParseControlPacket` returned `-3` (bad size) for **every frame the
Jetson ever sent**. The 500 ms failsafe then held the motors disarmed forever.
Symptom: "the motors just don't spin."

Verified against the original source — the old parser returns `-3` on a real
bridge frame. The struct is now the Jetson's layout byte-for-byte, with
`_Static_assert`s so future drift is a compile error rather than a silent dead
link.

### 7.2 The frame assembler could never align

`ProcessTerminalCommand` waited for exactly **30** bytes before inspecting
anything — the old, wrong frame length. With real 31-byte frames it always
tested a window straddling two frames, and on a checksum failure discarded all
30 bytes at once, eating into the *next* frame and guaranteeing the desync
repeated forever. Rewritten to derive the length from the size byte and to drop
exactly one byte on failure. Moved into `comm_protocol.c` so it is host-testable.

### 7.3 Torn reads of the control struct

`rx_cmd` was written from the USB CDC interrupt and read from the main loop
without protection. A 26-byte struct is not copied atomically, so a frame
landing mid-read mixed half of one command with half of the next. The ISR now
stages into a separate buffer and the main loop latches it with interrupts
masked for the copy only.

### 7.4 DShot mapping could send ESC configuration commands

The old mapping had a `v >= 48.0f` branch that passed the value straight
through as a **raw DShot codeword**. Values 1–47 are not throttle at all — they
are ESC config commands (beep, reverse direction, save settings). One corrupt
float could have reprogrammed an ESC mid-dive. NaN was worse: it failed every
comparison, fell to the normalised branch, and hit undefined behaviour in the
cast to `uint16_t`. Removed the raw path, added explicit range/NaN rejection,
and clamped to `[48, 2047]`.

### 7.5 The failsafe left stale thrusts loaded

On link loss the firmware cleared only the arm bit; the last commanded thrusts
stayed in the struct. The instant one frame arrived and set the arm bit again,
all six motors resumed at whatever they were doing when the link died. Now the
commands are zeroed too.

### 7.6 The bridge retransmitted dead commands forever

`hw_bridge_node` republished its last `/control/thrusters` at 50 Hz regardless
of whether anything was still publishing. A crashed control stack therefore kept
the STM32's own 500 ms failsafe permanently fed, and the vehicle kept thrusting.
Added `command_timeout_sec` (0.4 s, deliberately shorter than the firmware's
500 ms so it is the first line).

### 7.7 PID defects

| Defect | Consequence |
|---|---|
| Integral kept accumulating while the output was saturated | Classic integrator overshoot: the integral had to unwind through an equal and opposite error before the output could come off the stop |
| `ki == 0` skipped the clamp entirely | Integral grew unbounded. Invisible until someone raised `ki` — which these nodes do **every control cycle** from ROS parameters — then it was multiplied straight in |
| Integral bounded by `max_out` only | With asymmetric limits it wound far past anything the controller could act on in that direction |
| No `dt` sanity check | A stalled loop that resumed produced one enormous `dt`, spiking the output |
| Non-finite error propagated into the integral | A single NaN from a sensor poisoned the controller permanently |

Regression tests for the first four are in `tests/test_pid.py` and were
confirmed to fail against the original implementation.

### 7.8 Smaller fixes

- Non-finite wrench now commands zero thrust in the allocator instead of
  propagating NaN into all six motors.
- Elevator trim offset is clamped on the Jetson (it could push past ±1.0, which
  the firmware's new sanitiser would otherwise read as corruption and zero —
  cutting the elevator motors dead when asked for full authority).
- Bridge RX validates msg-id and size *before* trusting the length byte; a bogus
  length previously caused it to wait for and then discard up to 260 bytes,
  taking several valid frames with it.
- Waypoint tracker now zeroes its wrench and resets its PIDs when odometry goes
  stale, instead of driving torque from a frozen quaternion.
- Fixed the `sys.path` join in `tests/test_auv_logic.py`, which pointed at
  `tests/ros2_ws/…` and had been failing to import for some time.

## 8. Open items — mechanical, not code

The TAM is mathematically sound (rank 6, condition number 12.0, every DOF
reproduced exactly), but two things are worth confirming against the CAD:

- **The horizontal thrusters carry a large heave term** (`Fz` row is ±0.5015 for
  M0–M3), implying roughly a 40° out-of-plane tilt. Every surge command
  therefore spends vertical-thruster authority cancelling the heave it induces —
  about 0.58 units of vertical effort per 0.86 of horizontal. If the horizontals
  are actually mounted flat, that row should be zero and this is wasting thrust.
- **The pitch row is asymmetric front-to-rear by 1.92×** (0.1053 vs 0.0549)
  while the yaw row is asymmetric by only 0.87×. For four thrusters at equal
  |z| offset those ratios should track the geometry consistently.

Neither can be resolved from the code. Measure the mounting angles and offsets
and regenerate the matrix.

## 9. Tests

```bash
./tests/run_all.sh
```

- `tests/comm/test_comm_protocol.c` — 124 checks. Compiled natively with `gcc`;
  the protocol source has no HAL dependency, so the exact code that runs on the
  F401 is exercised here. Covers struct sizes, byte-exact round-trip against a
  frame built the way `hw_bridge_node.cpp` builds it, every rejection path, the
  command sanitiser, and the framer (byte-at-a-time, split at every possible
  boundary, back-to-back bursts, resync after garbage, recovery from a corrupt
  frame, telemetry interleaved with control, and buffer-overflow resistance).
- `tests/test_pid.py` — 13 tests, four of them regressions.
- `tests/test_vision_telemetry.py` — 15 tests on the wire format.
- `tests/test_thruster_allocator.py` — 13 numerical tests against the live TAM.
- `tests/test_visual_servo.py` — 17 integration tests spinning the real node
  under real rclpy, driven with real UDP datagrams.
- `tests/test_cmd_mux_override.py` — 9 integration tests on the override path,
  asserting on `/control/wrench` (what the allocator actually consumes).
- `tests/test_vision_end_to_end.py` — 9 tests: synthetic pool footage through
  the real detector, over UDP, into the real node, checking the vehicle would
  move the right way.

Total: 76 Python tests + 124 C checks.
