# Aggregated health/arming state published by the safety supervisor at 10 Hz.
# This is the single topic the Jetson should watch to know whether the ROV is
# alive and whether it is currently allowed to drive the thrusters.

std_msgs/Header header

# --- Arming ---
bool armed                  # true only when the operator armed AND no failsafe is active

# --- Failsafe reason (FAILSAFE_* constants below) ---
uint8 FAILSAFE_NONE = 0
uint8 FAILSAFE_PILOT_TIMEOUT = 1    # no /mini_rov/cmd_vel from the Jetson within timeout
uint8 FAILSAFE_STM32_TIMEOUT = 2    # no telemetry frames from the F103 within timeout
uint8 FAILSAFE_IMU_TIMEOUT = 3      # IMU stopped publishing (stabilisation unavailable)
uint8 FAILSAFE_ESTOP = 4            # explicit emergency stop request
uint8 failsafe

# --- Link health ---
bool pilot_link_ok           # Jetson -> Pi command stream is fresh
bool stm32_link_ok           # Pi <-> F103 UART telemetry is fresh
bool imu_ok                  # MPU9250 is producing samples

# Seconds since the last message was received on each link (-1.0 if never seen)
float32 pilot_link_age
float32 stm32_link_age
float32 imu_age
