# Final per-thruster command sent to the STM32F103.
#
# `thrust` is normalised motor effort in [-1.0, 1.0] and maps 1:1 onto the
# MotorCmd_Payload_t.thruster_cmds[4] field of the STM32 UART protocol.
# Index order is the DShot channel order on the F103:
#   [0] = TIM1_CH1 / PA8   [1] = TIM1_CH2 / PA9
#   [2] = TIM1_CH3 / PA10  [3] = TIM1_CH4 / PA11
#
# `armed` false forces the firmware to hold every ESC at neutral (1048).

std_msgs/Header header

float32[4] thrust
bool armed
