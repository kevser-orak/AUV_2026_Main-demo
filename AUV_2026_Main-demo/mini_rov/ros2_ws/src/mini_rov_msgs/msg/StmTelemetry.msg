# Decoded MSG_ID_TELEMETRY (0x01) frame from the STM32F103, published at ~20 Hz.
#
# NOTE: as of firmware branch `batarya_telemetry_eklendi_ioc_degisti_minor_fixes`
# the firmware zero-initialises the telemetry payload and only fills `is_armed`,
# so `esc_erpm` currently always reads [0,0,0,0]. The field is decoded anyway so
# no ROS-side change is needed once the firmware starts populating it from the
# bidirectional DShot `dshot_erpm_m*` globals.

std_msgs/Header header

uint32[4] esc_erpm
bool armed
