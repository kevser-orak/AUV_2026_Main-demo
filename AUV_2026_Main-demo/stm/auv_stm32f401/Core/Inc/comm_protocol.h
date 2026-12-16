#ifndef __COMM_PROTOCOL_H
#define __COMM_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/*
 * Jetson <-> STM32F401 wire protocol (USB CDC).
 *
 * Frame layout, both directions:
 *
 *     [0] 0xAA   sync
 *     [1] 0xBB   sync
 *     [2] size   payload length in bytes
 *     [3] msgid  0x01 telemetry (STM->Jetson), 0x10 control (Jetson->STM)
 *     [4..]      payload
 *     [last]     8-bit sum of every preceding byte
 *
 * The size byte is what the two sides must agree on, and it is exactly what
 * they disagreed on before: the Jetson bridge has always sent a 26-byte
 * control payload (flags + 6 floats + solenoid), while this header declared a
 * 25-byte one (is_armed + 6 floats). Comm_ParseControlPacket rejected every
 * single frame with -3 (bad size), so the STM32 never received a thruster
 * command in its life -- the 500 ms failsafe held the motors disarmed forever
 * and it looked exactly like "the motors just don't spin".
 *
 * The struct below is now the Jetson's 26-byte layout, byte for byte. The
 * _Static_asserts at the bottom of this header make any future drift a
 * compile error instead of a silent dead link.
 */

#define COMM_SYNC0              0xAAu
#define COMM_SYNC1              0xBBu

#define COMM_MSG_TELEMETRY      0x01u
#define COMM_MSG_CONTROL        0x10u

/* sync(2) + size(1) + msgid(1) + payload + checksum(1) */
#define COMM_FRAME_OVERHEAD     5u
#define COMM_FRAME_LEN(payload) ((uint16_t)((payload) + COMM_FRAME_OVERHEAD))

/* Bits in Control_Payload_t.flags, matching hw_bridge_node.cpp. */
#define CONTROL_FLAG_ARMED      0x01u
#define CONTROL_FLAG_SOLENOID   0x02u

#pragma pack(push, 1)
typedef struct {
    float imu_ax, imu_ay, imu_az;   // m/s^2 or g
    float imu_gx, imu_gy, imu_gz;   // rad/s or deg/s
    float mag_x, mag_y, mag_z;      // uT
    float pressure_pascal;          // Pa
    float depth_m;                  // meters
    float water_temp_c;             // °C
    float esc_voltage;              // Volts
    float esc_current;              // Amperes
    uint32_t esc_erpm[6];           // eRPM (6 Motors)
    uint8_t esc_temp;               // °C
    uint8_t is_armed;               // Arm state
} Telemetry_Payload_t;

typedef struct {
    uint8_t flags;                  // bit0 = armed, bit1 = solenoid
    float thruster_cmds[6];         // normalised -1.0 .. +1.0
    uint8_t solenoid;               // dedicated byte, mirrors CONTROL_FLAG_SOLENOID
} Control_Payload_t;
#pragma pack(pop)

#define TELEMETRY_PAYLOAD_SIZE  ((uint8_t)sizeof(Telemetry_Payload_t))   /* 82 */
#define CONTROL_PAYLOAD_SIZE    ((uint8_t)sizeof(Control_Payload_t))     /* 26 */

#define TELEMETRY_FRAME_SIZE    COMM_FRAME_LEN(TELEMETRY_PAYLOAD_SIZE)   /* 87 */
#define CONTROL_FRAME_SIZE      COMM_FRAME_LEN(CONTROL_PAYLOAD_SIZE)     /* 31 */

/*
 * These are the guard rails. If anyone edits a struct above without editing
 * the Jetson side to match, the firmware stops compiling instead of silently
 * refusing every packet at run time.
 */
#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(Control_Payload_t) == 26,
               "Control payload must stay 26 B to match hw_bridge_node.cpp");
_Static_assert(sizeof(Telemetry_Payload_t) == 82,
               "Telemetry payload must stay 82 B to match hw_bridge_node.cpp");
_Static_assert(sizeof(Telemetry_Payload_t) <= 255,
               "Payload length is carried in a single byte");
#endif

/*
 * Incremental receive framer.
 *
 * USB CDC delivers arbitrary chunks, not whole frames, so the assembler has to
 * be a byte-at-a-time state machine. Keeping it here rather than in main.c is
 * what makes it testable on the host -- this file has no HAL dependency.
 */
#define COMM_RX_BUF_SIZE 64

typedef struct {
    uint8_t  buf[COMM_RX_BUF_SIZE];
    uint16_t len;
    uint32_t frames_ok;     /* accepted control frames */
    uint32_t frames_bad;    /* frames dropped on checksum or header */
} Comm_RxState_t;

void Comm_RxInit(Comm_RxState_t *rx);

/*
 * Feed `len` received bytes. Returns how many complete, valid control frames
 * were decoded in this call; out_cmd holds the most recent one. Returning a
 * count rather than a bool means a caller that falls behind can tell.
 */
uint8_t Comm_RxFeed(Comm_RxState_t *rx, const uint8_t *data, uint32_t len,
                    Control_Payload_t *out_cmd);

void Comm_InitPayload(Telemetry_Payload_t *payload);
uint16_t Comm_Serialize(Telemetry_Payload_t *payload, uint8_t *buffer, uint16_t max_len);
int8_t Comm_ParseControlPacket(const uint8_t *buffer, uint16_t len, Control_Payload_t *out_cmd);

/* Convenience accessors so callers never poke at the flag bits by hand. */
uint8_t Comm_ControlIsArmed(const Control_Payload_t *cmd);
uint8_t Comm_ControlSolenoid(const Control_Payload_t *cmd);

#ifdef __cplusplus
}
#endif

#endif // __COMM_PROTOCOL_H
