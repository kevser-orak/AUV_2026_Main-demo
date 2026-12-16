#include "comm_protocol.h"
#include <string.h>

void Comm_InitPayload(Telemetry_Payload_t *payload) {
    memset(payload, 0, sizeof(Telemetry_Payload_t));
}

static uint8_t Comm_Checksum(const uint8_t *buffer, uint16_t len) {
    uint8_t checksum = 0;
    for (uint16_t i = 0; i < len; i++) {
        checksum += buffer[i];
    }
    return checksum;
}

uint16_t Comm_Serialize(Telemetry_Payload_t *payload, uint8_t *buffer, uint16_t max_len) {
    const uint16_t total_len = TELEMETRY_FRAME_SIZE;
    if (buffer == 0 || payload == 0 || max_len < total_len) {
        return 0; // Buffer too small
    }

    buffer[0] = COMM_SYNC0;
    buffer[1] = COMM_SYNC1;
    buffer[2] = TELEMETRY_PAYLOAD_SIZE;
    buffer[3] = COMM_MSG_TELEMETRY;

    memcpy(&buffer[4], payload, sizeof(Telemetry_Payload_t));

    buffer[total_len - 1] = Comm_Checksum(buffer, (uint16_t)(total_len - 1));

    return total_len;
}

/*
 * Sanitise one normalised thruster command.
 *
 * Two different failures need two different answers:
 *
 *   - A value that is wildly out of band (NaN, +/-inf, 1e38) did not come from
 *     the allocator, which only ever emits [-1, 1]. It is corruption that
 *     happened to survive an 8-bit checksum, and the safe reading of corruption
 *     is "no thrust". Note that every comparison against NaN is false, so NaN
 *     takes this branch naturally. That matters because the value is later cast
 *     to uint16_t, and casting NaN to an integer is undefined behaviour -- on
 *     this core it yields 0, which lands in the DShot 1..47 range reserved for
 *     ESC configuration commands rather than throttle.
 *
 *   - A value a little past the rails (1.02, because the bridge added an
 *     elevator trim offset on top of a full-scale command) is a legitimate
 *     saturation request. Zeroing it would cut that motor dead exactly when it
 *     was asked for everything it had, so clamp instead.
 */
#define COMM_CMD_PLAUSIBLE_LIMIT 2.0f

static float Comm_SanitizeCommand(float v) {
    if (!(v >= -COMM_CMD_PLAUSIBLE_LIMIT && v <= COMM_CMD_PLAUSIBLE_LIMIT)) {
        return 0.0f;        /* corruption, or NaN/inf */
    }
    if (v < -1.0f) {
        return -1.0f;       /* saturation */
    }
    if (v > 1.0f) {
        return 1.0f;
    }
    return v;
}

int8_t Comm_ParseControlPacket(const uint8_t *buffer, uint16_t len, Control_Payload_t *out_cmd) {
    /* Expected: 0xAA 0xBB Size(26) MsgID(0x10) Payload(26) Checksum -> 31 bytes */
    const uint16_t packet_len = CONTROL_FRAME_SIZE;

    if (buffer == 0 || out_cmd == 0) {
        return -6; // Bad arguments
    }

    if (len < packet_len) {
        return -1; // Not enough data
    }

    if (buffer[0] != COMM_SYNC0 || buffer[1] != COMM_SYNC1) {
        return -2; // Bad header
    }

    if (buffer[2] != CONTROL_PAYLOAD_SIZE) {
        return -3; // Bad size
    }

    if (buffer[3] != COMM_MSG_CONTROL) {
        return -4; // Bad MsgID (Not a control command)
    }

    if (buffer[packet_len - 1] != Comm_Checksum(buffer, (uint16_t)(packet_len - 1))) {
        return -5; // Bad checksum
    }

    memcpy(out_cmd, &buffer[4], CONTROL_PAYLOAD_SIZE);

    /*
     * Never trust a float that arrived over a wire. The checksum proves the
     * bytes are the ones that were sent; it proves nothing about whether the
     * sender was sane. A single corrupted-but-checksummed exponent byte is the
     * difference between "idle" and "full throttle".
     */
    for (int i = 0; i < 6; i++) {
        out_cmd->thruster_cmds[i] = Comm_SanitizeCommand(out_cmd->thruster_cmds[i]);
    }

    return 0; // OK
}

uint8_t Comm_ControlIsArmed(const Control_Payload_t *cmd) {
    return (cmd != 0 && (cmd->flags & CONTROL_FLAG_ARMED)) ? 1u : 0u;
}

uint8_t Comm_ControlSolenoid(const Control_Payload_t *cmd) {
    if (cmd == 0) {
        return 0u;
    }
    /* The bridge sets both the flag bit and the dedicated byte; honour either. */
    return ((cmd->flags & CONTROL_FLAG_SOLENOID) || cmd->solenoid) ? 1u : 0u;
}

/* ------------------------------------------------------------------ framer */

void Comm_RxInit(Comm_RxState_t *rx) {
    if (rx != 0) {
        memset(rx, 0, sizeof(*rx));
    }
}

/* Drop the leading byte, then discard anything before the next sync byte. */
static void Comm_Resync(Comm_RxState_t *rx) {
    if (rx->len == 0) {
        return;
    }
    memmove(rx->buf, rx->buf + 1, rx->len - 1);
    rx->len--;

    while (rx->len > 0 && rx->buf[0] != COMM_SYNC0) {
        memmove(rx->buf, rx->buf + 1, rx->len - 1);
        rx->len--;
    }
}

uint8_t Comm_RxFeed(Comm_RxState_t *rx, const uint8_t *data, uint32_t len,
                    Control_Payload_t *out_cmd) {
    uint8_t decoded = 0;

    if (rx == 0 || data == 0 || out_cmd == 0) {
        return 0;
    }

    for (uint32_t i = 0; i < len; i++) {
        if (rx->len >= COMM_RX_BUF_SIZE) {
            /* Cannot happen with a well-formed stream; resync rather than
               overflow if it somehow does. */
            rx->len = 0;
        }
        rx->buf[rx->len++] = data[i];

        /* Reject as early as possible so a stream of noise never accumulates. */
        if (rx->len == 1) {
            if (rx->buf[0] != COMM_SYNC0) {
                rx->len = 0;
            }
            continue;
        }
        if (rx->len == 2) {
            if (rx->buf[1] != COMM_SYNC1) {
                /* This byte may itself be the start of the real frame. */
                rx->buf[0] = rx->buf[1];
                rx->len = (rx->buf[0] == COMM_SYNC0) ? 1 : 0;
            }
            continue;
        }
        if (rx->len < 4) {
            continue;   /* still need size and msgid */
        }

        if (rx->buf[2] != CONTROL_PAYLOAD_SIZE || rx->buf[3] != COMM_MSG_CONTROL) {
            rx->frames_bad++;
            Comm_Resync(rx);
            continue;
        }

        if (rx->len < CONTROL_FRAME_SIZE) {
            continue;   /* wait for the rest of the payload */
        }

        if (Comm_ParseControlPacket(rx->buf, rx->len, out_cmd) == 0) {
            rx->frames_ok++;
            decoded++;
            rx->len = 0;
        } else {
            /* Checksum failure: a real frame may start inside what we buffered. */
            rx->frames_bad++;
            Comm_Resync(rx);
        }
    }

    return decoded;
}
