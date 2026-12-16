/*
 * Host-side unit tests for the STM32 <-> Jetson wire protocol.
 *
 * Builds and runs on the development machine with plain gcc -- no ARM
 * toolchain, no hardware. The point is that the protocol source is pure C with
 * no HAL dependency, so the exact code that runs on the F401 can be exercised
 * here, including the struct sizes that were the original bug.
 *
 *   gcc -std=c11 -Wall -Wextra -I ../../stm/auv_stm32f401/Core/Inc \
 *       test_comm_protocol.c ../../stm/auv_stm32f401/Core/Src/comm_protocol.c \
 *       -o /tmp/test_comm && /tmp/test_comm
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "comm_protocol.h"

static int failures = 0;
static int checks = 0;

#define CHECK(cond, ...) do {                          \
    checks++;                                          \
    if (!(cond)) {                                     \
        failures++;                                    \
        printf("  FAIL %s:%d: ", __FILE__, __LINE__);  \
        printf(__VA_ARGS__);                           \
        printf("\n");                                  \
    }                                                  \
} while (0)

/*
 * Build a control frame exactly the way hw_bridge_node.cpp does, byte for byte.
 * If this helper and the real bridge ever disagree the tests are worthless, so
 * it is deliberately written from the C++ source rather than from the header.
 */
static uint16_t build_bridge_control_frame(uint8_t *out, uint8_t flags,
                                           const float cmds[6], uint8_t solenoid) {
    uint8_t payload[26];
    payload[0] = flags;
    memcpy(&payload[1], cmds, 24);
    payload[25] = solenoid;

    out[0] = 0xAA;
    out[1] = 0xBB;
    out[2] = 26;        /* the bridge hard-codes size = 26 */
    out[3] = 0x10;
    memcpy(&out[4], payload, 26);

    uint8_t checksum = 0;
    for (int i = 0; i < 30; i++) {
        checksum += out[i];
    }
    out[30] = checksum;
    return 31;
}

static void test_struct_sizes(void) {
    printf("test_struct_sizes\n");
    /* This is the assertion that would have caught the original bug. */
    CHECK(sizeof(Control_Payload_t) == 26,
          "Control_Payload_t is %zu B, the bridge sends 26", sizeof(Control_Payload_t));
    CHECK(sizeof(Telemetry_Payload_t) == 82,
          "Telemetry_Payload_t is %zu B, the bridge expects 82", sizeof(Telemetry_Payload_t));
    CHECK(CONTROL_FRAME_SIZE == 31, "control frame is %u B, expected 31", CONTROL_FRAME_SIZE);
    CHECK(TELEMETRY_FRAME_SIZE == 87, "telemetry frame is %u B, expected 87", TELEMETRY_FRAME_SIZE);
}

static void test_parses_real_bridge_frame(void) {
    printf("test_parses_real_bridge_frame\n");
    float cmds[6] = {0.10f, -0.20f, 0.30f, -0.40f, 0.50f, -0.60f};
    uint8_t frame[64];
    uint16_t len = build_bridge_control_frame(frame, CONTROL_FLAG_ARMED, cmds, 0);

    Control_Payload_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    int8_t rc = Comm_ParseControlPacket(frame, len, &cmd);

    /* Before the fix this returned -3 (bad size) for every frame ever sent. */
    CHECK(rc == 0, "parse returned %d, expected 0", rc);
    CHECK(Comm_ControlIsArmed(&cmd) == 1, "armed flag not decoded");
    for (int i = 0; i < 6; i++) {
        CHECK(fabsf(cmd.thruster_cmds[i] - cmds[i]) < 1e-6f,
              "thruster %d decoded as %f, expected %f", i, cmd.thruster_cmds[i], cmds[i]);
    }
}

static void test_solenoid_and_disarmed(void) {
    printf("test_solenoid_and_disarmed\n");
    float cmds[6] = {0};
    uint8_t frame[64];

    uint16_t len = build_bridge_control_frame(
        frame, CONTROL_FLAG_ARMED | CONTROL_FLAG_SOLENOID, cmds, 1);
    Control_Payload_t cmd;
    CHECK(Comm_ParseControlPacket(frame, len, &cmd) == 0, "armed+solenoid frame rejected");
    CHECK(Comm_ControlIsArmed(&cmd) == 1, "armed not set");
    CHECK(Comm_ControlSolenoid(&cmd) == 1, "solenoid not set");

    len = build_bridge_control_frame(frame, 0, cmds, 0);
    CHECK(Comm_ParseControlPacket(frame, len, &cmd) == 0, "disarmed frame rejected");
    CHECK(Comm_ControlIsArmed(&cmd) == 0, "armed should be clear");
    CHECK(Comm_ControlSolenoid(&cmd) == 0, "solenoid should be clear");
}

static void test_rejects_bad_frames(void) {
    printf("test_rejects_bad_frames\n");
    float cmds[6] = {0};
    uint8_t frame[64];
    Control_Payload_t cmd;

    uint16_t len = build_bridge_control_frame(frame, CONTROL_FLAG_ARMED, cmds, 0);

    uint8_t truncated[64];
    memcpy(truncated, frame, len);
    CHECK(Comm_ParseControlPacket(truncated, 10, &cmd) == -1, "short frame not rejected");

    uint8_t bad[64];
    memcpy(bad, frame, len);
    bad[0] = 0x00;
    CHECK(Comm_ParseControlPacket(bad, len, &cmd) == -2, "bad sync not rejected");

    memcpy(bad, frame, len);
    bad[2] = 25;    /* the OLD payload size */
    CHECK(Comm_ParseControlPacket(bad, len, &cmd) == -3, "bad size not rejected");

    memcpy(bad, frame, len);
    bad[3] = 0x01;  /* telemetry msgid on the control path */
    CHECK(Comm_ParseControlPacket(bad, len, &cmd) == -4, "bad msgid not rejected");

    memcpy(bad, frame, len);
    bad[30] ^= 0xFF;
    CHECK(Comm_ParseControlPacket(bad, len, &cmd) == -5, "bad checksum not rejected");

    /* A single flipped payload bit must be caught by the checksum. */
    memcpy(bad, frame, len);
    bad[12] ^= 0x01;
    CHECK(Comm_ParseControlPacket(bad, len, &cmd) == -5, "payload corruption not caught");
}

static void test_sanitizes_commands(void) {
    printf("test_sanitizes_commands\n");
    uint8_t frame[64];
    Control_Payload_t cmd;

    /* NaN and inf must become 0.0, never reach the uint16_t cast downstream. */
    float nasty[6] = {NAN, INFINITY, -INFINITY, 1e30f, -1e30f, 0.5f};
    uint16_t len = build_bridge_control_frame(frame, CONTROL_FLAG_ARMED, nasty, 0);
    CHECK(Comm_ParseControlPacket(frame, len, &cmd) == 0, "frame with NaN rejected outright");
    for (int i = 0; i < 5; i++) {
        CHECK(cmd.thruster_cmds[i] == 0.0f,
              "non-finite/implausible command %d survived as %f", i, cmd.thruster_cmds[i]);
    }
    CHECK(cmd.thruster_cmds[5] == 0.5f, "valid command was clobbered");

    /* Mild overshoot from the elevator trim is saturation, so it clamps. */
    float trimmed[6] = {1.05f, -1.05f, 1.9f, -1.9f, 0.0f, 0.0f};
    len = build_bridge_control_frame(frame, CONTROL_FLAG_ARMED, trimmed, 0);
    CHECK(Comm_ParseControlPacket(frame, len, &cmd) == 0, "trimmed frame rejected");
    CHECK(cmd.thruster_cmds[0] == 1.0f, "1.05 should clamp to 1.0, got %f", cmd.thruster_cmds[0]);
    CHECK(cmd.thruster_cmds[1] == -1.0f, "-1.05 should clamp to -1.0, got %f", cmd.thruster_cmds[1]);
    CHECK(cmd.thruster_cmds[2] == 1.0f, "1.9 should clamp to 1.0, got %f", cmd.thruster_cmds[2]);
    CHECK(cmd.thruster_cmds[3] == -1.0f, "-1.9 should clamp to -1.0, got %f", cmd.thruster_cmds[3]);
}

static void test_telemetry_roundtrip(void) {
    printf("test_telemetry_roundtrip\n");
    Telemetry_Payload_t telem;
    Comm_InitPayload(&telem);
    telem.depth_m = 1.25f;
    telem.water_temp_c = 21.5f;
    telem.is_armed = 1;
    telem.esc_erpm[3] = 4321;

    uint8_t buf[128];
    uint16_t len = Comm_Serialize(&telem, buf, sizeof(buf));

    CHECK(len == TELEMETRY_FRAME_SIZE, "serialised %u B, expected %u", len, TELEMETRY_FRAME_SIZE);
    CHECK(buf[0] == 0xAA && buf[1] == 0xBB, "sync bytes wrong");
    CHECK(buf[2] == 82, "size byte is %u, the bridge expects 82", buf[2]);
    CHECK(buf[3] == 0x01, "msgid is %u, expected 0x01", buf[3]);

    uint8_t checksum = 0;
    for (int i = 0; i < len - 1; i++) {
        checksum += buf[i];
    }
    CHECK(buf[len - 1] == checksum, "checksum mismatch");

    /* The bridge memcpy's straight out of offset 4 -- verify that works. */
    Telemetry_Payload_t back;
    memcpy(&back, &buf[4], sizeof(back));
    CHECK(back.depth_m == 1.25f, "depth round-trip failed");
    CHECK(back.water_temp_c == 21.5f, "temp round-trip failed");
    CHECK(back.is_armed == 1, "armed round-trip failed");
    CHECK(back.esc_erpm[3] == 4321, "erpm round-trip failed");

    /* Too small a buffer must refuse rather than overflow. */
    uint8_t tiny[10];
    CHECK(Comm_Serialize(&telem, tiny, sizeof(tiny)) == 0, "undersized buffer not refused");
}

/* ------------------------------------------------------------------ framer */

static void test_framer_single_frame(void) {
    printf("test_framer_single_frame\n");
    float cmds[6] = {0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f};
    uint8_t frame[64];
    uint16_t len = build_bridge_control_frame(frame, CONTROL_FLAG_ARMED, cmds, 0);

    Comm_RxState_t rx;
    Comm_RxInit(&rx);
    Control_Payload_t cmd;
    memset(&cmd, 0, sizeof(cmd));

    uint8_t n = Comm_RxFeed(&rx, frame, len, &cmd);
    CHECK(n == 1, "expected 1 frame, got %u", n);
    CHECK(Comm_ControlIsArmed(&cmd) == 1, "armed flag lost through the framer");
    CHECK(fabsf(cmd.thruster_cmds[5] - 0.6f) < 1e-6f, "payload lost through the framer");
    CHECK(rx.len == 0, "framer left %u bytes buffered", rx.len);
}

static void test_framer_byte_at_a_time(void) {
    /*
     * The old assembler only ever inspected its buffer once it held exactly 30
     * bytes, so with 31-byte frames it could never align. Feeding one byte at a
     * time is the harshest version of what USB CDC actually does.
     */
    printf("test_framer_byte_at_a_time\n");
    float cmds[6] = {-1.0f, 1.0f, 0.0f, 0.5f, -0.5f, 0.25f};
    uint8_t frame[64];
    uint16_t len = build_bridge_control_frame(frame, CONTROL_FLAG_ARMED, cmds, 1);

    Comm_RxState_t rx;
    Comm_RxInit(&rx);
    Control_Payload_t cmd;
    uint8_t total = 0;

    for (uint16_t i = 0; i < len; i++) {
        total += Comm_RxFeed(&rx, &frame[i], 1, &cmd);
    }
    CHECK(total == 1, "byte-at-a-time delivery decoded %u frames, expected 1", total);
    CHECK(Comm_ControlSolenoid(&cmd) == 1, "solenoid lost");
    CHECK(cmd.thruster_cmds[0] == -1.0f, "full reverse lost");
}

static void test_framer_back_to_back_frames(void) {
    printf("test_framer_back_to_back_frames\n");
    uint8_t stream[64 * 5];
    uint16_t offset = 0;

    for (int f = 0; f < 5; f++) {
        float cmds[6];
        for (int i = 0; i < 6; i++) {
            cmds[i] = (float)f / 10.0f;
        }
        offset += build_bridge_control_frame(&stream[offset], CONTROL_FLAG_ARMED, cmds, 0);
    }

    Comm_RxState_t rx;
    Comm_RxInit(&rx);
    Control_Payload_t cmd;
    uint8_t n = Comm_RxFeed(&rx, stream, offset, &cmd);

    CHECK(n == 5, "expected 5 frames from one burst, got %u", n);
    /* out_cmd must hold the NEWEST frame, not the first. */
    CHECK(fabsf(cmd.thruster_cmds[0] - 0.4f) < 1e-6f,
          "framer kept the wrong frame: got %f, expected 0.4", cmd.thruster_cmds[0]);
}

static void test_framer_split_across_chunks(void) {
    printf("test_framer_split_across_chunks\n");
    float cmds[6] = {0.7f, 0.7f, 0.7f, 0.7f, 0.7f, 0.7f};
    uint8_t frame[64];
    uint16_t len = build_bridge_control_frame(frame, CONTROL_FLAG_ARMED, cmds, 0);

    /* Split at every possible boundary; all must reassemble. */
    for (uint16_t split = 1; split < len; split++) {
        Comm_RxState_t rx;
        Comm_RxInit(&rx);
        Control_Payload_t cmd;
        memset(&cmd, 0, sizeof(cmd));

        uint8_t n = Comm_RxFeed(&rx, frame, split, &cmd);
        n += Comm_RxFeed(&rx, &frame[split], (uint32_t)(len - split), &cmd);
        CHECK(n == 1, "split at %u decoded %u frames, expected 1", split, n);
        CHECK(fabsf(cmd.thruster_cmds[3] - 0.7f) < 1e-6f,
              "split at %u corrupted the payload", split);
    }
}

static void test_framer_resyncs_after_garbage(void) {
    printf("test_framer_resyncs_after_garbage\n");
    float cmds[6] = {0.33f, 0, 0, 0, 0, 0};
    uint8_t stream[128];
    uint16_t offset = 0;

    /* Leading noise, including bytes that look like a partial sync. */
    const uint8_t noise[] = {0x00, 0xFF, 0xAA, 0x12, 0xAA, 0xAA, 0xBB, 0x99, 0x01};
    memcpy(stream, noise, sizeof(noise));
    offset += sizeof(noise);
    offset += build_bridge_control_frame(&stream[offset], CONTROL_FLAG_ARMED, cmds, 0);

    Comm_RxState_t rx;
    Comm_RxInit(&rx);
    Control_Payload_t cmd;
    memset(&cmd, 0, sizeof(cmd));

    uint8_t n = Comm_RxFeed(&rx, stream, offset, &cmd);
    CHECK(n == 1, "did not resync after garbage: got %u frames", n);
    CHECK(fabsf(cmd.thruster_cmds[0] - 0.33f) < 1e-6f, "resynced onto the wrong data");
}

static void test_framer_recovers_from_a_corrupt_frame(void) {
    /*
     * A corrupt frame must cost exactly one frame. The old assembler threw away
     * a fixed 30 bytes on any failure, which ate into the following frame and
     * left the stream permanently misaligned.
     */
    printf("test_framer_recovers_from_a_corrupt_frame\n");
    float bad_cmds[6] = {0.1f, 0, 0, 0, 0, 0};
    float good_cmds[6] = {0.9f, 0, 0, 0, 0, 0};
    uint8_t stream[128];
    uint16_t offset = 0;

    offset += build_bridge_control_frame(&stream[offset], CONTROL_FLAG_ARMED, bad_cmds, 0);
    stream[offset - 1] ^= 0xFF;     /* wreck the checksum of frame 1 */
    offset += build_bridge_control_frame(&stream[offset], CONTROL_FLAG_ARMED, good_cmds, 0);

    Comm_RxState_t rx;
    Comm_RxInit(&rx);
    Control_Payload_t cmd;
    memset(&cmd, 0, sizeof(cmd));

    uint8_t n = Comm_RxFeed(&rx, stream, offset, &cmd);
    CHECK(n == 1, "expected to recover exactly the second frame, got %u", n);
    CHECK(fabsf(cmd.thruster_cmds[0] - 0.9f) < 1e-6f,
          "recovered the wrong frame: %f", cmd.thruster_cmds[0]);
    CHECK(rx.frames_bad >= 1, "corrupt frame was not counted");
}

static void test_framer_ignores_telemetry_echo(void) {
    printf("test_framer_ignores_telemetry_echo\n");
    Telemetry_Payload_t telem;
    Comm_InitPayload(&telem);
    uint8_t stream[256];
    uint16_t offset = Comm_Serialize(&telem, stream, sizeof(stream));

    float cmds[6] = {0.42f, 0, 0, 0, 0, 0};
    offset += build_bridge_control_frame(&stream[offset], CONTROL_FLAG_ARMED, cmds, 0);

    Comm_RxState_t rx;
    Comm_RxInit(&rx);
    Control_Payload_t cmd;
    memset(&cmd, 0, sizeof(cmd));

    uint8_t n = Comm_RxFeed(&rx, stream, offset, &cmd);
    CHECK(n == 1, "telemetry frame confused the control framer: %u frames", n);
    CHECK(fabsf(cmd.thruster_cmds[0] - 0.42f) < 1e-6f, "wrong payload after telemetry");
}

static void test_framer_never_overflows(void) {
    printf("test_framer_never_overflows\n");
    Comm_RxState_t rx;
    Comm_RxInit(&rx);
    Control_Payload_t cmd;

    /* A long run of sync bytes is the worst case for a naive buffer. */
    uint8_t evil[512];
    for (size_t i = 0; i < sizeof(evil); i++) {
        evil[i] = (i % 2) ? COMM_SYNC1 : COMM_SYNC0;
    }
    Comm_RxFeed(&rx, evil, sizeof(evil), &cmd);
    CHECK(rx.len <= COMM_RX_BUF_SIZE, "framer buffer overran: len=%u", rx.len);

    memset(evil, 0xAA, sizeof(evil));
    Comm_RxFeed(&rx, evil, sizeof(evil), &cmd);
    CHECK(rx.len <= COMM_RX_BUF_SIZE, "framer buffer overran on 0xAA flood: len=%u", rx.len);
}

int main(void) {
    printf("=== STM32 <-> Jetson protocol tests ===\n");
    test_struct_sizes();
    test_parses_real_bridge_frame();
    test_solenoid_and_disarmed();
    test_rejects_bad_frames();
    test_sanitizes_commands();
    test_telemetry_roundtrip();
    test_framer_single_frame();
    test_framer_byte_at_a_time();
    test_framer_back_to_back_frames();
    test_framer_split_across_chunks();
    test_framer_resyncs_after_garbage();
    test_framer_recovers_from_a_corrupt_frame();
    test_framer_ignores_telemetry_echo();
    test_framer_never_overflows();
    printf("=======================================\n");
    printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
