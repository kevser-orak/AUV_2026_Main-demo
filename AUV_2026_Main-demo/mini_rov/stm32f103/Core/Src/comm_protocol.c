#include "comm_protocol.h"
#include <string.h>

static RingBuffer_t rx_ring_buffer = { .head = 0, .tail = 0 };

uint8_t Comm_CalculateChecksum(const uint8_t *data, uint16_t len) {
    uint8_t checksum = 0;
    for (uint16_t i = 0; i < len; i++) {
        checksum += data[i];
    }
    return checksum;
}

void Comm_RxRingBuffer_Push(uint8_t data) {
    uint16_t next_head = (rx_ring_buffer.head + 1) % RING_BUFFER_SIZE;
    if (next_head != rx_ring_buffer.tail) {
        rx_ring_buffer.buffer[rx_ring_buffer.head] = data;
        rx_ring_buffer.head = next_head;
    }
}

static uint16_t RingBuffer_Available(void) {
    if (rx_ring_buffer.head >= rx_ring_buffer.tail) {
        return rx_ring_buffer.head - rx_ring_buffer.tail;
    }
    return RING_BUFFER_SIZE - rx_ring_buffer.tail + rx_ring_buffer.head;
}

static uint8_t RingBuffer_Peek(uint16_t offset) {
    uint16_t idx = (rx_ring_buffer.tail + offset) % RING_BUFFER_SIZE;
    return rx_ring_buffer.buffer[idx];
}

static void RingBuffer_Pop(uint16_t count) {
    rx_ring_buffer.tail = (rx_ring_buffer.tail + count) % RING_BUFFER_SIZE;
}

// GÜNCELLENDİ: Dinamik boyut hesaplama ve çift mesaj desteği
bool Comm_ParseIncoming(MotorCmd_Payload_t *motor_cmd, bool *battery_req_received) {
    uint16_t avail = RingBuffer_Available();

    // Varsayılan olarak bayrağı indir
    if (battery_req_received != NULL) {
        *battery_req_received = false;
    }

    // En küçük geçerli paket boyutu (Payload'suz Request paketi = 5 Byte)
    while (avail >= 5) {
        if (RingBuffer_Peek(0) == COMM_HEADER_BYTE1 && RingBuffer_Peek(1) == COMM_HEADER_BYTE2) {
            uint8_t payload_len = RingBuffer_Peek(2);
            uint8_t msg_id = RingBuffer_Peek(3);

            // Beklenen toplam paket boyutu: Header(4) + Payload + Checksum(1)
            uint16_t expected_packet_len = 4 + payload_len + 1;

            // --- GÜVENLİK ZIRHI: Mantıksız paket boyutunu reddet ---
                        if (expected_packet_len > 64) {
                            RingBuffer_Pop(1); // Hatalı byte'ı çöpe at
                            avail = RingBuffer_Available();
                            continue;          // Döngüye devam et, sistemi kilitleme
                        }

            if (avail >= expected_packet_len) {
                uint8_t buf[64]; // Max buffer, ring buffer'dan düz diziye çekiyoruz
                for (uint16_t i = 0; i < expected_packet_len; i++) {
                    buf[i] = RingBuffer_Peek(i);
                }

                // Checksum Doğrulaması (Checksum baytı hariç geri kalanı topla)
                uint8_t calc_checksum = Comm_CalculateChecksum(buf, expected_packet_len - 1);

                if (calc_checksum == buf[expected_packet_len - 1]) {
                    // 1. DURUM: Motor Komutu Geldi
                    if (msg_id == MSG_ID_MOTOR_CMD && payload_len == sizeof(MotorCmd_Payload_t)) {
                        if (motor_cmd != NULL) {
                            motor_cmd->arm_cmd = buf[4];
                            memcpy(motor_cmd->thruster_cmds, &buf[5], sizeof(float) * 4);
                        }
                        RingBuffer_Pop(expected_packet_len);
                        return true;
                    }
                    // 2. DURUM: Pi'den Batarya İsteği Geldi
                    else if (msg_id == MSG_ID_BATTERY_REQ && payload_len == 0) {
                        if (battery_req_received != NULL) {
                            *battery_req_received = true;
                        }
                        RingBuffer_Pop(expected_packet_len);
                        return true;
                    }
                }
            } else {
                // Header bulduk ama paketin tamamı henüz UART'tan gelmemiş, ana döngüye dön
                break;
            }
        }
        // Eğer Header uyuşmazlığı veya hatalı checksum varsa 1 byte kaydırarak aramaya devam et
        RingBuffer_Pop(1);
        avail = RingBuffer_Available();
    }
    return false;
}

void Comm_BuildTelemetryPacket(const Telemetry_Payload_t *telem, uint8_t *out_buf, uint16_t *out_len) {
    if (telem == NULL || out_buf == NULL || out_len == NULL) return;

    Packet_Telemetry_t packet;
    packet.header.header1 = COMM_HEADER_BYTE1;
    packet.header.header2 = COMM_HEADER_BYTE2;
    packet.header.payload_len = sizeof(Telemetry_Payload_t);
    packet.header.msg_id = MSG_ID_TELEMETRY;
    packet.payload = *telem;

    uint16_t packet_size_without_checksum = sizeof(Comm_Header_t) + sizeof(Telemetry_Payload_t);
    packet.checksum = Comm_CalculateChecksum((uint8_t *)&packet, packet_size_without_checksum);

    uint16_t total_len = sizeof(Packet_Telemetry_t);
    memcpy(out_buf, &packet, total_len);
    *out_len = total_len;
}

// YENİ: ADC Okumalarından sonra 6S voltajlarını Pi'ye gönderecek paket oluşturucu
void Comm_BuildBatteryPacket(const Battery_Payload_t *bat_data, uint8_t *out_buf, uint16_t *out_len) {
    if (bat_data == NULL || out_buf == NULL || out_len == NULL) return;

    Packet_Battery_t packet;
    packet.header.header1 = COMM_HEADER_BYTE1;
    packet.header.header2 = COMM_HEADER_BYTE2;
    packet.header.payload_len = sizeof(Battery_Payload_t);
    packet.header.msg_id = MSG_ID_BATTERY_RES;
    packet.payload = *bat_data;

    uint16_t packet_size_without_checksum = sizeof(Comm_Header_t) + sizeof(Battery_Payload_t);
    packet.checksum = Comm_CalculateChecksum((uint8_t *)&packet, packet_size_without_checksum);

    uint16_t total_len = sizeof(Packet_Battery_t);
    memcpy(out_buf, &packet, total_len);
    *out_len = total_len;
}
