#ifndef __COMM_PROTOCOL_H
#define __COMM_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#define COMM_HEADER_BYTE1     0xAA
#define COMM_HEADER_BYTE2     0xBB

// Mevcut ID'ler
#define MSG_ID_TELEMETRY      0x01
#define MSG_ID_MOTOR_CMD      0x10

// YENİ: Batarya Bilgisi ID'leri
#define MSG_ID_BATTERY_REQ    0x20 // Pi'den STM'e istek (Payload yok)
#define MSG_ID_BATTERY_RES    0x21 // STM'den Pi'ye cevap (6 adet float)

#define RING_BUFFER_SIZE      128

#pragma pack(push, 1)

typedef struct {
    uint8_t header1;     // 0xAA
    uint8_t header2;     // 0xBB
    uint8_t payload_len; // Size of payload in bytes
    uint8_t msg_id;      // Message ID
} Comm_Header_t;

// Mini ROV için Telemetri (Sadece ESC verileri ve Arm durumu)
typedef struct {
    uint32_t esc_erpm[4];           // ESC eRPM (4 Motor)
    uint8_t is_armed;               // Arm state (1/0)
} Telemetry_Payload_t;

// Mini ROV için Motor Komutları (4 Motor)
typedef struct {
    uint8_t arm_cmd;                // 1 = Armed, 0 = Disarmed
    float thruster_cmds[4];         // Normalized motor commands [-1.0, 1.0]
} MotorCmd_Payload_t;

// YENİ: Batarya Cevap Payload'u
typedef struct {
    float cell_voltages[6];         // 6 hücrenin hesaplanmış ADC voltaj karşılıkları
} Battery_Payload_t;

typedef struct {
    Comm_Header_t header;
    Telemetry_Payload_t payload;
    uint8_t checksum;
} Packet_Telemetry_t;

typedef struct {
    Comm_Header_t header;
    MotorCmd_Payload_t payload;
    uint8_t checksum;
} Packet_MotorCmd_t;

// YENİ: Batarya Paket Yapısı
typedef struct {
    Comm_Header_t header;
    Battery_Payload_t payload;
    uint8_t checksum;
} Packet_Battery_t;

#pragma pack(pop)

/* DUZELTME (2026-08-17): head/tail volatile degildi.
 *
 * head yalnizca USART2 kesmesinden (Comm_RxRingBuffer_Push) yaziliyor, tail
 * yalnizca ana donguden (Comm_ParseIncoming). Yani head, ana dongu icin
 * "gorunmez sekilde" degisen bir degisken. volatile olmadigi icin derleyici
 * Comm_ParseIncoming'in while dongusu boyunca head okumasini dongu disina
 * tasimakta serbestti (dongu icinde head'i yazan gorunur bir kod yok), bu da
 * bir tur gec kalmis parse anlamina gelirdi.
 *
 * Cortex-M3'te hizalanmis 16-bit erisimler atomik oldugu icin volatile
 * yeterli; kesme kilitlemeye gerek yok. Sadece kod uretimini etkiler,
 * zamanlamayi degistirmez. */
typedef struct {
    uint8_t buffer[RING_BUFFER_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
} RingBuffer_t;

uint8_t Comm_CalculateChecksum(const uint8_t *data, uint16_t len);
void Comm_RxRingBuffer_Push(uint8_t data);

// GÜNCELLENDİ: Artık sadece motor komutunu değil, batarya isteği gelip gelmediğini de yakalıyoruz
bool Comm_ParseIncoming(MotorCmd_Payload_t *motor_cmd, bool *battery_req_received);

void Comm_BuildTelemetryPacket(const Telemetry_Payload_t *telem, uint8_t *out_buf, uint16_t *out_len);
// YENİ: Batarya verisini paketleyen fonksiyon
void Comm_BuildBatteryPacket(const Battery_Payload_t *bat_data, uint8_t *out_buf, uint16_t *out_len);

#ifdef __cplusplus
}
#endif

#endif /* __COMM_PROTOCOL_H */
