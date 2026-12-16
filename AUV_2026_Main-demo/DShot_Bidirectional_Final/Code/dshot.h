#ifndef DSHOT_H
#define DSHOT_H

#include <stdbool.h>
#include <stdint.h>
#include "main.h"
/* 
 * NOT: Bidirectional DShot (Çift Yönlü DShot) Desteği
 * BLHeli_32 ESC'ler (Flycolor vb.) ekstra UART TLM kablosu olmadan da 
 * aynı PWM sinyal hattı üzerinden GCR formatında eRPM verisi gönderebilir.
 * İleride UART telemetrisi iptal edilirse, bu hattın Input Capture moduna 
 * geçirilerek okunmasıyla kablosuz telemetri (sadece RPM) alınabilir.
 */

extern volatile uint32_t dshot_erpm_left;
extern volatile uint32_t dshot_erpm_right;
extern volatile uint8_t dshot_telemetry_errors;

void DSHOT_Init(void);
void DSHOT_Write(uint16_t left_val, uint16_t right_val);
void DSHOT_Set_Targets(uint16_t left, uint16_t right);
void DSHOT_Update_Task(void const * argument);

#endif
