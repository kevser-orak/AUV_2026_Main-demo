#ifndef DSHOT_H
#define DSHOT_H

#include <stdbool.h>
#include <stdint.h>
#include "main.h"

/*
 * 4 Motor DShot300 Configuration (STM32F103 - 72MHz)
 * MOTOR_0: PA8  (TIM1_CH1)
 * MOTOR_1: PA9  (TIM1_CH2)
 * MOTOR_2: PA10 (TIM1_CH3)
 * MOTOR_3: PA11 (TIM1_CH4)
 */

extern volatile uint16_t dshot_target_m0;
extern volatile uint16_t dshot_target_m1;
extern volatile uint16_t dshot_target_m2;
extern volatile uint16_t dshot_target_m3;

extern volatile uint32_t dshot_erpm_m0;
extern volatile uint32_t dshot_erpm_m1;
extern volatile uint32_t dshot_erpm_m2;
extern volatile uint32_t dshot_erpm_m3;

extern volatile uint32_t dshot_telemetry_errors;

void DSHOT_Init(void);
void DSHOT_Write(uint16_t m0, uint16_t m1, uint16_t m2, uint16_t m3);
void DSHOT_Set_Targets(uint16_t m0, uint16_t m1, uint16_t m2, uint16_t m3);
void DShot_DisarmAll(void);

#endif /* DSHOT_H */
