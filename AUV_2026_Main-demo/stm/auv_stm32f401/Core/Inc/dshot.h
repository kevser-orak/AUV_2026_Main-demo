#ifndef DSHOT_H
#define DSHOT_H

#include "stm32f4xx_hal.h"

// DShot300 settings for 84MHz Timer Clock
#define DSHOT_ARR 279
#define DSHOT_T0  105
#define DSHOT_T1  210

/*
 * DShot codeword ranges.
 *
 * 0        = disarm / stop
 * 1..47    = ESC CONFIGURATION COMMANDS, not throttle (beep, reverse
 *            direction, save settings, ...). Never emit these as a throttle.
 * 48..2047 = throttle. In 3D mode 48..1047 is reverse and 1048..2047 forward,
 *            so 1048 is the neutral point.
 */
#define DSHOT_MIN_THROTTLE  48u
#define DSHOT_MAX_THROTTLE  2047u
#define DSHOT_3D_NEUTRAL    1048u

void DShot_Init(void);
void DShot_SetMotor(uint8_t motor, uint16_t throttle);
void DShot_UpdateAll(void);

#endif // DSHOT_H
