#ifndef __FAILSAFE_H
#define __FAILSAFE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#define FAILSAFE_DEFAULT_TIMEOUT_MS 1000 // 1 saniyelik zaman aşımı

typedef enum {
    FAILSAFE_STATE_OK = 0,
    FAILSAFE_STATE_TIMEOUT,
    FAILSAFE_STATE_EMERGENCY_STOP
} Failsafe_State_t;

void Failsafe_Init(uint32_t timeout_ms);
void Failsafe_UpdateHeartbeat(uint32_t current_time_ms);
Failsafe_State_t Failsafe_Check(uint32_t current_time_ms);
void Failsafe_TriggerEmergencyStop(void);
Failsafe_State_t Failsafe_GetState(void);

#ifdef __cplusplus
}
#endif

#endif /* __FAILSAFE_H */
