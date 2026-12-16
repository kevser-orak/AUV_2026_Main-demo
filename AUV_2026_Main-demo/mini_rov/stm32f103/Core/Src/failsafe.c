#include "failsafe.h"

static uint32_t heartbeat_timeout_period = FAILSAFE_DEFAULT_TIMEOUT_MS;
static uint32_t last_heartbeat_timestamp = 0;
static Failsafe_State_t current_failsafe_state = FAILSAFE_STATE_TIMEOUT; // Başlangıçta timeout durumunda başlasın ki motorlar ilk pakedi alana kadar dönmesin

void Failsafe_Init(uint32_t timeout_ms)
{
    if (timeout_ms > 0) {
        heartbeat_timeout_period = timeout_ms;
    }
    last_heartbeat_timestamp = 0;
    current_failsafe_state = FAILSAFE_STATE_TIMEOUT;
}

void Failsafe_UpdateHeartbeat(uint32_t current_time_ms)
{
    last_heartbeat_timestamp = current_time_ms;
    if (current_failsafe_state == FAILSAFE_STATE_TIMEOUT) {
        current_failsafe_state = FAILSAFE_STATE_OK;
    }
}

Failsafe_State_t Failsafe_Check(uint32_t current_time_ms)
{
    if (current_failsafe_state == FAILSAFE_STATE_EMERGENCY_STOP) {
        return FAILSAFE_STATE_EMERGENCY_STOP;
    }

    if ((current_time_ms - last_heartbeat_timestamp) > heartbeat_timeout_period) {
        current_failsafe_state = FAILSAFE_STATE_TIMEOUT;
    }

    return current_failsafe_state;
}

void Failsafe_TriggerEmergencyStop(void)
{
    current_failsafe_state = FAILSAFE_STATE_EMERGENCY_STOP;
}

Failsafe_State_t Failsafe_GetState(void)
{
    return current_failsafe_state;
}
