#ifndef MS5837_H
#define MS5837_H

#include <stdint.h>
#include <stdbool.h>
#include "main.h"

#define MS5837_CMD_RESET       0x1E
#define MS5837_CMD_ADC_READ    0x00
#define MS5837_CMD_PROM_READ   0xA0
#define MS5837_CMD_CONVERT_D1  0x40
#define MS5837_CMD_CONVERT_D2  0x50
#define MS5837_DENSITY_FRESHWATER 997.0474f

typedef struct {
    uint16_t c[7];
    float pressure_mbar;
    float temperature_c;
    float depth_m;
    float fluid_density;
    bool is_initialized;
} MS5837_t;

extern MS5837_t g_baro;

bool MS5837_Init(void);
bool MS5837_Read(void);
void MS5837_SetFluidDensity(float density);

#endif
