/**
  * @file           : ms5837.c
  * @brief          : MS5837-30BA High-Resolution Pressure & Depth Sensor Driver Implementation
  * @author         : Antigravity / AUV Team
  ******************************************************************************
  */

#include "ms5837.h"

extern I2C_HandleTypeDef hi2c1;

MS5837_t g_baro = {
    .pressure_mbar = 1013.25f,
    .temperature_c = 20.0f,
    .depth_m = 0.0f,
    .fluid_density = MS5837_DENSITY_FRESHWATER,
    .is_initialized = false
};

static uint16_t current_i2c_addr = (0x76 << 1);

static HAL_StatusTypeDef master_transmit(uint16_t dev_address, uint8_t *pData, uint16_t Size) {
    return HAL_I2C_Master_Transmit(&hi2c1, dev_address, pData, Size, 100);
}

static HAL_StatusTypeDef master_receive(uint16_t dev_address, uint8_t *pData, uint16_t Size) {
    return HAL_I2C_Master_Receive(&hi2c1, dev_address, pData, Size, 100);
}

bool MS5837_Init(void)
{
    uint8_t cmd = MS5837_CMD_RESET;
    uint16_t addrs[2] = {(0x76 << 1), (0x77 << 1)};
    bool found = false;

    // Scan bus 1 (I2C1)
    for (int i = 0; i < 2; i++) {
        if (HAL_I2C_Master_Transmit(&hi2c1, addrs[i], &cmd, 1, 100) == HAL_OK) {
            current_i2c_addr = addrs[i];
            found = true;
            break;
        }
    }

    if (!found) {
        return false;
    }

    HAL_Delay(10);

    // Read PROM C0..C6
    for (uint8_t i = 0; i < 7; i++) {
        uint8_t reg = MS5837_CMD_PROM_READ + (i * 2);
        uint8_t rx_buf[2] = {0};
        
        if (master_transmit(current_i2c_addr, &reg, 1) != HAL_OK) return false;
        if (master_receive(current_i2c_addr, rx_buf, 2) != HAL_OK) return false;
        g_baro.c[i] = (uint16_t)((rx_buf[0] << 8) | rx_buf[1]);
    }

    g_baro.is_initialized = true;
    return true;
}

bool MS5837_Read(void)
{
    if (!g_baro.is_initialized) return false;

    uint8_t rx_buf[3];

    // 1. Request D1 (Pressure) conversion
    uint8_t cmd = MS5837_CMD_CONVERT_D1;
    if (master_transmit(current_i2c_addr, &cmd, 1) != HAL_OK) return false;
    HAL_Delay(10);

    // Read 24-bit D1
    cmd = MS5837_CMD_ADC_READ;
    if (master_transmit(current_i2c_addr, &cmd, 1) != HAL_OK) return false;
    if (master_receive(current_i2c_addr, rx_buf, 3) != HAL_OK) return false;
    uint32_t D1 = ((uint32_t)rx_buf[0] << 16) | ((uint32_t)rx_buf[1] << 8) | rx_buf[2];

    // 2. Request D2 (Temperature) conversion
    cmd = MS5837_CMD_CONVERT_D2;
    if (master_transmit(current_i2c_addr, &cmd, 1) != HAL_OK) return false;
    HAL_Delay(10);

    // Read 24-bit D2
    cmd = MS5837_CMD_ADC_READ;
    if (master_transmit(current_i2c_addr, &cmd, 1) != HAL_OK) return false;
    if (master_receive(current_i2c_addr, rx_buf, 3) != HAL_OK) return false;
    uint32_t D2 = ((uint32_t)rx_buf[0] << 16) | ((uint32_t)rx_buf[1] << 8) | rx_buf[2];

    // 3. Perform 1st order temperature and pressure calculations
    int32_t dT = D2 - ((uint32_t)g_baro.c[5] * 256);
    int64_t OFF = ((int64_t)g_baro.c[2] * 65536) + (((int64_t)g_baro.c[4] * dT) / 128);
    int64_t SENS = ((int64_t)g_baro.c[1] * 32768) + (((int64_t)g_baro.c[3] * dT) / 256);

    int32_t TEMP = 2000 + (((int64_t)dT * g_baro.c[6]) / 8388608);

    // 4. Perform 2nd order temperature compensation
    int64_t Ti = 0;
    int64_t OFFi = 0;
    int64_t SENSi = 0;

    if (TEMP < 2000) { // Temperature < 20°C
        Ti = (3 * ((int64_t)dT * dT)) / 8589934592LL;
        OFFi = (3 * ((int64_t)(TEMP - 2000) * (TEMP - 2000))) / 2;
        SENSi = (5 * ((int64_t)(TEMP - 2000) * (TEMP - 2000))) / 8;

        if (TEMP < -1500) { // Temperature < -15°C
            OFFi = OFFi + 7 * ((int64_t)(TEMP + 1500) * (TEMP + 1500));
            SENSi = SENSi + 4 * ((int64_t)(TEMP + 1500) * (TEMP + 1500));
        }
    } else { // Temperature >= 20°C
        Ti = (2 * ((int64_t)dT * dT)) / 137438953472LL;
        OFFi = (1 * ((int64_t)(TEMP - 2000) * (TEMP - 2000))) / 16;
        SENSi = 0;
    }

    int64_t OFF2 = OFF - OFFi;
    int64_t SENS2 = SENS - SENSi;

    int32_t P = (((D1 * SENS2) / 2097152) - OFF2) / 8192;

    g_baro.temperature_c = (float)(TEMP - Ti) / 100.0f;
    g_baro.pressure_mbar = (float)P / 10.0f;

    // Calculate depth (meters)
    g_baro.depth_m = ((g_baro.pressure_mbar - 1013.25f) * 100.0f) / (g_baro.fluid_density * 9.80665f);
    if (g_baro.depth_m < 0.0f) {
        g_baro.depth_m = 0.0f;
    }

    return true;
}

void MS5837_SetFluidDensity(float density)
{
    if (density > 0.0f) {
        g_baro.fluid_density = density;
    }
}
