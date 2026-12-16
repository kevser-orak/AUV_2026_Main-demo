#ifndef INC_MPU9250_H_
#define INC_MPU9250_H_

#include "main.h"

// MPU9250 Register Addresses
#define MPU9250_REG_SMPLRT_DIV      0x19
#define MPU9250_REG_CONFIG          0x1A
#define MPU9250_REG_GYRO_CONFIG     0x1B
#define MPU9250_REG_ACCEL_CONFIG    0x1C
#define MPU9250_REG_ACCEL_CONFIG_2  0x1D
#define MPU9250_REG_I2C_MST_CTRL    0x24
#define MPU9250_REG_I2C_SLV0_ADDR   0x25
#define MPU9250_REG_I2C_SLV0_REG    0x26
#define MPU9250_REG_I2C_SLV0_CTRL   0x27
#define MPU9250_REG_I2C_SLV4_ADDR   0x31
#define MPU9250_REG_I2C_SLV4_REG    0x32
#define MPU9250_REG_I2C_SLV4_DO     0x33
#define MPU9250_REG_I2C_SLV4_CTRL   0x34
#define MPU9250_REG_I2C_SLV4_DI     0x35
#define MPU9250_REG_I2C_MST_STATUS  0x36
#define MPU9250_REG_ACCEL_XOUT_H    0x3B
#define MPU9250_REG_TEMP_OUT_H      0x41
#define MPU9250_REG_GYRO_XOUT_H     0x43
#define MPU9250_REG_EXT_SENS_DATA_00 0x49
#define MPU9250_REG_USER_CTRL       0x6A
#define MPU9250_REG_PWR_MGMT_1      0x6B
#define MPU9250_REG_PWR_MGMT_2      0x6C
#define MPU9250_REG_WHO_AM_I        0x75

// MPU9250 WHO_AM_I Expected Values
#define MPU9250_WHO_AM_I_VAL        0x71
#define MPU9250_WHO_AM_I_VAL_ALT    0x73

// AK8963 Registers and Values
#define AK8963_ADDRESS              0x0C
#define AK8963_REG_WHO_AM_I         0x00
#define AK8963_WHO_AM_I_VAL         0x48
#define AK8963_REG_INFO             0x01
#define AK8963_REG_ST1              0x02
#define AK8963_REG_HXL              0x03
#define AK8963_REG_ST2              0x09
#define AK8963_REG_CNTL1            0x0A
#define AK8963_REG_CNTL2            0x0B
#define AK8963_REG_ASAX             0x10

#define MPU9250_READ_FLAG           0x80

// Scale Factors (Betaflight math)
#define MPU9250_ACCEL_SCALE (1.0f / 2048.0f) // 16g -> 2048 LSB/g
#define MPU9250_GYRO_SCALE  (0.0010652644f)  // 2000dps -> (1/16.4) * (PI/180) = rad/s
#define MPU9250_MAG_SCALE   (0.15f)          // 16-bit resolution -> 0.15 uT/LSB

typedef struct {
    int16_t x, y, z;
} MPU9250_RawData_t;

typedef struct {
    float x, y, z;
} MPU9250_ScaledData_t;

typedef struct {
    SPI_HandleTypeDef *hspi;
    
    MPU9250_RawData_t accel_raw;
    MPU9250_RawData_t gyro_raw;
    MPU9250_RawData_t mag_raw;
    int16_t temp_raw;
    
    MPU9250_ScaledData_t gyro_bias;
    MPU9250_ScaledData_t accel_bias;
    
    uint8_t who_am_i;           // MPU9250 who am i
    uint8_t mag_who_am_i;       // Debug variable to confirm AK8963 connection
    MPU9250_ScaledData_t mag_asa; // Sensitivity adjustment values
    
    MPU9250_ScaledData_t accel; // in g
    MPU9250_ScaledData_t gyro;  // in rad/s
    MPU9250_ScaledData_t mag;   // in uT
    float temp;                 // in Celsius
} MPU9250_t;

// Function Prototypes
uint8_t MPU9250_Init(MPU9250_t *imu, SPI_HandleTypeDef *hspi);
void MPU9250_CalibrateGyro(MPU9250_t *imu);
void MPU9250_CalibrateAccel(MPU9250_t *imu);
void MPU9250_ReadScaled(MPU9250_t *imu);

#endif /* INC_MPU9250_H_ */
