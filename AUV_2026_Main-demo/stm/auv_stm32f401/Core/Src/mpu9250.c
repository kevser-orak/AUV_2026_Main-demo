#include "mpu9250.h"

// CS pin is PA4 according to pinmap
#define MPU9250_CS_PORT GPIOA
#define MPU9250_CS_PIN  GPIO_PIN_4

// Helper: Select / Deselect
static void MPU9250_Select(void) {
    HAL_GPIO_WritePin(MPU9250_CS_PORT, MPU9250_CS_PIN, GPIO_PIN_RESET);
}

static void MPU9250_Deselect(void) {
    HAL_GPIO_WritePin(MPU9250_CS_PORT, MPU9250_CS_PIN, GPIO_PIN_SET);
}

// Helper: Write 1 byte
static void MPU9250_WriteByte(SPI_HandleTypeDef *hspi, uint8_t reg, uint8_t data) {
    uint8_t tx[2];
    tx[0] = reg & 0x7F; // Write flag is 0
    tx[1] = data;
    
    MPU9250_Select();
    HAL_SPI_Transmit(hspi, tx, 2, 10);
    MPU9250_Deselect();
}

static void MPU9250_ReadRegisters(SPI_HandleTypeDef *hspi, uint8_t reg, uint8_t *data, uint16_t len) {
    uint8_t tx[20] = {0};
    uint8_t rx[20] = {0};
    
    tx[0] = reg | 0x80; // Read flag is 1
    
    MPU9250_Select();
    HAL_SPI_TransmitReceive(hspi, tx, rx, len + 1, 100);
    MPU9250_Deselect();
    
    // Veri, gönderilen adres byte'ından sonra gelmeye başlar.
    for(uint16_t i=0; i<len; i++) {
        data[i] = rx[i+1];
    }
}

// Helper: Write 1 byte to AK8963 via MPU9250 I2C Master
static void AK8963_WriteByte(SPI_HandleTypeDef *hspi, uint8_t reg, uint8_t data) {
    MPU9250_WriteByte(hspi, MPU9250_REG_I2C_SLV4_ADDR, AK8963_ADDRESS);
    MPU9250_WriteByte(hspi, MPU9250_REG_I2C_SLV4_REG, reg);
    MPU9250_WriteByte(hspi, MPU9250_REG_I2C_SLV4_DO, data);
    MPU9250_WriteByte(hspi, MPU9250_REG_I2C_SLV4_CTRL, 0x80); // Enable I2C SLV4
    
    HAL_Delay(1);
}

// Helper: Read 1 byte from AK8963 via MPU9250 I2C Master
static uint8_t AK8963_ReadByte(SPI_HandleTypeDef *hspi, uint8_t reg) {
    MPU9250_WriteByte(hspi, MPU9250_REG_I2C_SLV4_ADDR, AK8963_ADDRESS | 0x80); // Read flag
    MPU9250_WriteByte(hspi, MPU9250_REG_I2C_SLV4_REG, reg);
    MPU9250_WriteByte(hspi, MPU9250_REG_I2C_SLV4_CTRL, 0x80); // Enable I2C SLV4
    
    HAL_Delay(1);
    
    uint8_t data = 0;
    MPU9250_ReadRegisters(hspi, MPU9250_REG_I2C_MST_STATUS, &data, 1); // clear status
    MPU9250_ReadRegisters(hspi, MPU9250_REG_I2C_SLV4_DI, &data, 1);
    return data;
}

uint8_t MPU9250_Init(MPU9250_t *imu, SPI_HandleTypeDef *hspi) {
    imu->hspi = hspi;
    
    // Default bias to zero
    imu->gyro_bias.x = 0;
    imu->gyro_bias.y = 0;
    imu->gyro_bias.z = 0;
    
    imu->accel_bias.x = 0;
    imu->accel_bias.y = 0;
    imu->accel_bias.z = 0;

    uint8_t who_am_i = 0;
    
    // Check WHO_AM_I
    MPU9250_ReadRegisters(hspi, MPU9250_REG_WHO_AM_I, &who_am_i, 1);
    imu->who_am_i = who_am_i;
    
    if (who_am_i != MPU9250_WHO_AM_I_VAL && who_am_i != MPU9250_WHO_AM_I_VAL_ALT) {
        // Çakma (Clone) sensörler 0x70 veya 0x68 döndürebiliyor, bu yüzden iptal etmeden devam et
    }
    
    // Reset Device
    MPU9250_WriteByte(hspi, MPU9250_REG_PWR_MGMT_1, 0x80);
    HAL_Delay(100);
    
    // Wake up and select best clock (Auto select)
    MPU9250_WriteByte(hspi, MPU9250_REG_PWR_MGMT_1, 0x01);
    HAL_Delay(10);
    
    // Enable I2C Master mode and Disable I2C interface (since we are using SPI)
    MPU9250_WriteByte(hspi, MPU9250_REG_USER_CTRL, 0x20 | 0x10); // I2C_MST_EN | I2C_IF_DIS
    
    // Set I2C Master clock speed to 400kHz
    MPU9250_WriteByte(hspi, MPU9250_REG_I2C_MST_CTRL, 0x0D);
    
    // Reset AK8963
    AK8963_WriteByte(hspi, AK8963_REG_CNTL2, 0x01);
    HAL_Delay(10);
    
    // Check AK8963 WHO_AM_I
    imu->mag_who_am_i = AK8963_ReadByte(hspi, AK8963_REG_WHO_AM_I);
    if (imu->mag_who_am_i != AK8963_WHO_AM_I_VAL) {
        return 2; // Device found, but AK8963 magnetometer not found
    }
    
    // Put AK8963 into Power Down mode
    AK8963_WriteByte(hspi, AK8963_REG_CNTL1, 0x00);
    HAL_Delay(10);
    
    // Put AK8963 into Fuse ROM access mode to read calibration values
    AK8963_WriteByte(hspi, AK8963_REG_CNTL1, 0x0F);
    HAL_Delay(10);
    
    // Read ASAX, ASAY, ASAZ
    uint8_t asa[3];
    asa[0] = AK8963_ReadByte(hspi, AK8963_REG_ASAX);
    asa[1] = AK8963_ReadByte(hspi, AK8963_REG_ASAX + 1);
    asa[2] = AK8963_ReadByte(hspi, AK8963_REG_ASAX + 2);
    
    imu->mag_asa.x = (((float)asa[0] - 128.0f) * 0.5f / 128.0f) + 1.0f;
    imu->mag_asa.y = (((float)asa[1] - 128.0f) * 0.5f / 128.0f) + 1.0f;
    imu->mag_asa.z = (((float)asa[2] - 128.0f) * 0.5f / 128.0f) + 1.0f;
    
    // Put AK8963 into Power Down mode again
    AK8963_WriteByte(hspi, AK8963_REG_CNTL1, 0x00);
    HAL_Delay(10);
    
    // Put AK8963 into Continuous Measurement Mode 2 (100Hz, 16-bit)
    AK8963_WriteByte(hspi, AK8963_REG_CNTL1, 0x16);
    HAL_Delay(10);
    
    // Configure MPU9250's I2C_SLV0 to automatically read 7 bytes from AK8963 (HXL to ST2) at the sample rate
    MPU9250_WriteByte(hspi, MPU9250_REG_I2C_SLV0_ADDR, AK8963_ADDRESS | 0x80); // Read flag
    MPU9250_WriteByte(hspi, MPU9250_REG_I2C_SLV0_REG, AK8963_REG_HXL);
    MPU9250_WriteByte(hspi, MPU9250_REG_I2C_SLV0_CTRL, 0x80 | 0x07); // Enable (0x80) and read 7 bytes (0x07)

    
    // Set Sample Rate Divider to 0 (1kHz sample rate)
    MPU9250_WriteByte(hspi, MPU9250_REG_SMPLRT_DIV, 0x00);
    
    // Set Config (DLPF = 41Hz for GYRO, 46Hz for ACCEL)
    MPU9250_WriteByte(hspi, MPU9250_REG_CONFIG, 0x03);
    
    // Gyro Config (+- 2000 dps)
    MPU9250_WriteByte(hspi, MPU9250_REG_GYRO_CONFIG, 0x18);
    
    // Accel Config (+- 16g)
    MPU9250_WriteByte(hspi, MPU9250_REG_ACCEL_CONFIG, 0x18);
    
    // Accel Config 2 (DLPF = 41Hz)
    MPU9250_WriteByte(hspi, MPU9250_REG_ACCEL_CONFIG_2, 0x03);
    
    return 1; // Init successful
}

static void MPU9250_Read_Raw(MPU9250_t *imu) {
    uint8_t raw_data[21];
    
    // Read 21 bytes starting from ACCEL_XOUT_H (14 bytes of Accel/Gyro/Temp + 7 bytes of Mag)
    MPU9250_ReadRegisters(imu->hspi, MPU9250_REG_ACCEL_XOUT_H, raw_data, 21);
    
    imu->accel_raw.x = (int16_t)(raw_data[0] << 8 | raw_data[1]);
    imu->accel_raw.y = (int16_t)(raw_data[2] << 8 | raw_data[3]);
    imu->accel_raw.z = (int16_t)(raw_data[4] << 8 | raw_data[5]);
    
    imu->temp_raw    = (int16_t)(raw_data[6] << 8 | raw_data[7]);
    
    imu->gyro_raw.x  = (int16_t)(raw_data[8] << 8 | raw_data[9]);
    imu->gyro_raw.y  = (int16_t)(raw_data[10] << 8 | raw_data[11]);
    imu->gyro_raw.z  = (int16_t)(raw_data[12] << 8 | raw_data[13]);
    
    // Magnetometer data is Little Endian
    imu->mag_raw.x = (int16_t)(raw_data[15] << 8 | raw_data[14]);
    imu->mag_raw.y = (int16_t)(raw_data[17] << 8 | raw_data[16]);
    imu->mag_raw.z = (int16_t)(raw_data[19] << 8 | raw_data[18]);
}

void MPU9250_CalibrateGyro(MPU9250_t *imu) {
    int32_t gyro_sum_x = 0;
    int32_t gyro_sum_y = 0;
    int32_t gyro_sum_z = 0;
    const int num_samples = 1000;
    
    // Wait for sensor to stabilize
    HAL_Delay(100);
    
    for (int i = 0; i < num_samples; i++) {
        MPU9250_Read_Raw(imu);
        gyro_sum_x += imu->gyro_raw.x;
        gyro_sum_y += imu->gyro_raw.y;
        gyro_sum_z += imu->gyro_raw.z;
        HAL_Delay(5); // Wait 5ms between reads (total 1 sec)
    }
    
    // Store raw bias as float for better precision
    imu->gyro_bias.x = (float)gyro_sum_x / num_samples;
    imu->gyro_bias.y = (float)gyro_sum_y / num_samples;
    imu->gyro_bias.z = (float)gyro_sum_z / num_samples;
}

void MPU9250_CalibrateAccel(MPU9250_t *imu) {
    int32_t accel_sum_x = 0;
    int32_t accel_sum_y = 0;
    int32_t accel_sum_z = 0;
    const int num_samples = 1000;
    
    // Wait for sensor to stabilize
    HAL_Delay(100);
    
    for (int i = 0; i < num_samples; i++) {
        MPU9250_Read_Raw(imu);
        accel_sum_x += imu->accel_raw.x;
        accel_sum_y += imu->accel_raw.y;
        accel_sum_z += imu->accel_raw.z;
        HAL_Delay(5); // Wait 5ms between reads (total 1 sec)
    }
    
    imu->accel_bias.x = (float)accel_sum_x / num_samples;
    imu->accel_bias.y = (float)accel_sum_y / num_samples;
    // Z ekseninde yerçekimi olduğu için 1g (2048 LSB) beklenir, bu yüzden 2048'i çıkarıyoruz
    imu->accel_bias.z = ((float)accel_sum_z / num_samples) - 2048.0f;
}

void MPU9250_ReadScaled(MPU9250_t *imu) {
    // Read raw values first
    MPU9250_Read_Raw(imu);
    
    // Scale Accelerometer ((raw - bias) * scale) -> G
    imu->accel.x = ((float)imu->accel_raw.x - imu->accel_bias.x) * MPU9250_ACCEL_SCALE;
    imu->accel.y = ((float)imu->accel_raw.y - imu->accel_bias.y) * MPU9250_ACCEL_SCALE;
    imu->accel.z = ((float)imu->accel_raw.z - imu->accel_bias.z) * MPU9250_ACCEL_SCALE;
    
    // Scale Gyroscope ((raw - bias) * scale) -> rad/s
    imu->gyro.x = ((float)imu->gyro_raw.x - imu->gyro_bias.x) * MPU9250_GYRO_SCALE;
    imu->gyro.y = ((float)imu->gyro_raw.y - imu->gyro_bias.y) * MPU9250_GYRO_SCALE;
    imu->gyro.z = ((float)imu->gyro_raw.z - imu->gyro_bias.z) * MPU9250_GYRO_SCALE;
    
    // Convert temperature
    imu->temp = ((float)imu->temp_raw / 333.87f) + 21.0f;
    
    // Scale Magnetometer (raw * ASA * scale)
    // AK8963 axes are different from MPU9250. To align: Mag_X = Mag_Y, Mag_Y = Mag_X, Mag_Z = -Mag_Z
    imu->mag.x = (float)imu->mag_raw.y * imu->mag_asa.y * MPU9250_MAG_SCALE;
    imu->mag.y = (float)imu->mag_raw.x * imu->mag_asa.x * MPU9250_MAG_SCALE;
    imu->mag.z = (float)-imu->mag_raw.z * imu->mag_asa.z * MPU9250_MAG_SCALE;
}
