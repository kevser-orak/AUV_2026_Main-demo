#include "dshot.h"

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;

#define DSHOT_BUFFER_SIZE 30

static uint32_t dshot_m1[DSHOT_BUFFER_SIZE];
static uint32_t dshot_m2[DSHOT_BUFFER_SIZE];
static uint32_t dshot_m3[DSHOT_BUFFER_SIZE];
static uint32_t dshot_m4[DSHOT_BUFFER_SIZE];
static uint32_t dshot_m5[DSHOT_BUFFER_SIZE];
static uint32_t dshot_m6[DSHOT_BUFFER_SIZE];

static uint16_t motor_values[6] = {0, 0, 0, 0, 0, 0};

static uint16_t DShot_PreparePacket(uint16_t value) {
    uint16_t frame = (value << 1); 
    uint16_t csum = 0;
    uint16_t csum_data = frame;
    for (int i = 0; i < 3; i++) {
        csum ^=  csum_data;
        csum_data >>= 4;
    }
    csum = ~csum; // Bidirectional telemetri isteği için CRC terslenir
    csum &= 0xf;
    return (frame << 4) | csum;
}

static void DShot_PrepareBuffer(uint32_t *buffer, uint16_t value) {
    uint16_t packet = DShot_PreparePacket(value);
    for (int i = 0; i < 16; i++) {
        buffer[i] = (packet & (0x8000 >> i)) ? 187 : 93;
    }
    for (int i = 16; i < DSHOT_BUFFER_SIZE; i++) {
        buffer[i] = 0;
    }
}

void DShot_SetMotor(uint8_t motor, uint16_t throttle) {
    if (motor >= 1 && motor <= 6) {
        if (throttle > 2047) throttle = 2047;
        motor_values[motor - 1] = throttle;
    }
}

void DShot_UpdateAll(void) {
    DShot_PrepareBuffer(dshot_m1, motor_values[0]);
    DShot_PrepareBuffer(dshot_m2, motor_values[1]);
    DShot_PrepareBuffer(dshot_m3, motor_values[2]);
    DShot_PrepareBuffer(dshot_m4, motor_values[3]);
    DShot_PrepareBuffer(dshot_m5, motor_values[4]);
    DShot_PrepareBuffer(dshot_m6, motor_values[5]);
}

static void Start_DMA_Stream(DMA_Stream_TypeDef *Stream, uint32_t *Buffer, volatile uint32_t *CCR) {
    Stream->CR &= ~DMA_SxCR_EN;
    // Circular mod olduğu için bekleme (while) yapmaya gerek yok, init aşamasında boş zaten
    Stream->NDTR = DSHOT_BUFFER_SIZE;
    Stream->M0AR = (uint32_t)Buffer;
    Stream->PAR = (uint32_t)CCR;
    Stream->CR |= DMA_SxCR_EN;
}

void DShot_Init(void) {
    for(int i = 1; i <= 6; i++) {
        DShot_SetMotor(i, 1048);
    }
    DShot_UpdateAll(); // Prepare initial buffers

    // Preload aktif (Çok Önemli!)
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim2, TIM_CHANNEL_1);
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim2, TIM_CHANNEL_2);
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim2, TIM_CHANNEL_3);
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim3, TIM_CHANNEL_1);
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim3, TIM_CHANNEL_3);
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim3, TIM_CHANNEL_4);

    // PWM cikislarini aktif et (Bu komut timer'i BUSY state'ine gecirmez, sadece CCER'i aktif eder)
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

    // Timer'larin DMA isteklerini ac
    __HAL_TIM_ENABLE_DMA(&htim2, TIM_DMA_CC1);
    __HAL_TIM_ENABLE_DMA(&htim2, TIM_DMA_CC2);
    __HAL_TIM_ENABLE_DMA(&htim2, TIM_DMA_CC3);
    __HAL_TIM_ENABLE_DMA(&htim3, TIM_DMA_CC1);
    __HAL_TIM_ENABLE_DMA(&htim3, TIM_DMA_CC3);
    __HAL_TIM_ENABLE_DMA(&htim3, TIM_DMA_CC4);

    // Donanimsal DMA kanallarini baslat (HAL_TIM_PWM_Start_DMA kullanmiyoruz cunku HAL_BUSY hatasi veriyor)
    Start_DMA_Stream(DMA1_Stream5, dshot_m1, &htim2.Instance->CCR1); // TIM2_CH1
    Start_DMA_Stream(DMA1_Stream6, dshot_m2, &htim2.Instance->CCR2); // TIM2_CH2
    Start_DMA_Stream(DMA1_Stream1, dshot_m3, &htim2.Instance->CCR3); // TIM2_CH3
    Start_DMA_Stream(DMA1_Stream4, dshot_m4, &htim3.Instance->CCR1); // TIM3_CH1
    Start_DMA_Stream(DMA1_Stream7, dshot_m5, &htim3.Instance->CCR3); // TIM3_CH3
    Start_DMA_Stream(DMA1_Stream2, dshot_m6, &htim3.Instance->CCR4); // TIM3_CH4
}
