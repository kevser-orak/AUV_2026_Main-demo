#include "dshot.h"

extern TIM_HandleTypeDef htim4;

extern DMA_HandleTypeDef hdma_tim4_ch1;
extern DMA_HandleTypeDef hdma_tim4_ch2;

uint32_t dshot_dma_buffer_left[18];
uint32_t dshot_dma_buffer_right[18];

volatile uint16_t dshot_target_left = 0;
volatile uint16_t dshot_target_right = 0;

volatile uint32_t dshot_erpm_left = 0;
volatile uint32_t dshot_erpm_right = 0;
volatile uint8_t dshot_telemetry_errors = 0;

static uint32_t decode_gcr(uint32_t value) {
    value = value ^ (value >> 1); // extract gcr
    value &= 0xfffff; // First bit is start bit so discard it
    static const uint8_t decode[32] = {
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 9, 10, 11, 0xff, 13, 14, 15,
        0xff, 0xff, 2, 3, 0xff, 5, 6, 7, 0xff, 0, 8, 1, 0xff, 4, 12, 0xff
    };
    uint8_t nibble0 = decode[value & 0x1f];
    uint8_t nibble1 = decode[(value >> 5) & 0x1f];
    uint8_t nibble2 = decode[(value >> 10) & 0x1f];
    uint8_t nibble3 = decode[(value >> 15) & 0x1f];
    
    if (nibble0 == 0xff || nibble1 == 0xff || nibble2 == 0xff || nibble3 == 0xff) {
        return 0; // Error
    }
    
    uint32_t decodedValue = nibble0 | (nibble1 << 4) | (nibble2 << 8) | (nibble3 << 12);
    
    uint32_t csum = decodedValue;
    csum = csum ^ (csum >> 8);
    csum = csum ^ (csum >> 4);
    if ((~csum & 0x0f) != 0) {
        return 0; // Checksum error
    }
    
    uint32_t val12 = decodedValue >> 4;
    if (val12 == 0x0fff) return 0;
    
    uint32_t period = (val12 & 0x01ff) << ((val12 & 0xfe00) >> 9);
    if (period == 0) return 0;
    
    return (60000000 + period / 2) / period; // return full eRPM
}

static uint32_t extract_gcr_from_samples(uint8_t *samples, int num_samples, int channel_bit) {
    int start_idx = -1;
    // Find start bit (first 0)
    for (int i = 0; i < num_samples; i++) {
        if ((samples[i] & (1 << channel_bit)) == 0) {
            start_idx = i;
            break;
        }
    }
    if (start_idx < 0) return 0;
    
    uint32_t gcr = 0;
    for (int bit = 0; bit < 21; bit++) {
        int idx = start_idx + 4 + bit * 8; // center of the bit
        if (idx >= num_samples) return 0; // Not enough samples
        uint32_t level = (samples[idx] & (1 << channel_bit)) ? 1 : 0;
        gcr = (gcr << 1) | level;
    }
    return gcr;
}
void DSHOT_Init(void) {
    __HAL_RCC_DMA1_CLK_ENABLE();
    
    // TIM4_CH1 (Left Motor) -> DMA1 Stream 0 Channel 2
    hdma_tim4_ch1.Instance = DMA1_Stream0;
    hdma_tim4_ch1.Init.Channel = DMA_CHANNEL_2;
    hdma_tim4_ch1.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_tim4_ch1.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_tim4_ch1.Init.MemInc = DMA_MINC_ENABLE;
    hdma_tim4_ch1.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_tim4_ch1.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    hdma_tim4_ch1.Init.Mode = DMA_NORMAL;
    hdma_tim4_ch1.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_tim4_ch1.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&hdma_tim4_ch1);
    __HAL_LINKDMA(&htim4, hdma[TIM_DMA_ID_CC1], hdma_tim4_ch1);

    // TIM4_CH2 (Right Motor) -> DMA1 Stream 3 Channel 2
    hdma_tim4_ch2.Instance = DMA1_Stream3;
    hdma_tim4_ch2.Init.Channel = DMA_CHANNEL_2;
    hdma_tim4_ch2.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_tim4_ch2.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_tim4_ch2.Init.MemInc = DMA_MINC_ENABLE;
    hdma_tim4_ch2.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_tim4_ch2.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    hdma_tim4_ch2.Init.Mode = DMA_NORMAL;
    hdma_tim4_ch2.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_tim4_ch2.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&hdma_tim4_ch2);
    __HAL_LINKDMA(&htim4, hdma[TIM_DMA_ID_CC2], hdma_tim4_ch2);

    // DShot300 Configuration (84MHz clock)
    // CubeMX TIM4 ayarlarında AutoReload 279 olarak ayarlandı (280 ticks per bit).
    // Prescaler 0 olarak ayarlandı.
    
    // 1. TIM4 PWM çıkışlarını başlat (CCR = 0 olduğundan çıkışlar LOW kalır)
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 0);
    
    // DShot için KESİNLİKLE zorunlu: Preload (Shadow Register) aktif edilmelidir.
    // Yoksa DMA aynı PWM periyodu içerisinde defalarca tetiklenip buffer'ı anında tüketir.
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim4, TIM_CHANNEL_1);
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim4, TIM_CHANNEL_2);

    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
    
    // 2. TIM4 CH1 ve CH2 için DMA İsteklerini (DMA Request) aktif et
    __HAL_TIM_ENABLE_DMA(&htim4, TIM_DMA_CC1);
    __HAL_TIM_ENABLE_DMA(&htim4, TIM_DMA_CC2);
}

static uint16_t dshot_prepare_frame(uint16_t value, bool telemetry) {
    // Bidirectional DShot (Erata) için telemetri biti her zaman 0 kalmalıdır!
    // Bunun yerine CRC (Checksum) değeri terslenerek (inverted) gönderilir.
    uint16_t frame = (value << 1); 
    uint16_t csum = 0;
    uint16_t csum_data = frame;
    for (int i = 0; i < 3; i++) {
        csum ^=  csum_data;
        csum_data >>= 4;
    }
    if (telemetry) {
        csum = ~csum; // Bidirectional telemetri isteği için CRC terslenir
    }
    csum &= 0xf;
    return (frame << 4) | csum;
}

void DSHOT_Write(uint16_t left_val, uint16_t right_val) {
    // Sinyal kusursuz! Artık Telemetri isteğini (Bidirectional) aktifleştiriyoruz!
    uint16_t frame_l = dshot_prepare_frame(left_val, true);
    uint16_t frame_r = dshot_prepare_frame(right_val, true);

    // DShot 0 = 33.33% duty cycle -> 280 * 0.3333 = 93
    // DShot 1 = 66.67% duty cycle -> 280 * 0.6667 = 187
    for (int i = 0; i < 16; i++) {
        dshot_dma_buffer_left[i] = (frame_l & (0x8000 >> i)) ? 187 : 93;
        dshot_dma_buffer_right[i] = (frame_r & (0x8000 >> i)) ? 187 : 93;
    }
    
    // Append zeros to drop PWM low at the end of the frame
    dshot_dma_buffer_left[16] = 0;
    dshot_dma_buffer_left[17] = 0;
    dshot_dma_buffer_right[16] = 0;
    dshot_dma_buffer_right[17] = 0;

    // --- Doğrudan Register (Bare-metal) Seviyesinde DMA Tetiklemesi ---

    // Gönderimden önce pinleri tekrar Alternate Function (AF2) Push-Pull moduna al.
    // GPIOB->MODER: PB6(13:12) ve PB7(15:14). Alternate Function = 10 (binary) = 2U
    GPIOB->MODER = (GPIOB->MODER & ~((3U << 12) | (3U << 14))) | ((2U << 12) | (2U << 14));
    
    // Sol Motor (TIM4 CH1 -> DMA1 Stream 0)
    hdma_tim4_ch1.Instance->CR &= ~DMA_SxCR_EN; // DMA'yı durdur
    while((hdma_tim4_ch1.Instance->CR & DMA_SxCR_EN)); // Tamamen durana kadar bekle
    DMA1->LIFCR = DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CFEIF0; // Bayrakları temizle
    hdma_tim4_ch1.Instance->NDTR = 18; // Veri uzunluğu
    hdma_tim4_ch1.Instance->M0AR = (uint32_t)dshot_dma_buffer_left; // Bellek adresi
    hdma_tim4_ch1.Instance->PAR = (uint32_t)&htim4.Instance->CCR1;  // Hedef adres
    hdma_tim4_ch1.Instance->CR |= DMA_SxCR_EN; // DMA'yı Başlat
    
    // Sağ Motor (TIM4 CH2 -> DMA1 Stream 3)
    hdma_tim4_ch2.Instance->CR &= ~DMA_SxCR_EN; // DMA'yı durdur
    while((hdma_tim4_ch2.Instance->CR & DMA_SxCR_EN)); // Tamamen durana kadar bekle
    DMA1->LIFCR = DMA_LIFCR_CTCIF3 | DMA_LIFCR_CHTIF3 | DMA_LIFCR_CTEIF3 | DMA_LIFCR_CDMEIF3 | DMA_LIFCR_CFEIF3; // Bayrakları temizle
    hdma_tim4_ch2.Instance->NDTR = 18; // Veri uzunluğu
    hdma_tim4_ch2.Instance->M0AR = (uint32_t)dshot_dma_buffer_right; // Bellek adresi
    hdma_tim4_ch2.Instance->PAR = (uint32_t)&htim4.Instance->CCR2;  // Hedef adres
    hdma_tim4_ch2.Instance->CR |= DMA_SxCR_EN; // DMA'yı Başlat

    // --- Bidirectional DShot Telemetry (Line Release) ---
    // Sinyalin gidişi bitene kadar bekle
    while((hdma_tim4_ch1.Instance->CR & DMA_SxCR_EN) || (hdma_tim4_ch2.Instance->CR & DMA_SxCR_EN));

    // Wait until PWM is completely finished
    uint32_t pwm_timeout = DWT->CYCCNT + (84 * 20); // 20us wait
    while((int32_t)(DWT->CYCCNT - pwm_timeout) < 0);

    // Pinleri INPUT (00) moduna çek.
    GPIOB->MODER &= ~((3U << 12) | (3U << 14));

    // BITBANG RECEIVE GCR (Left and Right simultaneously)
    uint32_t start_time = DWT->CYCCNT;
    while ((GPIOB->IDR & ((1 << 6) | (1 << 7))) == ((1 << 6) | (1 << 7))) {
        if (DWT->CYCCNT - start_time > 84 * 40) break; // 40us timeout for start bit
    }
    
    uint8_t samples[200];
    __disable_irq(); // disable interrupts for ~66us
    uint32_t next_sample = DWT->CYCCNT;
    for (int i = 0; i < 200; i++) {
        samples[i] = (GPIOB->IDR >> 6) & 3; // get PB6 and PB7
        next_sample += 28; // 84MHz / 3 MHz = 28 cycles = 0.33us per sample
        while((int32_t)(DWT->CYCCNT - next_sample) < 0);
    }
    __enable_irq();

    // Decode telemetry
    uint32_t gcr_l = extract_gcr_from_samples(samples, 200, 0); // PB6 is bit 0 in samples
    uint32_t gcr_r = extract_gcr_from_samples(samples, 200, 1); // PB7 is bit 1 in samples
    
    if (gcr_l) {
        uint32_t erpm = decode_gcr(gcr_l);
        if (erpm) dshot_erpm_left = erpm;
        else dshot_telemetry_errors++;
    }
    
    if (gcr_r) {
        uint32_t erpm = decode_gcr(gcr_r);
        if (erpm) dshot_erpm_right = erpm;
        else dshot_telemetry_errors++;
    }
}

void DSHOT_Set_Targets(uint16_t left, uint16_t right) {
    dshot_target_left = left;
    dshot_target_right = right;
}

void DSHOT_Update_Task(void const * argument) {
    // FreeRTOS Task: Kesintisiz ve hızlı (1000Hz) DShot sinyal gönderimi sağlar.
    extern void osDelay(uint32_t ticks);
    
    // Boot / Disarm Sequence
    for (int i = 0; i < 100; i++) {
        DSHOT_Write(0, 0);
        osDelay(1);
    }

    // Arming Sequence (ESC'nin güvenle arm olması için kesinlikle en az 2-3 saniye 48 alması GEREKİR!)
    for (int i = 0; i < 3000; i++) {
        DSHOT_Write(48, 48);
        osDelay(1);
    }

    // Normal Gönderim Döngüsü (Control_Update'in belirlediği hedefleri yollar)
    while (1) {
        DSHOT_Write(dshot_target_left, dshot_target_right);
        osDelay(1); // 1ms = 1000Hz güncelleme
    }
}
