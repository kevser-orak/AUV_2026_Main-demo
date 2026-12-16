#include "d_shot.h"

extern TIM_HandleTypeDef htim1;

extern DMA_HandleTypeDef hdma_tim1_ch1;
extern DMA_HandleTypeDef hdma_tim1_ch2;
extern DMA_HandleTypeDef hdma_tim1_ch3;
extern DMA_HandleTypeDef hdma_tim1_ch4_trig_com;

uint16_t dshot_dma_buffer_m0[18];
uint16_t dshot_dma_buffer_m1[18];
uint16_t dshot_dma_buffer_m2[18];
uint16_t dshot_dma_buffer_m3[18];

volatile uint16_t dshot_target_m0 = 1048;
volatile uint16_t dshot_target_m1 = 1048;
volatile uint16_t dshot_target_m2 = 1048;
volatile uint16_t dshot_target_m3 = 1048;

volatile uint32_t dshot_erpm_m0 = 0;
volatile uint32_t dshot_erpm_m1 = 0;
volatile uint32_t dshot_erpm_m2 = 0;
volatile uint32_t dshot_erpm_m3 = 0;

volatile uint32_t dshot_telemetry_errors = 0;

static uint32_t decode_gcr(uint32_t value) {
    value = value ^ (value >> 1);
    value &= 0xfffff;
    static const uint8_t decode[32] = {
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 9, 10, 11, 0xff, 13, 14, 15,
        0xff, 0xff, 2, 3, 0xff, 5, 6, 7, 0xff, 0, 8, 1, 0xff, 4, 12, 0xff
    };
    uint8_t nibble0 = decode[value & 0x1f];
    uint8_t nibble1 = decode[(value >> 5) & 0x1f];
    uint8_t nibble2 = decode[(value >> 10) & 0x1f];
    uint8_t nibble3 = decode[(value >> 15) & 0x1f];

    if (nibble0 == 0xff || nibble1 == 0xff || nibble2 == 0xff || nibble3 == 0xff) {
        return 0;
    }

    uint32_t decodedValue = nibble0 | (nibble1 << 4) | (nibble2 << 8) | (nibble3 << 12);

    uint32_t csum = decodedValue;
    csum = csum ^ (csum >> 8);
    csum = csum ^ (csum >> 4);
    if ((~csum & 0x0f) != 0) {
        return 0;
    }

    uint32_t val12 = decodedValue >> 4;
    if (val12 == 0x0fff) return 0;

    uint32_t period = (val12 & 0x01ff) << ((val12 & 0xfe00) >> 9);
    if (period == 0) return 0;

    uint32_t erpm = (60000000 + period / 2) / period;
    return erpm / 7;
}

static uint32_t extract_gcr_from_samples(uint8_t *samples, int num_samples) {
    int start_idx = -1;
    for (int i = 0; i < num_samples; i++) {
        if (samples[i] == 0) {
            start_idx = i;
            break;
        }
    }
    if (start_idx < 0) return 0;

    uint32_t gcr = 0;
    for (int bit = 0; bit < 21; bit++) {
        int idx = start_idx + 4 + bit * 8;
        if (idx >= num_samples) return 0;
        uint32_t level = samples[idx] ? 1 : 0;
        gcr = (gcr << 1) | level;
    }
    return gcr;
}

void DSHOT_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);

    /* KRITIK: Bidirectional DShot terslenmis sinyal ister (idle HIGH, bitler
     * LOW darbe). Bunu CCER icindeki CCxP bitleri saglar (= TIM_OCPOLARITY_LOW).
     *
     * tim.c zaten LOW olarak ayarliyor, ama o dosya CubeMX tarafindan uretiliyor
     * ve .ioc'de bu ayar tutulmadigi icin her "Generate Code" isleminde sessizce
     * HIGH'a geri doner. Bu bir kez zaten yasandi. Burasi kullanici kodu oldugu
     * icin CubeMX dokunmaz; ayari burada da zorlayarak hatanin geri gelmesini
     * engelliyoruz.
     *
     * Polarity yanlis oldugunda belirti: ESC'ler HICBIR komuta tepki vermez
     * (motorlar hic donmez), ama telemetri/UART tamamen saglikli gorunur. */
    htim1.Instance->CCER |= (TIM_CCER_CC1P | TIM_CCER_CC2P |
                             TIM_CCER_CC3P | TIM_CCER_CC4P);

    __HAL_TIM_ENABLE_OCxPRELOAD(&htim1, TIM_CHANNEL_1);
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim1, TIM_CHANNEL_2);
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim1, TIM_CHANNEL_3);
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim1, TIM_CHANNEL_4);

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    __HAL_TIM_ENABLE_DMA(&htim1, TIM_DMA_CC1);
    __HAL_TIM_ENABLE_DMA(&htim1, TIM_DMA_CC2);
    __HAL_TIM_ENABLE_DMA(&htim1, TIM_DMA_CC3);
    __HAL_TIM_ENABLE_DMA(&htim1, TIM_DMA_CC4);
}

static uint16_t dshot_prepare_frame(uint16_t value, bool telemetry) {
    uint16_t frame = (value << 1);
    uint16_t csum = 0;
    uint16_t csum_data = frame;
    for (int i = 0; i < 3; i++) {
        csum ^=  csum_data;
        csum_data >>= 4;
    }
    if (telemetry) {
        csum = ~csum;
    }
    csum &= 0xf;
    return (frame << 4) | csum;
}

void DSHOT_Write(uint16_t m0_val, uint16_t m1_val, uint16_t m2_val, uint16_t m3_val) {
    uint16_t frame_m0 = dshot_prepare_frame(m0_val, true);
    uint16_t frame_m1 = dshot_prepare_frame(m1_val, true);
    uint16_t frame_m2 = dshot_prepare_frame(m2_val, true);
    uint16_t frame_m3 = dshot_prepare_frame(m3_val, true);

    // F1 TIM1 APB2 (72MHz): ARR = 239. DShot 0: ~79, DShot 1: ~160
    for (int i = 0; i < 16; i++) {
        dshot_dma_buffer_m0[i] = (frame_m0 & (0x8000 >> i)) ? 160 : 79;
        dshot_dma_buffer_m1[i] = (frame_m1 & (0x8000 >> i)) ? 160 : 79;
        dshot_dma_buffer_m2[i] = (frame_m2 & (0x8000 >> i)) ? 160 : 79;
        dshot_dma_buffer_m3[i] = (frame_m3 & (0x8000 >> i)) ? 160 : 79;
    }

    dshot_dma_buffer_m0[16] = 0; dshot_dma_buffer_m0[17] = 0;
    dshot_dma_buffer_m1[16] = 0; dshot_dma_buffer_m1[17] = 0;
    dshot_dma_buffer_m2[16] = 0; dshot_dma_buffer_m2[17] = 0;
    dshot_dma_buffer_m3[16] = 0; dshot_dma_buffer_m3[17] = 0;

    // STM32F1 GPIOA CRH (PA8, PA9, PA10, PA11) Alternate Function Push-Pull (0xB)
    GPIOA->CRH = (GPIOA->CRH & 0xFFFF0000) | 0x0000BBBB;

    // M0: TIM1_CH1 -> DMA1 Channel 2
    hdma_tim1_ch1.Instance->CCR &= ~DMA_CCR_EN;
    while((hdma_tim1_ch1.Instance->CCR & DMA_CCR_EN));
    DMA1->IFCR = DMA_IFCR_CGIF2;
    hdma_tim1_ch1.Instance->CNDTR = 18;
    hdma_tim1_ch1.Instance->CMAR = (uint32_t)dshot_dma_buffer_m0;
    hdma_tim1_ch1.Instance->CPAR = (uint32_t)&htim1.Instance->CCR1;
    hdma_tim1_ch1.Instance->CCR |= DMA_CCR_EN;

    // M1: TIM1_CH2 -> DMA1 Channel 3
    hdma_tim1_ch2.Instance->CCR &= ~DMA_CCR_EN;
    while((hdma_tim1_ch2.Instance->CCR & DMA_CCR_EN));
    DMA1->IFCR = DMA_IFCR_CGIF3;
    hdma_tim1_ch2.Instance->CNDTR = 18;
    hdma_tim1_ch2.Instance->CMAR = (uint32_t)dshot_dma_buffer_m1;
    hdma_tim1_ch2.Instance->CPAR = (uint32_t)&htim1.Instance->CCR2;
    hdma_tim1_ch2.Instance->CCR |= DMA_CCR_EN;

    // M2: TIM1_CH3 -> DMA1 Channel 6
    hdma_tim1_ch3.Instance->CCR &= ~DMA_CCR_EN;
    while((hdma_tim1_ch3.Instance->CCR & DMA_CCR_EN));
    DMA1->IFCR = DMA_IFCR_CGIF6;
    hdma_tim1_ch3.Instance->CNDTR = 18;
    hdma_tim1_ch3.Instance->CMAR = (uint32_t)dshot_dma_buffer_m2;
    hdma_tim1_ch3.Instance->CPAR = (uint32_t)&htim1.Instance->CCR3;
    hdma_tim1_ch3.Instance->CCR |= DMA_CCR_EN;

    // M3: TIM1_CH4 -> DMA1 Channel 4
    hdma_tim1_ch4_trig_com.Instance->CCR &= ~DMA_CCR_EN;
    while((hdma_tim1_ch4_trig_com.Instance->CCR & DMA_CCR_EN));
    DMA1->IFCR = DMA_IFCR_CGIF4;
    hdma_tim1_ch4_trig_com.Instance->CNDTR = 18;
    hdma_tim1_ch4_trig_com.Instance->CMAR = (uint32_t)dshot_dma_buffer_m3;
    hdma_tim1_ch4_trig_com.Instance->CPAR = (uint32_t)&htim1.Instance->CCR4;
    hdma_tim1_ch4_trig_com.Instance->CCR |= DMA_CCR_EN;

    /* KRITIK DUZELTME (2026-08-17): burada EN biti bekleniyordu.
     *
     * STM32F1 DMA'sinda EN biti normal modda transfer bitince donanim
     * tarafindan TEMIZLENMEZ. Kanit vendor HAL'in kendi kodunda:
     * HAL_DMA_IRQHandler()'in transfer-complete dalinda yalnizca TC/TE
     * kesmeleri kapatilip State=READY yapiliyor, EN'e hic dokunulmuyor;
     * buna karsilik transfer-ERROR dalinda "A hardware clear of its EN bits
     * is performed" yorumu var. Yani EN'i donanim SADECE hata durumunda
     * temizliyor.
     *
     * Sonuc: bu dongu her cagrida 200 us timeout'una kadar bosa donuyordu.
     * DShot300 cercevesi ise 18 x 3.33 us = ~60 us'de bitiyor. Dolayisiyla
     * pinler ancak ~220 us'de floating input'a cekiliyordu; ESC'nin
     * bidirectional telemetri yaniti ~90 us'de baslayip ~145 us'de bittigi
     * icin ornekleme penceresi telemetriyi TAMAMEN kaciriyordu. Hat surekli
     * idle HIGH gorunuyor, extract_gcr_from_samples() hicbir 0 ornegi
     * bulamiyor ve erpm hicbir zaman guncellenmiyordu.
     *
     * Yani "esc_erpm doldurulmuyor" duzeltmesi tek basina yeterli degildi:
     * telemetri zaten hic cozulemiyordu.
     *
     * Cozum: EN yerine, anlami her ailede net olan transfer-complete
     * bayraklarini bekle. Bayraklar her transferden once CGIFx ile
     * temizlendigi icin temiz basliyorlar.
     *
     * Kanal eslemesi: CH1->DMA1_Ch2, CH2->DMA1_Ch3, CH3->DMA1_Ch6,
     * CH4->DMA1_Ch4 (yukaridaki CGIFx temizlemeleriyle ayni).
     *
     * Yan fayda: 2 ms'de ~140 us bosa bekleme kalkiyor (~%7 CPU). */
    const uint32_t tc_mask = DMA_ISR_TCIF2 | DMA_ISR_TCIF3 |
                             DMA_ISR_TCIF4 | DMA_ISR_TCIF6;
    uint32_t dma_timeout = DWT->CYCCNT;
    while ((DMA1->ISR & tc_mask) != tc_mask) {
        if (DWT->CYCCNT - dma_timeout > 72 * 200) break; // 200us timeout (72MHz)
    }

    uint32_t pwm_timeout = DWT->CYCCNT + (72 * 20);
    while((int32_t)(DWT->CYCCNT - pwm_timeout) < 0);

    // Set PA8-PA11 to Floating Input (0x4)
    GPIOA->CRH = (GPIOA->CRH & 0xFFFF0000) | 0x00004444;

    uint32_t start_time = DWT->CYCCNT;
    while ( (GPIOA->IDR & (1 << 8)) &&
            (GPIOA->IDR & (1 << 9)) &&
            (GPIOA->IDR & (1 << 10)) &&
            (GPIOA->IDR & (1 << 11)) ) {
        if (DWT->CYCCNT - start_time > 72 * 40) break;
    }

    static uint8_t samples_m0[200], samples_m1[200], samples_m2[200], samples_m3[200];

    __disable_irq();
    uint32_t next_sample = DWT->CYCCNT;
    for (int i = 0; i < 200; i++) {
        uint32_t porta = GPIOA->IDR;

        samples_m0[i] = (porta >> 8) & 1;
        samples_m1[i] = (porta >> 9) & 1;
        samples_m2[i] = (porta >> 10) & 1;
        samples_m3[i] = (porta >> 11) & 1;

        next_sample += 24; // 72MHz / 3 MHz = 24 cycles = 0.33us per sample
        while((int32_t)(DWT->CYCCNT - next_sample) < 0);
    }
    __enable_irq();

    uint32_t gcr_m0 = extract_gcr_from_samples(samples_m0, 200);
    uint32_t gcr_m1 = extract_gcr_from_samples(samples_m1, 200);
    uint32_t gcr_m2 = extract_gcr_from_samples(samples_m2, 200);
    uint32_t gcr_m3 = extract_gcr_from_samples(samples_m3, 200);

    if (gcr_m0) { uint32_t erpm = decode_gcr(gcr_m0); if (erpm) dshot_erpm_m0 = erpm; else dshot_telemetry_errors++; }
    if (gcr_m1) { uint32_t erpm = decode_gcr(gcr_m1); if (erpm) dshot_erpm_m1 = erpm; else dshot_telemetry_errors++; }
    if (gcr_m2) { uint32_t erpm = decode_gcr(gcr_m2); if (erpm) dshot_erpm_m2 = erpm; else dshot_telemetry_errors++; }
    if (gcr_m3) { uint32_t erpm = decode_gcr(gcr_m3); if (erpm) dshot_erpm_m3 = erpm; else dshot_telemetry_errors++; }

    // Restore to Output AF (0xB)
    GPIOA->CRH = (GPIOA->CRH & 0xFFFF0000) | 0x0000BBBB;
}

void DSHOT_Set_Targets(uint16_t m0, uint16_t m1, uint16_t m2, uint16_t m3) {
    dshot_target_m0 = m0;
    dshot_target_m1 = m1;
    dshot_target_m2 = m2;
    dshot_target_m3 = m3;
}

void DShot_DisarmAll(void) {
    /* DUZELTME (2026-08-16): burada 0 gonderiliyordu. DShot'ta 0 "MOTOR_STOP"
     * ozel komutudur ve 1-47 arasi da ozel komut aralgidir; firmware'in geri
     * kalani (arming dizisi ve failsafe) ise notr icin 1048 kullaniyor.
     * Iki farkli "durdurma" konvansiyonunu ayni kod tabaninda tutmak, ileride
     * bu fonksiyonu cagiran birinin ESC'yi 3D notr yerine ozel komut moduna
     * sokmasina yol acardi. Firmware genelindeki notr degeri ile hizalandi. */
    DSHOT_Set_Targets(1048, 1048, 1048, 1048);
    DSHOT_Write(1048, 1048, 1048, 1048);
}
