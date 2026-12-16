/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "failsafe.h"
#include "d_shot.h" // 4 motorlu yeni dshot kütüphanemiz
#include "comm_protocol.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

uint8_t rx_data_byte;
uint32_t last_telem_time = 0;
uint32_t last_dshot_time = 0; // DShot sinyal frekansını ayarlamak için

uint16_t adc_buffer[6];
volatile uint8_t adc_dma_complete = 0;

/* DUZELTME (2026-08-17): firmware gercek arm durumunu hic tutmuyordu; bkz.
 * asagidaki telemetri bloku. Pi'nin en son gonderdigi arm komutu. */
static uint8_t commanded_arm = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */

  HAL_UART_Receive_IT(&huart2, &rx_data_byte, 1);

  /* DUZELTME (2026-08-17): ADC kalibrasyonu hic yapilmiyordu.
   *
   * STM32F1'de ADC'nin dahili bir kalibrasyon mekanizmasi var ve ST her
   * guc-acilisindan sonra calistirilmasini sart kosuyor; yapilmazsa donusum
   * sonucuna kalici bir offset hatasi biniyor. Bu ADC dogrudan batarya hucre
   * gerilimlerini olcuyor, dolayisiyla offset hatasi Pi'ye yanlis hucre
   * voltaji olarak gidiyor ve dusuk-voltaj karari bunun uzerine kuruluyor.
   *
   * HAL_ADCEx_Calibration_Start() ADC'yi kendisi durdurup/etkinlestirdigi
   * icin MX_ADC1_Init() sonrasinda dogrudan cagrilabilir. */
  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  Failsafe_Init(1000);

  DSHOT_Init();



  // --- ESC ARMING SEQUENCE ---
    // ESC'lerin kendini kurması için ~3 saniye boyunca nötr (1048) sinyali basıyoruz.
    for (int i = 0; i < 1500; i++) {
        DSHOT_Write(1048, 1048, 1048, 1048);
        HAL_Delay(2); // 2ms x 1500 = 3000ms (3 Saniye)
    }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

	  MotorCmd_Payload_t motor_cmd;
	        bool battery_req = false; // YENİ: Batarya isteği bayrağı
	        uint32_t current_time = HAL_GetTick();

	        // 1. UART üzerinden gelen bir paket var mı kontrol et
	        if (Comm_ParseIncoming(&motor_cmd, &battery_req)) { // HATA BURADA ÇÖZÜLDÜ

	            // Geçerli bir paket aldık, Failsafe sayacını sıfırla!
	            Failsafe_UpdateHeartbeat(current_time);

	            // --- DURUM 1: EĞER GELEN PAKET BATARYA İSTEĞİ İSE ---
	            if (battery_req) {


	            	// --- EKLENEN KISIM: İSTEK GELDİĞİ ANDA OKUMAYI TETİKLE ---
	            	// DUZELTME (2026-08-16): Burada eskiden HAL_ADC_PollForConversion()
	            	// vardi. HAL, DMA etkinken bu fonksiyondan DERHAL HAL_ERROR doner
	            	// (stm32f1xx_hal_adc.c, CR2_DMA kontrolu). Yani 6 donusum (~50us)
	            	// bitmeden Stop_DMA cagriliyor ve adc_buffer'daki bayat/sifir veri
	            	// Pi'ye batarya gerilimi diye gonderiliyordu.
	            	// Artik DMA tamamlanma bayragini bekliyoruz; donusum gercekten
	            	// bitmediyse paketi HIC gondermiyoruz - yanlis voltaj, voltaj
	            	// yoklugundan daha tehlikelidir.
	            	adc_dma_complete = 0;
	            	if (HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buffer, 6) == HAL_OK) {
	            	    uint32_t adc_start = HAL_GetTick();
	            	    /* Tipik ~50us; 5 ms yalnizca emniyet siniri. */
	            	    while (!adc_dma_complete && (HAL_GetTick() - adc_start) < 5) {
	            	        __NOP();
	            	    }
	            	}
	            	HAL_ADC_Stop_DMA(&hadc1);

	            	if (adc_dma_complete) {
	                Battery_Payload_t bat_res;

	                // DMA'nın doldurduğu adc_buffer'dan verileri alıp gerçek voltaja çevir
	                for (int i = 0; i < 6; i++) {
	                    // 12-bit ADC (0-4095) -> 3.3V referans
	                    float pin_voltage = ((float)adc_buffer[i] / 4095.0f) * 3.3f;
	                    // %10 gerilim bölücü kullandığınız için ölçülen değeri 10 ile çarpıyoruz
	                    bat_res.cell_voltages[i] = pin_voltage * 10.0f;
	                }

	                uint8_t packet_buf[64];
	                uint16_t packet_len = 0;

	                // Paketi oluştur ve doğrudan yolla
	                Comm_BuildBatteryPacket(&bat_res, packet_buf, &packet_len);
	                HAL_UART_Transmit(&huart2, packet_buf, packet_len, HAL_MAX_DELAY);
	            	}
	            }
	            // --- DURUM 2: EĞER GELEN PAKET MOTOR KOMUTU İSE ---
	            else {
	                commanded_arm = motor_cmd.arm_cmd ? 1 : 0;
	                if (motor_cmd.arm_cmd) {
	                    uint16_t targets[4];
	                    for (int i = 0; i < 4; i++) {
	                        float t = motor_cmd.thruster_cmds[i];
	                        if (t < -1.0f) t = -1.0f;
	                        if (t > 1.0f) t = 1.0f;

	                        if (t < 0.0f) {
	                            targets[i] = (uint16_t)(1048.0f + (t * 1000.0f));
	                        } else {
	                            targets[i] = (uint16_t)(1048.0f + (t * 999.0f));
	                        }
	                    }
	                    DSHOT_Set_Targets(targets[0], targets[1], targets[2], targets[3]);
	                } else {
	                    // Yazılımsal Disarm (Güvenli durdurma komutu geldi)
	                    DSHOT_Set_Targets(1048, 1048, 1048, 1048);
	                }
	            }
	        }

	        // 2. Failsafe Kontrolü (İletişim koptu mu?)
	        if (Failsafe_Check(current_time) != FAILSAFE_STATE_OK) {
	            // İletişim 1 saniyeden uzun süredir yok! Güvenlik için motorları durdur.
	            DSHOT_Set_Targets(1048, 1048, 1048, 1048);
	            /* Failsafe motorlari notre cekti; artik armed degiliz. Baglanti
	             * geri geldiginde Pi'nin acik bir arm komutu gondermesi gerekir. */
	            commanded_arm = 0;
	        }

	        // 3. 20 Hz Periyotla Telemetri Gönderimi (ESC durumları vs.)
	        if (current_time - last_telem_time >= 50) {
	            last_telem_time = current_time;

	            Telemetry_Payload_t telem = {0};

	            /* DUZELTME (2026-08-16): esc_erpm daha once hic doldurulmuyordu, bu
	             * yuzden Pi her zaman [0,0,0,0] goruyordu. Bidirectional DShot
	             * cozumlemesi zaten dshot_erpm_m* globallerini uretiyor. */
	            telem.esc_erpm[0] = dshot_erpm_m0;
	            telem.esc_erpm[1] = dshot_erpm_m1;
	            telem.esc_erpm[2] = dshot_erpm_m2;
	            telem.esc_erpm[3] = dshot_erpm_m3;

	            /* DUZELTME (2026-08-17): burada yalnizca failsafe durumu
	             * raporlaniyordu, yani "UART baglantisi saglikli mi". Bu, alanin
	             * adiyla (is_armed) ve protokol dokumaniyla celisiyordu: Pi acik
	             * bir disarm (arm_cmd=0) gonderip komut akisini surdurdugunde
	             * failsafe OK kaliyor ve firmware motorlar notrde beklerken
	             * "armed=1" bildiriyordu. Gercek arm durumu = Pi'nin son arm
	             * komutu VE saglikli baglanti. */
	            telem.is_armed = (commanded_arm &&
	                              Failsafe_GetState() == FAILSAFE_STATE_OK) ? 1 : 0;

	            uint8_t packet_buf[64];
	            uint16_t packet_len = 0;

	            Comm_BuildTelemetryPacket(&telem, packet_buf, &packet_len);
	            HAL_UART_Transmit(&huart2, packet_buf, packet_len, HAL_MAX_DELAY);
	        }

	        // 4. DShot Sinyallerini Motora Basma (2ms Periyot)
	        if (current_time - last_dshot_time >= 2) {
	            last_dshot_time = current_time;
	            // Set_Targets ile ayarlanan güncel değerleri DMA üzerinden donanıma yaz
	            DSHOT_Write(dshot_target_m0, dshot_target_m1, dshot_target_m2, dshot_target_m3);
	        }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

// UART Receive Complete Callback
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == USART2)
    {
        // Gelen 1 byte'i ring buffer'a at
        Comm_RxRingBuffer_Push(rx_data_byte);

        // Kesmeyi bir sonraki byte icin tekrar kur (Cok kritik!)
        HAL_UART_Receive_IT(&huart2, &rx_data_byte, 1);
    }
}

/* KRITIK DUZELTME (2026-08-16)
 *
 * Bu callback daha once tanimli degildi ve bu, komut baglantisini kalici olarak
 * oldurebilecek tek noktali bir arizaydi.
 *
 * HAL, Overrun (ORE) hatasini "blocking error" sayar: HAL_UART_IRQHandler icinde
 * UART_EndRxTransfer() cagrilir, RXNE kesmesi kapatilir, RxState READY'ye cekilir
 * ve HAL_UART_ErrorCallback() cagrilir. Zayif (weak) varsayilan callback bos
 * oldugu icin HAL_UART_Receive_IT() BIR DAHA HIC kurulmuyordu -> Pi'den gelen
 * hicbir komut bir daha alinmiyordu -> failsafe devreye girip motorlar kalici
 * olarak duruyordu. Dalis ortasinda araci tasta birakan tam olarak budur.
 *
 * ORE bu firmware'de gercekci bir risk: DSHOT_Write() her 2 ms'de bir,
 * bidirectional DShot telemetrisini ornekleyebilmek icin ~67 us boyunca
 * __disable_irq() yapiyor. 115200 baud'da bir byte ~87 us surer, yani marj cok
 * dar. Ustelik sebep ne olursa olsun (gurultu, uzun bir ISR) TEK bir overrun
 * baglantiyi kalici olarak kaybettiriyordu.
 *
 * Cozum: hatayi temizle ve alimi derhal yeniden kur.
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        /* ORE bayragi SR ardindan DR okunarak temizlenir. */
        volatile uint32_t dummy;
        dummy = huart->Instance->SR;
        dummy = huart->Instance->DR;
        (void)dummy;

        huart->ErrorCode = HAL_UART_ERROR_NONE;

        /* Kismi bir cerceve kalmis olabilir; parser zaten checksum ile
         * senkronizasyonu yeniden kurar, o yuzden buffer'i bosaltmiyoruz. */
        HAL_UART_Receive_IT(&huart2, &rx_data_byte, 1);
    }
}

/* ADC DMA dizisinin gercekten bittigini bildirir (batarya okumasi icin). */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        adc_dma_complete = 1;
    }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
