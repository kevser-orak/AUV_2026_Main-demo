# MCU_STM32F401 Pin Konfigürasyonu ve Şema Bağlantıları

**Proje:** AUV 2026 Video Demo (F401 Geçişi)
**Ana Bileşen:** STM32F401RCTx

Bu belge, projenin STM32F446'dan STM32F401'e taşınmasının ardından güncellenen yeni pin haritasını ve sistem bağlantılarını içermektedir.

---

## 1. DSHOT300 Motor Çıkışları (Timer PWM / DMA)

| Motor Kanalı | Pin | Timer & Kanal | DMA Stream |
|---|---|---|---|
| **M1** | PA0 | TIM2_CH1 | DMA1 Stream 5 |
| **M2** | PA1 | TIM2_CH2 | DMA1 Stream 6 |
| **M3** | PA2 | TIM2_CH3 | DMA1 Stream 1 |
| **M4** | PA6 | TIM3_CH1 | DMA1 Stream 4 |
| **M5** | PB0 | TIM3_CH3 | DMA1 Stream 7 |
| **M6** | PB1 | TIM3_CH4 | DMA1 Stream 2 |

> **Not:** Çalışan konfigürasyona göre DShot sinyalleri TIM2 ve TIM3 üzerinden bu pinlere taşınmıştır. Eski TIM1 pinleri (PA8, PA9, vs) geçersizdir.

---

## 2. IMU (MPU9250) SPI Bağlantıları

| STM32 Görevi | Sensör Kartı Pini (Modül) | STM32 Pini | Fonksiyon |
|---|---|---|---|
| **IMU_CS** (Chip Select) | **NCS** (veya CS) | PA4 | GPIO_Output |
| **SPI1_SCK** (Clock) | **SCL** (veya SCLK) | PA5 | SPI1_SCK |
| **SPI1_MISO** (Master In) | **ADO** (veya SDO) | PB4 | SPI1_MISO (PA6'dan taşındı) |
| **SPI1_MOSI** (Master Out)| **SDA** (veya SDI) | PA7 | SPI1_MOSI |
| **IMU_DRDY** (Data Ready) | **INT** (Interrupt) | PB5 | GPIO_Input / EXTI5 (PB0'dan taşındı) |

---

## 3. Derinlik Sensörü (MS5837) I2C Bağlantıları

| Görev | Pin | Fonksiyon |
|---|---|---|
| **I2C1_SCL** | PB8 | I2C1_SCL |
| **I2C1_SDA** | PB9 | I2C1_SDA |

---

## 4. Haberleşme ve USB

| Görev | Pin | Fonksiyon |
|---|---|---|
| **USART1_TX** | PA9 | Raspberry Pi / ROS2 ile Telemetri (USART2'den taşındı) |
| **USART1_RX** | PA10 | Raspberry Pi / ROS2 ile Telemetri (USART2'den taşındı) |
| **USB_OTG_FS_DM** | PA11 | USB CDC (Debug / Config) |
| **USB_OTG_FS_DP** | PA12 | USB CDC (Debug / Config) |

---

## 5. Sistem, Debug ve Diğer Pinler

| Görev | Pin | Fonksiyon |
|---|---|---|
| **STATUS_LED** | PC13 | Durum LED'i (GPIO_Output) |
| **NOSE_SOLENOID** | PC14 | Solenoid Kontrol (GPIO_Output) |
| **RCC_OSC_IN** | PH0 - OSC_IN | 8MHz / 25MHz HSE Kristal Girişi |
| **RCC_OSC_OUT** | PH1 - OSC_OUT | HSE Kristal Çıkışı |
| **SYS_JTMS-SWDIO** | PA13 | SWD Programlama Veri |
| **SYS_JTCK-SWCLK** | PA14 | SWD Programlama Saat |