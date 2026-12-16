# MCU_STM32 Şema Bağlantı Listesi

**Proje:** Control_Board_AUV_V2
**Ana Bileşen:** STM32F446RCT6 (U3)

---

## 1. Güç Girişi ve Regülasyon

| Bileşen | Bağlantı / Görev |
|---|---|
| K1 (USB mini) | VBUS, D-, D+, SHIELD (x3), GND — USB girişi |
| E1 (PTC) | VBUS hattında aşırı akım koruması (VBUS → PTC → F1) |
| E2 (TVS Diode) | USB_DATA_N / USB_DATA_P hatlarını korur (not: "TVS Diode!") |
| C1 | 2.2uF — USB veri hattı (D- tarafı) |
| F1 (Ferrite Bead 1206) | VBUS filtreleme |
| C2 | 2.2uF — F1 çıkışı filtre |
| C3 | 22uF/805 — F1 çıkışı filtre |
| U1 (LDO_3V3) | VIN → VOUT dönüştürücü, GND/ADJ → GND, VOUT → +3V3 |
| C4 | 22uF/805 — U1 çıkış filtresi |
| D1 (Green LED) | +3V3 güç göstergesi (LED_KA807) |
| R1 | 1K_805 — D1 akım sınırlama direnci |

---

## 2. MCU (U3 – STM32F446RCT6) Besleme

| Pin | Bağlantı |
|---|---|
| VDD_1/2/3/4 | +3V3 |
| VBAT | +3V3 |
| VDDA/VREF+ | +3V3 (R2: 10K + C5: 100nF ile filtreli, D2 Green LED göstergesi) |
| VCAP_1 | C13 (2.2uF) → GND (internal regülatör kapasitörü) |
| VSS_1/2/3/4, VSSA/VREF- | GND |
| Bypass Kapasitörleri | C6 (4.7uF), C7–C12 (100nF x6) |

### Reset ve Boot
- **NRST** → R3 (10K, +3V3 pull-up)
- **BOOT0** → R4 (1K_805) ile ilişkili

### Osilatör Devresi
- **X1**: 25MHz kristal → PC14-OSC32_IN / PC15-OSC32_OUT (veya PH0/PH1)
- **C14, C15**: 22pF x2 (yük kapasitörleri)
- **R9**: 33R_805 (osilatör seri direnç)

---

## 3. MCU Portları – Fonksiyonel Bağlantılar

| Pin(ler) | Fonksiyon | Gittiği Yer |
|---|---|---|
| PA2 / PA3 | USART_TX / USART_RX | K6 (7pin JST) |
| PA4–PA7 | INT_SPI_SCK, INT_SPI_MISO, INT_SPI_MOSI, MOTOR_1 | — |
| PA9 | MOTOR_0 | — |
| PA11 / PA12 | USB_DATA_N / USB_DATA_P | USB OTG |
| PA13 / PA14 | MCU_SWDIO / MCU_SWCLK | K3 (SWD) |
| PB3 | MCU_SWO | K3 (SWD) |
| PB6 / PB7 | I2C_1_SCL / I2C_1_SDA | R5, R6 (1K2_805) pull-up |
| PB10 | EXT_SPI_SCK | — |
| PB12 | COB_LED_1 | K8 |
| PB13 | COB_LED_2 | K10 |
| PB14 | MOTOR_2 | — |
| PC0 / PC1 / PC2 | EXT_SPI_MOSI, EXT_SPI_MISO, EXT_SPI_CS1 | — |
| PC3 | MPU_1_CS | U2 (MPU-9255) |
| PC4 | MPU_2_CS | U4 (MPU-9255) |
| PC6 / PC7 | I2C_2_SCL / I2C_2_SDA | R7, R8 (1K2_805) pull-up |
| PC8 | MOTOR_3 | — |
| PC12 / PC13 | EXT_INT_13, EXT_INT_14 | — |

---

## 4. Motor Sürücü Çıkışı

- **K2 (3x6pin Header)**: MOTOR_0 … MOTOR_5 — 6 kanal motor kontrol çıkışı

---

## 5. SWD Programlama

- **K3 (6 pin)**: MCU_SWDIO, MCU_SWCLK, MCU_NRST, MCU_SWO, GND, +3V3

---

## 6. IMU Modülleri (MPU-9255)

**U2 ve U4** — birbirinin aynısı, iki bağımsız IMU hattı:

| Pin | Bağlantı |
|---|---|
| VCC | +3V3 (3.3V veya 5V) |
| GND | GND |
| SCL | I2C_1_SCL (U2) / I2C_2_SCL (U4) |
| SDA | I2C_1_SDA (U2) / I2C_2_SDA (U4) |
| EDA / ECL | Kullanılmıyor (bağlantısız) |
| ADO | GND / adres seçimi |
| INT | EXT_INT_13 (U2) / EXT_INT_14 (U4) |
| NCS | MPU_1_CS (U2) / MPU_2_CS (U4) |
| FSYNC | Bağlı değil / GND |

---

## 7. Harici Konektörler

| Konektör | Tip | Sinyaller |
|---|---|---|
| K4 | 5pin JST | FMPI2C_SCL, FMPI2C_SDA, GND, +3V3 |
| K5 | 12pin JST | EXT_SPI_CS1, EXT_SPI_MOSI, EXT_SPI_MISO, EXT_SPI_CS2, EXT_SPI_SCK, GND, +3V3 |
| K6 | 7pin JST | USART_TX, USART_RX, USART_CK, GND, +3V3 |
| K7 | 5pin JST | FMPI2C_SCL, FMPI2C_SDA, GND, +3V3 (K4'ün ikinci hattı) |
| K8 | 3pin Header (90°) | COB_LED_1, GND |
| K9 | 3pin Header (90°) | — |
| K10 | 3pin Header (90°) | COB_LED_2, GND |

---

## 8. Kullanılan Dirençler Özeti

| Referans | Değer | Görev |
|---|---|---|
| R1 | 1K_805 | D1 (Power LED) akım sınırlama |
| R2 | 10K | VREF+ filtre/pull-up |
| R3 | 10K | NRST pull-up |
| R4 | 1K_805 | BOOT0 / D2 (LED) ile ilişkili |
| R5, R6 | 1K2_805 | I2C_1 (SCL/SDA) pull-up |
| R7, R8 | 1K2_805 | I2C_2 (SCL/SDA) pull-up |
| R9 | 33R_805 | Kristal osilatör seri direnç |

---

## 9. Kullanılan Kondansatörler Özeti

| Referans | Değer | Görev |
|---|---|---|
| C1, C2 | 2.2uF | Güç/USB filtre |
| C3, C4 | 22uF/805 | LDO giriş/çıkış filtre |
| C5 | 100nF | VREF+ filtre |
| C6 | 4.7uF | VDD bypass |
| C7–C12 | 100nF (x6) | VDD bypass |
| C13 | 2.2uF | VCAP_1 (internal regülatör) |
| C14, C15 | 22pF (x2) | Kristal yük kapasitörleri |

---

*Not: Bu liste şema görselinden çıkarılmıştır, gerçek PCB ile karşılaştırılarak doğrulanması önerilir.*