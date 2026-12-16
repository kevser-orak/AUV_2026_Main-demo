# STM32F401 DShot300 (ve Bidirectional Telemetri) CubeMX Kurulum Rehberi

Bu rehber, SARA (Otonom Su Altı Roket Aracı) projesinde kullanılan STM32F401RCT6 (Blackpill) mikrodenetleyicisi üzerinde **DShot300** sinyallerini ve çift yönlü telemetriyi (Bidirectional DShot) donanımsal DMA kullanarak üretmek için gereken eksiksiz STM32CubeMX ayarlarını içerir.

Bu ayarlar temiz bir projeye (Clean Repo) geçişte veya sıfırdan proje oluşturulurken birebir uygulanmalıdır.

---

## 1. Clock (Saat) Konfigürasyonu
DShot zamanlaması nanosaniye mertebesinde kritik olduğu için işlemcinin maksimum saat hızında çalışması gerekir.
* **Clock Configuration** sekmesine gidin.
* Sistem saatinin (HCLK / SystemCoreClock) **84 MHz** olarak ayarlandığından emin olun.

---

## 2. Timer (Zamanlayıcı) Seçimi ve Konfigürasyonu
DShot sinyalleri için projede **TIM4** kullanılmaktadır. Motor kontrol sinyalleri PB6 ve PB7 pinlerinden çıkacaktır.

* **Timers -> TIM4** sekmesini açın.
* **Clock Source:** `Internal Clock`
* **Channel 1:** `PWM Generation CH1` (Sol Motor İtkisi - PB6)
* **Channel 2:** `PWM Generation CH2` (Sağ Motor İtkisi - PB7)

### Parameter Settings (Parametre Ayarları)
TIM4 altındaki konfigürasyon menüsünde değerleri şu şekilde ayarlayın:
* **Prescaler (PSC):** `0` *(Timer saati bölünmez, tam hız olan 84 MHz'de çalışır)*
* **Counter Mode:** `Up`
* **Counter Period (AutoReload Register - ARR):** `279` *(84 MHz / 280 = 300 kHz DShot frekansı)*
* **Auto-reload preload:** `Disable` *(Kod içinde `__HAL_TIM_ENABLE_OCxPRELOAD` komutuyla donanımsal kilitlenmeleri önlemek için manuel aktifleştirilecektir)*

### PWM Generation Channel 1 ve Channel 2 Ayarları
* **Mode:** `PWM mode 1`
* **Pulse:** `0`
* **CH Polarity:** `Low` *(ÇOK KRİTİK: Kullanılan ESC "Inverted DShot" beklediği için sinyalin Idle durumu High olmalıdır. Polarity Low yapılarak bu sağlanır)*
* **Fast Mode:** `Disable`

---

## 3. DMA Ayarları (Direct Memory Access)
DShot verisini (16 bitlik dizi) hiçbir işlemci gücü harcamadan Timer PWM çıkışına basmak için DMA gereklidir. TIM4 konfigürasyon menüsündeki **DMA Settings** sekmesine gelin ve `Add` butonuna basarak iki kanal ekleyin (TIM4_CH1 ve TIM4_CH2):

**TIM4_CH1 (DMA1 Stream 0) ve TIM4_CH2 (DMA1 Stream 3) için Ortak Ayarlar:**
* **Direction:** `Memory To Peripheral` *(SRAM'deki veri dizisini donanım registerine kopyalar)*
* **Priority:** `High` veya `Very High`
* **Mode:** `Normal` *(Kesinlikle Circular SEÇİLMEMELİDİR. Aksi halde paket durmadan tekrarlanır)*
* **Data Width (Peripheral):** `Word` (32 Bits)
* **Data Width (Memory):** `Word` (32 Bits)
* **Increment Address:** 
  * `Memory` kutucuğu **İŞARETLİ** (Her veri aktarımında bellekteki sıradaki değere geçer)
  * `Peripheral` kutucuğu **İŞARETSİZ** (Hep aynı Timer CCR registerına yazar)

---

## 4. GPIO Ayarları (Pin Hızları)
* **System Core -> GPIO** sekmesine gelin.
* **PB6** ve **PB7** pinlerini bulun.
* **Maximum output speed:** `Very High` veya `High` olarak seçin. *(DShot bitleri 3.33 mikrosaniye sürdüğü için pin kenar yükselmelerinin çok keskin olması gerekir).*
* **Pull-up/Pull-down:** `No pull-up and no pull-down`.

---

## 5. NVIC (Kesme - Interrupt) Ayarları
Projede DShot verilerini arka arkaya hızlıca gönderebilmek ve `HAL_BUSY` (Meşgul) kilitlenmelerini aşmak için HAL kütüphanesi yerine **Bare-Metal (Register-Level)** DMA yazma işlemi (`dshot.c` içinde `DSHOT_Write` fonksiyonu) kullanılmaktadır.

* **System Core -> NVIC** sekmesine gelin.
* `DMA1 Stream 0 global interrupt` ve `DMA1 Stream 3 global interrupt` seçeneklerinin yanındaki onay işaretini (Tik) **KALDIRIN** (Disable). 
* İşlemci, veri iletiminin bitip bitmediğini kesmeler (interrupt) ile değil, kod içindeki bir `while` döngüsü ile (Polling) DMA registerlerini kontrol ederek anlar. Bu sayede gereksiz işlemci kesmeleri (overhead) önlenmiş olur.

---
**Tarih:** Temmuz 2026
**Hazırlayan:** Antigravity
