# STM32 üzerinde DShot300 Uygulama Rehberi ve Karşılaşılan Hataların Çözümü

Bu doküman, SARA (Otonom Su Altı Roket Aracı) projesinde STM32F401RCT6 (Blackpill) mikrodenetleyicisi üzerinde **DShot300** protokolünün DMA kullanılarak sıfırdan implemente edilmesi sırasında karşılaşılan teknik zorlukları ve kalıcı çözümlerini belgelemek amacıyla oluşturulmuştur. İleride sistemin farklı pinlere taşınması veya DShot frekansının (örneğin DShot600'e) güncellenmesi durumunda referans alınması elzemdir.

## 1. DShot300 Zamanlaması ve Timer (TIM) Konfigürasyonu
DShot300 protokolü `300 kHz` hızında çalışır. Her bir veri biti `3.33 µs` sürer.
* **0 Biti:** %37.5 Duty Cycle (1.25 µs High)
* **1 Biti:** %75.0 Duty Cycle (2.50 µs High)

Projemizde sistem frekansı (SystemCoreClock) **84 MHz** olarak ayarlanmıştır.
DShot300 sinyalini üretecek olan Timer (bizim durumumuzda TIM4), tam olarak 300 kHz üretecek şekilde konfigüre edilmelidir.

**Sık Yapılan Kritik Hata:** CubeMX üzerinden kod üretilirken Timer'ın `Counter Period (AutoReload Register - ARR)` değeri `65535` olarak unutulmamalıdır! 
* **Doğru Konfigürasyon:** `84.000.000 Hz / 300.000 Hz = 280 tick`. (Timer 0'dan saydığı için `ARR = 279` olmalıdır). Prescaler `0` kalmalıdır.
* **Inverted DShot (Terslenmiş Sinyal) Ayarı:** Kullanılan ESC donanımında DShot sinyalinin terslenmiş olması, yani boşta (Idle) HIGH (3.3V) kalıp sinyallerin LOW'a doğru inmesi gerektiği fark edilmiştir. Bu yüzden `sConfigOC.OCPolarity = TIM_OCPOLARITY_LOW;` olarak ayarlanmalıdır. CubeMX varsayılanı HIGH'dır, bu manuel olarak LOW'a çekilmezse ESC hiçbir sinyali okumaz.

Eğer ARR `65535` olarak unutulursa, sinyal 1.2 kHz gibi çok düşük bir frekansta üretilir, duty cycle süreleri bir milisaniyenin binde biri (iğne ucu kadar) olur ve osiloskopta sinyal tamamen düz çizgi olarak görülür. **Bu hata, ilk aşamada DShot sinyalinin osiloskopta çıkmamasının ana sebebiydi.**

## 2. Timer PWM Preload (Shadow Register) Zorunluluğu
DShot'ta veri çıkışı sağlanırken DMA (Direct Memory Access) sürekli olarak Timer'ın `CCR` (Capture/Compare Register) değerlerini günceller. 
Eğer Timer kanalında `OCPreload` (Output Compare Preload) aktif **edilmezse**, DMA tarafından `CCR` değerine yapılan her yazma işlemi **anında** donanıma yansır. Bu durum, aynı PWM döngüsü içerisinde sayaç (`CNT`) hedef değere ulaştıkça defalarca DMA tetiklenmesine sebep olur ve 18 bitlik DMA tamponu (buffer) bir mikrosaniye bile geçmeden anında tükenir. 

**Çözüm:** `dshot.c` içindeki `DSHOT_Init` fonksiyonunda, DMA başlatılmadan önce mutlaka preload aktif edilmelidir:
```c
__HAL_TIM_ENABLE_OCxPRELOAD(&htim4, TIM_CHANNEL_1);
__HAL_TIM_ENABLE_OCxPRELOAD(&htim4, TIM_CHANNEL_2);
```
Bu sayede DMA, `CCR` registerına yazsa bile donanım bu değeri bir sonraki PWM döngüsü (Update Event) başlayana kadar bekletir. Bu, DMA'nın kusursuz bir şekilde sadece periyot başlarında tetiklenmesini sağlar.

## 3. HAL_TIM_PWM_Start_DMA Kilitlenme Sorunu (State = HAL_BUSY)
Standart HAL kütüphanesinin `HAL_TIM_PWM_Start_DMA` komutu, işlemi bitirdiğinde DMA kesmesi (Interrupt) ile State'ini `READY` konumuna döndürmeyi bekler. 
DShot kodlarında DMA kesmeleri bilerek kapalı tutulur (işlemciyi meşgul etmemek için). Bu durumda HAL State makinesi `HAL_BUSY` (Meşgul) konumunda sonsuza kadar takılı kalır ve DShot döngüsü sadece bir kez çalışıp durur.

**Bare-Metal (Register-Level) DMA Çözümü:** 
Sorunu aşmak için, veriyi gönderirken yavaş ve hantal olan HAL DMA fonksiyonları yerine doğrudan STM32'nin donanımsal registerları (`LIFCR`, `NDTR`, `M0AR`, `CR`) kullanılmıştır:
```c
// DMA'yı durdur ve bekle
hdma_tim4_ch1.Instance->CR &= ~DMA_SxCR_EN; 
while((hdma_tim4_ch1.Instance->CR & DMA_SxCR_EN)); 

// Geçmiş transferden kalan Flag'leri temizle (ÇOK ÖNEMLİ)
DMA1->LIFCR = DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 | ...; 

// Yeniden adresle ve başlat
hdma_tim4_ch1.Instance->NDTR = 18; 
hdma_tim4_ch1.Instance->M0AR = (uint32_t)dshot_dma_buffer_left; 
hdma_tim4_ch1.Instance->CR |= DMA_SxCR_EN;
```
Bu yapı sayesinde işlemci hiçbir zaman kilitlenmez, gecikme sıfıra iner ve saniyede istenilen hızda (örneğin döngü bazlı 8000 Hz'e kadar) DShot veri paketi gönderilebilir.

## 4. Doğrulama (Veri Paketi)
* `DSHOT_Write(48, 48)` (Arming dizilimi) gönderildiğinde ve `telemetry = 1` olduğunda ortaya çıkan bit dizesi: `0000 0110 0001 0111` olmalıdır. (Osiloskopta da tam olarak bu dize yakalanmıştır).
* Bu, sistemin DShot CRC matematiğinin, Timer/DMA tetiklemelerinin ve Voltaj lojiğinin (3.3V) donanımla tam bir uyum içinde çalıştığını kanıtlar.

**Hazırlayan:** Antigravity (Otonom Araç Gömülü Sistem Asistanı)
**Tarih:** Temmuz 2026
