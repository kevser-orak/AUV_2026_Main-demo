# DShot300 Bare-Metal Sürücüsü Yedekleri ve Entegrasyon Rehberi

Bu klasör (`DShot_Clean_Backup`), SARA projesinin test deposunda kusursuz olarak çalıştırılan (ve osiloskop ile %100 doğrulanan) **DShot300** kütüphanesini (`dshot.c` ve `dshot.h`) içerir.

Bu kütüphane, standart ve hantal `HAL_TIM_PWM_Start_DMA` fonksiyonları yerine, doğrudan donanım seviyesinde (Bare-Metal) DMA registerlarına müdahale ederek gecikmesiz ve kilitlenmesiz bir DShot sinyali üretir.

Ana repoya (Main Repo) aktarırken sorun yaşamamak için aşağıdaki **Zorunlu Konfigürasyonları** kendi `main.c` veya STM32CubeMX ayarlarınıza uygulamanız şarttır.

## 1. Ana Repo Entegrasyon Adımları (STM32CubeMX / main.c)
Bu kütüphanenin çalışması için TIM4 (veya seçilen herhangi bir Timer) ayarlarının şu şekilde olması GEREKİR:

1. **System Core Clock:** 84 MHz
2. **Prescaler (PSC):** 0
3. **Counter Period (ARR):** `279` (Bu çok kritiktir! 65535 kalırsa çalışmaz. `84MHz / 280 = 300kHz` formülünden gelir).
4. **DMA Ayarları:** 
   * TIM4_CH1 -> DMA1 Stream 0 Channel 2 (Memory to Peripheral, Word to Word, Memory Increment Enable)
   * TIM4_CH2 -> DMA1 Stream 3 Channel 2 (Memory to Peripheral, Word to Word, Memory Increment Enable)
   * *Not:* Circular mode KESİNLİKLE KAPALI (Normal mod) olmalıdır.

## 2. Bidirectional DShot (Çift Yönlü Telemetri) Gelecek Planlaması Notu
Bizim sistemimizde standart DShot sinyalinden ziyade **Bidirectional (Çift Yönlü) DShot** kullanılmaktadır. Amacımız;
ESC'ye ayrı bir telemetri kablosu (UART) ÇEKMEDEN, gönderdiğimiz DShot paketinin (`telemetry=1` ayarlanmış haliyle) hemen ardından, ESC'nin **aynı sinyal kablosu üzerinden** bize geri gönderdiği (GCR formatındaki) eRPM telemetri paketini yakalayıp okumaktır.

Bu kütüphanedeki `dshot.c` dosyası şu anda **Sadece Gönderim (Transmit) - DShot300** işlemini kusursuz yapacak şekilde tasarlanmış ve doğrulanmıştır.

### Bidirectional DShot'ı Eklemek İçin Yapılması Gerekenler:
Bu temiz altyapının üzerine Bidirectional DShot ekleneceği zaman şu mantık kurgulanmalıdır:
1. `DSHOT_Write()` fonksiyonu ile DMA üzerinden 16 bitlik veri gönderilir.
2. Bu gönderim süresi yaklaşık `53.3 µs` sürer.
3. Gönderim biter bitmez (DMA TC - Transfer Complete kesmesi tetiklendiğinde), gönderim yapılan GPIO pini (örn. PB6) **Output (AF_PP) modundan Input Capture (AF_PP Timer Input) moduna** çevrilmelidir.
4. Yaklaşık 30 µs'lik bir beklemenin ardından ESC hattan sinyal yollamaya başlar. 
5. Timer'ın Input Capture kanalı ile (veya EXTI kesmesi kullanarak) bu dijital sinyalin yükselen ve düşen kenarları arasındaki süreler ölçülüp 0 ve 1 bitleri çözülür (GCR Decoding).
6. Paket bitince Pin tekrar Output (DShot) moduna alınır.

Bu klasör, gelecekteki ana repo entegrasyonunda temel "Kusursuz Çalışan Taban" olarak kullanılmak üzere güvenli bir şekilde arşivlenmiştir.
