# STM32 Projesi Teknik Tasarım ve Algoritma Detayları

Bu doküman, Jetson Xavier ile haberleşen ve otonom su altı aracının alt seviye donanım kontrolünü sağlayan STM32F446RCT6 tabanlı özel kartın (Control_Board_AUV_V2) donanımsal ve yazılımsal mimari detaylarını açıklar. `stm.md` ve pinout gereksinimleri baz alınarak hazırlanmıştır.

---

## 1. Proje Mimarisi ve Çalışma Döngüsü (RTOS Kararı)

Proje, donanıma tam hakimiyet sağlamak amacıyla **Makefile** tabanlı ve saf **C** dili ile geliştirilecektir. 

### 1.1. İşletim Sistemi (FreeRTOS) vs. Bare-Metal
Gereksinimlerde belirtildiği üzere RTOS kullanımına kod miktarına göre karar verilecektir. 
*   **Tavsiye:** Sistemde eş zamanlı çalışması gereken yüksek hızlı motor sinyalleri (DShot150), çift I2C hattından asenkron sensör okuması ve yüksek frekanslı USB CDC haberleşmesi olacağı için **FreeRTOS** kullanımı sistemin kararlılığını artıracaktır.
*   **Task Yapısı (Eğer RTOS kullanılırsa):**
    *   `Task_Comm (USB)`: Jetson'dan gelen komutları (MAVLink vb.) çözen ve sensör verilerini paketleyip Jetson'a gönderen yüksek öncelikli task.
    *   `Task_Sensor`: Çift IMU ve basınç sensörü verilerini periyodik olarak okuyan ve filtreleyen task.
    *   `Task_Motor`: Alınan hedefleri motorlara güvenli bir şekilde basan ve güvenlik kontrollerini (Failsafe) yapan task.

---

## 2. Jetson - STM Haberleşmesi (USB CDC)

Kart üzerindeki K1 (USB mini) konnektörü ve PA11/PA12 (USB_DATA) pinleri üzerinden Jetson ile tam çift yönlü (full-duplex) haberleşme sağlanacaktır.

### 2.1. Haberleşme Yöntemi
*   **USB CDC VCP (Virtual COM Port):** STM32 kendini Jetson'a standart bir seri port olarak gösterecektir.
*   **Kesme (Interrupt) Tabanlı Okuma:** USB hattından veri geldiğinde CPU'yu bloklamamak için Rx işlemlerinde kesmeler (Interrupts) kullanılacaktır. Gelen veri bir dairesel tampona (Ring Buffer) alınacak ve veri çözümleme (MAVLink ayrıştırma) işlemi ana döngüde veya ilgili RTOS taskında gerçekleştirilecektir.

---

## 3. Sensör Okuma Mimarisi (Çift MPU-9255 ve Diğerleri)

Kartta iki adet MPU-9255 sensörü (U2 ve U4) güvenilirliği artırmak için bağımsız I2C hatlarına (I2C_1 ve I2C_2) bağlanmıştır.

### 3.1. I2C Okuma Stratejisi
*   Veri okumaları işlemi sırasında CPU bloklanmamalıdır (Polling yerine DMA veya Interrupt tercih edilmelidir).
*   **Data Ready (DRDY) Kesmesi:** MPU-9255'lerin INT pinleri (PC12 ve PC13) dış kesme (EXTI) olarak ayarlanacaktır. Sensörde yeni veri hazır olduğunda (örn: 200 Hz'de) bu pinler STM32'yi uyaracak ve sadece veri hazır olduğunda I2C okuması tetiklenecektir. Bu sayede I2C hattında gereksiz trafik engellenir.

### 3.2. Harici Sensörler
Basınç sensörü veya ek dış modüller, K4, K5, K7 gibi harici konnektörler üzerinden SPI veya FMPI2C ile okunacak şekilde genişletilebilir bir mimari kurulacaktır.

---

## 4. Motor Kontrolü (Bidirectional DShot300 Protokolü)

Altı adet bağımsız motor, geleneksel PWM yerine modern, hızlı ve dijital bir protokol olan **Çift Yönlü (Bidirectional) DShot300** ile sürülecektir.

### 4.1. DShot300 ve Donanımsal Gerçekleme (Timer + DMA + Telemetri)
*   **Protokol Yapısı:** DShot300 protokolü, saniyede 300 kbit hızında, 16-bitlik (11 bit itki verisi, 1 bit telemetri isteği, 4 bit CRC checksum) paketler halinde ESC'ye gönderilir. Çift yönlü haberleşme sayesinde ESC'den motor devri (eRPM) gibi telemetri verileri aynı pin üzerinden okunabilir.
*   **DMA Kullanımı:** Bu kadar yüksek hızlı ve kesin zamanlama (timing) gerektiren dijital bitleri yazılımsal yollarla (bit-banging) üretmek mümkün değildir. Bu nedenle motor çıkış pinlerinin bağlı olduğu donanımsal Timer'ların (TIM1 ve TIM8) PWM kanalları **DMA (Direct Memory Access)** kullanılarak beslenecektir. (Motor 0-2: TIM1, Motor 3-5: TIM8)
*   **İşleyiş:** STM32 hafızasında hazırlanan DShot bit desenleri (0'lar ve 1'lerin duty-cycle süreleri), DMA ile doğrudan Timer birimine aktarılacak, işlemci (CPU) motor sürme işine hiç karışmayacaktır. İletim tamamlandıktan hemen sonra pinler Giriş (Input) moduna alınarak, ESC'den gelen eRPM telemetri verisi okunur. Ardından pinler sinyal gürültüsünü engellemek için yeniden çıkış (AF) moduna alınarak LOW seviyesine çekilir.

---

## 5. Güvenlik ve Hata Yönetimi (Failsafe)

Otonom Sualtı Araçları (AUV), kritik iletişim kayıplarında donanımsal olarak kendi güvenliğini sağlamak zorundadır.

### 5.1. Heartbeat (Kalp Atışı) Kontrolü
*   Jetson ile STM32 arasında sürekli bir bağlantı izleme mekanizması kurulacaktır. Jetson periyodik olarak bir "Heartbeat" (Yaşıyorum) paketi gönderecektir.
*   STM32 tarafında bir Timer, son alınan geçerli paketten itibaren geçen süreyi sayacaktır.

### 5.2. Failsafe Senaryosu (İletişim Kaybı)
*   Eğer belirlenen zaman aşımı süresi boyunca (Timeout, örn. 1 veya 2 saniye) Jetson'dan veri gelmezse, STM32 otonom olarak devreye girerek tüm motorları **0 hızına (DShot Disarm)** çekecektir.
*   Bu durum, yazılımsal bir kilitlenme veya kablo kopması durumunda aracın kontrolsüzce hareket etmesini engelleyecektir.

### 5.3. Donanımsal Acil Durdurma (Kill Switch / Magnetic Switch)
*   **Şartname Zorunluluğu:** Yarışma sızdırmazlık ve görev videosu kuralları gereği, araç üzerinde dışarıdan müdahale edilebilir bir "Acil Durdurma Butonu" (manyetik switch) bulunmalıdır.
*   **Donanım Kesintisi:** Bu manyetik switch doğrudan ana batarya hattını kestiği için, acil durdurma anında tüm aracın (Jetson, STM32 ve ESC'ler) gücü donanımsal olarak anında kesilir. Bu sayede tüm motorlar durur ve sistem güvenli bir şekilde kapanır. Bu işlem tamamen elektriksel olduğundan STM32 tarafında ekstra bir yazılımsal kesme (interrupt) kodu yazılmasına gerek yoktur.
