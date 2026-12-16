# AUV Projesi Yapılacaklar (To-Do) Listesi

Bu liste, gereksinimleri belirlenmiş olan otonom su altı aracının yazılım geliştirme aşamalarını takip etmek için oluşturulmuştur.

---

## Faz 1: STM32 Alt Seviye Kontrolcü Geliştirimi (Mevcut Durum: Başlangıç Yapılmış)
- [ ] **1.1. FreeRTOS Kurulumu:** `stm/auv_stm32f446` klasöründeki mevcut proje şu an bare-metal (sadece HAL) durumunda. Projeye CubeMX üzerinden FreeRTOS (CMSIS-V2) dahil edilecek, sistem saati (SysTick yerine Timer tabanlı) ayarlanacak ve Task yapıları kurulacak.
- [ ] **1.2. USB CDC Haberleşmesi:** `USB_OTG_FS` donanımı açık, ancak `USB_DEVICE` (CDC sınıfı) kütüphanesinin eklenmesi ve Jetson ile MAVLink benzeri paket alışveriş (Rx/Tx) kodunun yazılması gerekiyor.
- [x] **1.3. DShot300 Bidirectional Motor Sürücüsü:** 6 motor için gerekli Timer ve DMA kanallarının CubeMX üzerinden ayarlanıp, Çift Yönlü DShot300 bit-pattern ve telemetri okuma kodunun sisteme entegre edilmesi (Tamamlandı).
- [ ] **1.4. Sensör Sürücüleri:** I2C_1 ve I2C_2 birimlerinin DMA veya Interrupt moduyla aktifleştirilip, MPU-9255 sensörleri için EXTI (Data Ready) pin okuma mantığının kurulması.
- [ ] **1.5. Failsafe Sistemi:** USB kesintisi anında motorları kapatacak yazılımsal Timer (Heartbeat) mantığının `main.c` içine entegre edilmesi.

---

## Faz 2: ROS2 Üst Seviye Yazılım Altyapısı (Jetson)
- [ ] **2.1. ROS2 Çalışma Alanı (Workspace):** Ubuntu 20.04 üzerinde ROS2 Foxy için temel proje paketinin (`auv_core`) oluşturulması.
- [ ] **2.2. Hardware Bridge Node:** STM32 ile haberleşmeyi yönetecek, sensör verilerini ROS Topic'lerine publish edip, kontrol verilerini STM32'ye iletecek node'un yazılması.
- [ ] **2.3. Konum ve Yönelim Algoritmaları:** MPU-9255'ten alınan verilerin Madgwick/Mahony ve EKF (robot_localization) ile işlenerek aracın anlık konum ve yöneliminin (`/odom`) bulunması.

---

## Faz 3: Kontrol ve Otonomi
- [ ] **3.1. Thruster Allocation Matrix (TAM):** Araç merkezinden istenen 6 eksenli itki gücünü, 6 motorun RPM/DShot sinyallerine çevirecek matematiksel algoritmanın (Matris) kodlanması.
- [ ] **3.2. PID Kontrolcüler:** Belirlenen hedef nokta veya hıza (örn. Z ekseninde derinlik, Yaw ekseninde dönüş) ulaşmak için PID döngülerinin tasarlanması.
- [ ] **3.3. Waypoint Tracker:** Araca verilen X, Y hedeflerine gitmek için Line of Sight (LOS) Guidance yörünge takip algoritmasının uygulanması.
- [ ] **3.4. Görev Planlayıcı (Mission Planner):** Şartnamede belirtilen videodaki hareket dizisini (örn: *havuzda 15 sn bekle*, *1 metre ileri git*) State Machine veya BehaviorTree kullanılarak yönetecek beynin kodlanması.

---

## Faz 4: Entegrasyon ve Test
- [/] **4.1. STM32 Donanım Testleri:** Osiloskop ile DShot pinlerinin incelenmesi (Tamamlandı). I2C IMU verilerinin doğruluğunun teyit edilmesi.
- [ ] **4.2. Haberleşme Testi:** Jetson ve STM32'nin yüksek frekansta veri kaybedip kaybetmediğinin kontrolü.
- [ ] **4.3. Kuru Test (Dry Run):** Tüm sistem havuz öncesi masada çalıştırılarak; "Görev Başlat -> Kontrolcü Hesaplasın -> Motorlar Dönsün" döngüsünün test edilmesi.
