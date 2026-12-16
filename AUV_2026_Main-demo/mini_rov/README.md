# Mini ROV — Raspberry Pi Zero 2W Yazılımı

Mini ROV'un Raspberry Pi Zero 2W üzerinde çalışan ROS 2 (Humble) yazılımı.
Pi, Jetson ile STM32F103 arasında **orta katman kontrolcü** olarak görev yapar.

```
Yer İstasyonu  <--Ethernet-->  Jetson  <--Ethernet/DDS-->  Pi Zero 2W  <--UART-->  STM32F103  --DShot-->  4x ESC
      |                                                         |
      +<-------------- H.264 RTP/UDP (GStreamer) ---------------+
```

> Bu belge İngilizce teknik terimleri korur; kodun içindeki yorumlar da
> İngilizcedir. Mimari kararların gerekçeleri için `system_architecture.md`,
> değişiklik geçmişi için depo kökündeki `DEVELOPMENT_LOG.md` dosyasına bakın.

---

## 1. Paketler

| Paket | Dil | Görevi |
|---|---|---|
| `mini_rov_msgs` | IDL | `ThrusterCommand`, `RovStatus`, `StmTelemetry` mesajları |
| `mini_rov_hw` | C++ | STM32F103 UART köprüsü, MPU9250 IMU sürücüsü |
| `mini_rov_control` | C++ | Güvenlik süpervizörü, PID kontrolcü, itki dağıtıcı |
| `mini_rov_camera` | Python | GStreamer H.264 yayın süpervizörü |
| `mini_rov_bringup` | — | Launch, parametreler, DDS ayarı, systemd, test ortamı |

Firmware `mini_rov/stm32f103/` altındadır (STM32CubeIDE projesi). Pi tarafındaki
protokol kodeki bu kaynağa karşı `test_firmware_interop` ile doğrulanır.

**Neden C++/Python ayrımı:** Pi Zero 2W'de 512 MB RAM var ve her `rclpy`
düğümü ~30-50 MB tüketir. Kontrol zincirindeki beş düğüm C++ **component**
olarak yazıldı ve **tek bir `component_container_mt` süreci** içinde
çalışır — toplam ~50 MB ve düğümler arası mesajlar süreç içi (zero-copy)
gider. Kamera süpervizörü saniyede bir kez uyandığı için Python'da kaldı ve
ayrı süreçte çalışır; GStreamer takılırsa kontrol döngüsü onunla birlikte
düşmesin diye.

---

## 2. Topic Haritası

Jetson'un ilgilendiği arayüz:

| Topic | Tip | Yön | Açıklama |
|---|---|---|---|
| `/mini_rov/cmd_vel` | `geometry_msgs/Twist` | Jetson → Pi | Pilot komutu, eksenler `[-1, 1]` |
| `/mini_rov/arm` | `std_msgs/Bool` | Jetson → Pi | Arm/disarm |
| `/mini_rov/estop` | `std_msgs/Bool` | Jetson → Pi | Acil durdurma |
| `/mini_rov/thrusters/trim` | `std_msgs/Float64MultiArray` | Jetson → Pi | Motor başına doğrudan katkı (4 değer) |
| `/mini_rov/status` | `mini_rov_msgs/RovStatus` | Pi → Jetson | Arm durumu, failsafe, link sağlığı |
| `/mini_rov/battery` | `sensor_msgs/BatteryState` | Pi → Jetson | 6S hücre gerilimleri |
| `/mini_rov/mpu9250/data` | `sensor_msgs/Imu` | Pi → Jetson | Füzyonlu IMU (yönelim dahil) |
| `/mini_rov/mpu9250/attitude` | `geometry_msgs/Vector3Stamped` | Pi → Jetson | Roll/pitch/yaw (derece) |

Pi içi kontrol zinciri:

```
/mini_rov/cmd_vel ─► safety_supervisor ─► /mini_rov/cmd_vel/safe
                            │                       │
                            ▼                       ▼
                    /mini_rov/status ────►  pid_controller
                            │                       │
                            │                       ▼
                            │            /mini_rov/control/wrench
                            │                       │
                            ▼                       ▼
                     thruster_allocator ─► /mini_rov/thrusters/cmd
                                                    │
                                                    ▼
                                             stm32_bridge ──UART──► F103
```

Tüm topic'ler **reliable, depth 10** QoS kullanır. Tether kablolu Ethernet ve
mesajlar onlarca bayt olduğu için güvenilirlik bedava; ayrıca `ros2 topic echo`
ek bayrak istemeden çalışır — havuz başında hata ayıklarken bu çok önemli.

---

## 3. Mikser (Thruster Allocator)

STM32 hiçbir matematik yapmaz: 4 adet `-1.0 .. 1.0` float alır ve DShot ile
motorlara basar. Dolayısıyla motoru hareket ettirmek isteyen **her talep**
Pi üzerinde toplanmak zorundadır:

```
motor[i] = pilot[i] + stabilizasyon[i] + trim[i]      →  sonra [-1, 1] sınırla
```

Örnek (pilot ileri iterken dalga aracı burun aşağı yatırıyor):

| | M0 | M1 |
|---|---|---|
| Pilot | +0.5 | +0.5 |
| Pitch PID | −0.2 | +0.2 |
| **Toplam** | **0.3** | **0.7** |

### Toplama neden "wrench uzayında" yapılıyor?

Bu depoda pilot ve PID katkıları motor başına değil, 6-DOF **kuvvet/moment
(wrench)** olarak üretilir ve TAM matrisine girmeden önce toplanır. Bu
matematiksel olarak **birebir aynı** işlemdir, çünkü dönüşüm doğrusaldır:

```
pinv · (τ_pilot + τ_pid)  ==  pinv · τ_pilot  +  pinv · τ_pid
```

`test_allocation.cpp` içindeki `Mixer.WrenchSpaceMixingEqualsPerMotorMixing`
testi bu özdeşliği doğrudan doğrular. Wrench uzayında çalışmak, tek bir `tam`
parametresinin herhangi bir itici yerleşimini tarif edebilmesini sağlar —
hangi motorun ne yaptığını koda gömmek zorunda kalmayız.

Motor başına doğrudan katkı vermek isterseniz (denge trimi, tezgâh testi):

```bash
ros2 topic pub -1 /mini_rov/thrusters/trim std_msgs/msg/Float64MultiArray \
  '{data: [-0.2, 0.2, 0.0, 0.0]}'
```

Bu değerler mikserde aynen toplanır.

### Doygunluk politikası

`config/mini_rov.yaml` → `thruster_allocator.saturation`:

- **`clamp`** (varsayılan, şartnamenin istediği): her motor bağımsız sınırlanır.
  Doymayan motorlar tam değerini korur.
- `scale`: en kötü motor sığana kadar tüm vektör küçültülür. Sonuç kuvvet
  vektörünün yönü korunur, toplam otoriteden feragat edilir.

Hangisi olursa olsun çıkış **her zaman** son adımda `[-1, 1]` aralığına
sabitlenir; STM32 sözleşmesi bu ve aşağı akışta kimsenin tekrar kontrol etmesi
gerekmez.

### UART paketi

`Stm32BridgeNode` tam olarak 4 float içeren `MotorCmd_Payload_t` yapısını
gönderir:

```c
struct { uint8_t arm_cmd; float thruster_cmds[4]; }   // 17 bayt, paketlenmiş
```

Boyut `static_assert` ile derleme zamanında sabitlenmiştir ve
`test_firmware_interop` gerçek firmware kaynağıyla karşılıklı doğrulanır.

---

## 4. Kurulum (Pi Zero 2W)

```bash
sudo ./scripts/setup_pi.sh
sudo reboot
```

Script şunları yapar: PL011 UART'ı Bluetooth'tan alıp GPIO14/15'e verir
(`dtoverlay=disable-bt`), seri konsolu kapatır, I2C'yi açar, kullanıcıyı
`dialout`/`i2c` gruplarına ekler, GStreamer paketlerini kurar.

> **Neden `disable-bt` şart:** Pi'nin varsayılan GPIO UART'ı mini-UART'tır ve
> baud hızı CPU saatine bağlıdır. İşlemci hız düşürdüğünde 115200 kayar ve
> STM32'ye giden çerçeveler bozulur. `disable-bt` iyi olan PL011'i pinlere verir.

Doğrulama:

```bash
ls -l /dev/ttyAMA0     # STM32F103 bağlantısı
i2cdetect -y 1         # MPU9250 0x68'de görünmeli
```

Derleme:

```bash
cd ~/AUV_2026_Main/mini_rov/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

---

## 5. Çalıştırma

```bash
ros2 launch mini_rov_bringup bringup.launch.py
```

Faydalı argümanlar:

```bash
# IMU olmadan (sentetik veri)
ros2 launch mini_rov_bringup bringup.launch.py use_mock_imu:=true

# Kamerayı başlatmadan
ros2 launch mini_rov_bringup bringup.launch.py start_camera:=false

# Farklı seri port
ros2 launch mini_rov_bringup bringup.launch.py stm32_port:=/dev/ttyUSB0
```

Aracı sürmek:

```bash
ros2 topic pub -1 /mini_rov/arm std_msgs/msg/Bool '{data: true}'
ros2 topic pub -r 20 /mini_rov/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.5}}'
```

> `cmd_vel` **sürekli** yayınlanmalıdır. 0.5 saniye sessizlikte süpervizör
> failsafe'e girip motorları durdurur — bu kasıtlıdır, tether koptuğunda
> araç son komutu sonsuza kadar uygulamasın diye.

Klavye ile test pilotu:

```bash
ros2 run mini_rov_bringup keyboard_teleop.py
```

---

## 6. Donanımsız Test Ortamı

Tüm yığın, gerçek üretim kodu ile, hiçbir donanım olmadan çalıştırılabilir.
`tools/stm32_simulator.py` bir pseudo-terminal açar ve F103'ün UART
protokolünü birebir konuşur.

```bash
ros2 launch mini_rov_bringup sitl.launch.py
```

Simülatör firmware'in test açısından önemli tüm davranışlarını taklit eder:
boot'taki ~3 s ESC arming penceresi, 128 baytlık RX ring buffer'ın dolunca
**yeni** baytları düşürmesi, 1 s failsafe, 20 Hz telemetri, batarya cevapları
ve DShot eşlemesi (nötr 1048, geri 48-1047, ileri 1049-2047).

Testleri çalıştırma:

```bash
cd ~/AUV_2026_Main/mini_rov/ros2_ws
colcon test
colcon test-result --verbose
```

| Test | Kapsam |
|---|---|
| `test_stm32_protocol` (gtest) | Çerçeve kodlama/çözme, checksum, resync, bölünmüş paketler |
| `test_madgwick` (gtest) | Yerçekiminden roll/pitch geri kazanımı, yaw entegrasyonu, NaN koruması |
| `test_pid` (gtest) | Anti-windup, deadzone, açı sarma, kapalı çevrim yakınsama |
| `test_allocation` (gtest) | TAM sözde-tersi, doygunluk ölçekleme, erişilemez eksenler |
| `test_simulator_protocol` (pytest) | Simülatörün firmware'e sadakati |
| `test_stack_integration` (launch_testing) | Uçtan uca: arm → PID → dağıtım → UART → DShot, ve failsafe'ler |

Entegrasyon testi kendi DDS domain'inde çalışır (PID'den türetilir), böylece
aynı ağdaki başka bir yığınla karışmaz.

---

## 7. Kamera Yayını

Video **ROS'a hiç girmez**. 640x480 RGB kare ~920 kB'dir; 30 fps'de 27 MB/s
serileştirme demektir ve Pi Zero 2W bunu kaldıramaz. Bunun yerine VideoCore
donanım H.264 kodlayıcısı kullanılıp RTP/UDP ile doğrudan yer istasyonuna
gönderilir.

Yer istasyonunda izlemek için:

```bash
gst-launch-1.0 -v udpsrc port=5000 ! application/x-rtp,encoding-name=H264,payload=96 \
  ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! autovideosink sync=false
```

Hedef adres `config/mini_rov.yaml` içindeki `camera_streamer.host` ile ayarlanır.

Yayını çalışırken açıp kapatmak:

```bash
ros2 service call /mini_rov/camera_streamer/enable std_srvs/srv/SetBool '{data: false}'
```

---

## 8. Ayarlama (Tuning)

Tüm parametreler `config/mini_rov.yaml` içinde ve yorumlanmıştır.

**İlk ıslak testten önce mutlaka doğrulanacak iki şey:**

1. **`thruster_allocator.tam`** — Varsayılan yerleşim 2 yatay (surge + yaw) +
   2 dikey (heave + roll) iticidir. Mekanik ekibin gerçek yerleşimi farklıysa
   bu matris değişmelidir. Sway ve pitch satırları sıfırdır çünkü bu yerleşim
   onları fiziksel olarak üretemez; dağıtıcı bu talepleri en-küçük-kareler ile
   düşürür, çalışan eksenleri bozmaz.
2. **`stm32_bridge.cells_are_cumulative`** — F103, altı ADC kanalını 1:10
   bölücüden okur. Bunlar balans kablosu uçlarına bağlıysa okumalar
   **kümülatiftir** (her biri paket eksisinden ölçülür) ve tek hücre gerilimi
   ardışık farktır. Varsayılan `true`. Donanım her hücreyi bağımsız ölçüyorsa
   `false` yapın.

Motor yönü ters çıkarsa ESC kablolarını değiştirmek yerine:

```yaml
thruster_directions: [1.0, -1.0, 1.0, 1.0]
```

PID ayarı: havuzda `kp`'yi araç salınmaya başlayana kadar artırın, sonra
%30 geri çekin.

---

## 9. Uzaktan Aktivasyon (SSH'siz Çalıştırma)

Her seferinde Pi'ye SSH ile bağlanmak pratik değil. İki katmanlı çözüm:

### 9.1 Açılışta otomatik başlatma

```bash
sudo ./scripts/install_services.sh
```

Bu iki systemd servisi kurar ve **açılışta etkinleştirir**:

| Servis | Görevi |
|---|---|
| `mini_rov.service` | Asıl kontrol yığını (`bringup.launch.py`). `Restart=always` |
| `mini_rov-agent.service` | Uzaktan aktivasyon ajanı. Yığın dursa bile ayakta kalır |

Böylece **normal çalışmada hiçbir şey yapmanıza gerek yok**: Pi'ye güç
geldiği anda araç hazır. Güvenli, çünkü süpervizör açıkça arm komutu
gelmeden iticileri sürmez.

Ayarlar `/etc/default/mini_rov` dosyasındadır (`ROS_DOMAIN_ID`, DDS config
yolu, ek launch argümanları). Değiştirdikten sonra servisi yeniden başlatın.

### 9.2 Jetson'dan kontrol

Ajan ayrı bir servis olarak çalışır — yönettiği yığın çökse bile erişilebilir
kalır. `mini_rov.service`'i ROS 2 seviyesinde değil, systemd üzerinden yönetir:
`/mini_rov/agent/activate` çağrıldığında ajan arka planda

```bash
sudo -n systemctl start|stop|restart mini_rov.service
```

çalıştırır. `sudo -n` **non-interactive**'tir: sudoers kuralı eksik ya da
yanlışsa, kimsenin cevaplayamayacağı bir parola isteminde asılı kalmak yerine
derhal hata döner. `start`/`restart` sonrası ajan servise devreye girmesi için
kısa bir süre tanır, ardından `systemctl is-active` ile gerçekten hedef duruma
ulaşıldığını doğrular ve cevabı ona göre döner — yani `success: true` "komut
kabul edildi" değil, "yığın gerçekten o durumda" anlamına gelir.

Jetson'dan, SSH olmadan:

```bash
# Durum (JSON: çalışıyor mu, uptime, CPU sıcaklığı, boş RAM)
ros2 topic echo /mini_rov/agent/status

# Yığını başlat / durdur
ros2 service call /mini_rov/agent/activate std_srvs/srv/SetBool '{data: true}'
ros2 service call /mini_rov/agent/activate std_srvs/srv/SetBool '{data: false}'

# Parametre değişikliğinden sonra yeniden başlat
ros2 service call /mini_rov/agent/restart std_srvs/srv/Trigger
```

> **Güvenlik notu:** Ajan `sudo systemctl` çağırır, ama `/etc/sudoers.d/mini_rov-agent`
> yalnızca **tek bir servis** üzerinde **dört fiile** (`start`, `stop`,
> `restart`, `is-active`) izin verir. Ajan ağdan erişilebilir olduğu için
> yetkileri aracın saldırı yüzeyidir; blanket `systemctl` izni verilmedi.
> `test_agent.py` hem bu kısıtı hem de sudoers şablonuyla tutarlılığı test eder.

Faydalı olduğu durumlar: takılmış bir düğümü kurtarmak, parametre
değişikliğinden sonra yeniden başlatmak, ya da birinin elleri suyun içindeyken
itici yazılımını tamamen kapatmak.

> **Doğrulama durumu:** `install_services.sh` gerçek Pi donanımında henüz
> çalıştırılmadı — servisler ve sudoers kuralı kurulu değil. Kurulumdan sonra
> Jetson'dan `/mini_rov/agent/status`'un yayınladığını ve `/mini_rov/agent/activate`'in
> gerçekten çalıştığını doğrulayın (bkz. `docs/TODO.md`).

---

## 10. Bilinen Sınırlar

- **Yaw sürüklenir.** Manyetometre füzyona dahil edilmedi: dört iticinin
  akımı, IMU'nun santimetreler yakınındaki manyetik alanı bozar. Yaw sadece
  jiroskop entegrasyonudur, bu yüzden `orientation_covariance[8]` bilinçli
  olarak yüksek raporlanır. Heading hold *göreli* bir başlık tutar.
- **Derinlik sensörü yok.** F103'te basınç sensörü bulunmuyor, dolayısıyla
  derinlik tutma (depth hold) yapılamaz. Heave tamamen açık çevrimdir.
- **`esc_erpm` artık dolduruluyor** (2026-08-16'da firmware'de düzeltildi).
  Değerler bidirectional DShot telemetrisinden gelir; ESC'niz bunu
  desteklemiyorsa alan sıfır kalır.
