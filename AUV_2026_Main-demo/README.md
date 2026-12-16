# AUV 2026 Otonom Kontrol & Telemetri Sistemi Kullanım Kılavuzu

Bu depo, AUV 2026 İnsansız Su Altı Aracı'nın otonom kontrol, durum kestirimi, motor itki dağıtımı ve STM32 donanım köprü yazılımlarını içermektedir.

---

## 1. Proje Dizin Yapısı

Depo içerisindeki temel klasörlerin ve dosyaların düzeni aşağıdaki gibidir:

```txt
├── docker/
│   ├── Dockerfile                 # ROS2 Foxy tabanlı geliştirme ortamı docker reçetesi
│   └── docker-compose.yml         # Konteyner hacim ve ağ ayarlarını içeren compose dosyası
├── ros2_ws/
│   └── src/
│       ├── auv_core/              # Python tabanlı otonom kontrol ve planlama paketi
│       │   ├── auv_core/          # Kestirim, Dağıtım, PID Kontrolcü ve Planlayıcı düğümleri
│       │   └── launch/
│       │       └── auv_launch.py  # Tüm sistemi başlatan ana ROS2 fırlatma (launch) dosyası
│       └── auv_hw_bridge/         # C++ tabanlı ultra-düşük gecikmeli donanım köprü paketi
│           └── src/
│               └── hw_bridge_node.cpp # STM32 USB CDC serial sürücüsü
├── tests/
│   ├── data/                      # Kaydedilmiş ham IMU ve mesafe test verileri (.txt)
│   ├── test_full_mission.py       # Tam otonom parkur görevi simülasyonu
│   ├── test_full_mission_all_motors.py # Tüm motor güçlerini yazdıran parkur simülasyonu
│   ├── test_playback_1metre.py    # 1 metrelik IMU kaydı oynatma simülasyonu
│   ├── test_playback_130cm.py     # 130 cm'lik ileri gidiş oynatma simülasyonu
│   └── test_yaw_and_circle.py     # Dönüş ve dairesel yörünge simülasyonu
├── mini_rov/                      # Mini ROV (Raspberry Pi Zero) alt sistemi
│   ├── ros2_ws/                   # Mini ROV'a ait bağımsız ROS2 çalışma alanı (mini_rov_core paketi)
│   ├── scripts/                   # GStreamer kamera başlatma scriptleri
│   ├── README.md                  # Mini ROV kullanım kılavuzu
│   └── system_architecture.md     # Mini ROV mimari dokümanı
├── utility/
│   └── extract_pdf.py             # Raporlardan veri ayıklama yardımcı betiği
└── stm/
    └── auv_stm32f401/              # STM32F401 kontrolcü gömülü C kodları (DShot, IMU, Basınç sensörü)
```

---

## 2. Geliştirme Ortamı ve Docker Kullanımı

Aracın yazılımları, bağımlılık çelişkilerini önlemek amacıyla Docker konteyneri içerisinde çalıştırılır.

### Konteyneri Derleme ve Çalıştırma
Sistem ana dizinindeyken aşağıdaki komutları terminalde çalıştırın:

```bash
# Docker imajını derleyin (sadece ilk seferde veya Dockerfile değiştiğinde gerekir)
docker compose -f docker/docker-compose.yml build
```
```bash
# Konteyneri arka planda ayağa kaldırın
docker compose -f docker/docker-compose.yml up -d

# Çalışan konteynerin bash terminaline bağlanın
docker exec -it auv_dev_container bash
```

---

## 3. Çalışma Alanını Derleme (Build)

Konteyner içerisine bağlandıktan sonra, C++ ve Python ROS2 paketlerini derlemek için:

```bash
# ROS2 sistem bağımlılıklarını kaynaklayın
source /opt/ros/humble/setup.bash

# Derleme komutunu çalıştırın
cd /workspace/ros2_ws
colcon build
source install/setup.bash
```
---
## 3.5 auv_hw_bridge başlatma
```bash
ros2 run auv_hw_bridge hw_bridge_node --ros-args -p use_mock:=false -p port:=/dev/ttyACM0
```
```bash
ros2 param set /hw_bridge_node elevator_offset 0.1
```

*   **Not:** Araç üzerinde dikey asansör motorlarına manuel kalibrasyon uygulamak isterseniz `elevator_offset` parametresini kullanabilirsiniz. Varsayılan değeri `0.0`'dır. Başlatırken değiştirmek için `--ros-args -p elevator_offset:=0.1` ekleyebilir veya çalışma anında `ros2 param set /hw_bridge_node elevator_offset 0.1` ile güncelleyebilirsiniz.

## 3.7 Motorlara Güç Verme
```bash
ros2 topic pub /control/arm std_msgs/msg/Bool '{data: true}' -1
```

```bash
ros2 topic pub /control/thrusters std_msgs/msg/Float64MultiArray '{data: [0, 0, 0, 0, 0, 0]}' -1
```

## 3.8 Allocator Node
```bash
ros2 run auv_core thruster_allocator_node
```

*   **Not:** Doğrudan kuvvet (wrench) komutları verildiğinde motorlara varsayılan olarak anında (gecikmesiz) uygulanır. Ancak test sırasında motorların çalışmasından önce **10 saniye gecikme** (güvenlik ve gözlem payı) eklemek isterseniz, aşağıdaki komutları kullanabilirsiniz. Durdurma komutları (tümü 0) her durumda anında uygulanır.

Gecikme ile başlatmak için (örneğin 10 saniye):
```bash
ros2 run auv_core thruster_allocator_node --ros-args -p command_delay_sec:=10.0
```

Sistem çalışırken anlık olarak gecikme eklemek için:
```bash
ros2 param set /thruster_allocator_node command_delay_sec 10.0
```

```bash
# Force X (+10)
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: 10.0, y: 0.0, z: 0.0}, torque: {x: 0.0, y: 0.0, z: 0.0}}"
```
```bash
# Force X (-10)
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: -10.0, y: 0.0, z: 0.0}, torque: {x: 0.0, y: 0.0, z: 0.0}}"
```
```bash
# Force Y (+10)
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: 0.0, y: 10.0, z: 0.0}, torque: {x: 0.0, y: 0.0, z: 0.0}}"
```
```bash
# Force Y (-10)
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: 0.0, y: -10.0, z: 0.0}, torque: {x: 0.0, y: 0.0, z: 0.0}}"
```
```bash
# Force Z (+10)
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: 0.0, y: 0.0, z: 10.0}, torque: {x: 0.0, y: 0.0, z: 0.0}}"
```
```bash
# Force Z (-10)
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: 0.0, y: 0.0, z: -10.0}, torque: {x: 0.0, y: 0.0, z: 0.0}}"
```
```bash
# Torque X (+10)
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: 0.0, y: 0.0, z: 0.0}, torque: {x: 10.0, y: 0.0, z: 0.0}}"
```
```bash
# Torque X (-10)
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: 0.0, y: 0.0, z: 0.0}, torque: {x: -10.0, y: 0.0, z: 0.0}}"
```
```bash
# Torque Y (+10)
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: 0.0, y: 0.0, z: 0.0}, torque: {x: 0.0, y: 10.0, z: 0.0}}"
```
```bash
# Torque Y (-10)
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: 0.0, y: 0.0, z: 0.0}, torque: {x: 0.0, y: -10.0, z: 0.0}}"
```
```bash
# Torque Z (+10)
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: 0.0, y: 0.0, z: 0.0}, torque: {x: 0.0, y: 0.0, z: 10.0}}"
```
```bash
# Torque Z (-10)
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: 0.0, y: 0.0, z: 0.0}, torque: {x: 0.0, y: 0.0, z: -10.0}}"
```
```bash
# durdurma işi
ros2 topic pub -1 /control/wrench geometry_msgs/msg/Wrench "{force: {x: 0.0, y: 0.0, z: 0.0}, torque: {x: 0.0, y: 0.0, z: 0.0}}"
```
## 3.9 Vslam Başlatma

```bash
ros2 launch isaac_ros_visual_slam isaac_ros_visual_slam_realsense.launch.py & sleep 5 && rviz2 -d /home/huma/Desktop/vslam.rviz
```
baktın vslam kapanmıyo ctrl c sıçtı bunu yaz
```bash
kill -9 %1
```
## 4. Sistemi Başlatma (Launch Command)

Tüm otonom yazılım yığınını başlatmak için ana fırlatma dosyası kullanılır.

### A. Simülasyon / Mock Modunda Başlatma (Gerçek Donanım Yokken)
Bu modda STM32 bağlı olması gerekmez, sensör verileri otonom olarak simüle edilir:
```bash
# Sistemi MOCK modunda başlatın
ros2 launch auv_core auv_launch.py use_mock:=True
```

### B. Gerçek Donanım Bağlıyken Başlatma (Havuz Testi)
STM32, Jetson'a USB CDC sanal seri portu üzerinden bağlıyken otonom testi başlatmak için:
```bash
# Sistemi donanım bağlantısıyla başlatın
ros2 launch auv_core auv_launch.py
```

---

## 5. ROS2 Düğümleri (Nodes) ve Akış Şeması

Yazılım yığını, gevşek bağlı (loosely coupled) 5 ana ROS2 düğümünden oluşur:

1.  **`hw_bridge_node` (C++):** 
    *   STM32 ile USB CDC üzerinden haberleşir.
    *   **Girdi:** `/control/thrusters` (motor güçleri), `/control/arm` (motor kilit durumu).
    *   **Çıktı:** `/sensor/imu/raw` (ivme/gyro), `/sensor/mag` (manyetometre), `/sensor/pressure` (derinlik barometresi).
2.  **`state_estimator_node` (Python):** 
    *   Sensör verilerini tamamlayıcı filtre (Complementary Filter) ile işler.
    *   **Girdi:** `/sensor/...` konuları.
    *   **Çıktı:** `/state/pose` (konum ve yönelim kuaterniyonu), `/state/velocity` (hız).
3.  **`waypoint_tracker_node` (Python):** 
    *   Hedef konuma ulaşmak için PID kontrol döngülerini çalıştırır.
    *   **Girdi:** `/state/...` ve `/control/targets` (Hedef Derinlik, Hedef Hız, Hedef Açı).
    *   **Çıktı:** `/control/wrench` (Gerekli Net Kuvvet ve Tork vektörü).
4.  **`thruster_allocator_node` (Python):**
    *   Kuvvet ve tork vektörünü (Wrench), Thruster Allocation Matrix (TAM) yalancı tersi (pseudoinverse) matris çarpımıyla 6 motora dağıtır.
    *   **Girdi:** `/control/wrench`.
    *   **Çıktı:** `/control/thrusters` (her motor için `-1.0` ile `1.0` arası güç komutu).
5.  **`mission_planner_node` (Python):**
    *   Parkur görevini yürüten durum makinesini (State Machine) işletir.
    *   **Çıktı:** `/control/targets` (Hedefleri günceller).
6.  **`minirov_release_node` (Python):**
    *   Mini ROV'u ana araçtan ayırmak için solenoid mekanizmasını tetikler.
    *   **Servis:** `/auv/release_minirov` (std_srvs/SetBool).
    *   **Çıktı:** `/control/solenoid` (hw_bridge'e iletilir).

---

## 5.5 Mini ROV Hibrit Ağ İletişimi (Hybrid Networking)
Mini ROV, Jetson'a 100 Mbps (4 telli) ethernet tether ile bağlıdır. Ağı boğmamak için hibrit bir mimari kullanılmıştır:
- **Motor Kontrol ve Telemetri:** Gecikmesiz ROS 2 DDS (`Cyclone DDS`) kullanılarak doğrudan iletilir (`setup_network.sh`).
- **Kamera Akışı:** ROS 2'yi bypass eden özel bir GStreamer betiği (`start_video_stream.sh`) ile donanımsal H.264 (UDP) olarak aktarılır. Ayrıntılar için `mini_rov/README.md` dosyasına bakınız.

---

## 6. PID Kontrolcü Katsayıları ve Kalibrasyon (Tuning)

Motorların gereksiz yere tam güçte çalışıp ısınmasını ve bataryayı tüketmesini önlemek için optimize edilmiş yumuşak PID değerleri kullanılmaktadır.

### Katsayıları Değiştirme ve Dinamik Ayarlama

Kontrolcü katsayılarını iki farklı yöntemle değiştirebilirsiniz:

#### A. Kalıcı Değiştirme (Launch Dosyası)
Kalıcı katsayıları [auv_launch.py](file:///c:/Users/yasao/Documents/GitHub/Auv_2026_video_demo/ros2_ws/src/auv_core/launch/auv_launch.py) içerisindeki parametre bloklarından değiştirebilirsiniz.

#### B. Dinamik Değiştirme (Çalışma Anında Terminalden)
Sistem çalışırken düğümleri yeniden başlatmaya veya derlemeye gerek kalmadan katsayıları anlık olarak değiştirebilirsiniz. Bunun için yeni bir terminal açıp konteynere bağlanarak standard ROS2 parametre komutlarını kullanın:

```bash
# 1. Mevcut tüm parametreleri listeleyin
ros2 param list

# 2. Çalışma anında derinlik Kp değerini 20.0 yapın
ros2 param set /waypoint_tracker_node pid_depth_kp 20.0

# 3. Çalışma anında Yaw Kd değerini 5.5 yapın
ros2 param set /waypoint_tracker_node pid_yaw_kd 5.5

# 4. Güncel parametre değerini kontrol edin
ros2 param get /waypoint_tracker_node pid_depth_kp
```

### Optimize Katsayılar Tablosu:

| Kontrol Döngüsü | Parametre Adı | Değer (Smooth) | Açıklama |
| :--- | :--- | :---: | :--- |
| **Derinlik (Z)** | `pid_depth_kp` <br> `pid_depth_ki` <br> `pid_depth_kd` | **15.0** <br> **1.0** <br> **5.0** | Derinlik hatasını sıfırlar. Yüksek türev ($K_d$), dalış esnasında overshoot'u önlemek için motorlara yumuşak fren yaptırır. |
| | `buoyancy_comp` | **-5.0** | Nötr yüzerliliği sağlamak için dikey motorlara uygulanan sabit yukarı yönlü kuvvet (Newton). |
| **Dönüş (Yaw)** | `pid_yaw_kp` <br> `pid_yaw_ki` <br> `pid_yaw_kd` | **12.0** <br> **0.2** <br> **4.0** | Aracın duruş açısını (heading) hedefe kilitler. |
| **Hız (X)** | `pid_speed_kp` <br> `pid_speed_ki` <br> `pid_speed_kd` | **8.0** <br> **0.2** <br> **1.0** | Aracın ileri gidiş hızını sabitler. |
| **Dengeleme** | `pid_roll_kp` / `kd` <br> `pid_pitch_kp` / `kd` | **10.0** / **2.0** <br> **12.0** / **2.0** | Yalpalamayı söndürerek aracın dik durmasını sağlar. |

---

## 7. Görev Tanımlama (YAML Konfigürasyonu)

Görev akışı (görev planlayıcı - mission planner) yeni mimarisiyle birlikte kod içerisindeki sabit (hardcoded) durum makinesinden ayrılmış ve tamamen dışarıdan **YAML yapılandırma dosyası** ile kontrol edilebilir hale getirilmiştir.

Görev konfigürasyon dosyası `ros2_ws/src/auv_core/config/mission_config.yaml` konumundadır. Python kodunu değiştirmeden veya yeniden derlemeden görev parkurunu bu dosya üzerinden güncelleyebilirsiniz.

### Görev Dosyası Yapısı ve Görev (Task) Tipleri

Desteklenen görev tipleri:
*   `straight` (Düz Gitme): Belirtilen süre (`duration`) boyunca sabit bir güç (`force`) ile aracın o anki açısını (yaw) koruyarak ilerlemesini sağlar.
*   `turn` (Dönme): Görev başladığı andaki açıya göre relatif olarak dönüş yapar (`relative_yaw_deg`). Eksi (-) değerler sağa (saat yönünde), artı (+) değerler sola (saat yönünün tersine) dönüşü ifade eder. Dönüş tamamlandığında sıradaki göreve geçilir.
*   `circle` (Daire Çizme): Belirtilen süre boyunca hem düz güç uygular (`force`) hem de hedef açıyı kademeli olarak değiştirerek aracın 360 derecelik bir daire çizmesini sağlar (`direction: "cw"` veya `"ccw"`). Dairenin yarıçapı/çapı uygulanan kuvvet ve süre artırılarak büyütülebilir.
*   `stop` (Durma): Tüm motor itkilerini sıfırlar ve motorları kilitler (disarm). Görevi sonlandırmak için kullanılır.

### Örnek Konfigürasyon (`mission_config.yaml`)

```yaml
global:
  depth: 0.5          # Tüm görev boyunca hedeflenen sabit derinlik (metre)
  loop_rate_hz: 10    # Planlayıcı döngü frekansı

mission:
  # 15 saniye düz git
  - type: "straight"
    duration: 15.0
    force: 0.3

  # 90 derece sağa dön
  - type: "turn"
    relative_yaw_deg: -90.0

  # Daire çiz (Büyük çaplı bir daire için kuvvet ve süre dengelenir)
  - type: "circle"
    duration: 25.0
    force: 0.4
    direction: "cw"

  # Görevi bitir
  - type: "stop"
```

Değişiklik yaptıktan sonra aracı başlatırken (`ros2 launch auv_core auv_launch.py`) sistem güncel YAML dosyasını okuyarak göreve başlayacaktır. Ekstra bir ayar yapmanıza gerek yoktur.


---

## 8. Çevrimdışı Simülasyon ve Test Araçları

Donanım veya havuz yokken tüm kontrol mantığını ve yörüngeyi doğrulamak için `tests/` klasöründeki Python simülasyonları kullanılır.

### A. Tüm Görevi Simüle Etme (Parkur Testi)
Durum makinesinin geçişlerini ve 6 motorun ürettiği güçleri grafiksel olarak loglamak için:
```bash
python3 /workspace/tests/test_full_mission_all_motors.py
```

### B. Daire Çizme ve Sağa Dönüş Testi
Aracın sağa $90^{\circ}$ dönüş esnasındaki diferansiyel motor tepkilerini ve ardından daire yörüngesini kapatma hassasiyetini doğrulamak için:
```bash
python3 /workspace/tests/test_yaw_and_circle.py
```

### C. Kayıt Oynatma (Playback) Testleri
Elinizdeki ham sensör kayıt dosyalarını kontrolcüye besleyerek tepkisini ölçmek için:
```bash
# 1 Metrelik havuz kaydı oynatımı
python3 /workspace/tests/test_playback_1metre.py

# 130 Cm'lik düz gitme kaydı oynatımı
python3 /workspace/tests/test_playback_130cm.py
```
