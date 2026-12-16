# Isaac ROS & AUV Ortam Konfigürasyonu

Bu belge, Jetson (aarch64) üzerinde koşan AUV sistemimizdeki birleştirilmiş Isaac ROS Visual SLAM ve Blackpill donanım kontrol ortamının konfigürasyon detaylarını içerir.

## 🛠 Sistem ve Yazılım Sürümleri

* **İşletim Sistemi (Konteyner İçi):** Ubuntu 22.04 (Jammy)
* **ROS 2 Sürümü:** Humble Hawksbill
* **Isaac ROS cuVSLAM Sürümü:** 11.4
* **Konteyner Taban İmajı:** `isaac_ros_dev-aarch64` (NVIDIA'nın resmi Jetson geliştirici ortamı tabanlı)
* **Derleme Aracı:** `colcon`

## ⚙️ Çözülen Kritik Konfigürasyon Problemleri ve Yapılan Ayarlar

Sistemin düzgün çalışması ve derlenmesi için aşağıdaki spesifik ayarlar yapılmıştır:

1. **ROS 2 Dağıtım Çakışması (Foxy vs Humble):**
   Önceki versiyonda hem `foxy` hem `humble` paketleri aynı ortamda bulunuyordu ve bu durum `isaac_ros_nitros` donanım hızlandırma tiplerinin (özellikle `type_adapter.hpp`) bulunamamasına yol açıyordu. Dockerfile içerisinden Foxy deposu ve `ros-foxy-*` bağımlılıkları tamamen kaldırılarak sistem saf **ROS 2 Humble** ortamına çekildi.
   
2. **CUDA `build-essential` Çakışması:**
   `build-essential` paketi, `cuda::std::__3::hypot` fonksiyonlarında derleme hatalarına neden olan header çakışmaları yaratıyordu. Bu nedenle konteyner içerisindeki C++ derleme araç zinciri orijinal Isaac ROS imajında geldiği şekliyle bırakıldı ve sonradan standart `build-essential` paketinin kurulması iptal edildi.

3. **Görüntüleme (Rviz) İzinleri:**
   Konteynerin içinden (vslam çalışırken) Rviz'in ana Jetson makinesine pencere açabilmesi için `docker-compose.yml` içerisinde `/tmp/.X11-unix` bağlanmış ve `start_terminals.sh` betiğine yerel X11 sunucusuna yetki veren `xhost +local:root` eklentisi yapılmıştır.

4. **NVTX ve Jetson Shared Library (Shared Memory) Ayarları:**
   Humble ortamının paylaşımlı kütüphaneleri ve NVIDIA araç kitlerinin konteynerin read-only yapısından etkilenmemesi için `docker-compose.yml` içerisindeki yetkiler ve mountlar optimize edilmiştir.

## 🚀 Çalıştırma Talimatları

Bu konfigürasyon, hem VSLAM işlemini hem de otonom aracın alt denetleyicisi olan Blackpill kartının haberleşmesini aynı konteyner üzerinde çalıştırmanıza olanak tanır.

**Konteyneri Başlatma:**
```bash
./start_terminals.sh
```

**1. Terminal (Donanım/Blackpill Kontrolü):**
```bash
source /workspace/ros2_ws/install/setup.bash
# İlgili Blackpill düğümlerini başlatın (örn. auv_hw_bridge)
```

**2. Terminal (Isaac ROS Visual SLAM):**
```bash
source /workspace/ros2_ws/install/setup.bash
ros2 launch isaac_ros_visual_slam isaac_ros_visual_slam_realsense.launch.py
```
