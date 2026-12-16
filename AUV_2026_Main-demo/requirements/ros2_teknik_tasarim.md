# ROS2 Paketi Teknik Tasarım ve Algoritma Detayları

Bu doküman, Otonom Sualtı Aracı (AUV) projesinin Jetson Xavier üzerinde koşacak olan ROS2 (Foxy) mimarisinin teknik detaylarını, kullanılacak algoritmaları ve modüller arası ilişkileri açıklar. `Rospaketi.md` içerisinde belirtilen gereksinimlerin mühendislik ve yazılım tasarımı karşılıklarını içerir.

---

## 1. Jetson - STM Haberleşmesi (Communication Bridge)

İki donanım (Jetson ve STM32) arasındaki haberleşme, sistemin omurgasını oluşturur. Yüksek frekanslı sensör verileri ve kritik motor komutları bu hat üzerinden minimum gecikme ile aktarılmalıdır.

### 1.1. Protokol Seçimi: MAVLink veya Özel Frame Yapısı
Standart seri haberleşme yerine paket bütünlüğünü (checksum), paket kayıplarını ve veri tiplerini kolayca yönetebilmek için **MAVLink** (veya protobuffers/cobs tabanlı özel bir yapı) kullanılmalıdır.
*   **Neden MAVLink?** Düşük bant genişliği tüketir, CRC ile veri bütünlüğünü doğrular ve ROS2 tarafında `mavros` veya özel bir parser ile kolayca ROS mesajlarına (Topic) dönüştürülebilir.

### 1.2. ROS2 Node Mimarisi: `hw_bridge_node`
Bu haberleşmeyi yönetecek özel bir C++ veya Python node'u (`hw_bridge_node`) yazılacaktır.
*   **İş parçacığı (Thread) Yapısı:** Seri port okuma işlemi bloklayıcı (blocking) olmaması için ayrı bir thread'de asenkron (async) olarak çalışmalıdır.
*   **Publisher'lar (STM -> Jetson):** 
    *   `/sensor/imu/raw` (sensor_msgs/Imu): MPU-9255'ten gelen ivme, jiroskop verileri (100 Hz+).
    *   `/sensor/mag` (sensor_msgs/MagneticField): MPU-9255'ten gelen manyetometre verileri.
    *   `/sensor/pressure` (sensor_msgs/FluidPressure): Derinlik hesabı için basınç sensörü verisi (20-50 Hz).
*   **Subscriber'lar (Jetson -> STM):**
    *   `/control/thrusters` (std_msgs/Float64MultiArray): 6 motor için hesaplanmış PWM veya RPM değerleri.
    *   `/control/arm` (std_msgs/Bool): Motorları aktif/pasif etme (Arm/Disarm) komutu.

---

## 2. Konum ve Yönelim Bulma Algoritması (State Estimation)

Sualtında GPS çalışmadığı için aracın konumu ve yönelimi, sensörlerin "Dead Reckoning" (Hesaplayarak İlerleme) mantığıyla birleştirilmesiyle (Sensor Fusion) bulunur.

### 2.1. Yönelim (Orientation / Attitude) Hesabı
*   **Algoritma:** **Madgwick** veya **Mahony** Filtresi.
*   **İşleyiş:** İvmeölçer (yerçekimi vektörü) ve manyetometre (kuzey yönü) verileri referans alınarak, jiroskopun zamanla oluşturduğu kayma (drift) düzeltilir.
*   **Çıktı:** Aracın Roll, Pitch ve Yaw açıları Quaternion formatında (`/odom/orientation`) elde edilir. Manyetometre kullanımı, özellikle Yaw eksenindeki (Z ekseni etrafında dönüş) sonsuz kaymayı (yaw drift) engellemek için kritiktir.

### 2.2. Derinlik (Z Ekseni Konumu) Hesabı
*   **Algoritma:** Hidrostatik Basınç Denklemi + 1D Kalman Filtresi.
*   **İşleyiş:** $Z = (P_{ölçülen} - P_{yüzey}) / (\rho \cdot g)$ formülü ile ham derinlik bulunur ($\rho$: su özkütlesi, $g$: yerçekimi). Bu ham veri sensör gürültüsü içerdiği için, IMU'nun Z ekseni ivmesi ile basit bir **Kalman Filtresinde** birleştirilerek pürüzsüz ve tepkisel bir derinlik verisi elde edilir.

### 2.3. Yatay Konum (X ve Y Ekseni) Hesabı
Sualtı hız sensörü (DVL) olmadığı için, X ve Y eksenindeki konum tahmini en zorlu kısımdır.
*   **Algoritma:** İleri Kinematik Model (Forward Kinematics) + Extended Kalman Filter (EKF) (örn. ROS2 `robot_localization` paketi).
*   **İşleyiş:** 
    1. İvmeölçerin çift integrali çok hızlı hata biriktirir, bu yüzden tek başına KULLANILAMAZ.
    2. Bunun yerine "Model Bazlı Hız Tahmini" yapılır: Motorlara verilen komutlar (ne kadar itki ürettikleri) ile aracın hidrodinamik sürtünme katsayıları (Drag) hesaplanarak aracın suya göre tahmini hızı (Pseudo-Velocity) bulunur.
    3. EKF içerisine IMU verisi ve tahmin edilen hız verisi sokularak X, Y konumu elde edilir.

---

## 3. Görev Planlama (Mission Planning)

Görev planlayıcı, aracın "beyni"dir. Otonom hareketleri sıralı ve mantıklı bir şekilde yönetir.

### 3.1. Mimari: Behavior Trees (Davranış Ağaçları) veya Durum Makineleri (State Machine)
*   ROS2 için endüstri standardı olan **BehaviorTree.CPP (BT.cpp)** kullanılması önerilir. İçiçe geçmiş "İleri git", "Eğer engel varsa dön", "Derinliği koru" gibi komutları modüler ağaçlar şeklinde tasarlamamızı sağlar.
*   Alternatif olarak **SMACH** (Python tabanlı State Machine) kullanılabilir.

### 3.2. Görev Dosyası Formatı
Görevler YAML veya JSON formatında araca yüklenmelidir. Örnek bir JSON/YAML akışı:
```yaml
mission:
  - action: "set_depth"
    target: 0.5        # 50 cm derinliğe in
    tolerance: 0.05
  - action: "wait"
    duration: 15.0     # Şartname Görev Videosu için 15 saniye havuzda bekleme görevi
  - action: "move_distance"
    distance_x: 1.0    # Şartname Görev Videosu için 1 metrelik alanda hareket
    speed: 0.5
  - action: "turn_yaw"
    target_angle: 90.0 # 90 derece dön
```

### 3.3. Action Server Yapısı
Görev planlayıcı, ROS2 **Action Client** olarak çalışır. Örneğin "90 derece dön" emrini Waypoint Tracker'a (Action Server) gönderir ve oradan "Görev Tamamlandı" veya "Çalışıyor" geri bildirimlerini bekler. Tamamlandığında bir sonraki göreve geçer.

---

## 4. Waypoint Tracker (Yörünge Takibi ve Kontrol)

Görev planlayıcıdan gelen soyut hedefleri (ör: X metre ileri git, Y açısına dön), aracın anlayacağı Fiziksel Kuvvet/Moment (Wrench) hedeflerine dönüştürür.

### 4.1. Algoritma: LOS (Line of Sight) Guidance & PID Cascade Kontrolü
*   **Görüş Hattı (LOS) Algoritması:** Araç şu anki konumundan hedef noktaya (waypoint) sanal bir çizgi çeker. Bu çizgiye olan yanal sapma (cross-track error) hesaplanarak aracın dönmesi gereken ideal "Yaw (Sapma) açısı" belirlenir.
*   **PID Kontrolcüler:** 6 eksenin (veya aktif olarak kullanılan 4 eksenin: İleri, Yanal, Derinlik, Dönüş) her biri için bağımsız PID kontrolcüler yazılacaktır.
    *   **Z (Derinlik) PID:** Hata = Hedef Derinlik - Mevcut Derinlik -> Çıktı = Z İtki Kuvveti
    *   **Yaw (Yönelim) PID:** Hata = Hedef Açı - Mevcut Açı -> Çıktı = Yaw Momenti
    *   **X (İleri) PID:** Belirlenen hıza ulaşmak için ileri itki kuvveti üretir.

### 4.2. ROS2 Çıktısı
Bu modül, aracın gövde merkezinde (Center of Mass) üretilmesi gereken toplam İtki ve Momentleri (Kuvvetleri) hesaplar ve bir `geometry_msgs/Wrench` veya özel bir komut topic'i ile **Motor Kontrol Algoritması** modülüne gönderir.

---

## 5. Motor Kontrol Algoritması (Thruster Allocation)

Aracın ağırlık merkezinde hesaplanan 6 eksenli kuvvet ve moment taleplerini, araç üzerindeki 6 bağımsız motorun dönme hızlarına (DShot150 değerlerine) paylaştıran algoritmaya **Thruster Allocation Matrix (TAM)** denir.

### 5.1. Thruster Allocation Algoritmasının İşleyişi
Bu algoritma saf Lineer Cebir matris hesaplamalarına dayanır.
1.  **Konfigürasyon Matrisi (T):** Her bir motorun araç üzerindeki konumu $(x, y, z)$ ve yönelimi (açıları) kullanılarak 6x6 boyutlarında (6 eksen kuvvet, 6 motor) bir T matrisi oluşturulur.
    *   Düz duran motorlar belirli eksenlerde kuvvet üretirken, eğik duran motorlar (Kritik Tasarım Raporu'ndaki yapıya göre) sadece X ve Y değil, aynı zamanda Z ekseninde de hareket sağlayacak şekilde 3 boyutlu vektörel bileşenlere ayrılır.
2.  **Kuvvet Hesabı (Pseudo-Inverse):** Kontrolcüden gelen istenen kuvvet/moment vektörü tau = [X, Y, Z, Roll, Pitch, Yaw] olsun. Motorlara verilmesi gereken itki vektörü (u) şu denklemle bulunur:
    u = T_pseudo_inverse * tau

### 5.2. İtki (Thrust) -> RPM -> DShot150 Dönüşümü
Matris işleminden çıkan sonuç, her motorun üretmesi gereken kuvveti (Newton cinsinden) verir. 
*   **Non-lineer Dönüşüm:** Pervanelerin ürettiği itki, hızın karesiyle orantılıdır (F = c * RPM^2). Bu nedenle Newton değerinin karekökü alınarak motorun RPM'i bulunur.
*   **ESC Sinyali:** Bulunan RPM değeri, kullanılan ESC'nin karakteristiğine göre dijital bir protokol olan **DShot150** sinyaline eşlenerek STM32'ye gönderilmek üzere hazırlanır. DShot150 kullanımı, standart PWM'e göre çok daha yüksek çözünürlük, anında tepki süresi ve daha kararlı bir kontrol sağlar.

### 5.3. Ağırlık Merkezi (Center of Gravity - CoG) Telafisi
Motorların fiziksel yerleşimi mekanik merkeze göre tasarlansa da, pil veya donanım yerleşimi nedeniyle gerçek ağırlık merkezi (CoG) kayabilir. TAM matrisi oluşturulurken motor konum (x, y, z) değerleri, geometrik merkeze göre değil, doğrudan tespit edilen **gerçek ağırlık merkezine** göre sisteme girilmelidir (Bu bir parametre/YAML dosyası ile configure edilebilir olmalıdır).
