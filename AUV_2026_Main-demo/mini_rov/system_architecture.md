# Mini ROV Sistem ve Haberleşme Mimarisi

Bu doküman Mini ROV'un yazılım mimarisini ve **arkasındaki gerekçeleri**
açıklar. Kullanım talimatları için `README.md`'ye bakın.

> **Bu doküman 2026-08-16'da güncellendi.** Önceki sürüm, motorların Pi'nin
> GPIO pinlerinden doğrudan PWM/DShot ile sürüleceğini varsayıyordu. Donanım
> mimarisi değişti: itki kontrolü artık ayrı bir **STM32F103** üzerinde
> ve Pi ile UART üzerinden konuşuyor.

---

## 1. Donanım Zinciri

```
┌──────────────┐   Ethernet   ┌──────────┐   Ethernet   ┌──────────────┐  UART   ┌───────────┐  DShot300  ┌─────┐
│ Yer İstasyonu│◄────────────►│  Jetson  │◄────────────►│  Pi Zero 2W  │◄───────►│ STM32F103 │◄──────────►│ ESC │
│  (joystick)  │              │ (ana AUV)│   ROS 2 DDS  │  Ubuntu 22.04│ 115200  │   72 MHz  │            │ x4  │
└──────────────┘              └──────────┘              └──────────────┘  8N1    └───────────┘            └─────┘
        ▲                                                       │                      │
        └───────────── H.264 RTP/UDP (GStreamer, DDS dışı) ─────┘                      │
                                                                        MPU9250 ◄──I2C──┘ (Pi'ye bağlı)
                                                                        6x ADC ──────────► batarya hücreleri
```

| Bileşen | Görev |
|---|---|
| Pi Zero 2W | 4x Cortex-A53 @1 GHz, **512 MB RAM**. ROS 2 Humble. Kontrol döngüsü, IMU, kamera. |
| STM32F103 | DShot300 üretimi (TIM1 CH1-4 → PA8-PA11), batarya ADC, 1 s failsafe. |
| MPU9250 | Pi'ye I2C ile bağlı (0x68). Accel + gyro. |
| Pi Kamera | CSI. Donanımsal H.264 (VideoCore). |

**512 MB RAM** bu mimarinin en belirleyici kısıtıdır ve aşağıdaki kararların
çoğunun sebebidir.

---

## 2. Jetson ↔ Pi: Neden Düz ROS 2 DDS (ve nasıl ayarlandı)

### Değerlendirilen seçenekler

| Seçenek | Sonuç |
|---|---|
| **ROS 2 DDS (ayarlanmış)** | ✅ **Seçildi** |
| Özel UDP köprüsü | ❌ Reddedildi |
| rosbridge (WebSocket/JSON) | ❌ Reddedildi |

**Özel UDP köprüsü neden reddedildi:** Yazması kolay, yaşatması zor. `ros2 topic
echo`, `ros2 bag record`, `rqt` ve tüm ROS araç zincirini kaybedersiniz — yani
havuz başında hata ayıklarken elinizde hiçbir şey kalmaz. Ayrıca serileştirme,
yeniden bağlanma ve keşif mantığını kendiniz yazıp kendiniz debug edersiniz.
Kazanç birkaç kB/s; bedel çok yüksek.

**rosbridge neden reddedildi:** JSON metin tabanlıdır. 50 Hz'de küçük mesajlar
için bile Pi Zero 2W'de gereksiz CPU yakar ve gecikme ekler. Web arayüzü
gerekmedikçe anlamsız.

**DDS neden uygun:** Tether kablolu Ethernet. Mesajlarımız onlarca bayt,
saniyede birkaç kB. Binary CDR serileştirmesi zaten hızlı. Ve en önemlisi:
tüm ROS araçları çalışmaya devam eder.

### Ama varsayılan haliyle değil

Kutudan çıktığı gibi DDS, peer'ları **multicast SPDP** duyurularıyla keşfeder
ve bunu her ağ arayüzüne yayar. 512 MB'lık bir kartta, aynı hattı H.264 video
ile paylaşırken bu boşa CPU ve boşa tether bant genişliğidir. Dahası, ROV bir
yarışma alanının wifi'sine bağlanırsa binadaki **her** ROS 2 makinesini keşfeder.

Bu yüzden `config/cyclonedds.xml` şunları yapar:

- `<AllowMulticast>false</AllowMulticast>` — multicast tamamen kapalı
- `<Peers>` — sadece iki bilinen adres (Pi ve Jetson) unicast
- `<Interfaces>` — sadece tether NIC'i (`eth0`)
- `<LeaseDuration>3s</LeaseDuration>` — tether koptuğunda 30 s değil ~3 s'de toparlanma
- Küçük soket buffer'ları — RAM tasarrufu

Her iki makinede de:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///.../config/cyclonedds.xml
```

> **Not:** `mini_rov_msgs` paketi **hem Pi'de hem Jetson'da** derlenmelidir;
> aksi halde DDS tip hash'leri uyuşmaz ve topic'ler eşleşmez.

---

## 3. Süreç Mimarisi: Tek Container

Beş C++ düğüm `rclcpp_components` olarak yazıldı ve **tek bir
`component_container_mt` sürecinde** çalışır.

```
┌─────────── component_container_mt (tek süreç, ~50 MB) ───────────┐
│  safety_supervisor → pid_controller → thruster_allocator          │
│                                              ↓                    │
│  mpu9250 ──────────────────────────────► stm32_bridge             │
└───────────────────────────────────────────────────────────────────┘
        camera_streamer (ayrı Python süreci, ~35 MB)
```

**Neden:** Ayrı süreçler olsaydı beş `rclcpp` düğümü ~50 MB × 5 = 250 MB
ederdi; `rclpy` olsaydı daha da kötü. Tek container hem RAM'i düşürür hem de
düğümler arası mesajları **süreç içi (intra-process)** geçirir — kontrol
zinciri boyunca serileştirme yoktur.

`_mt` (multi-threaded) seçildi çünkü 200 Hz'lik UART okuma döngüsü, 50 Hz'lik
kontrol tick'inin arkasında beklememeli. Pi Zero 2W'nin dört çekirdeği var.

**Kamera neden ayrı:** Saniyede bir uyanır, kontrol yolunda değildir. Bir
GStreamer yeniden başlatma takılırsa iticiler onunla birlikte düşmemeli.

---

## 4. Kontrol Zinciri

```
/mini_rov/cmd_vel  (Jetson'dan pilot komutu)
        │
        ▼
┌──────────────────┐  Arm durumunun ve tüm watchdog'ların TEK sahibi.
│ safety_supervisor│  Failsafe'te sıfır Twist yayınlar ve armed=false der.
└──────────────────┘
        │ /mini_rov/cmd_vel/safe        │ /mini_rov/status
        ▼                               │
┌──────────────────┐                    │
│  pid_controller  │◄── /mini_rov/mpu9250/data
└──────────────────┘                    │
        │ /mini_rov/control/wrench (6-DOF)
        ▼                               ▼
┌──────────────────┐
│thruster_allocator│  6x4 TAM sözde-tersi → 4 motor
└──────────────────┘
        │ /mini_rov/thrusters/cmd
        ▼
┌──────────────────┐
│   stm32_bridge   │  50 Hz MSG_ID_MOTOR_CMD
└──────────────────┘
```

### 4.1 Kontrol felsefesi: sensörün destekleyebildiği kadarı

Öteleme eksenleri (surge/sway/heave) **açık çevrimdir**. DVL yok, derinlik
sensörü yok, kullanılabilir manyetometre yok — kapatılacak bir hız çevrimi
mevcut değil. Pilot komutu doğrudan kuvvete ölçeklenir.

Kapalı çevrim olanlar, MPU9250'nin gerçekten destekleyebildikleridir:

- **Roll ve pitch** → her zaman düz duruma çekilir (kendini doğrultma desteği)
- **Yaw** → pilot çevirirken hız komutu, bıraktığı anda **başlık tutma**

Yaw jiroskop entegrasyonuna dayandığı için *göreli* bir başlık tutar ve yavaş
sürüklenir. Bu, sensör setinin dürüst sınırıdır; yine de tether'ın yarattığı
sürekli dönme eğiliminin çoğunu pilotun üzerinden alır.

**Manyetometre neden füzyona alınmadı:** IMU, dört iticinin santimetreler
yakınında. Motor akımı dünya manyetik alanını bastırır. Yanlış yaw, hiç
yaw'dan kötüdür. Bu yüzden `orientation_covariance[8]` bilinçli olarak
roll/pitch'in 100 katı raporlanır — aşağı akıştaki tüketiciler ne kadar
güvenebileceklerini bilsin.

### 4.2 İtki dağıtımı

TAM 6x4'tür: satır = DOF `[Fx Fy Fz Mx My Mz]`, sütun = motor (DShot kanal
sırası: PA8, PA9, PA10, PA11).

Varsayılan yerleşim — 2 yatay + 2 dikey:

```
      pruva
   M0     M1     yatay,  merkez hattından ±0.15 m  → surge + yaw
   M2     M3     dikey,  merkez hattından ±0.12 m  → heave + roll
```

Dört itici altı DOF'u kapsayamaz. Moore-Penrose sözde-tersi bu yüzden bilinçli
bir **en-küçük-kareler** çözümüdür: erişilemez eksenler (bu yerleşimde sway ve
pitch) üretilmez, çalışan eksenleri bozmazlar. `unachievable_fraction()` ne
kadarının düştüğünü ölçer ve düğüm bunu loglar.

**Doygunluk:** Varsayılan `clamp` politikasında her motor bağımsız sınırlanır.
Alternatif `scale` politikasında tüm vektör birlikte küçültülür; bu, sonuç
kuvvetinin yönünü korur — motorları tek tek kırpmak o vektörü **döndürür** ve
pilota "araç benimle güreşiyor" hissi verir. Ayrıntı için §4.3.

### 4.3 Mikser: toplama nerede yapılıyor

STM32 hiçbir mantık içermez — 4 float alır, DShot'a basar. Otonom PID mi, yerden
joystick mi, umursamaz. Bu ayrımın tamamı Pi'de yaşanmak zorundadır:

```
motor[i] = pilot[i] + stabilizasyon[i] + trim[i]   ->  [-1, 1] aralığına sabitle
```

Bu depoda pilot ve PID katkıları motor başına değil **wrench uzayında** toplanır,
sonra TAM sözde-tersinden geçirilir. Dönüşüm doğrusal olduğu için ikisi aynı
şeydir:

```
pinv · (τ_pilot + τ_pid)  ==  pinv · τ_pilot  +  pinv · τ_pid
```

`Mixer.WrenchSpaceMixingEqualsPerMotorMixing` testi bu özdeşliği doğrudan
doğrular. Wrench uzayında çalışmanın kazancı: tek bir `tam` parametresi herhangi
bir itici yerleşimini tarif edebilir; "M0 ileri gider" bilgisini koda gömmek
gerekmez. Mekanik ekip yerleşimi değiştirdiğinde YAML değişir, kod değişmez.

`/mini_rov/thrusters/trim` topic'i motor başına doğrudan katkı vermek isteyenler
için açık kapı bırakır (denge trimi, tezgâh testi); mikser onu da aynı toplamaya
dahil eder.

**Doygunluk politikası** (`saturation`):

- `clamp` (varsayılan): her motor bağımsız sınırlanır; doymayan motorlar tam
  değerini korur. Şartnamenin istediği davranış.
- `scale`: en kötü motor sığana kadar tüm vektör küçültülür; sonuç kuvvetin yönü
  korunur, otoriteden feragat edilir.

Hangisi seçilirse seçilsin çıkış son adımda mutlaka `[-1, 1]`'e sabitlenir.

### 4.4 Failsafe katmanları

| Katman | Süre | Etki |
|---|---|---|
| `safety_supervisor` pilot watchdog | 0.5 s | Disarm, sıfır komut, sebep raporlanır |
| `safety_supervisor` STM32 watchdog | 1.0 s | Disarm |
| `stm32_bridge` komut bayatlama | 0.3 s | UART'a disarm gönderilir |
| **F103 firmware failsafe** | **1.0 s** | Tüm ESC'ler nötr (1048) |

Pi tarafı kasıtlı olarak firmware'den daha hızlı tepki verir ve **neden**
durduğunu söyleyebilir. Firmware failsafe'i son savunma hattıdır.

Ek olarak: süpervizör disarm durumundayken son pilot komutunu **unutur**.
Aksi halde çubuğu ileride tutarken disarm edip tekrar arm eden bir pilot,
aracın bir döngü boyunca ileri fırlamasına sebep olurdu.

---

## 5. UART Protokolü (Pi ↔ F103)

Kaynak: `auv_stm` deposu, `batarya_telemetry_eklendi_ioc_degisti_minor_fixes`
dalı, `Core/Src/comm_protocol.c`.

**115200 8N1**, USART2 (F103'te PA2=TX, PA3=RX).

```
+------+------+-------------+--------+--------------+----------+
| 0xAA | 0xBB | payload_len | msg_id | payload[len] | checksum |
+------+------+-------------+--------+--------------+----------+
```

`checksum` = kendisinden önceki tüm baytların toplamı, 8 bite kırpılmış.
Tüm çok baytlı alanlar little-endian (her iki taraf da little-endian).

| ID | Yön | Payload | Boyut |
|---|---|---|---|
| `0x10` MOTOR_CMD | Pi → STM | `uint8 arm` + `float32[4] thrust` | 17 B (çerçeve 22 B) |
| `0x20` BATTERY_REQ | Pi → STM | yok | 0 B (çerçeve 5 B) |
| `0x01` TELEMETRY | STM → Pi | `uint32[4] erpm` + `uint8 armed` | 17 B (çerçeve 22 B) |
| `0x21` BATTERY_RES | STM → Pi | `float32[6] cell_v` | 24 B (çerçeve 29 B) |

`stm32_protocol.hpp` içindeki `static_assert`'ler bu boyutları derleme
zamanında sabitler; firmware struct'ı değişirse derleme kırılır — sessizce
yanlış çözülmez.

Bant genişliği: 50 Hz komut + 20 Hz telemetri + 1 Hz batarya ≈ **1.5 kB/s**.
115200 baud ≈ 11.5 kB/s sağlar. Bolca pay var.

### 5.1 Firmware denetimi: bulunan ve düzeltilen hatalar (2026-08-16 / 17)

Firmware `mini_rov/stm32f103/` altına eklendikten sonra satır satır incelendi.
**Dokuz** gerçek sorun bulundu (ilk beşi 2026-08-16, kalan dördü 2026-08-17'deki
ikinci turda). Hiçbiri tahmin değil; her biri ya vendor HAL kaynağıyla ya da
takımın kendi dokümanıyla kanıtlandı.

**1. DShot sinyal polaritesi yanlıştı — iticiler HİÇ çalışmazdı. (en kritik)**

`tim.c` içinde `sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH` idi (CubeMX
varsayılanı). Ama bu firmware **bidirectional DShot** kullanıyor:
`dshot_prepare_frame(..., true)` checksum'ı tersliyor ve `d_shot.c` ESC cevabını
okumak için pinleri floating input'a çekiyor. Bidirectional DShot **terslenmiş**
sinyal ister — idle HIGH, bitler LOW darbe — ve bunu sağlayan şey polarity
LOW'dur.

Takımın kendi dokümanı bunu zaten yazmış
(`DShot_Bidirectional_Final/Docs/cubemx_dshot_setup_guide.md`):

> **CH Polarity: `Low`** *(ÇOK KRİTİK …)* — "bu manuel olarak LOW'a çekilmezse
> **ESC hiçbir sinyali okumaz**."

Kural şudur: **terslenmiş checksum ⟺ polarity LOW**. F401 projesinde polarity
HIGH doğrudur, çünkü orada checksum terslemesi iptal edilmiştir (normal DShot,
`"IPTAL EDILDI! Push-Pull ... kisa devre"`). F103 ise terslemeyi koruyup
polariteyi HIGH bırakmış — tutarsız kombinasyon.

*Kök neden:* `.ioc` dosyasında OCPolarity anahtarı tutulmuyor (CubeMX yalnızca
varsayılan-dışı değerleri yazar), dolayısıyla her "Generate Code" işleminde
elle yapılan LOW düzeltmesi sessizce HIGH'a döner. Branch adının
`..._ioc_degisti_...` olması tam olarak bunun yaşandığını gösteriyor.

*Düzeltme:* hem `tim.c` LOW'a çekildi, hem de aynı ayar `DSHOT_Init()` içinde
CCER `CCxP` bitleriyle **tekrar zorlandı**. `d_shot.c` kullanıcı kodudur, CubeMX
ona dokunmaz; böylece hata aynı yoldan geri gelemez.

*Belirti (ileride işinize yarar):* polarity yanlışken ESC'ler hiçbir komuta tepki
vermez, motorlar hiç dönmez — ama UART, telemetri ve tüm ROS grafiği kusursuz
görünür. Yani hata, yazılımın çalıştığı her yerde "yazılım iyi, motor bozuk"
gibi görünür.

**2. UART overrun, komut bağlantısını KALICI olarak öldürüyordu.**

`HAL_UART_ErrorCallback` tanımlı değildi. HAL, Overrun'ı (ORE) "blocking error"
sayar: `UART_EndRxTransfer()` çağırır, RXNE kesmesini kapatır, `RxState`'i
READY'ye çeker ve zayıf (boş) callback'i çağırır. Sonuç:
`HAL_UART_Receive_IT()` bir daha hiç kurulmuyordu — Pi'den gelen hiçbir komut
alınmıyor, failsafe devreye giriyor ve motorlar kalıcı olarak duruyordu. ORE
burada gerçekçi bir risk: `DSHOT_Write()` her 2 ms'de bir ~67 µs `__disable_irq()`
yapıyor, 115200 baud'da bir byte ise ~87 µs. Sebep ne olursa olsun **tek bir**
overrun aracı taşta bırakırdı. Callback eklendi: SR→DR okunarak ORE temizlenir
ve alım derhal yeniden kurulur.

**3. Batarya telemetrisi bayat/sıfır veri gönderiyordu.**

`HAL_ADC_PollForConversion()`, DMA etkinken **derhal `HAL_ERROR` döner**
(`stm32f1xx_hal_adc.c`, `CR2_DMA` kontrolü). Yani 6 dönüşüm (~50 µs) bitmeden
`HAL_ADC_Stop_DMA()` çağrılıyor ve `adc_buffer`'daki eski veri hücre gerilimi
diye gönderiliyordu; ilk istekte bu sıfırdır. Artık DMA tamamlanma callback'i
bekleniyor (`HAL_ADC_ConvCpltCallback`, DMA1_Channel1 IRQ üzerinden) ve dönüşüm
bitmediyse paket **hiç** gönderilmiyor — yanlış voltaj, voltaj yokluğundan
tehlikelidir.

**4. `esc_erpm` hiç doldurulmuyordu.**

`Telemetry_Payload_t telem = {0}` ile sıfırlanıp yalnızca `is_armed`
yazılıyordu; bidirectional DShot çözümlemesi `dshot_erpm_m*` globallerini
üretmesine rağmen pakete kopyalanmıyordu. Kopyalama eklendi. (Not: bu global
aslında kutup çiftine bölünmüş **RPM** tutuyor, eRPM değil; isim yanıltıcı.)

**5. `DShot_DisarmAll()` nötr için 0 gönderiyordu.**

DShot'ta 0 "MOTOR_STOP" özel komutudur (1-47 arası özel komut aralığı), oysa
firmware'in geri kalanı nötr için 1048 kullanır. Fonksiyon şu an hiç
çağrılmıyor, ama iki farklı "durdurma" konvansiyonunu aynı kod tabanında
bırakmak tuzaktır — 1048 ile hizalandı.

**6. DMA tamamlanma tespiti `EN` bitine bakıyordu — bidirectional telemetri
hiç çalışmıyordu. (ikinci en kritik)**

`DSHOT_Write()` çerçeveyi DMA'ya verdikten sonra dört kanalın `CCR`'sindeki
`EN` bitinin temizlenmesini bekliyordu. STM32F1 DMA'sında **EN, normal modda
transfer bitince donanım tarafından temizlenmez.** Kanıt vendor HAL'in kendi
kodunda: `HAL_DMA_IRQHandler()`'ın transfer-complete dalında yalnızca TC/TE
kesmeleri kapatılıp `State = READY` yapılıyor, `EN`'e hiç dokunulmuyor — buna
karşılık transfer-**error** dalında açık açık *"A hardware clear of its EN bits
is performed"* yorumu var. Yani `EN`'i donanım sadece hata durumunda temizliyor.

Sonuç zinciri:

| Zaman | Olay |
|---|---|
| ~60 µs | DShot300 çerçevesi biter (18 bit × 3.33 µs), DMA işini bitirir |
| ~90 µs | ESC bidirectional telemetri yanıtını sürmeye başlar |
| ~145 µs | Telemetri yanıtı biter |
| **~220 µs** | **Bekleme döngüsü 200 µs timeout'una dayanır, pinler ancak şimdi floating input'a çekilir** |

Yani örnekleme penceresi telemetriyi **tamamen** kaçırıyordu: hat sürekli idle
HIGH görünüyor, `extract_gcr_from_samples()` hiçbir `0` örneği bulamıyor, `erpm`
hiçbir zaman güncellenmiyordu. Üstelik `dshot_telemetry_errors` sayacı da artmaz
(o sayaç yalnızca GCR bulunup çözülemediğinde artıyor) — yani arıza sessizdi.

Bunun önemli bir sonucu var: **(4) numaralı düzeltme tek başına yeterli
değildi.** `esc_erpm` alanını doldurmak, doldurulacak bir veri olmadığı için Pi'de
hâlâ `[0,0,0,0]` olarak görünecekti.

*Düzeltme:* `EN` yerine, anlamı her STM32 ailesinde net olan transfer-complete
bayrakları (`DMA_ISR_TCIFx`) beklenir. Bayraklar her transferden önce zaten
`CGIFx` ile temizlendiği için temiz başlıyorlar. Kanal eşlemesi CH1→Ch2,
CH2→Ch3, CH3→Ch6, CH4→Ch4. Yan fayda: 2 ms'de ~140 µs boşa bekleme kalktı
(~%7 CPU). Bekleme doğru zamanda bittiği için `+20 µs` bekleme ve `40 µs`
hat-LOW timeout sabitleri de artık anlamlı bir pencereye denk geliyor — bu
sabitlerin baştan doğru bir DMA beklemesi için tasarlandığının işareti.

**7. ADC kalibrasyonu hiç yapılmıyordu — batarya voltajlarında kalıcı offset.**

STM32F1'in ADC'sinde dahili bir kalibrasyon mekanizması var ve ST her
güç-açılışından sonra çalıştırılmasını şart koşuyor; yapılmazsa dönüşüm sonucuna
kalıcı bir offset hatası biniyor. `MX_ADC1_Init()` bu çağrıyı hiç yapmıyordu.
Bu ADC doğrudan batarya hücre gerilimlerini ölçtüğü için offset, Pi'ye yanlış
hücre voltajı olarak gidiyor ve düşük-voltaj kararı bunun üzerine kuruluyor.
`HAL_ADCEx_Calibration_Start()` ADC'yi kendisi durdurup etkinleştirdiği için
`MX_ADC1_Init()` sonrasında doğrudan çağrılabiliyor.

**8. `telem.is_armed` arm durumunu değil bağlantı durumunu bildiriyordu.**

Alan `(Failsafe_GetState() == FAILSAFE_STATE_OK)` ile dolduruluyordu, yani
"UART bağlantısı sağlıklı mı" sorusunun cevabıyla. Firmware gerçek arm durumunu
hiçbir yerde tutmuyordu. Pilot açık bir disarm (`arm_cmd = 0`) gönderip komut
akışını sürdürdüğünde failsafe OK kalıyor ve firmware, motorlar nötrde beklerken
`armed = 1` bildiriyordu. Artık Pi'nin son arm komutu ayrıca tutuluyor ve
`is_armed = son_arm_komutu && failsafe_OK`; failsafe tetiklendiğinde bayrak
düşürülüyor, dolayısıyla bağlantı geri geldiğinde Pi'nin açık bir arm komutu
göndermesi gerekiyor.

Bugünkü etkisi sınırlıydı — `safety_supervisor` bu topic'i yalnızca **geldi mi**
diye watchdog olarak kullanıyor, `armed` alanını okumuyor. Ama alan adıyla ve bu
dokümandaki protokol tablosuyla çelişiyordu; ileride okuyacak birini yanıltırdı.

**9. Ring buffer `head`/`tail` alanları `volatile` değildi.**

`head` yalnızca USART2 kesmesinden yazılıyor, `tail` yalnızca ana döngüden.
Yani `head`, ana döngü açısından "görünmez şekilde" değişen bir değişken.
`volatile` olmadığı için derleyici `Comm_ParseIncoming()`'in `while` döngüsü
boyunca `head` okumasını döngü dışına taşımakta serbestti (döngü içinde `head`'i
yazan görünür bir kod yok). Cortex-M3'te hizalanmış 16-bit erişimler atomik
olduğu için `volatile` yeterli; kesme kilitlemeye gerek yok. Yalnızca kod
üretimini etkiler, zamanlamayı değiştirmez.

### Değiştirilmeyenler (bilinçli)

- **DShot bit süreleri (79 / 160 @ ARR 239).** Spec 37.5 %/75 % der, buradaki
  değerler 32.9 %/66.7 %'dir. Ama takımın sahada çalışan F4 uygulamasındaki
  93/187 @ ARR 279 değerleri de aynı oranlara denk geliyor — yani bu değerler
  doğrulanmış referansın ölçeklenmiş hali. Osiloskop olmadan dokunulmadı.
- **Örnekleme döngüsünün yazılımsal zamanlaması.** Telemetri örnekleri
  `DWT->CYCCNT` ile 24 çevrimde bir (3 MHz) alınıyor; bu, 375 kbit/s'lik
  bidirectional DShot300 yanıtı için bit başına tam 8 örnek demek ve
  `extract_gcr_from_samples()`'ın `bit*8` adımıyla birebir tutuyor. Ancak döngü
  gövdesi 24 çevrimi aşarsa bekleme hiç gerçekleşmez ve zamanlama kayar. Bu
  ancak osiloskopla ya da çalışan telemetriyle doğrulanabilir; körlemesine
  DMA/timer tabanlı yakalamaya çevirmek bu aşamada risk.
- **Kutup çifti sayısı 7 olarak gömülü.** `decode_gcr()` sonunda `erpm / 7`
  var; bu 14 kutuplu motor varsayımıdır ve doğrusu **RPM** üretir (alan adı
  `esc_erpm` yanıltıcı). Motorlar 14 kutuplu değilse bildirilen değer ölçekli
  yanlış olur. Telemetri kontrol yolunda olmadığı için beklemeye alındı.
- **NVIC önceliklerinin hepsi 0.** USART2'yi DMA kanallarının üzerine çıkarmak
  overrun marjını artırırdı; ancak (2) numaralı düzeltmeden sonra tek bir
  overrun artık yalnızca bir byte kaybettiriyor ve parser checksum ile
  senkronu geri kazanıyor.

Firmware `arm-none-eabi-gcc -Wall -Wextra` ile **uyarısız** derleniyor — yalnızca
kullanıcı modülleri değil, vendor HAL dahil tüm ağaç, ve `STM32F103C8TX_FLASH.ld`
ile **link de ediliyor**: 14.8 kB flash (64 kB'ın %23'ü), 3.7 kB RAM (20 kB'ın
%19'u). Protokol katmanı `test_firmware_interop` ile gerçek kaynak host'ta
derlenerek çift yönlü doğrulanıyor.

**Donanımda çalıştırılarak test edilmedi** — elimizde kart yok. Bu, dokuz
düzeltmenin tamamı için geçerli ve özellikle (1) polarite ile (6) DMA bekleme
düzeltmesi için önemli: ikisi de "hiç çalışmıyor" ile "çalışıyor" arasındaki farkı
oluşturuyor ve ikisi de ancak osiloskopla kesin doğrulanabilir. Tezgâh test
listesi `docs/TODO.md` içinde.

### Firmware'de fark edilen iki davranış

1. **Boot'ta ~3 s ESC arming penceresi.** `main()` içindeki
   `for (i<1500) { DSHOT_Write(1048...); HAL_Delay(2); }` döngüsü sırasında
   ana döngü çalışmaz, dolayısıyla UART parse edilmez. RX kesmesi baytları
   128 baytlık ring buffer'a doldurur ve buffer dolduğunda **yeni** baytlar
   düşer. Bu yüzden köprü açılışta `startup_delay: 4.0` saniye susar —
   F103 uyandığında bayat komut yığınına tepki vermesin diye.
2. **`esc_erpm` her zaman sıfırdı** — §5.1'de anlatıldığı gibi düzeltildi. İki
   ayrı sebebi vardı ve ikisi de gerekiyordu: alan pakete hiç kopyalanmıyordu
   (§5.1/4) **ve** DMA beklemesi telemetri penceresini kaçırdığı için
   kopyalanacak veri de üretilmiyordu (§5.1/6).

---

## 6. Video: Neden ROS'un Dışında

640x480 RGB kare ≈ 920 kB. 30 fps → **27 MB/s** serileştirme. Pi Zero 2W bunu
kaldıramaz; `sensor_msgs/Image` yayınlamak kontrol döngüsünü aç bırakır.

Bunun yerine VideoCore donanım kodlayıcısı (`v4l2h264enc`) ile H.264'e
sıkıştırılıp RTP/UDP olarak doğrudan yer istasyonuna gönderilir. ARM
çekirdekleri neredeyse hiç yük almaz ve gecikme <50 ms kalır.

`camera_streamer` düğümü kareye hiç dokunmaz — sadece GStreamer sürecinin
yaşam döngüsünü yönetir: başlatır, ölürse geri başlatır, servis üzerinden
açıp kapatılır.

Boru hattındaki iki ince ayrıntı:

- `config-interval=1` (hem `h264parse` hem `rtph264pay`) — SPS/PPS saniyede
  bir tekrar gönderilir, böylece sonradan bağlanan (veya tether kesintisinden
  sonra dönen) alıcı beklemeden çözmeye başlar.
- `sync=false async=false` (udpsink) — ağ tökezlediğinde boru hattı durmaz.
  Geç kalmış kareyi düşürmek, gecikme biriktirmekten iyidir.

---

## 7. Test Ortamı

`tools/stm32_simulator.py` bir pseudo-terminal açar, iyi bilinen bir yola
symlink verir ve F103 protokolünü birebir konuşur. `stm32_bridge`'in `port`
parametresi bu symlink'e bakınca **tüm üretim kodu** donanımsız çalışır.

Simülatör firmware'in test açısından önemli davranışlarını taklit eder: boot
arming penceresi, ring buffer taşma semantiği, 1 s failsafe, 20 Hz telemetri,
DShot eşlemesi. Yani "simülatörde çalışıyor" gerçekten bir şey ifade eder.

```
ros2 launch mini_rov_bringup sitl.launch.py
```

Entegrasyon testi kendi DDS domain'inde koşar (PID'den türetilmiş). Bu şart:
domain 0'da başka bir yığın varsa yabancı `/mini_rov/cmd_vel` trafiği pilot
watchdog'unu besler ve failsafe testleri rastgele geçip kalır.

---

## 8. Uzaktan Aktivasyon

Pi'ye her seferinde SSH ile bağlanmak sahada zaman kaybıdır. İki katman:

**Katman 1 — systemd, açılışta.** `mini_rov.service` kontrol yığınını
`Restart=always` ile çalıştırır ve açılışta etkindir. Normal çalışmada hiçbir
aktivasyon gerekmez: güç gelince araç hazırdır. Bu güvenlidir, çünkü süpervizör
açık bir arm komutu gelmeden iticileri sürmez. `Nice=-5` ve
`OOMScoreAdjust=-500` ile kontrol döngüsü 512 MB'lık kartta öncelikli tutulur.

**Katman 2 — ajan, uzaktan müdahale için.** `mini_rov-agent.service` ayrı ve çok
küçük bir düğümdür; tek işi `mini_rov.service`'in yaşam döngüsünü yönetmektir.
**Ayrı** servis olması kasıtlıdır: yönettiği şeyle birlikte ölen bir ajan işe
yaramaz. Jetson'dan:

```
/mini_rov/agent/activate   (SetBool)  yığını başlat / durdur
/mini_rov/agent/restart    (Trigger)  yeniden başlat
/mini_rov/agent/status     (String)   JSON: çalışıyor mu, uptime, CPU sıcaklığı, RAM
```

Ajan `sudo systemctl` çağırır; `/etc/sudoers.d/mini_rov-agent` yalnızca **tek
servis** üzerinde **dört fiile** izin verir. Ajan ağdan erişilebilir olduğu için
yetkileri aracın saldırı yüzeyidir — blanket `systemctl` izni bilinçli olarak
verilmedi. `sudo -n` kullanılır ki eksik bir sudoers kuralı, kimsenin
cevaplayamayacağı bir parola isteminde asılı kalmak yerine derhal hata versin.

CPU sıcaklığı raporlanır, çünkü Pi Zero 2W'de kontrol döngüsünün gecikmeye
başlamasının en yaygın sebebi termal kısıtlamadır.

---

## 9. Açık Konular

| Konu | Durum |
|---|---|
| TAM gerçek mekanik yerleşimle doğrulanmalı | ⚠️ İlk ıslak testten önce |
| Batarya bölücüsü kümülatif mi? | ⚠️ `cells_are_cumulative` doğrulanmalı |
| Derinlik sensörü yok → depth hold yok | Donanım kararı bekliyor |
| Yaw sürüklenmesi (manyetometre yok) | Kabul edilen sınır |
| Firmware `esc_erpm` doldurmuyor | ✅ Düzeltildi (§5.1/4 + §5.1/6) |
| **Yamalı firmware donanımda denenmedi** | ⚠️ **Dalıştan önce şart** — özellikle DShot polaritesi (§5.1/1) ve DMA beklemesi (§5.1/6) |
| DShot bit süreleri spec'ten sapıyor | Osiloskopla doğrulanmalı (§5.1) |
| Telemetri örnekleme döngüsü 24 çevrim bütçesine sığıyor mu? | Çalışan eRPM telemetrisi bunu dolaylı olarak kanıtlar (§5.1) |
| Motor kutup çifti sayısı 7 olarak gömülü | Motor 14 kutuplu değilse RPM ölçekli yanlış (§5.1) |
| `mini_rov_core` `COLCON_IGNORE`'unu kaybetti, yeniden derleniyor | ⚠️ Ya `git rm -r` ya da işaretçiler geri konmalı |
