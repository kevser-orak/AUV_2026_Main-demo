# DShot Bidirectional (Çift Yönlü) Telemetri Notu

## Osiloskopta Görülen Geri Dönüş Sinyali (Bidirectional DShot)
Flycolor Raptor 5 50A (BLHeli_32) ESC, harici bir UART (TLM) kablosuna ihtiyaç duymadan, aynı PWM (DShot) sinyal kablosu üzerinden veri gönderebilme yeteneğine sahiptir. 

DShot paketinde `Telemetry Biti = 1` olarak ayarlandığında, STM32'den ESC'ye 16 bitlik veri gönderildikten hemen sonra (yaklaşık 30 mikrosaniye bekleme süresinin ardından), ESC aynı sinyal hattını "Çıkış" (Output) moduna çeker ve **GCR (Group Coded Recording)** formatında bir veri paketi geri yollar. Osiloskopta DShot gönderiminin hemen ardından görülen fazladan veri paketi budur.

### Avantajları ve Özellikleri
* **Avantajı:** Ekstra UART (TLM) kablolaması gerektirmez. ESC'ye giden tek bir sinyal kablosu üzerinden hem motor hızı kontrol edilir hem de dönüş hızı öğrenilir.
* **Gelen Veri:** Bu yöntem (standart halinde) **yalnızca eRPM (Elektriksel Devir)** verisini iletir. UART tabanlı telemetrideki gibi Voltaj, Akım ve Sıcaklık verilerini (periyodik olarak rotasyona sokmadıkça) doğrudan iletmez.
* **STM32 Üzerinde Uygulanması:** STM32 donanımında, bir pini DMA ile PWM Output olarak kullanırken mikrosaniyeler içinde Input Capture (Sinyal Yakalama) moduna geçirip gelen GCR sinyalini çözmek karmaşık bir "Timer DMA hilesi" veya "Bitbanging" gerektirir.

### Mevcut Durum (Başarılı Uygulama)
Şu anki yazılım mimarimizde (SARA Firmware), DShot Bidirectional Telemetrisi STM32F401RCT6 üzerinde **başarıyla entegre edilmiştir**. 
* **Uygulama Yöntemi**: PWM (DShot) paketi gönderildikten hemen sonra (DMA tamamlanınca), sinyal pini INPUT moduna alınmakta ve mikrosaniye seviyesinde (yaklaşık 66 µs boyunca) DWT çevrim sayacı ile *bitbanging* yapılarak GCR paketi çözülmektedir.
* **Telemetri Biti ve CRC Erata**: Standart DShot telemetrisinden farklı olarak, Bidirectional (Çift Yönlü) DShot'ta 16 bitlik veri paketindeki telemetri biti **0** olarak bırakılır ve 4 bitlik CRC (Checksum) değeri **terslenerek (inverted)** gönderilir. Bu sayede ESC, UART üzerinden değil aynı hattan GCR cevabı döndürür.
* **Sinyal ve Güvenli Çalışma Sınırları**: Yapılan osiloskop ve seri port testleri sonucunda, ESC'nin motoru çalıştırmaya başladığı sıfır (arm) noktası **48** olarak belirlenmiştir. DShot hedef değeri **1900**'lere yaklaştığında ESC'nin işlem yükü ve sinyaldeki darbe (pulse) uzunluğu sebebiyle telemetri verisinde kayıplar (packet loss) gözlemlenmiştir. Bu nedenle itki algoritmasında güvenli üst sınır (Max) **1800** olarak sınırlandırılmalıdır.
* **Kullanım**: Canlı hız değerleri `dshot_erpm_left` ve `dshot_erpm_right` değişkenleri üzerinden okunabilmektedir. Bu yapı, ekstra UART TLM kablosuna olan ihtiyacı tamamen ortadan kaldırmıştır.
