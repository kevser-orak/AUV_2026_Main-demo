Bu kısım ros paketi gereksinimlerini içerir. 

Yapılması gerekenler

## Jetson stm haberleşmesi

    Bir haberleşme protokolü (mavlink vb de olabilir) iki kart arasındaki usb haberleşmesi için kullanılacak. Bu haberleşme üzerinden stm ve jetson a gitmeis gereken veriler full-duplex bir biçimde gönderilecek. Jetson host olacak. stmden gönderilecek  veriler arasında imu verisi, basıç sensörü verisi ve ileride gerekli görülen veriler olacak. Jetsondan stme ise motor hızları, arm komutları gibi veriler gönderilecek.


## Konum ve yönelim bulma algoritması
    
    Stmden gelen imu verileri ışığında aracın konumu tahmini olarak hesaplanacak. Bu aşamaya gerekli olan filtreler eklenecek. Ayrıca konum bulunması kısmında 2. bir plan olarak aracın tahmini suya göre hızından tahmini konum tahmini yapabilen bir algoritma yapılması lazım imunun yeterli olmadığı kısımda. Yönelim için ise mpudan gelen veriler uygun filtreler ile quaternion verisine çevrilecek. Derinlik verisi basınç sensörü verileri ile hesaplanabilir.

## Görev planlama

    Aracın video boyunca hareketlerini planlayan ve önceden girilmiş bir hareket dizisini kontrollü bir biçimde (örneğin 90 derece sağa dön ve ileri git komutlarını 90 derece dönüldükten sonra kontrollü bir biçimde ileri gidecek biçimde) gerçekleştiren bir görev algoritması. Bu görev algoritması önceden planlanmış görev planını(örneğin iyi tanımlanmış bir txt formatında ya da daha uygun bir format var ise o şekilde) alıp uygulayacak. Komutlar şu şekilde olacak geliştirilebilir. Derinliği 30 cm ayarla, t saniye x hızında git, x metre git, x derece dön, r yarıçapında x hızında hareket et vb.

## Waypoint tracker

    Aracın görev planlamasında verilen hareketlerine göre waypoinler ile rota çizip(yolu belirli noktalara bölüp bu noktaların takibi) ,konum ve yönelim algoritmasından gelen veriler ile birlikte aracın kontrolünü sağlayacak algoritma. Bu algoritma ve görev planlama arasındaki ayrım düzgün yapılmalı gerekirse algoritma içerikleri değiştirilebilir.

## Motor kontrol algoritması

    Aracın motorlarını kontrol etmek amaçlı bir algoritma. Bu algoritma eğik ve düz duran motorları lineer cebir yardımı ile yaptıkları torkları dönüş hızları ile lineer kabul edip aracın istenilen eksenlerde bağımsız bir şekilde hareketini sağlayacak. Aracın motorları hali hazırda 6 eksende bağımsız hareket sağlayabilmekte. HümaAuv/auv_old_codes/auv_main/main3/src incelenebilir. Bu kısımda aracın ağırlık merkezi ile ilgili bilgiler de matrix hesabına eklenmeli. 