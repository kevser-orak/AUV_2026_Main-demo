Bu proje kapsamında otonom bir su altı aracının görev, kontrol ve haberleşme algoritmları yazılacaktır. Herhangi bir bilgi için requirements klasörü incelenecek.
Bu projenin kapsamında şartnamede belirtilen video çekimi için gerekli olan tüm algoritmalar geliştirilecek. Kartlar ve bağlantılarına şartnameden ulaşılabilir. 

Geliştirilmesi gerekilen kodlar

- Rospaketi
    Bu paket jetson xavier üzerinde çalışacak (ubuntu 20.04 ros2 foxy) ve aracın bütün görev algoritmaları kontrol algoritmaları kontrolcü kart ile haberlşeme kodları bu paket içerisinde olacak. Aracın test aşamasını kolaylaştırmak için, bu kısımda yazılacak olan kodlar modüler ve configure edilebilir olmalıdır.Daha detaylı bilgi için ilgili md dosyasını inceleyin.

- STM projesi
    Bu kısımda ise C ile yazılmış makefile proje yapısına sahip bir stm kodu yazılacaktır. STM32F446rct6 modeline uygun olacak şekilde yapılması gerek. Bu mikrodenetleyicinin bulunduğu kart özel tasarım bir kart olduğu için pinoutlar requirements klasörüne bakılabilir. Sensörler, motorlar bu karta (artık kontrolcü kart olarak isimlendirelim) bağlı olacak. Daha detaylı bilgi için ilgili md dosyasını inceleyin.

Araç ile ilgili önemli bilgiler. Jetson ve stm usb üzerinden haberleşir. 