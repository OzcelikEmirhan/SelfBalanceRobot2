# 01 – Şartname özeti (denge robotu ve ESP32 açısından)

Kaynak: YTÜ EEF ÇDTP "İki Tekerlekli Ev İçi Hasta Destek Robotu" teknik şartnamesi, 24 Eylül 2026 sürümü (`reference/sartname.pdf`). Çelişki olursa PDF geçerlidir.

## Proje
Kendi dengesini aktif sağlayan iki tekerlekli robot, bir ilaç kutusunu eldiven komutlarıyla hedef noktaya taşır, sonra otomatik şarj istasyonuna gidip insan müdahalesi olmadan şarjı başlatır. Telefon uygulaması görevi kamerayla izler ve raporlar.

Modüller: A denge robotu (bizim ekip: Kontrol ve Otomasyon), B eldiven, C otomatik şarj istasyonu, D mobil uygulama, E ilaç kutusu taşıma.

## Değişmez koşullar
- Puanlanan testlerde yalnız iki ana teker yere değer; üçüncü teker, ayak, destek yok.
- Robot enerjisizken pasif olarak dik kalamaz. Ön test: motorlar enerjisizken ±10°'den bırakılınca 5 s içinde dik konuma dönmemeli / dik kalmamalı. → Ağırlık merkezi aksın ÜSTÜNDE olmalı.
- Ana besleme ≤ 24 V DC (bizde 3S Li-ion, ≤ 12,6 V).
- Erişilebilir fiziksel motor durdurma / ana güç kesme; BMS'li paket; motor hattında sigorta veya elektronik akım koruması ZORUNLU.
- Hazır kendini dengeleyen robot/kit ana platform olamaz.
- İlaç kutusu robot üzerinde sabit kalmalı ama gövdeye monte edilmemeli (duvarlı yuva).
- **Final başladıktan sonra firmware, kontrol parametresi, mekanik ya da kablolama değiştirilemez.** Yalnız yeniden başlatma ve aynı tip pille şarj/değişim serbest. → Tek parametre setiyle dolu/boş pilde, kutulu/kutusuz çalışmalı. PWM'i ölçülen pil gerilimiyle ölçekle.

## Puanlanan testler (her alt test geçti = 5 / kaldı = 0)
**Ö1 Denge ve temel hareket**
1. 30 s statik denge
2. Yaklaşık 1 m ileri gidip 3 s durma
3. Yaklaşık 1 m geri gidip 3 s durma
4. +10° ve −10° başlangıç eğiminden 10 s içinde toparlanma (ikisi birlikte)

**Ö2 Eldivenle komut** – ileri, geri, sola dön, sağa dön, dur. İleri/geri ≈ 0,5 m, dönüş ≈ 90°. Her hareket komutundan sonra "dur" çalıştırılır. Komut yalnız eldivenden kablosuz gelir; robot **2 s içinde** tepki verir ve dengesini korur.

**Ö3 Otomatik şarj**
1. İstasyon merkezli 30 cm yarıçaplı, 90°'lik yaklaşma bölgesindeki başlangıçtan, insan/eldiven yönlendirmesi olmadan istasyonu **IR alıcı-verici** ile algılayıp yönelme
2. Yaklaşırken yön ve hızı kendisi ayarlayıp şarj konumuna yerleşme
3. Doğru yerleşmeden sonra şarj en geç 5 s içinde kendiliğinden başlar, donanımsal gösterge yanar
4. Robot çekilince gösterge en geç 2 s içinde söner, geri konunca 5 s içinde yanar
- Şarj modunda robot dock'a dayanabilir veya sabitlenebilir; **stabil olduktan sonra motorlar durdurulmalı.**
- Şarj göstergesi şarj devresinin CHG/STAT çıkışıyla sürülür, yazılımla yakılamaz.

**Ö4 Mobil uygulama** – uygulama robottan kablosuz olarak **şarj durumu ve güncel eğim açısını en az 1 Hz** alır; bağlantı 2 s'den fazla kopmamalı. Uygulama hareket bilgisini (hareket ediyor, dönüyor, statik denge, toparlanma) ve yönü (ileri/geri/sağ/sol) gösterir; robot bu durumu da gönderebilir.

**Ö5 Bütünleşik görev (4 kez tekrar)** – kutuyla başla → eldivenle hedefe git (~1 m + yön değişimi) → kutuyu düşürmeden 5 s bekle → istasyon yaklaşma bölgesine gel → otonom bul, hizalan, dock'a yerleş → şarj başlar → uygulama raporu.

## Test ortamı
Düz, sert, kuru, yatay iç mekân zemini. Kutu düşerse alt test başarısız. İki teker dışında bir parçanın zemine değmesi ya da insanın robota dokunması başarısızlık.

## Bütçe (şartname önerisi)
Motor 2 adet 700–1.400 TL; sürücü 250–650 TL; MCU 300–700 TL; IMU 150–350 TL. Toplam hedef ~9.500 TL/takım.
