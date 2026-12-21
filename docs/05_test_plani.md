# 05 – Geliştirme sırası, ölçümler ve kabul testleri

Her adım bitmeden sonrakine geçme. Her adımın sonunda seri porttan ölçülebilir bir çıktı olsun.

## Geliştirme sırası
1. **Kurulum** – PlatformIO projesi, blink, seri çıktı, `config.h`.
2. **MPU6050** – 200 Hz INT ile okuma, tamamlayıcı filtre. Kabul: robot elle eğilince açı doğru işaretle değişiyor; dururken gürültü < 0,2° rms; gyro ofseti kalibre.
3. **Enkoderler** – PCNT. Kabul: tekeri elle tam 1 tur → sayım ≈ 440 (gerçek redüktör oranını buradan bul). Yön işaretleri: robotun ileri hareketinde iki sayım da artmalı.
4. **Motorlar (tekerler havada)** – IBT-2 RPWM/LPWM ve EN, yön kontrolü, 2 A akım sınırının devreye girdiği an (seri telemetri). Sonra ölçümler (aşağıda).
5. **Güvenlik** – eğim kesme (45°), acil stop, watchdog, düşük pil (3S için ~9,9 V altı uyarı).
6. **Denge** – önce yalnız θ ve θ̇ kazançları (K3, K4) yarı değerle → robot elde tutulurken tepkiyi gözle; sonra tam değer; sonra hız (K2), en son konum (K1).
7. **Sapma ve manevralar** – 90° dönüş, 0,5 m ve 1 m hareket, ileri besleme.
8. **Haberleşme** – ESP-NOW eldiven, BLE telemetri; komutun 2 s içinde tepki verdiğini ölç.
9. **Yanaşma** – IR ile istasyon bulma, yavaş yaklaşma (0,08 m/s), temas, motorları durdurma.

## Motor parametre ölçümleri (adım 4)
| Ne | Nasıl | Sonuç nereye |
|---|---|---|
| Sargı direnci R | Motor uçlarında multimetre, mili 4–5 konuma çevirip en düşük değer | `robot_params.m` motor bloğu |
| Boşta hız ve akım | 6 V ve 12 V'ta enkoderden hız, ampermetreden akım | Ke = (V − I·R)/ω |
| Mekanik zaman sabiti | Boşta gerilim basamağı; hızın %63'üne varma süresi | Jm |
| Ölü bölge | PWM'i yavaşça artır; tekerin döndüğü gerilim (havada ve yerde) | V_db |
| Redüktör boşluğu | Motor sabitken tekeri iki yöne çevir, açıyı ölç | > 2° ise not et |
| Gövde kütlesi, AM yüksekliği | Tart; bıçak sırtı üzerinde dengeleyerek AM'yi bul | mb, l |
| Gövde ataleti | Gövdeyi aksından baş aşağı as, küçük salınım periyodu T: I_aks = mb·g·l·T²/4π², Ib = I_aks − mb·l² | Ib |
Ölçümler bitince MATLAB'da `design_controller(robot_params())` → yeni K, FF, sapma kazançları → `config.h`.

## Kabul testleri (şartname, MATLAB `run_all_tests` ile de koşulur)
| Test | Geçme ölçütü |
|---|---|
| 30 s statik denge | düşmeden 30 s |
| 1 m ileri + 3 s dur / 1 m geri + 3 s dur | son konum 0,8–1,2 m; durunca kaymıyor |
| ±10° toparlanma | ikisi de 10 s içinde (simülasyon ~0,7 s) |
| Eldiven 5 komut | ileri/geri ~0,5 m, dönüş ~90°, tepki ≤ 2 s, denge korunuyor |
| Pasif kararlılık | motorlar enerjisizken ±10°'den bırakınca düşüyor |
| Yanaşma | 30 cm / 90° yaklaşma bölgesinden otonom yerleşme; stabil olunca motorlar duruyor |
| Telefon | eğim + şarj durumu ≥ 1 Hz, kopma ≤ 2 s |
| Tek parametre seti | dolu (12,6 V) ve boş (~9,6 V) pilde, kutulu ve kutusuz aynı firmware ile geçiyor |

## Hata ayıklama ipuçları
- Robot bir yöne kaçıp düşüyor: θ işareti veya motor yönü ters; ya da "dik" açı kalibrasyonu yanlış.
- Hızlı titreme: K4 (eğim hızı) çok büyük veya gyro gürültüsü / gecikme fazla; IMU montajı gevşek.
- Yavaş ileri-geri salınım: konum/hız kazançları ya da enkoder işareti.
- Sürekli bir yöne kayıyor: IMU sıfır hatası (1° ≈ 3,5 cm), kalibre et.
- Dönüşte durmuyor: sapma PID işareti veya gyro z ekseni.
Telemetriyle eğim, u, x'i 100–200 Hz'de kaydetmek için gerekirse Serial'i yalnız düşük öncelikli görevden, tampon üzerinden kullan.
