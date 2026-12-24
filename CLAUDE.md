# Denge robotu – ESP32 yazılımı (Claude Code için proje belleği)

YTÜ EEF ÇDTP "Ev içi ilaç taşıma denge robotu", Modül A: iki tekerlekli, kendi kendini dengeleyen robot. Bu depo robotun ESP32 firmware'idir. Kullanıcı Kontrol ve Otomasyon öğrencisi. Açıklamaları Türkçe yap. Kod içindeki tanımlayıcılar İngilizce ya da ASCII Türkçe olsun (ğ, ş, ı kullanma).

## Şu anki durum (21.12.2026)
- Kablolamanın hepsi yapıldı ama **hiçbiri doğrulanmadı**. İlk iş `docs/07_baglanti_kontrolu.md` adımlarıyla bağlantıları tek tek kontrol etmek. Yazılımda henüz yalnız `src/config.h` var.
- Sürücü 20.12'de **TB6612'den 2 × IBT-2'ye (BTS7960)** değişti. Pin haritası da o gün yeniden dağıtıldı. Geçerli olan `src/config.h`. `docs/` içinde eski sayılar kalmış olabilir; **çelişkide `config.h` geçerlidir** (ör. `docs/03`'teki K değerleri eskidir). Teker Ø65 mm, `WHEEL_R` 0,0325 m (24.12).
- Bağlantı şeması (Tinkercad tarzı çizim, kart kart pin tabloları): claude.ai'deki "Denge robotu bağlantı şeması" sayfası. Kullanıcıda açık.
- Pil gerilimi bölücüsü (GPIO34) ve acil stop bölücüsü (GPIO36) **takılmamış olabilir**. Başlarken kullanıcıya sor. Takılı değilse pil gerilimi için sabit 11,1 V kullan; acil stop algısını devre dışı bırak (acil stop motor gücünü zaten fiziksel olarak keser).

## Kart: ESP32
Kullanıcının kartında "ESP32D" yazıyor. Bu, ESP32-WROOM-32D modüllü bir DevKit demek; GPIO'lar herhangi bir ESP32 DevKit'le aynı. PlatformIO'da `board = esp32dev`. Kart 30 ya da 38 pinli olabilir; bu yalnız kart üstündeki pin sırasını değiştirir, kodu etkilemez. Kesin çip adını görmek için: `pio run -t upload` çıktısında "Chip is ESP32-D0WD..." satırı, ya da `pio pkg exec -- esptool.py chip_id`.

## Telefon uygulaması (`app/`)
25.12.2026'dan beri telefon uygulaması da bu depoda (React + Vite; önceki yeri `cdtp-project`, dal `phone-test-app`). Bilgisayar uygulamayı sunar ve robotla telefon arasında köprü kurar; ayrıntı `app/README.md`.
- Çalıştırma: `cd app`, ilk seferde `npm install`, sonra `npm start`; telefonda `https://<bilgisayar-ip>:5173`. Denetim: `npm run lint` ve `npm test`.
- WebSocket paketi ya da metin komutları (`src/iletisim/comm.*`) değişirse aynı commit'te `app/src/robot/packet.js` ve `docs/04` de değişmeli. Uygulama seri günlükteki `>> ELDIVEN:`, `>> hareket` ve `# iletisim:` satırlarını okur (`app/src/robot/gloveLog.js`, `moveLog.js`).
- `app/data/` (kayıtlar, videolar, imza anahtarı) git'e girmez.
- Uygulamanın kodu ve arayüzü İngilizce.

## Önce oku
| Dosya | İçerik |
|---|---|
| `src/config.h` | **Tek doğru kaynak:** pinler, sabitler, kazançlar |
| `docs/07_baglanti_kontrolu.md` | Kabloların enerjisiz ve enerjili kontrolü, ilk çalıştırma sırası |
| `docs/05_test_plani.md` | Geliştirme sırası, motor ölçümleri, kabul testleri, hata ayıklama |
| `docs/04_yazilim_mimarisi.md` | FreeRTOS görevleri, kurallar, durum makinesi, ESP-NOW/BLE paketleri, MPU6050 ayarları |
| `docs/03_model_ve_kontrol.md` | Dinamik model, kontrol yapısı, kestirim, motor komutu (sayılar için `config.h`'ye bak) |
| `docs/02_donanim.md` | Parçalar, motor verisi, pin haritası, güç ve güvenlik |
| `docs/01_sartname_ozeti.md` | Şartnamenin bizi ilgilendiren kısmı, puanlanan testler |
| `docs/06_karar_kaydi.md` | Kararlar ve nedenleri |
| `reference/denge_robotu_sim/controller_step.m` | Firmware'in referans algoritması (MATLAB) |
| `reference/sim_python/` | Python referans modeli |

## Donanım özeti
- ESP32 (WROOM-32D DevKit), MPU6050 (GY-521, I2C 0x68), 2 × JGB37-520 12 V 1000 RPM Hall enkoderli motor (~440 sayım/teker turu, ölçülecek), 2 × IBT-2 (BTS7960), 3S Li-ion + BMS, buck 5 V → ESP32 VIN ve MPU (GY-521) VCC (24.12, kartın kendi LDO'su 3,3 V yapar; bkz. `docs/06`), ESP32 3V3 → enkoderler, TSOP'lar, IBT-2 VCC.
- Acil stop NC kontağı yalnız motor gücünü (VM → iki IBT-2'nin B+'sı) keser; ESP32 açık kalır.
- **IBT-2 sürme:** her kartta R_EN ve L_EN birleşik, tek GPIO, 10 kΩ ile GND'ye çekili.
  - İleri (u > 0): RPWM = görev oranı, LPWM = 0. Geri: tersi.
  - Fren: EN = 1, RPWM = LPWM = 0. Serbest: EN = 0.
  - PWM **5 kHz** (21.12'de 20 kHz'ten indirildi: IBT-2 anahtarlama kaybı ölü bölgeyi büyütüyordu; bkz. `docs/06`), 10 bit, LEDC.
  - Sağ motor ayna takılı: `MOT_R_DIR = -1`. Yönler tekerler havadayken doğrulanacak.
- **Motor kabloları** (kullanıcı ölçtü): kırmızı M1 → IBT-2 M−, siyah enkoder GND, sarı C1 (A), yeşil C2 (B), mavi enkoder 3V3, beyaz M2 → IBT-2 M+.
- **Pinler** (`config.h`):

| İşlev | GPIO |
|---|---|
| MPU SDA / SCL / INT | 21 / 22 / 23 |
| Sol enkoder A / B | 25 / 26 |
| Sağ enkoder A / B | 18 / 19 |
| Sol IBT-2 RPWM / LPWM / EN | 27 / 14 / 13 |
| Sağ IBT-2 RPWM / LPWM / EN | 4 / 16 / 17 |
| Pil gerilimi (100k/27k) | 34 |
| İstasyon teması (100k/27k) | 39 |
| Acil stop algısı (100k/33k, analog) | 36 |
| IR sol / sağ (TSOP, RMT) | 32 / 35 |
| Boş | 33 |

## Kesin kurallar (bozma)
1. `controlTask` içinde Serial, delay, malloc, Wi-Fi/BLE çağrısı yok. Adım < 2 ms, ölçümden PWM'e < 10 ms.
2. I2C'yi yalnız `controlTask` kullanır.
3. Çekirdekler arası veri yalnız `Setpoint` ve `Snapshot` yapılarıyla, `portMUX` kritik bölgesinde kopyalanır.
4. Arduino `loop()` boş; görevler `xTaskCreatePinnedToCore` ile.
5. |θ| > 45° ya da acil stop → motorlar o adımda kapanır (EN = 0), supervisor beklenmez.
6. Pinler ve kazançlar yalnız `src/config.h`'de. Kalibrasyon NVS'de.
7. PWM görev oranı pil gerilimiyle ölçeklenir. Tek parametre seti dolu ve boş pilde çalışmalı.
8. Kullanılmayacak pinler: 6–11, 0, 2, 5, 12, 15, 1, 3. ADC2 Wi-Fi açıkken çalışmaz.
9. Enkoder VCC 3,3 V. ESP32 girişleri 5 V'a dayanıklı değil.
10. Açılışta ilk iş iki EN pinini LOW yap (GPIO14 açılışta kısa PWM verir).

## Çalışma biçimi
- **Küçük adımlarla ilerle.** Her adım ayrı bir test programı (ör. `test/` altında ya da `src/main.cpp` geçici sürümü) ve seri porttan doğrulanabilir bir çıktıyla biter. Kullanıcı sonucu onaylamadan sonraki adıma geçme.
- Sıra: (0) bağlantı kontrolü (`docs/07`) → (1) seri + boş program → (2) MPU6050 → (3) enkoderler → (4) motorlar, tekerler havada → (5) güvenlik → (6) denge → sonrası `docs/05`.
- Donanımla ilgili bir varsayım yaparsan (eksen yönü, işaret, kablo) kodda `// DOGRULA:` yorumu bırak ve kullanıcıya söyle.
- **Motoru ilk kez döndüren ya da dengeyi açan kodu yüklemeden önce uyar:** tekerler havada ya da robot elde tutuluyor, acil stop elin altında olmalı.
- Ölçülen değerler gelince `config.h`'yi ve ilgili `docs/` dosyasını güncelle, `docs/06_karar_kaydi.md`'ye bir satır ekle.
- Kütle 1057 g (21.12 tartıldı). Denge kazançları (`K_*`, `FL_*`) 24.12'de Ø65 teker ve 1,0 kg gövde ile yeniden hesaplandı (`docs/06`). Gerçek robotta sorun çıkarsa `reference/sim_python` ile yeniden hesapla.
- Derleme: `pio run`. Yükleme: `pio run -t upload`. Robottaki yazılım `adim7`: `pio run -e adim7 -t upload` ya da kablosuz `python3 tools/wifi_yukle.py` (bilgisayar robotun Wi-Fi'ında). `adim1`–`adim6` kablosuz yüklemeyi içermez; yüklenirse yeniden USB gerekir. Seri: `pio device monitor -b 115200`. Yüklerken pil kapalı ya da acil stop basılı olsun.
