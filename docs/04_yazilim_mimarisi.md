# 04 – Yazılım mimarisi (ESP32)

## Araç zinciri
VS Code + PlatformIO, `platform = espressif32`, `board = esp32dev`, `framework = arduino`. Gerekirse ESP-IDF sürücüleri (PCNT, MCPWM/LEDC, esp_timer, NVS) doğrudan kullanılır. ROS/micro-ROS kullanılmıyor (06_karar_kaydi.md).

Önerilen klasör yapısı:
```
src/
  main.cpp            görevleri başlatır, loop() boş
  config.h            pinler, sabitler, kazançlar (tek yer)
  imu_mpu6050.*       sürücü + tamamlayıcı filtre
  encoders.*          PCNT
  motors.*            IBT-2 RPWM/LPWM + EN, akım sınırı, ölü bölge, pil ölçekleme
  battery.*           ADC + filtre
  control.*           LQR, ileri besleme, sapma PID, Kanayama
  state_machine.*     durumlar ve geçişler
  iletisim/comm.*     Wi-Fi SoftAP + WebSocket telemetri, ESP-NOW eldiven alıcısı (24.12, ilk depodan taşındı)
  shared.*            Setpoint / Snapshot yapıları ve kilitleri
test/                 masa testleri (PlatformIO unit test veya seri komutlar)
```

## Görevler (FreeRTOS)
| Görev | Çekirdek | Hız | Öncelik | İş |
|---|---|---|---|---|
| `controlTask` | 1 | 200 Hz, MPU6050 INT tetikler (yedek: esp_timer) | en yüksek (configMAX_PRIORITIES−1) | IMU oku → filtre → enkoder → kestirim → LQR + FF + sapma → PWM; güvenlik kesmesi |
| `supervisorTask` | 0 | 50 Hz | orta | durum makinesi, komut kuyruğu, manevra hedefleri |
| `commTask` | 0 | olay | 2 | Wi-Fi SoftAP, ESP-NOW (paket doğrulama → komut kuyruğu), HTTP/WebSocket sunucusu (çekirdek 0, öncelik 2) |
| `telemetryTask` | 0 | 20 Hz (şartname min 1 Hz) | 1 | Snapshot kopyası → WebSocket ikili mesaj |

ESP-IDF Wi-Fi, lwIP (tcpip) ve esp_timer görevleri de çekirdek 0'da (Arduino sdkconfig). Çekirdek 1'de yalnız `controlTask` (en yüksek öncelik) ve Arduino'nun olay görevi (`CONFIG_ARDUINO_EVENT_RUNNING_CORE=1`, öncelik controlTask'tan düşük, yalnız bağlantı olaylarında kısa çalışır) var.

## Kesin kurallar
1. `controlTask` beklemez: Serial, delay, malloc, Wi-Fi/ESP-NOW/WebSocket çağrısı yok. Bir adım < 2 ms; ölçümden PWM'e gecikme < 10 ms.
2. I2C (MPU6050) yalnız `controlTask` içinden okunur.
3. Çekirdekler arası veri yalnız iki yapı ile:
   - `Setpoint` (supervisor → control): mod, v_cmd, ω_cmd, hedef tipi (tut/hareket/dönüş/rota), motor_enable.
   - `Snapshot` (control → telemetry/supervisor): t, θ, θ̇, ham ivme, x, v, ψ, uL, uR, pil V, mod, düştü bayrağı.
   - Kopyalama `portENTER_CRITICAL(&mux)` içinde, kısa memcpy. Kuyruk yalnız komutlar için.
4. Arduino `loop()` boş (`vTaskDelete(NULL)` veya uzun delay); görevler `xTaskCreatePinnedToCore` ile.
5. Watchdog: `controlTask` her adımda besler; kaçırırsa motorlar kapanır.
6. Kazançlar ve pin numaraları yalnız `config.h`'de. Kalibrasyon değerleri (gyro ofseti, dik açı) NVS'de.

## Durum makinesi (supervisorTask)
| Durum | Motor | Giriş | Çıkış |
|---|---|---|---|
| KALIBRASYON | kapalı | açılış | 2 s hareketsiz → gyro ofseti alındı |
| BEKLEME | kapalı | kalibrasyon bitti / düştü / acil stop bırakıldı | robot elle dik tutulur, 0,5 s boyunca \|θ\| < 5° (`adim7`: kendiliğinden, ~0,2 s boyunca < 8° ve < 20°/s) |
| DENGE_TUT | açık | denge başladı / manevra bitti / DUR komutu | komut geldi |
| HAREKET | açık | İLERİ/GERİ (±0,5 m) | hedefe varıldı → DENGE_TUT |
| DONUS | açık | SOL/SAĞ (±90°) | açıya varıldı → DENGE_TUT |
| YANASMA | açık | SARJA_GIT komutu / yaklaşma bölgesine gelindi | IR hizalandı, temas oldu → SARJ |
| SARJ | kapalı (dock'a yaslanmış) | stabil temas | kullanıcı yeniden başlatır |
| DUSTU | kapalı | \|θ\| > 45° | robot kaldırılır → BEKLEME |
| ACIL_STOP | kapalı | buton / telefon | bırakılınca → BEKLEME |

- DUSTU ve ACIL_STOP'a geçişi `controlTask` da anında yapar (20 ms beklemez).
- Manevra sürerken gelen komut: DUR her zaman kabul edilir; diğerleri kuyruğa alınır ya da reddedilir (karar: ekip). Tepki ≤ 2 s (şartname).
- Eldiven susarsa robot DENGE_TUT'ta kalır, durmaz.

## Eldiven → robot (ESP-NOW)
Biçim eldiven ekibinin deposundan: `github.com/silaklc/eldiven-alici` (24.12).
```c
typedef struct __attribute__((packed)) {
  uint8_t  komut;   // 0 DUR, 1 ILERI, 2 GERI, 3 SOL, 4 SAG
  uint8_t  sayac;   // sıra sayacı (robot kullanmıyor)
} Paket;
```
- Eldiven sabit adrese gönderir: `02:C1:D7:00:00:01`. Robot bu adresi STA arayüzüne yazar (`GLOVE_RX_MAC`); AP telefon için ayrı kalır. Aynı anda bu adresle ikinci bir alıcı çalışmamalı.
- Kanal 1 (`WIFI_CHANNEL`). Eldiven kodunda kanal seçilmediği varsayıldı. `// DOGRULA:`
- Eldiven komut değişince hemen (3 tekrar), sabitken 10 Hz gönderir. Robot yalnız komut **değişince** hareket başlatır.
- 500 ms paket gelmezse DUR. Bağlantı (yeniden) kurulunca önce DUR görülmeden hareket komutu kabul edilmez.
- ILERI/GERI `GLOVE_MOVE_M`, SOL/SAG `GLOVE_TURN_DEG`. Hareket sürerken DUR: yumuşak durur; başka yön: önce durur, sonra yenisi başlar.
- Eldiven dengeyi açmaz; denge kapalıyken komut reddedilir.

## Robot → telefon (Wi-Fi SoftAP + WebSocket)
Robot kendi erişim noktasını açar (`WIFI_SSID` / `WIFI_PASS`, kanal `WIFI_CHANNEL`; ev modemi kullanılmaz). Telefon bağlanır, `http://192.168.4.1` basit bir izleme sayfası verir; uygulama `ws://192.168.4.1/ws` adresine bağlanır. BLE yerine Wi-Fi seçildi: ESP-NOW zaten Wi-Fi radyosunda, BLE eklenince radyo zaman paylaşımına girer (`docs/06`, 30.11 ve 24.12).

Robot → telefon, 20 Hz, ikili, little-endian, 27 bayt (tip 1):
| Bayt | Alan | Tip | Birim |
|---|---|---|---|
| 0 | tip | uint8 | 1 = durum |
| 1 | sürüm | uint8 | 1 |
| 2 | sıra | uint16 | |
| 4 | zaman | uint32 | ms |
| 8 | eğim θ | int16 | 0,01° |
| 10 | eğim hızı θ̇ | int16 | 0,1 °/s |
| 12 | ham ivme ileri | int16 | mg |
| 14 | ham ivme yukarı | int16 | mg |
| 16 | hız v | int16 | mm/s |
| 18 | sapma ψ | int16 | 0,1° |
| 20 | durum | uint8 | 0 KALIBRASYON, 1 BEKLEME, 2 DENGE_TUT, 3 HAREKET, 4 DONUS, 5 YANASMA, 6 SARJ, 7 DUSTU, 8 ACIL_STOP, 9 TEST |
| 21 | hareket | uint8 | 0 yok, 1 statik denge, 2 hareket, 3 dönüş, 4 toparlanma |
| 22 | yön | uint8 | 0 yok, 1 ileri, 2 geri, 3 sol, 4 sağ |
| 23 | pil | uint16 | mV |
| 25 | şarj | uint8 | 0/1 |
| 26 | bayraklar | uint8 | b0 düştü, b1 acil, b2 düşük pil, b3 IMU hatası, b4 pil ölçümü yok, b5 denge açık, b6 eldiven bağlı, b7 watchdog |

Telefon → robot (metin): `acil` (motorlar kapanır, B/T reddedilir), `birak`, `ileri <cm>` / `geri <cm>` (2–100), `sol <derece>` / `sag <derece>` (5–180), `dur`. Telefondan başlatılan hareket sürerken `PHONE_LINK_TIMEOUT_MS` boyunca mesaj gelmezse robot durur. Hareket komutları uygulamadaki sürüş ve testler içindir (25.12) ve yalnız robot dengedeyken çalışır; şartnamenin eldiven testlerinde (Ö2, Ö5) hareket yalnız eldivenden verilir. Biçim telefon ekibiyle (Bilgisayar) ortak; robot tarafı belirler.

## Kablosuz yazılım yükleme (25.12)
`python3 tools/wifi_yukle.py` derler, bilgisayar robotun Wi-Fi'ına geçince `POST /guncelle` ile yükler (başlık `X-Sifre` = `OTA_PASS`), sonra `GET /surum` ile doğru yazılımın çalıştığını denetler.
- Yalnız motorlar kapalıyken (BEKLE / DUSTU) kabul edilir. Yazma başlayınca kart her durumda yeniden başlar.
- Yeni yazılım diğer bölüme yazılır; çalışan silinmez. İlk açılışta `OTA_CONFIRM_MS` (10 s) boyunca motorlar kilitlidir, sonra yazılım kalıcı olur. Bu süre dolmadan kart çöker ya da kapanırsa eski yazılıma döner.
- Onay flash'a yazar ve kontrol döngüsünü duraklatır; bu yüzden denge açıkken yapılmaz (`commUpdateBegin` / `commUpdateEnd`).

## MPU6050 ayarları
| Kayıt | Değer |
|---|---|
| PWR_MGMT_1 | saat kaynağı gyro X |
| SMPLRT_DIV | 4 → 200 Hz |
| CONFIG (DLPF_CFG) | 3 → 42–44 Hz, ~5 ms gecikme |
| GYRO_CONFIG | ±500 °/s |
| ACCEL_CONFIG | ±4 g |
| INT_ENABLE | DATA_RDY |
I2C 400 kHz; 14 baytlık blok okuma (ACCEL_XOUT_H'den). Eksen yönleri montaja göre `config.h`'de işaret/eksen eşlemesiyle düzeltilir.

## PWM ve enkoder
- PWM: LEDC, 5 kHz (21.12.2026 ölçümü; 20 kHz'te IBT-2 kaybı büyük), 10 bit.
- PCNT: her motor için bir birim, A/B quadrature (4x), glitch filtresi ~1 µs, taşmayı 32 bit sayaçla izle.
