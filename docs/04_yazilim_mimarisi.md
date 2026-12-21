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
  comm_espnow.*       eldiven alıcısı
  comm_ble.*          telefon telemetrisi
  shared.*            Setpoint / Snapshot yapıları ve kilitleri
test/                 masa testleri (PlatformIO unit test veya seri komutlar)
```

## Görevler (FreeRTOS)
| Görev | Çekirdek | Hız | Öncelik | İş |
|---|---|---|---|---|
| `controlTask` | 1 | 200 Hz, MPU6050 INT tetikler (yedek: esp_timer) | en yüksek (configMAX_PRIORITIES−1) | IMU oku → filtre → enkoder → kestirim → LQR + FF + sapma → PWM; güvenlik kesmesi |
| `supervisorTask` | 0 | 50 Hz | orta | durum makinesi, komut kuyruğu, manevra hedefleri |
| `commTask` | 0 | olay | orta | ESP-NOW paket doğrulama → komut kuyruğu; BLE bağlantı yönetimi |
| `telemetryTask` | 0 | 10–20 Hz (şartname min 1 Hz) | düşük | Snapshot → BLE notify |

## Kesin kurallar
1. `controlTask` beklemez: Serial, delay, malloc, Wi-Fi/BLE çağrısı yok. Bir adım < 2 ms; ölçümden PWM'e gecikme < 10 ms.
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
| BEKLEME | kapalı | kalibrasyon bitti / düştü / acil stop bırakıldı | robot elle dik tutulur, 0,5 s boyunca \|θ\| < 5° |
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
```c
typedef struct __attribute__((packed)) {
  uint8_t  magic;   // 0xA5
  uint8_t  seq;     // her yeni komutta +1
  uint8_t  cmd;     // 0 DUR, 1 ILERI, 2 GERI, 3 SOL, 4 SAG, 5 SARJA_GIT
  uint8_t  crc;     // basit XOR veya CRC-8
} GloveMsg;
```
Aynı seq ikinci kez işlenmez (eldiven aynı komutu tekrar gönderebilir). Robot, eldivenin MAC adresiyle eşleşir (pairing). Paket biçimi eldiven ekibiyle (Elektronik/Biyomedikal) ortak sabitlenecek.

## Robot → telefon (BLE)
GATT servisi, notify karakteristiği, 10–20 Hz (şartname en az 1 Hz, kopma ≤ 2 s):
| Alan | Tip | Birim |
|---|---|---|
| eğim θ | int16 | 0,01° |
| eğim hızı θ̇ | int16 | 0,1 °/s |
| ham ivme ax, az | int16 | mg |
| hız v | int16 | mm/s |
| sapma ψ | int16 | 0,1° |
| durum (mod) | uint8 | enum yukarıdaki tablo |
| hareket bilgisi | uint8 | statik denge / hareket ediyor / dönüyor / toparlanıyor |
| yön | uint8 | ileri / geri / sol / sağ / yok |
| pil gerilimi | uint16 | mV |
| şarj oluyor | uint8 | CHG/STAT girişinden |
Biçim telefon ekibiyle (Bilgisayar) ortak sabitlenecek. ESP-NOW ve BLE aynı radyoyu paylaşır; bu veri hızlarında sorun yok. Wi-Fi istenirse ESP-NOW ile aynı kanal kullanılmalı.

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
