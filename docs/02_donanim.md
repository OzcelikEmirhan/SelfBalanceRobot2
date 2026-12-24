# 02 – Donanım

Durum: 30.11.2026 itibarıyla parçalar alındı. Değerlerin çoğu satıcı/benzer ürün verisinden tahmin; "ÖLÇ" yazanlar ölçülüp bu dosya güncellenmeli.

## Seçilen parçalar
| Parça | Model | Not |
|---|---|---|
| Mikrodenetleyici | ESP32-WROOM-32D DevKit | 2 çekirdek, PCNT, MCPWM/LEDC, ESP-NOW + BLE |
| IMU | MPU6050 (I2C), GY-521 | Ayar: 04_yazilim_mimarisi.md. WHO_AM_I = 0x72 (kopya çip, kayıtlar aynı; 21.12.2026). Eksenler: +X yukarı, +Z ileri, +Y sağa; eşleme `config.h` |
| Motor ×2 | JGB37-520 12 V 1000 RPM, Hall enkoderli (Robotistan, ürün kodu 24149) | Ayrıntı aşağıda |
| Motor sürücü ×2 | IBT-2 (BTS7960 yarım köprü ×2), her motora bir kart (~50 × 50 × 43 mm, ~65 g) | 20.12.2026'da TB6612'nin yerine. 6–27 V, akım payı çok büyük; girişler RPWM, LPWM, R_EN, L_EN; kart VCC'si 3,3 V (74HC244 tampon). PWM ≤ 25 kHz; 5 kHz kullanılıyor (21.12.2026: anahtarlama kaybı sol kart ~3,5 µs, sağ kart ~6,5 µs / periyot) |
| Pil | 3S Li-ion, BMS'li | 12,6 V dolu, ~10,8 V yükte, ~9,6 V boş kabul |
| Teker | Ø65 mm, 6 mm altıgen kaplin (Robotistan) | |

Seçim gerekçesi ve elenen seçenekler: 06_karar_kaydi.md.

## Motor: JGB37-520 12 V 1000 RPM
Satıcı sayfasında tork/akım yok. Kullanılan veri (CHIHAI GM37-520 12 V tablosu, 1:10):
| Büyüklük | Değer | Durum |
|---|---|---|
| Redüktör oranı | 1:10 (1000 RPM) | ÖLÇ: enkoder sayımı ile |
| Boşta hız / akım @12 V | 960 rpm / ≤0,16 A | ÖLÇ |
| Kilitli tork / akım @12 V | 2 kg·cm (0,196 N·m) / ≤3,5 A | Karamsar veri: 1,6 kg·cm, 2,4 A |
| Sargı direnci R | ≈ 3,4 Ω (12 V / 3,5 A) | ÖLÇ: multimetre |
| Zemk sabiti Ke (çıkışta) | ≈ 0,114 V·s/rad | ÖLÇ: boşta hız + akım |
| Tork sabiti Kt (çıkışta, verim dahil) | ≈ 0,056 N·m/A | |
| Ölü bölge | ≈ 0,55 V | ÖLÇ |
| Rotor ataleti Jm | ≈ 2×10⁻⁶ kg·m² (tahmin) → tekerde Jr = Jm·N² ≈ 2×10⁻⁴ | ÖLÇ: zaman sabiti |
| Enkoder | 11 PPR motor milinde, A/B Hall → 11 × 4 × 10 = **440 sayım/teker turu** → 0,46 mm/sayım (Ø65) | ÖLÇ |
| Mekanik | Redüktör Ø37 mm, 6 mm D-mil, mil motor merkezinden **7 mm kaçık**, 31 mm çaplı daire üzerinde 6 × M3 | Boyu ÖLÇ |
| Kütle | ≈ 170–175 g | |
| Enkoder beslemesi | Ayrı 3,3 V veya 5 V. **ESP32 için 3,3 V kullan.** Enkoder VCC'ye 12 V verme. | |

Kablo renkleri motora göre değişebilir; tipik: kırmızı/beyaz motor uçları, mavi enkoder VCC, siyah enkoder GND, sarı A, yeşil B. **Takmadan önce multimetre ile doğrula.**

Akım: sınırsız durumda ±10° toparlanmada anlık ~3,1 A, hareket sırasında < 0,85 A, dururken < 0,3 A (simülasyon). Yazılımda 2,0 A akım sınırı konur (config.h `I_LIM`); bu sınırla simülasyonda tüm testler geçti (en büyük toparlanma açısı 43°, itme 0,26 N·s). DRV8833 kullanılamaz: besleme üst sınırı 10,8 V, 3S dolu pil 12,6 V.

IBT-2'nin iç direnci ~0,02 Ω (TB6612'de ~0,5 Ω idi); motor R ölçülünce kazançlar yeniden hesaplanmalı. İki kart ~130 g ekler: yerleşim kesinleşince kütle ve AM ile kazançları yeniden hesapla.

## Pin haritası (ESP32-WROOM-32D)
| İşlev | GPIO | Not |
|---|---|---|
| MPU6050 SDA / SCL | 21 / 22 | 400 kHz |
| MPU6050 INT | 23 | veri-hazır kesmesi |
| Sol enkoder A / B | 25 / 26 | PCNT birim 0 |
| Sağ enkoder A / B | 18 / 19 | PCNT birim 1 |
| IBT-2 #1 (sol) RPWM / LPWM / EN | 27 / 14 / 13 | EN = R_EN + L_EN birleşik, 10 kΩ ile GND'ye |
| IBT-2 #2 (sağ) RPWM / LPWM / EN | 4 / 16 / 17 | aynı |
| Pil gerilimi | 34 | ADC1; 100 kΩ / 27 kΩ bölücü (12,6 V → 2,68 V) |
| İstasyon teması | 39 | ADC1; şarj pedi + → 100 kΩ / 27 kΩ |
| Acil stop algısı | 36 | ADC1; VM → 100 kΩ / 33 kΩ, analog okunur |
| IR alıcılar sol / sağ | 32 / 35 | RMT ile okunur |
| Boş | 33 | |

Kullanma: 6–11 (flash), 0, 2, 5, 12, 15 (strap; özellikle 12), 1 ve 3 (USB seri). ADC2 pinleri Wi-Fi açıkken analog okuma yapamaz.

IBT-2'nin VCC ucu 3,3 V'a bağlanır (5 V'ta tampon çip 3,3 V sinyali güvenilir okumaz). B+'ya 3S (acil stop ve sigortadan sonra), B+–B− arasına kartın yanına 470 µF / 25 V elektrolitik kondansatör. Bağlantı şeması: 'Denge robotu bağlantı şeması' sayfası.

## Güç ve güvenlik (elektrik ekibiyle birlikte)
- 3S paket BMS'li olmalı. Motor hattında gecikmeli sigorta ya da PTC (iki motor aynı anda ~3 A çekebilir → ~6 A anlık).
- Erişilebilir acil stop / ana anahtar: motor gücünü fiziksel olarak keser.
- ESP32 için 3S → 5 V buck regülatör; enkoderler 3,3 V'tan (DevKit regülatörü). MPU6050 (GY-521) VCC 24.12'den beri 5 V'tan (VIN): 3,3 V'tan beslenince motor akımında MPU kendini sıfırlıyordu. Kartın LDO'su 3,3 V yapar, pull-up'lar 3,3 V'ta (DOGRULA: SDA boşta ~3,3 V ölçülecek).
- Şarj durum bilgisi (CHG/STAT) ESP32'nin bir girişine de bağlanırsa telefona "şarj oluyor" gönderilebilir.

## Mekanik özet (CAD ile güncellenecek)
- Ağırlık merkezi aksın üstünde; hedef l ≈ 40 mm, gövde ≈ 0,94 kg (tekerlerle 1,02 kg). Kutu tepsisinin tabanı aks üstü 100–120 mm, pil alt katta (≈ 50 mm).
- İz genişliği: iki motor sırt sırta + teker; motor boyu ölçülünce kesinleşecek (~200 mm varsayıldı).
- IMU orta düzlemde, aks üstü ≈ 70 mm (60–100 mm), rijit plakaya vidalı (ivmeölçer hatası en az; 07.12.2026 analizi).
- Motor gövdesi çıkış milinin 7 mm üstünde (zemin açıklığı). Ayrıntı: 07.12.2026 'JGB37 sistem dinamiği ve optimum parametreler' dokümanı.
- İlaç kutusu üst katta duvarlı yuvada (≥ 20 mm duvar).
