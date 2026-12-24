# 06 – Karar kaydı (neden böyle?)

| Tarih | Karar | Neden | Elenen seçenekler |
|---|---|---|---|
| 24.11.2026 | Kontrol: ayrık LQR + ileri besleme, sapma için ayrı PID | Dört durumu modelden hesaplanan kazançlarla birlikte geri besler; kararlılık garantili; ileri besleme 1 m'de aşmayı ~12 cm'den ~3 cm'ye indirdi | Kademeli PID (deneme-yanılma ayarı) |
| 24.11.2026 | Enkoderli motor şart | Enkodersiz robot simülasyonda statikte ±7–23 cm salındı, 1 m harekette düştü; mesafe (0,8–1,2 m), 0,5 m komutları ve yanaşma ölçüm ister | Enkodersiz + voltajdan hız tahmini |
| 24.11.2026 | Kontrol frekansı 200 Hz, gecikme < 10 ms | Kararsız kutup ~9 rad/s; 20 ms gecikmede salınım başlıyor | 100 Hz (çalışır ama pay az) |
| 25.11.2026 | Ağırlık merkezi aksın üstünde, IMU aks hizasında (07.12'de 70 mm'ye taşındı) | Pasif kararlılık ön testi; IMU uzaktaysa sahte ivme | — |
| 29.11.2026 | Pil 3S Li-ion (ekipte mevcut) | — | 2S |
| 29.11.2026 | Motor: JGB37-520 12 V 1000 RPM enkoderli (Robotistan, stokta) | 3S ile tüm testleri geçiyor (±10°'den 0,7 s, ≥40° toparlanma, 1 m'de gerilimin %34'ü) | Motorobit 12 V 80 RPM (hız yetmiyor, 1 m'de düştü); 25GA-370 12 V 200 RPM (teknik olarak en iyi, hiçbir mağazada stokta yok); 6 V 130 RPM (arkasında enkoder yeri yok) |
| 29.11.2026 | Sürücü: 5–35 V 15 A çift kanal | Motor anlık ~3 A çekiyor; TB6612 1,2 A sürekli | TB6612 + yazılım akım sınırı (ucuz ama payı az); L298N (2 V düşüm) |
| 29.11.2026 | Teker Ø65 mm | Hızlı motorla küçük teker daha çok kuvvet ve çözünürlük veriyor | 80, 100 mm |
| 30.11.2026 | ROS2 / micro-ROS yok | Denge ESP32 içinde; micro-ROS ayrı bilgisayar + agent ister, gecikme ve bellek yükü getirir; eldiven ve telefon için ESP-NOW/BLE yeterli | micro-ROS; ROS2 sadece telemetri görselleştirme için ileride dizüstünde opsiyonel |
| 30.11.2026 | FreeRTOS: çekirdek 1 denge, çekirdek 0 iletişim + durum makinesi | Wi-Fi/BLE yığını çekirdek 0'da; denge döngüsü kesintisiz kalır | Tek döngü (loop) |
| 30.11.2026 | Araç zinciri: PlatformIO + Arduino çatısı | Kolay; ESP-IDF sürücülerine erişim var | Saf ESP-IDF |
| 07.12.2026 | LQR ağırlıkları θ 6°, θ̇ 90°/s, u 3 V → K = [−26.76, −26.86, −47.60, −4.392] | Önceki K'nin gecikme payı 6,8 ms; yenisi 27 ms, gerilim titreşimi 0,37 → 0,11 V | Önceki sert K (u 10,8 V) |
| 07.12.2026 | Hareket referansı düz çıkış (flatness) + smoothstep9 profil, vmax 0,4 / amax 0,5 | 1 m'de aşma 5 mm; trapez + basit ileri beslemede 6 cm geri sekme | Trapez + filtreli ivme ileri beslemesi |
| 07.12.2026 | Hız 8 örnek (40 ms) pencereden; CF α 0,995 + referans ivmesi düzeltmesi; IMU aks üstü 70 mm | Kuantalama titreşimi en az; hareket sırasında eğim hatası 2,2° → 0,06° | IMU aks hizasında, 2 örnek ortalama |
| 07.12.2026 | Geometri: Ø65 teker, tepsi aks üstü 100–120 mm, pil alt katta, iz ~200 mm | 168 tasarım × 8 koşul taraması: alçak gövde itmeye en dayanıklı | Uzun gövde (tepsi > 150 mm), üst katta pil |
| 07.12.2026 | Sürücü: TB6612FNG + 2,0 A yazılım akım sınırı (önceki 15 A kart kararının yerine) | Elde DRV8833 vardı (10,8 V sınırı, 3S'e uygun değil); TB6612 ucuz, küçük, 3S'e uygun; 2 A sınırla simülasyonda tüm testler geçti | 15 A DIR+PWM kart (daha çok pay, daha büyük); DRV8833 (gerilim yetmez) |
| 07.12.2026 | Şasi: vidasız ABS v2 (açık ön/arka, alt bağlar, arkadan kayan raflar) | Montaj sırası ve kablo erişimi; v1'de kartlar panel iç yüzünde raflarla çakışıyordu | v1 (kapalı paneller) |
| 20.12.2026 | Sürücü: 2 × IBT-2 (BTS7960), her motora bir kart; pinler kablolar kesişmeyecek şekilde yeniden dağıtıldı (config.h) | Kullanıcı iki IBT-2 buldu; akım payı TB6612'den çok büyük, köprü lehimi yok | 2 × TB6612 kanalları paralel (küçük, ama köprü lehimi ve 2,4 A sürekli sınır) |
| 21.12.2026 | IMU eksen eşlemesi: +X yukarı, +Z ileri, θ̇ = −gy; WHO_AM_I 0x72 kopya çip kabul | Dik → öne eğik ölçümü (az 0,33 → 0,03 g, öne eğilirken gy < 0); veriler düzgün, 200 Hz INT kayıpsız | — |
| 21.12.2026 | Her geliştirme adımı ayrı PlatformIO ortamı (`src/adimlar/`, `pio run -e adimN`) | Eski test programları kaybolmaz, geri dönülebilir | Tek geçici main.cpp |
| 21.12.2026 | Enkoder: ENC_CPR = 440 (4x) doğrulandı; işaret sol +1, sağ −1 (ENC_*_DIR) | Elle 10 tur: sol +4407, sağ −4402 sayım; temiz kuadratur, gürültü yok (sağ kablo düzeltildikten sonra) | — |
| 21.12.2026 | Motor yönü: MOT_L_DIR = −1, MOT_R_DIR = +1 (önceki tahmin +1 / −1 ikisi de tersti) | Tekerler havada %20 ileri/geri, yön enkoderden: sol ham + → geri, sağ ham + → ileri; her komutta yalnız doğru teker döndü | — |
| 21.12.2026 | Ölü bölge motor ve yön başına ayrı (V_DB_*): sol 0,84 V, sağ ileri 1,68 V / geri 1,38 V; telafide durma değeri | Havada rampa ölçümü: sağ motor %13,5–16'da, sol %8'de kalkıyor; mekanik sürtünme bulunamadı (dişli kutusu farkı). Tek V_DEADBAND (0,55 V, tahmin) yetmez | Tek ortak ölü bölge |
| 21.12.2026 | PWM 20 kHz → **5 kHz**; ölü bölge 5 kHz'te: sol 0,24 V, sağ ileri 0,48 / geri 0,36 V (önceki satırdaki 20 kHz değerlerinin yerine) | Aynı ölçüm 5/10/20 kHz'te: kayıp periyot başına sabit süre (sol ~3,5 µs, sağ ~6,5 µs), yani sürücüden; 5 kHz'te iki motor aynı ve doğrusal. 'Sağ dişli sıkı' yorumu yanlıştı. Ses farkı duyulmadı | 10 kHz (sağ/sol farkı kalıyor), 20 kHz (sağ %10'da dönmüyor) |
| 21.12.2026 | Güvenlik (adım 5): eğim kesmesi controlTask'ta aynı adımda, watchdog supervisor'da (çekirdek 0, 15 ms), IMU kaybı 20 ms / 3 ardışık I2C hatası; kesme kilitli, yeniden açma komutla ve \|θ\| < 10° | Test: öne +25,0° ve geriye −25,0°'de ilk aşan adımda EN = 0; dik konumda kilit tuttu; 300 ms takılmada supervisor 15,4 ms'de kesti. Adım en çok 0,83 ms, INT→PWM 0,83 ms (takılma sonrası tek adım 1,25 ms) | Yalnız ESP-IDF görev watchdog'u (5 s, çok yavaş) |
| 21.12.2026 | IMU_TH0_DEG_INIT = −21,9° (tahmin −19°) | 'Z' ölçümü, robot elde dik tutulurken. Gerçek denge noktası 6. adımda kalibre edilip NVS'e yazılacak | — |
| 21.12.2026 | Kütle 1057 g (tartıldı, pil ve kablolar dahil); LQR kazançları (K_*) **değiştirilmedi** | sim_python ile 969 g → 1057 g: K en çok %2 değişiyor (modelin eski K'yı yeniden üretme hatası %3). AM yüksekliği 45–75 mm arasında K_TH en çok %7 değişiyor, bu yüzden AM ölçümü ertelendi | AM salınım testi |
| 21.12.2026 | İlk denge (adım 6): robot dengede kalıyor ama 9–11 Hz, ±2° titreşim, u ±9 V. Gerçek denge noktası θ0 ≈ −18,9° (eski MPU). MPU kartı esniyor → yeni MPU sağlam takılacak, sonra tekrar | Kazanç ×0,5 ve ölü bölge kapalı: genlik değişmedi. Sapma kapalı ya da K_THD ×0,6: daha kötü; K_THD ×0,35: düştü. Gyro sıfırı robot hareketsizken ölçülmeli (yüklemeden sonra elde ölçülünce θ +2° kaydı) | Kazançları düşürmek (işe yaramadı) |
| 21.12.2026 | Yeni MPU (0x72) kasaya düz takıldı: +Z yukarı, +X geri, θ̇ = −gy, sapma gz; θ0 ≈ −1,2° | Eski kart esniyordu. Dik a = (−0,02, 0,01, 1,04), öne eğik ax artıyor | — |
| 21.12.2026 | IMU INT süzgeci: 2 ms içinde gelen ikinci INT yok sayılır (IMU_INT_MIN_US); adım 6'da INT_STATUS (0x3A) DATA_RDY kontrolü | Yeni kablolamada INT 400 Hz geliyordu, yarısında yeni veri yoktu (çift tetik). Süzgeçle 200 Hz, boş okuma 0 | INT'siz zamanlayıcıyla okuma |
| 21.12.2026 | Enkoder PCNT süzgeci 1 → 10 µs (ENC_GLITCH_NS); ESP32'de enkoderlerin GND pini değiştirildi | Sağ A hattında dokunmadan binlerce µs-altı kenar, bir ara dört hat birden kesildi. GND pini değişince iki enkoder temiz (sol +466, sağ −521 / ~1 tur; kablo oynarken sayım sabit). Enkoder 3V3 ucunda 2,9 V ölçüldü (ESP32'de 3,3): bir bağlantıda direnç var, izlenecek | Yalnız yazılım süzgeci (kopmayı çözmez) |
| 21.12.2026 | Sol enkoder motor dönerken bir kez hiç saymadı; kablo yeniden takıldıktan sonra tekrar testi temiz | 3 tur sol ±%20: −2109/+2001, −2134/+2032, −2150/+2046; sağ +2054/−2130 (her biri ~4,6–4,9 tur, 1,5 s). Kopma yeniden çıkarsa 6 pinli motor soketi ve mavi/siyah hat ilk şüpheli | — |
| 21.12.2026 | Yeni MPU ile θ0 = −2,35° (Z, NVS'e yazıldı). İşaret testi geçti (θ>0 → ileri; sola dönüş sapma +) | Dik tutuşta ivmeölçer ortalaması | — |
| 21.12.2026 | Denge titreşimi 7,9 Hz, ±4°; kazanç ×0,5–0,7 ve u süzgeci (8 Hz) gidermedi | Gerilim → gövde ivmesi arasında ~20 ms gecikme ölçüldü (modelde 1–5 ms); kazanç düşünce genlik değil frekans düştü → mekanik boşluk | Kazancı düşürmek, u süzgeci (genliği büyüttü) |
| 24.12.2026 | Tekerler mile gevşekti, sıkıldı: titreşim ±4° → ±0,8° (G 1,0, ~13 Hz), ±0,3° (G 0,7). Konum ±1 mm | Asıl neden teker–mil boşluğuydu. Yüksek akımda hâlâ ara ara I2C hatası (3 adet, adım 5,9 ms) | — |
| 24.12.2026 | Yana yatma kesmesi ROLL_CUTOFF_DEG 15° | Robot yana düşüp bir teker havada kalınca sapma kontrolü tam güçle döndürdü | — |
| 24.12.2026 | I2C 400 → 200 kHz (I2C_HZ), açılışta ve çalışırken I2C hat kurtarma (9 SCL), MPU açma 3 deneme | Motor çalışınca 1844 I2C hatası, bir açılışta MPU açılmadı. 200 kHz'te adım 1,43 ms (< 2 ms) | Yalnız yazılım (MPU sıfırlanması sürdü) |
| 24.12.2026 | MPU (GY-521) VCC: ESP32 3V3 → 5 V (VIN) | 3,3 V beslemede motor akımıyla MPU iki kez sıfırlandı (PWR_MGMT_1 = 0x40). 5 V'ta 20 s dengede IMU kaybı 0, I2C hatası 0, θ ±0,4–0,5°, konum ±2 cm. DOGRULA: SDA boşta ~3,3 V | Motorlara 100 nF, MPU'ya 10–100 µF (hâlâ önerilir) |
| 24.12.2026 | Denge kazancı G 0,7 (geçici, komutla); P 1,3 belirgin fark yapmadı | G 1,0'da ±0,8°, G 0,7'de ±0,3–0,5° | — |
| 24.12.2026 | Telefon: Wi-Fi SoftAP + WebSocket, eldiven: ESP-NOW; kod ilk depodan (SelfBalanceRobot `comm_wifi`, `comm_espnow`) `src/iletisim/comm.*`'ye taşındı, `adim7` ortamı | İlk deponun 30.11 kararı: BLE radyoyu ESP-NOW ile paylaştırır, RAM yükü; SoftAP'ta kanal robotta. Tüm iletişim görevleri çekirdek 0'da, controlTask'a dokunmuyor; veri Snapshot kopyasından. 200 Hz ayar kaydı taşınmadı (kural 3) | BLE (NimBLE) notify |

## Açık sorular (ekiple / diğer bölümlerle)
- Eldiven paket biçimi ve eşleşme (Elektronik + Biyomedikal)
- WebSocket mesaj biçiminin telefon uygulamasıyla teyidi (Bilgisayar)
- CHG/STAT sinyalinin ESP32'ye bağlanması, istasyon kontak yüksekliği, IR verici tipi/frekansı (Elektrik)
- Manevra sırasında gelen yeni komut: kuyruk mu, red mi?
- Robot istasyondan otomatik ayrılsın mı (şartnamede serbest)?
