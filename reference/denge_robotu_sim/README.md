# Denge Robotu – Simulink Simülasyonu ve 3B Görselleştirme

YTÜ EEF ÇDTP iki tekerlekli ilaç taşıma robotu için dinamik model, denetleyici, test senaryoları ve 3B animasyon.
**Donanım (30.11.2026):** 2 × JGB37-520 12V 1000 RPM enkoderli motor, Ø65 mm teker, 3S Li-ion, 15 A çift motor sürücü. Parametreler bu donanıma göre güncellendi; motor ölçülünce `robot_params.m` içindeki motor bloğu yeniden düzenlenmeli ve `run_all_tests` tekrar koşulmalı.

Gereken tek araç kutusu **Simulink**; `'motor','matlab'` seçeneğiyle Simulink olmadan da çalışır. MATLAB R2019b veya üstü önerilir.

## Hızlı başlangıç

```matlab
cd denge_robotu_sim
mass_report(robot_params())          % kütle, CG, atalet tensörleri
build_balance_model                  % denge_robotu.slx'i kurar (bir kez)
R = run_scenario('ileri_1m');        % 1 m ileri: grafik + 3B animasyon
R = run_scenario('gorev', 'hiz', 2); % bütünleşik görev, 2x hızlı
T = run_all_tests                    % 13 test, geçti/kaldı tablosu
```

## Dosyalar

| Dosya | Ne yapar |
| --- | --- |
| `robot_params.m` | Parça tablosu (kütle, boyut, konum) → gövde CG, 3×3 atalet tensörü, teker ve rotor ataletleri, motor modeli. **CAD bitince buradaki tabloyu CAD'in kütle özellikleriyle güncelleyin.** |
| `mass_report.m` | Tüm kütle özelliklerini yazdırır, isteğe bağlı CSV'ye yazar |
| `design_controller.m` | Ayrık LQR (Riccati iterasyonu, araç kutusu gerekmez), sapma PID'i, ileri besleme, yol takip kazançları |
| `plant_dyn.m` | Doğrusal olmayan robot dinamiği (Lagrange, motor, sürtünme, itme bozucusu) |
| `controller_step.m` | ESP32'de koşacak 200 Hz denetleyici: sensör modeli, kestirim, Kanayama yol takibi, LQR, sapma PID'i, doyma |
| `make_scenario.m` | Manevraları ve rotaları referans yörüngesine çevirir |
| `build_balance_model.m` | `denge_robotu.slx`'i programatik kurar |
| `run_scenario.m` | Senaryoyu koşar, şartname ölçütüyle değerlendirir, grafikleri ve 3B animasyonu açar |
| `animate_robot3d.m` | 3B animasyon (parça tablosundan çizilen gövde, dönen tekerler, rota izi, istasyon), MP4 kaydı |
| `run_all_tests.m` | Bütün senaryoları animasyonsuz koşar |
| `pack_for_sim.m` | Simulink blokları için sayısal parametre yapıları |

## Simulink modeli

```
Saat ─────────────────────────────┐
                                  ▼
Hesap gecikmesi ──u──► Robot dinamiği (plant_dyn) ──ż──► Integrator ──z──┬──► log_z, Eğim scope
      ▲                                                                   │
      │                    Örnekleme (ZOH, Ts) ◄──────────────────────────┘
      │                          │
Denetleyici (ESP32, controller_step) ◄── Dijital saat (Ts)
      ├── dbg  ──► log_c
      └── stop ──► Düştü (Stop Simulation)
```

Çözücü ode4, 0,5 ms sabit adım; denetleyici 5 ms (200 Hz) ve bir örnek hesap gecikmeli.
Parametreler çalışma alanından okunur (`PL`, `CT`, `REF`, `Z0`, `Ts`, `Tlog`); `run_scenario` bunları hazırlar.
Modeli elle çalıştırmak isterseniz önce bir kez `run_scenario` çağırın, sonra Simulink'te Run'a basın.

## Senaryolar

| Ad | Ne test eder | Geçme ölçütü |
| --- | --- | --- |
| `statik` | 30 s statik denge, 0,5° IMU montaj hatasıyla | 30 s düşmemek |
| `toparlanma_p10` / `toparlanma_m10` | ±10° başlangıç eğiminden toparlanma | 10 s içinde kalıcı olarak ±1° içinde |
| `ileri_1m` / `geri_1m` | 1 m git, 3 s dur | Son konum 0,8–1,2 m; durunca 1 cm'den az kayma |
| `ileri_05m` / `geri_05m` | Eldiven ileri/geri komutu | Son konum 0,4–0,6 m |
| `sola_90` / `saga_90` | Eldiven dönüş komutu | 90° ± 10° |
| `itme` | Dururken gövdeye 2 N × 0,1 s itme | Düşmemek |
| `kare_1m` | 1 m kenarlı kare: git-dön | Son konum hatası < 10 cm |
| `rota_S` | S rotası (spline takibi) | Son konum hatası < 5 cm |
| `gorev` | Bütünleşik görev: bekle, 1 m, 90°, 0,5 m, bekle, istasyona rota + yavaş yanaşma | İstasyon konumunda < 3 cm |
| `ozel` | Kendi rotanız | Son konum hatası < 5 cm |

Kendi rotanız:

```matlab
run_scenario('ozel', 'waypoints', [0 0; 0.6 0; 1.0 0.5; 1.6 0.5])
run_scenario('ozel', 'segments', {{'bekle',1},{'git',0.5},{'don',-90},{'git',0.3},{'bekle',2}})
```

Parça türleri: `{'bekle',s}`, `{'git',m}` (eksi = geri), `{'don',derece}`, `{'don_mutlak',derece}`, `{'rota',[x y; ...]}`, `{'yanas',m}` (0,08 m/s).

Her senaryoya eklenebilen seçenekler: `'kutu_g'` (ilaç kutusu kütlesi; denetleyici 35 g'a göre ayarlı kalır), `'Vbatt'`, `'imu_bias'` [°], `'gurultu'`, `'vmax'`, `'hiz'` (animasyon), `'video','dosya.mp4'`, `'kamera','takip'`, `'motor','matlab'`.

## 3B görünüm

Gövde, `robot_params.m`'deki parça tablosundan kutu ve silindirlerle çizilir. Renkler parça grubunu gösterir: gri tahrik, krem şasi, yeşil elektronik, mavi batarya, turuncu yük, sarı istasyon arayüzü. Kırmızı küre gövde ağırlık merkezidir. Tekerlerdeki kırmızı kol dönüşü gösterir. Kesikli çizgi referans rota, mavi çizgi robotun izidir. `gorev` senaryosunda şarj istasyonu da çizilir.

Pencerenin altındaki kontroller simülasyonu yeniden koşturmadan oynatır: **Baştan oynat** (R tuşu), **Duraklat/Devam** (boşluk), hız seçimi (0,25x–4x), zaman çubuğu (sürükle) ve sol/sağ ok (0,5 s geri/ileri). Animasyon arka planda çalıştığı için komut satırı serbest kalır. Pencereyi kapattıysan `animate_robot3d` yazman yeterli: son senaryonun sonucu çalışma alanında hep `R` adıyla durur.

## Modelin sınırları

- Yunuslama (pitch) ve sapma (yaw) modelleniyor; yuvarlanma (roll), teker kayması, redüktör boşluğu ve motor endüktansı yok.
- İstasyonla temas modellenmiyor; yanaşma istasyonun 6 cm önünde (aks konumu) duruyor.
- Robot 60°'yi geçerse simülasyon durur; yere çarpma modellenmiyor.
- Motor parametreleri tahmin. Motor gelince sargı direnci, boşta hız/akım ve mekanik zaman sabiti ölçülüp `robot_params.m`'de güncellenmeli.
- Gürültü değerleri: eğim 0,1°, gyro 0,5°/s (1σ), gyro z ofseti 0,3°/s.

## Doğrulama

Bu paket MATLAB'da çalıştırılmadan hazırlandı. Aynı bitki, denetleyici ve referans kodu satır satır Python'a çevrilip bütün senaryolar koşuldu: 13 senaryonun 13'ü geçti; sonuçlar `dogrulama/` klasöründe. Simulink'te ilk çalıştırmada bir hata çıkarsa `'motor','matlab'` ile aynı modeli Simulink'siz koşabilirsiniz.
