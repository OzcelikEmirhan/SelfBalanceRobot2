# 03 – Model ve kontrol

Güncelleme 07.12.2026. Ayrıntılı analiz ve grafikler: "Denge robotu – JGB37 sistem dinamiği ve optimum parametreler" dokümanı (claude.ai artifact NQdQc1eYwrraYPkkhKtosP). Python referans modeli: `reference/sim_python/` (bal.py, loop.py, evalr.py). Kazançlar `config.h`'de.

## Koordinatlar ve durumlar
- x: teker merkezinin kat ettiği yol [m], ẋ: hız
- θ: gövde eğimi, **öne eğilme pozitif** [rad], θ̇
- ψ: sapma (yaw) açısı, sola pozitif [rad]
- α: tekerin gövdeye göre açısı. **Enkoder α'yı ölçer**, x'i değil: x = r·(α + θ)

## Doğrusal olmayan model (Lagrange)
```
M11 = mb + 2mw + 2(Iw + Jr)/r²
M12 = mb·l·cosθ − 2Jr/r
M22 = Ib + mb·l² + 2Jr
[M11 M12; M12 M22]·[ẍ; θ̈] = [τ/r + mb·l·sinθ·θ̇²;  −τ + mb·g·l·sinθ]
τ = τL + τR,  τi = Kt·ii − τf·sign(α̇i),  ii = (ui − Ke·α̇i)/R
Jψ·ψ̈ = (d/2r)·(τR − τL)
```

## Parametreler (önerilen tasarım; motor verisi tahmin)
| | Değer |
|---|---|
| Gövde kütlesi mb (tekerler hariç) | 0,936 kg (toplam 1,016 kg) |
| AM yüksekliği l | 40,2 mm |
| Gövde ataleti Ib (AM etrafında) | 1,77×10⁻³ kg·m² |
| Teker r / iz d | 32,5 mm / 147 mm (CAD v2.1; analiz 200 mm ile yapıldı, 147 mm ile yeniden doğrulandı) |
| Yansıyan rotor ataleti Jr | 2×10⁻⁴ kg·m² |
| Sapma ataleti Jψ | 8,55×10⁻³ kg·m² |
| R / Ke / Kt / τf | 3,43 Ω / 0,114 V·s/rad / 0,056 N·m/A / 0,009 N·m |
| Pil (açık devre) / iç direnç | 11,1 V (10,0–12,6) / 0,15 Ω |

Doğrusal model (z = [x, ẋ, θ, θ̇], u = ortak gerilim):
```
A = [0 1 0 0; 0 −3.396 −1.997 0.110; 0 0 0 1; 0 54.40 113.87 −1.768]
B = [0; 0.969; 0; −15.52]
```
Açık çevrim kutuplar: 0; −2,31; −12,50; **+9,64 rad/s** (eğim 72 ms'de ikiye katlanır).

## Denge: ayrık LQR (Ts = 5 ms, 200 Hz)
Bryson ağırlıkları: x 0,10 m; ẋ 0,25 m/s; θ 6°; θ̇ 90°/s; **u 3 V**.
```
u0 = −K·[x̂ − x_r,  v̂ − v_r,  θ̂ − θ_r,  ω_gyro − θ̇_r] + u_ff
K  = [−26.76, −26.86, −47.60, −4.392]
```
Kapalı çevrim kutuplar: −32,2; −14,9; −1,91 ± 1,14j rad/s. Gecikme payı 26,8 ms (1 ms nominal gecikmenin üstüne); kazançlar 0,25–14 katı arasında kararlı.
Önceki K = [−73.4, −72.0, −148.4, −13.94] (u 10,8 V) gecikme payı yalnız 6,8 ms → kullanılmaz. Robot gerçekte fazla yumuşaksa u ağırlığı 5 V'a çıkarılabilir (MATLAB/Python ile yeniden hesapla).
İşaret kontrolü: robot öne eğilince (θ > 0) u0 > 0 olmalı, tekerler öne dönmeli.

## Hareket referansı: düz çıkış (flatness)
Düz çıkış y (durgunken y = x) ve türevleri y1..y4'ten:
```
x_r = y − 0.01221·y2      v_r = y1 − 0.01221·y3     (24.12 düzeltme: y3/y4 yazıyordu)
θ_r = 0.1957·y2           θ̇_r = 0.1957·y3
u_ff = 3.505·y1 + 1.436·y2 − 0.0651·y3 − 0.01261·y4
```
Profil: hız 0 → vm → 0, rampalar s(τ) = 126τ⁵ − 420τ⁶ + 540τ⁷ − 315τ⁸ + 70τ⁹ (τ = t/Ta), Ta = 2,461·vm/amax, sabit hız süresi Tc = d/vm − Ta. Kısa mesafede vm = min(vmax, √(d·amax/2,461)).
- y1 = vm·[s(τ1) − s(τ2)], y2 = vm/Ta·[s′(τ1) − s′(τ2)], y3 = vm/Ta²·[s″…], y4 = vm/Ta³·[s‴…]; τ1 = t/Ta, τ2 = (t − Ta − Tc)/Ta; [0,1] dışında s = sınır değer, türevler 0.
- y = ∫y1 dt (her adımda topla ya da kapalı formül).
- Öneri: vmax 0,4 m/s, amax 0,5 m/s² → 1 m: 4,5 s, 0,5 m: 3,1 s. Üst sınır amax 1,2 m/s².
- Rota takibinde (Kanayama, yanaşma ≤ 0,1 m/s) basit ileri besleme: θ_ff = 0.1957·a_f, u_ff = 3.505·v + 1.436·a_f (a_f: 0,15 s süzülmüş ivme).

## Sapma (yaw): PID, uL = u0 − Δ, uR = u0 + Δ
```
ψ_cmd += ω_cmd·Ts ;  ψ_cmd, ψ̂'ten en fazla ±0,5 rad uzaklaşabilir
Δ = Kp·(ψ_cmd − ψ̂) + Kd·(ω_cmd − gz) + Ki·∫(ψ_cmd − ψ̂),  ∫ sınırı ±0,2 rad·s
Kp = 13.56, Kd = 1.55, Ki = 27.1   (ωn = 15 rad/s, ζ = 1; CAD v2.1 kütle/atalet ve 147 mm iz ile. 200 mm iz için 19.15 / 2.20 / 38.3 idi)
```
90° dönüş, 1 s kübik referansla 0,9 s'de 2° içine oturur; akım < 0,6 A.

## Kestirim
- Eğim: θ̂ = 0,995·(θ̂ + ω_gyro·Ts) + 0,005·θ_acc, θ_acc = atan2(−(f_x − ÿ_ref), f_z) (ivmeölçer işaretleri montaja göre). ÿ_ref = y2 (hareket yoksa 0). Gyro ofseti açılışta 2 s; "dik" açı dengede kalibre edilir (1,5° hata → 1 m'de 4 cm kısa durma).
- IMU aks üstü ~70 mm, orta düzlemde, rijit.
- Konum: x̂ = r·(ᾱ + θ̂), ᾱ = iki enkoderin ortalaması.
- Hız: v̂ = (x̂[k] − x̂[k−8]) / (8·Ts) (40 ms pencere; 1 örnekte titreşim 2 V rms).
- Sapma: ψ̂ = 0,98·(ψ̂ + gz·Ts) + 0,02·ψ_enc, ψ_enc = r·(αR − αL)/d.

## Motor komutu
1. Ölü bölge telafisi: u += V_db·clip(u/0,1, −1, 1). **V_db ölçülmeli** (tahmin 0,55 V); yanlışsa yerinde ±2,5 cm salınım.
2. Doyma: |u| ≤ 0,98·V_pil (ölçülen, 50 ms süzülmüş).
3. Akım sınırı uygulanır (config.h `I_LIM`), sonra PWM görev oranı = |u| / V_pil; yön IBT-2 RPWM/LPWM ile (u > 0: RPWM = görev oranı, LPWM = 0). PWM 5 kHz (21.12.2026; ölü bölge ölçümü, `docs/06`).
4. |θ̂| > 45° → motorlar kapalı (DUSTU).

## Simülasyon sonuçları (önerilen tasarım, nominal)
- +10°'den toparlanma 0,38 s; tepe akım 2,4 A; toparlanabilen en büyük eğim 53°
- Statik: θ rms 0,12°, konum salınımı 9 mm, gerilim titreşimi 0,11 V rms
- 1 m: son konum 1,004 m, aşma 5 mm, en büyük eğim 6°, gerilimin %24'ü
- İtme dayanımı (tepsi hizasında): 0,35 N·s; 8 koşulun en kötüsünde 0,24 N·s
- 8 koşulun 7'sinde tüm senaryolar geçti; zayıf motor + yanlış ölü bölge tahmininde 5 cm salınım (doğru ölü bölgeyle geçiyor)

**Motor parametreleri ve CAD kütle özellikleri gelince K, düz çıkış katsayıları ve sapma kazançları yeniden hesaplanmalı.**

## CAD v2.1 ile doğrulama (07.12.2026)
CAD'den çıkarılan değerler: gövde 851 g (35 g kutuyla), AM aks üstü 40,5 mm ve 2,5 mm önde, Ib = 1,71×10⁻³ kg·m², teker 22 g, iz 147 mm. TB6612 iç direnci (+0,5 Ω) ve 2,0 A akım sınırı dahil. Mevcut LQR kazançları (K) değişmeden geçerli: CAD'e göre yeniden hesaplanan K en çok %3 farklı. 8 koşuldan 7'si geçti; kalan "zayıf motor + boş pil" önceki analizdeki gibi ölü bölge yanlışken statik ±3 cm salınım. Kutu 0 / 150 g iken denge açısı −0,7° / +1,4° kayar → 1 m testinde +25 / −38 mm. Ayrıntı: CAD paketindeki KONTROL_RAPORU.md.

Öneri: "dik açı" kalibrasyonunu kutu takılıyken yap; ileride dururken ortalama motor gerilimini sıfıra çeken yavaş bir dik açı düzeltmesi (τ ≈ 10 s) eklenirse kutu kütlesinden bağımsız olur.
