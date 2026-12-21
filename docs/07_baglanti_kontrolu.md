# 07 – Bağlantı kontrolü ve ilk çalıştırma

Kablolama bitti ama doğrulanmadı. Bu adımları sırayla yap; bir adım tutmazsa durup düzelt. Multimetre konumları: bip (süreklilik), Ω, diyot, DC V.

## A. Enerjisiz kontrol (pil ayrık, USB takılı değil)

### A1. Kısa devre yok
| Ölçüm (bip) | Beklenen |
|---|---|
| Pil hattı (sigortadan sonra) ↔ GND | ötmez (birkaç kΩ ya da yüksek) |
| VM (acil stoptan sonra) ↔ GND | ötmez |
| Buck OUT+ ↔ GND | ötmez |
| ESP32 3V3 ↔ GND | ötmez (düşük kΩ normal) |
| ESP32 VIN ↔ GND | ötmez |
| Her IBT-2 B+ ↔ B− | ötmez |
| Her IBT-2 M+ ↔ M− | birkaç Ω (motor sargısı), bip ötebilir; normal |

### A2. Ortak GND
Bip: ESP32 GND ↔ pil P− ↔ buck IN− ↔ buck OUT− ↔ iki IBT-2 B− ↔ iki IBT-2 header GND ↔ MPU GND ↔ iki enkoder siyah ↔ iki TSOP GND. Hepsi birbiriyle öter.

### A3. 3,3 V hattı
Bip: ESP32 3V3 ↔ MPU VCC ↔ iki enkoder mavi ↔ iki IBT-2 VCC ↔ TSOP VS (araya 100 Ω varsa ~100 Ω). Hepsi öter. **IBT-2 VCC hiçbir yerde 5 V'a ya da pile bağlı olmamalı.**

### A4. Sinyaller (ESP32 pini ↔ karşı uç, bip öter)
| ESP32 | Karşı uç |
|---|---|
| 21 / 22 / 23 | MPU SDA / SCL / INT |
| 25 / 26 | Sol motor sarı / yeşil |
| 18 / 19 | Sağ motor sarı / yeşil |
| 27 / 14 / 13 | Sol IBT-2 RPWM / LPWM / R_EN |
| 4 / 16 / 17 | Sağ IBT-2 RPWM / LPWM / R_EN |
| 32 / 35 | Sol / sağ TSOP OUT |
| 39 | İstasyon bölücüsünün orta noktası |
| 34 | Pil bölücüsünün orta noktası (takılıysa) |
| 36 | Acil stop bölücüsünün orta noktası (takılıysa) |

Komşu pinler arasında bip ötmemeli. Özellikle ESP32'nin yan yana pinlerinde lehim köprüsü olmasın.

### A5. IBT-2 EN
Her kartta: R_EN ↔ L_EN öter. R_EN ↔ GND ~10 kΩ. R_EN ↔ VCC, R_IS, L_IS ötmez.

### A6. Enkoder kablosu
Kırmızı ↔ beyaz birkaç Ω (motor). Diyot konumunda kırmızı prob siyaha, siyah prob maviye: bir değer (0,4–1,5). Ters: OL.

## B. Yalnız USB ile (pil ayrık)
1. ESP32'yi USB'ye tak. Kart ısınmamalı. ESP32 3V3 ↔ GND ≈ 3,3 V.
2. MPU kartının LED'i yanar. İki IBT-2'nin VCC LED'i (varsa) yanar.
3. Boş bir programla seri port açılıyor mu bak (`pio device monitor`).
4. Sonra yazılım adımları: MPU okuma, enkoder sayımı (tekeri elle çevir). Motor bu aşamada dönemez: VM yok.

## C. Pil ile, ESP32 bağlı değilken
1. ESP32'nin VIN kablosunu ayır ya da ESP32'yi soketten çıkar.
2. Pili bağla. Buck OUT ≈ 5,0 V olmalı; değilse trimpotla ayarla.
3. Acil stop basılıyken IBT-2 B+ ≈ 0 V. Bırakınca ≈ pil gerilimi (10–12,6 V).
4. Pili ayır, ESP32'yi bağla.

## D. Pil + ESP32, tekerler havada
1. Acil stop basılı başla. Pil bağlı, USB ayrık (program yüklemek için USB'yi takacaksan önce pili ayır ya da acil stopa bas).
2. Motor test programı: önce EN = 0 iken hiçbir şey dönmemeli. Sonra her motor tek tek, düşük görev oranında (%15–20), ileri ve geri.
3. Kontrol: doğru motor mu döndü, yön doğru mu, enkoder sayısı dönüşle aynı işarette mi artıyor. Ters olanı `config.h`'de (`MOT_*_DIR`, enkoder A/B) düzelt.
4. Bu bitmeden robotu yere koyma.
