// config.h - tum pinler, sabitler ve kazanclar burada.
// Kaynak: docs/02_donanim.md, docs/03_model_ve_kontrol.md
// Kazanclar TAHMINI motor verisiyle hesaplandi; motor olculunce yeniden hesapla.
#pragma once

// ---------- Pinler ----------
constexpr int PIN_I2C_SDA   = 21;
constexpr int PIN_I2C_SCL   = 22;
constexpr int PIN_IMU_INT   = 23;   // 20.12: IBT-2 pin duzeni (baglanti semasi, kablolar kesismez)
constexpr int PIN_ENC_L_A   = 25;
constexpr int PIN_ENC_L_B   = 26;
constexpr int PIN_ENC_R_A   = 18;
constexpr int PIN_ENC_R_B   = 19;
// 20.12 Surucu: 2 x IBT-2 (BTS7960), her motora bir kart. Kart VCC = 3.3 V (girisindeki 74HC244 icin).
// Ileri (u > 0): RPWM = gorev orani, LPWM = 0. Geri: tersi. Fren: EN = 1, RPWM = LPWM = 0 (iki alt kol iletimde).
// Serbest (bosta): EN = 0. R_EN ve L_EN kartta birlesik; 10k pull-down: acilista (GPIO14 boot'ta kisa PWM verir) motor kapali.
constexpr int PIN_MOT_L_RPWM = 27;
constexpr int PIN_MOT_L_LPWM = 14;
constexpr int PIN_MOT_L_EN   = 13;  // R_EN + L_EN
constexpr int PIN_MOT_R_RPWM = 4;   // sag motor ters yonde takili: yon isareti yazilimda (MOT_R_DIR)
constexpr int PIN_MOT_R_LPWM = 16;
constexpr int PIN_MOT_R_EN   = 17;  // R_EN + L_EN
constexpr int PIN_VBAT_ADC  = 34;   // 100k / 27k bolucu
constexpr bool VBAT_FITTED  = false;  // DOGRULA: pil bolucusu takili mi? false ise VBAT_NOM kullanilir
constexpr float VBAT_NOM    = 11.1f;  // V, bolucu yokken varsayilan pil gerilimi
constexpr int PIN_IR_L      = 32;   // TSOP OUT, RMT ile oku
constexpr int PIN_IR_R      = 35;   // TSOP OUT, RMT ile oku
// 19.12: yanasma temasi algilama. Sarj pedi (+), diyottan ONCE, 100k / 27k bolucu ile buraya.
// Istasyon gerilimi gelince (> ~10 V) "temas oldu" -> SARJ durumu; pil olcumu (34) bunu ayirt edemez.
constexpr int PIN_DOCK_ADC  = 39;   // VN, ADC1, yalniz giris (yalniz analog okunur)
// Acil stopun NC kontagi motor beslemesine (VM) seri. Durum: VM -> 100k / 33k -> buraya, ANALOG oku
// (birakili 9.9-12.6 V -> 2.46-3.13 V; basili 0 V). Esik ~1.5 V. Dijital okuma 9.9 V'ta sinirda kalir.
constexpr int PIN_ESTOP_ADC = 36;   // VP, ADC1, yalniz giris
constexpr bool ESTOP_FITTED = false;  // DOGRULA: acil stop bolucusu takili mi? false ise algi kapali
constexpr float ESTOP_DIV   = (100.0f + 33.0f) / 33.0f;
constexpr float ESTOP_V_MIN = 6.0f;  // V (VM), altinda "acil stop basili"
// Istasyon IR kodlari (Nano): sol, sag ve orta 'arama' LED'i ayri kod basar. Robot orta kodla istasyonu bulur
// (+-45 derece yaklasma bolgesi), son 15-20 cm'de sol/sag dengesiyle ortalanir.

// ---------- Zamanlama ----------
constexpr float TS         = 0.005f;   // 200 Hz kontrol
constexpr int   SUP_HZ     = 50;
constexpr int   TELEM_HZ   = 20;
constexpr int   PWM_FREQ   = 5000;    // 21.12: 5 kHz secildi (20 kHz'de IBT-2 her periyotta ~3.5-6.5 us kaybediyor -> buyuk olu bolge)
constexpr int   PWM_BITS   = 10;
constexpr int   IMU_INT_MIN_US = 2000;  // 21.12 yeni MPU: INT darbesi cift tetikliyor (400 Hz, yarisi bos). Bu sureden yakin INT yok sayilir
constexpr uint32_t I2C_HZ = 200000;    // 24.12: 400 kHz te motor calisirken I2C hatalari; 15 bayt ~0,9 ms (adim < 2 ms)

// ---------- Mekanik / motor ----------
constexpr float WHEEL_R      = 0.0325f;  // m (Ø65, 24.12 kullanici bildirdi; onceki 0.025). DOGRULA: lastikli cap / 2, 15 cm hareketi cetvelle
constexpr float TRACK_D      = 0.175f;   // m  sasi v3 lastik ortasi-ortasi; DOGRULA: olc
constexpr float ENC_CPR      = 440.0f;   // sayim / teker turu (4x kuadratur). 21.12 olcum, 10 tur: sol +4407, sag -4402
constexpr float ENC_L_DIR    = 1.0f;     // sol: ileri donuste sayim artiyor (olculdu 21.12)
constexpr float ENC_R_DIR    = -1.0f;    // sag: ileri donuste sayim azaliyor, ayna takili (olculdu 21.12)
constexpr int   ENC_GLITCH_NS = 10000;   // PCNT parazit suzgeci (en cok ~12700). 21.12: sag enkoder A hattinda us-alti parazit; gercek kenar >= ~270 us arayla
constexpr float VBAT_DIV     = (100.0f + 27.0f) / 27.0f;
constexpr float V_DROP       = 0.0f;     // BTS7960: sabit dusum yok
constexpr float R_DRV        = 0.02f;    // BTS7960 ust+alt anahtar ~16 mohm (tipik)
constexpr float MOT_L_DIR    = -1.0f;    // olculdu 21.12: ham + (RPWM) sol tekeri GERI ceviriyor
constexpr float MOT_R_DIR    = 1.0f;     // olculdu 21.12: ham + (RPWM) sag tekeri ILERI ceviriyor
constexpr float MOT_R        = 3.4f;     // sargi direnci [ohm]  DOGRULA: olc
constexpr float MOT_KE       = 0.114f;   // zemk sabiti [V*s/rad]. 21.12 iki motor bosta ~81 dev/dk/V -> ~0.118 (akim olculmedi)
constexpr float I_LIM        = 2.0f;     // yazilimsal akim siniri [A]. Surucu (IBT-2) siniri degil; 3 A sigorta iki motoru besler
// Akim siniri: |u - MOT_KE*w_teker| <= (MOT_R + R_DRV) * I_LIM ; w_teker = enkoder hizi [rad/s]
// (simulasyonda 2.0 A ile tum testler gecti: en buyuk toparlanma 43 deg, itme 0.26 N*s)
// Olu bolge (21.12 olcumu, tekerler havada, pil ~12.0 V varsayimi: V = gorev orani * 12.0), teker yonunde.
// Durma gorev orani [%]:      5 kHz        10 kHz       20 kHz
//   sol ileri / geri          2.0 / 2.0    3.5 / 3.5    7.0 / 6.5
//   sag ileri / geri          4.0 / 3.0    7.0 / 6.0    14.0 / 11.5
// Kayip, IBT-2 anahtarlamasinda periyot basina sabit sure (sol ~3.5 us, sag ~6.5 us): frekans dusunce kuculur.
// 5 kHz'te iki motorun hiz egrisi ayni ve dogrusal (~81 dev/dk/V). Telafide DURMA degeri kullanilir.
constexpr float V_DB_L_FWD   = 0.24f;    // V (5 kHz)
constexpr float V_DB_L_BWD   = 0.24f;    // V
constexpr float V_DB_R_FWD   = 0.48f;    // V
constexpr float V_DB_R_BWD   = 0.36f;    // V  (simulasyon 0.55 V varsaymisti)
// 24.12: dar rampa (0,1 V) disli boslugunda ~17 Hz titresimi besliyordu; telafi kapaliyken darbeden sonra 0,4 Hz
// +-1,3 deg sallanma sonmuyordu. Genis rampa (1 V) ikisinin ortasi: sallanma yariya indi, hizli titresim yok.
constexpr bool  DB_ON_INIT     = true;   // olu bolge telafisi (seri 'D')
constexpr float DB_RAMP_V_INIT = 1.0f;   // telafi |u| bu degere kadar dogrusal artar (seri 'R')

// ---------- Durgun mod (24.12): dik ve sakinken motorlar frende; ~15 Hz disli boslugu titresimi olmasin ----------
// Giris: suzulmus egim/konum/hiz esik altinda REST_HOLD_S. Cikis: herhangi bir esik asilinca ayni adimda tam denge.
// DOGRULA: esikler robotta denenecek. Hareket komutu eklenince referans degisimi de uyandirmali.
constexpr bool  REST_ON_INIT     = false;  // seri 'N 0/1'. 24.12: cozmedi (15 s'de 17 uyanma), kapali
constexpr float REST_TAU_S       = 0.2f;
constexpr float REST_HOLD_S      = 0.3f;
constexpr float REST_BLANK_S     = 0.1f;
constexpr float REST_TH_IN_DEG   = 0.8f;
constexpr float REST_TH_OUT_DEG  = 1.5f;
constexpr float REST_THD_OUT_DPS = 12.0f;
constexpr float REST_X_IN_M      = 0.02f;
constexpr float REST_X_OUT_M     = 0.04f;
constexpr float REST_V_IN_MPS    = 0.02f;
constexpr float VBAT_LOW     = 9.9f;     // 3S dusuk pil uyarisi

// ---------- IMU eksen eslemesi ----------
// 21.12 aksam: YENI MPU (GY-521 kopya, WHO_AM_I = 0x72), kasaya DUZ yatirilarak takildi.
// Ham eksen indeksi: 0 = X, 1 = Y, 2 = Z.  +Z yukari, +X GERI, +Y saga.
// Egim (one pozitif):  th_acc = atan2(-IMU_FWD_SIGN * a[IMU_AX_FWD], a[IMU_AX_UP]) - th0
//                      th_dot = IMU_PITCH_SIGN * g[IMU_GYRO_PITCH]
// Olcum: dik a = (-0.022, +0.009, +1.041), one ~15 deg egik a = (+0.274, +0.008, +1.009); one egilirken gy < 0.
// Sapma hizi: yaw = IMU_YAW_SIGN * (cos(th0)*g[UP] - sin(th0)*IMU_FWD_SIGN*g[FWD]) (th0 kucuk: ~g[UP]).
// (Eski MPU 19 deg arkaya yatikti: +X yukari, +Z ileri, th0 = -18.9 deg; esniyordu -> 10 Hz titresim.)
constexpr int   IMU_AX_UP        = 2;     // Z
constexpr int   IMU_AX_FWD       = 0;     // X
constexpr float IMU_FWD_SIGN     = -1.0f; // +X geri
constexpr int   IMU_GYRO_PITCH   = 1;     // Y
constexpr float IMU_PITCH_SIGN   = -1.0f; // th_dot = -gy
constexpr int   IMU_GYRO_YAW     = 2;     // Z (yukari ekseni)
constexpr float IMU_YAW_SIGN     = 1.0f;  // sola donus pozitif (25.12 robotta dogrulandi: L 45 sola dondu)
constexpr float IMU_TH0_DEG_INIT = -1.2f; // dik tutulurken ivmeolcer egimi. DOGRULA: denge noktasi Z/O ile, NVS'e W

// ---------- Kestirim ----------
constexpr float CF_ALPHA     = 0.995f;   // egim tamamlayici filtre (tau ~1 s)
constexpr bool  ACC_COMP     = true;     // ivmeolcer x'ten referans ivmesini (y2) cikar
constexpr int   VEL_WIN      = 8;        // hiz = (x_hat[k] - x_hat[k-8]) / (8*TS)
constexpr float IMU_H        = 0.096f;   // IMU aks ustu yuksekligi [m] (bilgi)

// ---------- Denge LQR (V, SI) : u0 = -K * [x-xr, v-vr, th-thr, gyro-thdr] + uff ----------
// Bryson: x 0.10 m, v 0.25 m/s, th 6 deg, thd 90 deg/s, u 3 V. Gecikme payi ~27 ms.
// (Onceki K = [-73.4,-72.0,-148.4,-13.9] gecikme payi yalniz 6.8 ms idi; kullanma.)
constexpr float K_X     = -27.34f;  // 24.12: teker Ø65, govde 1,0 kg; onceki -27.46
constexpr float K_V     = -27.12f;  // 24.12: teker Ø65, govde 1,0 kg; onceki -27.80
constexpr float K_TH    = -55.19f;  // 24.12: teker Ø65, govde 1,0 kg; onceki -58.53
constexpr float K_THD   = -5.818f;  // 24.12: teker Ø65, govde 1,0 kg; onceki -6.034
// Acilista K'nin carpani (seri 'G' ile degisir). 24.12: tekerler sikilinca G 1,0'da ~13 Hz +-0,8 deg titresim,
// G 0,7'de +-0,3..0,5 deg ve 20 s serbest denge. K_THD x1,3 (P 1.3) titresimi buyuttu, kullanma; bkz. THD_SCALE_INIT.
constexpr float GAIN_SCALE_INIT = 0.7f;
// Acilista yalniz K_THD'nin ek carpani (seri 'P'). 24.12: olu bolge telafisi KAPALI iken P 0,6, G 0,7'de
// ~17 Hz titresim kesildi (thd rms 17 -> 0,4..1,1 deg/s). Telafi acikken P 0,8 bile titriyordu.
// Dikkat: dogrusal sim gecikme payi P 0,6'da 17-22 ms (P 0,8: 44-49). G 0,5 salinimi buyuttu, kullanma.
constexpr float THD_SCALE_INIT = 0.6f;

// ---------- Duz cikis (flatness) referansi: y ve turevleri y1..y4'ten ----------
// xr = y - FL_X3*y2 ; vr = y1 - FL_X3*y3 (24.12 duzeltme: y3/y4 yaziyordu, birim tutmuyordu) ; thr = FL_TH2*y2 ; thdr = FL_TH2*y3
// uff = FL_U1*y1 + FL_U2*y2 + FL_U3*y3 + FL_U4*y4
constexpr float FL_X3  = 0.01556f;  // 24.12: teker Ø65, govde 1,0 kg; onceki 0.01406
constexpr float FL_TH2 = 0.1693f;  // 24.12: teker Ø65, govde 1,0 kg; onceki 0.1501
constexpr float FL_U1  = 3.505f;  // 24.12: teker Ø65, govde 1,0 kg; onceki 4.556
constexpr float FL_U2  = 1.508f;  // 24.12: teker Ø65, govde 1,0 kg; onceki 1.453
constexpr float FL_U3  = -0.0738f;  // 24.12: teker Ø65, govde 1,0 kg; onceki -0.0812
constexpr float FL_U4  = -0.01615f;  // 24.12: teker Ø65, govde 1,0 kg; onceki -0.01546
// Profil: hiz rampasi smoothstep9, Ta = 2.461*vmax/amax
constexpr float A_MAX     = 0.5f;      // m/s^2 (ust sinir 1.2)
constexpr float V_MAX     = 0.4f;      // m/s
// Ilk hareket denemeleri (seri 'M', 24.12): yavas ve kisa
constexpr float MOVE_V_MAX  = 0.15f;   // m/s
constexpr float MOVE_A_MAX  = 0.3f;    // m/s^2
constexpr float MOVE_D_MAX  = 1.00f;   // m      25.12: 0.30 -> 1.00, uygulamanin 1 m testi (sartname O1). Eldiven yine GLOVE_MOVE_M
constexpr float MOVE_CHK_M  = 0.06f;   // referans bu kadar ilerleyince tekerlerin saydigi denetlenir (24.12: 0.03 kalkis gecikmesinde yanlis alarm verdi)
constexpr float MOVE_PSI_OK_RAD = 0.1f; // hareket sirasinda sapma bundan kucukse saymayan enkoder kopuk sayilir
constexpr float MOVE_ERR_M  = 0.08f;   // konum hatasi bunu asarsa hareket birakilir
constexpr float MOVE_STOP_TAU_S = 0.3f; // DUR: referans hizi bu zaman sabitiyle soner
constexpr float TURN_W_MAX  = 0.8f;    // rad/s
constexpr float TURN_A_MAX  = 1.6f;    // rad/s^2
constexpr float TURN_ERR_RAD = 0.35f;  // donus hatasi bunu asarsa donus birakilir
constexpr uint32_t MOVE_ENC_MIN = 100; // sayim; acilistan beri her enkoder en az bu kadar saymis olmali
// Rota takibinde (Kanayama, dusuk hiz) basit ileri besleme:
constexpr float FF_TH_A   = 0.1693f;  // 24.12: teker Ø65, govde 1,0 kg; onceki 0.1501
constexpr float FF_U_V    = 3.505f;  // 24.12: teker Ø65, govde 1,0 kg; onceki 4.556
constexpr float FF_U_A    = 1.508f;  // 24.12: teker Ø65, govde 1,0 kg; onceki 1.453
constexpr float FF_TAU    = 0.15f;
constexpr float W_MAX     = 2.0f;      // rad/s

// ---------- Sapma PID ----------
constexpr float YAW_KP    = 17.9f;  // 24.12: teker Ø65, govde 1,0 kg; onceki 16.92
constexpr float YAW_KD    = 2.07f;  // 24.12: teker Ø65, govde 1,0 kg; onceki 1.87
constexpr float YAW_KI    = 35.8f;  // 24.12: teker Ø65, govde 1,0 kg; onceki 33.85
constexpr float YAW_MIS_TAU_S = 2.0f;  // gyro-enkoder uyusmazligi sizintili toplam
constexpr float YAW_MIS_LIM   = 0.21f; // rad (12 deg)
constexpr float YAW_I_LIM = 0.03f;     // rad*s -> en cok 1 V (0,2 iken 6,8 V'a kadar sisiyordu, 24.12)
constexpr float YAW_U_LIM = 1.5f;      // V  teker basina sapma komutu siniri
constexpr float NOPWR_U_V = 2.5f;      // V  bu komutta robot kipirdamiyorsa motor gucu yok say
constexpr float NOPWR_T_S = 0.5f;
constexpr float YAW_E_LIM = 0.5f;      // rad

// ---------- Rota takibi (Kanayama) ----------
constexpr float TRK_KX = 1.5f, TRK_KY = 10.0f, TRK_KPSI = 3.0f;

// ---------- Wi-Fi SoftAP + WebSocket (telefon), ESP-NOW (eldiven) ----------
// 24.12: SelfBalanceRobot (ilk depo) comm_wifi / comm_espnow kodundan tasindi. Karar: docs/06 (30.11, BLE yerine Wi-Fi).
// ESP-NOW ayni kanali kullanir; eldiven bu kanala sabitlenmeli. Wi-Fi ve lwIP gorevleri cekirdek 0'da (sdkconfig).
#ifdef SAHTE_VERI   // yedek kart (MPU yok, sahte veri): asil robotla ayni anda acik olabilsin diye ayri ad
constexpr const char* WIFI_SSID      = "DengeRobotu-Sahte";
#else
constexpr const char* WIFI_SSID      = "DengeRobotu2";  // 24.12: ad degisti, telefon eski kayitli agi kullanmasin
#endif
constexpr const char* WIFI_PASS      = "denge2027";  // WPA2, en az 8 karakter; bos = sifresiz ag
constexpr int         WIFI_CHANNEL   = 1;            // eldiven kanal secmiyor: ESP32 varsayilani 1. DOGRULA: eldiven kodunda kanal
constexpr int8_t    WIFI_TX_QDBM   = 34;  // verici gucu, 0,25 dBm birimi (34 = 8,5 dBm). 24.12: 20 dBm'de USB beslemede brownout reset
constexpr int         WS_PORT        = 80;           // http://192.168.4.1 , ws://192.168.4.1/ws
constexpr int         WS_MAX_CLIENTS = 2;
constexpr uint32_t    PHONE_LINK_TIMEOUT_MS = 2500;  // telefondan baslatilan hareket surerken bu sure mesaj gelmezse DUR (uygulama her 1 s 'p' yollar)
constexpr const char* OTA_PASS       = "denge-guncelle-2027";  // kablosuz yazilim yukleme (tools/wifi_yukle.py buradan okur)
constexpr uint32_t    OTA_CONFIRM_MS = 10000;                  // yeni yazilim bu kadar sorunsuz calisinca kalici olur; once cokerse eskisine doner
// Paket: 2 bayt {komut 0..4, sayac}, 10 Hz (github.com/silaklc/eldiven-alici). Eldiven bu sabit adrese gonderir;
// robot adresi STA arayuzune yazar. Ayni anda bu adresle ikinci bir alici calismamali.
constexpr uint8_t  GLOVE_RX_MAC[6] = {0x02, 0xC1, 0xD7, 0x00, 0x00, 0x01};
constexpr uint8_t  GLOVE_MAC[6] = {0, 0, 0, 0, 0, 0};  // hepsi 0: her gondericiden kabul (gelistirme)
constexpr uint32_t GLOVE_LINK_TIMEOUT_MS = 500;   // bu sure paket gelmezse DUR
constexpr float    GLOVE_MOVE_M   = 0.15f;        // m  ILERI/GERI. Sartname ~0,5 m; alan dar oldugu icin simdilik 15 cm
constexpr float    GLOVE_TURN_DEG = 90.0f;        // deg  SOL/SAG

// ---------- Guvenlik ----------
constexpr float TILT_CUTOFF_DEG = 25.0f;   // v5: one ~21 derecede tampon yere deger (burun tamponu v3.1 ile ayni profil)
constexpr float ROLL_CUTOFF_DEG = 15.0f;   // 24.12 yana yatma kesmesi (ivmeolcer, ~50 ms suzgec). 175 mm izde bir teker ~1 cm kalkinca ~3 derece
constexpr float DOCK_LEAN_DEG   = 10.0f;   // UST SINIR. 19.12: robot PIN_DOCK_ADC temas verene kadar yavasca one yatar, temas + 1 derece; serit yaylari yuku tasir, denge 7-12.7 derece
// 19.12 istasyonda durma: temas (PIN_DOCK_ADC > DOCK_V_MIN) ve egim DOCK_LEAN_DEG'de 0.5 s sabitse motorlari
// KISA DEVRE FRENE al (IBT-2: EN = HIGH, RPWM = LPWM = LOW). EN LOW serbest birakir (teker kolay doner);
// fren yavas kaymaya direnc katar. Asil tutan: istasyonda tekerin arkasindaki 3 mm takoz (I06).
constexpr bool  DOCK_BRAKE      = true;
constexpr float DOCK_V_MIN      = 10.0f;   // V, ped gerilimi (bolucu sonrasi degil, gercek)
constexpr float DOCK_SETTLE_S   = 0.5f;
constexpr float DOCK_EXTRA_DEG  = 5.0f;    // 19.12 son kontrol: ilk iki-ped temasi ~3.9 derecede (alt ped 0.6, ust ped 3.8); +5 -> ~8.9 derece (DOCK_LEAN_DEG ile sinirli). +1 ile ust ped ~0.5 N kalirdi
constexpr float DOCK_LEAN_RATE  = 2.0f;    // derece/s, yaslanma hizi
#ifdef WITH_COMM    // adim7: bilgisayarsiz calisir, robot dik ve sakin tutulunca kendisi dengeye gecer (kullanici istegi, 25.12)
constexpr bool     AUTO_BALANCE  = true;
constexpr float    TILT_START_DEG = 10.0f;   // BEKLEME -> DENGE_TUT; AUTO_TH_DEG'den buyuk olmali
constexpr float    START_HOLD_S  = 0.05f;    // s   25.12: 0.5 -> 0.05, dik tutulunca hemen baslasin (kullanici istegi)
#else
constexpr bool     AUTO_BALANCE  = false;
constexpr float    TILT_START_DEG = 5.0f;    // BEKLEME -> DENGE_TUT
constexpr float    START_HOLD_S  = 0.5f;
#endif
constexpr float    AUTO_TH_DEG   = 8.0f;     // deg   dengeye gecmek icin en cok egim (25.12: 4 -> 8; robot yukluyken 3.4-5.4 derecede dengede duruyor, 4 baslatmiyordu)
constexpr float    AUTO_THD_DPS  = 20.0f;    // deg/s
constexpr uint32_t AUTO_STILL_MS = 150;      // bu sure dik ve sakin kalmali (25.12: 1000 -> 150)
constexpr uint32_t AUTO_RETRY_MS = 1000;     // dustukten sonra bekleme (25.12: 3000 -> 1000)
constexpr uint32_t AUTO_RETRY_NOPWR_MS = 300;  // motor gucu yokken (acil stop basili) denendiyse: stop birakilinca hemen baslasin
