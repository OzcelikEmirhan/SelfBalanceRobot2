// ADIM 6 - Denge  (pio run -e adim6 -t upload)
// Referans: reference/denge_robotu_sim/controller_step.m, docs/03 (hareket referansi yok: yerinde dur).
//
// Modlar:
//   BEKLE  motorlar kapali
//   ISARET isaret testi, TEKERLER HAVADA: yalniz egim terimleri, |u| <= 3 V.
//          One egince iki teker ILERI donmeli. Robotu yukaridan bakinca sola cevirince yaw > 0 olmali.
//   HAZIR  'B' sonrasi: robot |th| < TILT_START_DEG'de START_HOLD_S tutulunca DENGE'ye gecer
//   DENGE  LQR + sapma PID
//   DUSTU  egim / watchdog / IMU kesmesi, kilitli ('S' ile BEKLE)
// Seri komut (115200, \n):
//   T isaret testi   B dengeyi baslat   S durdur
//   Z th0 olc (robot dengede/dik tutulurken, 0.5 s ortalama)   + / -  th0'i 0.2 derece kaydir
//   P <carpan> yalniz K_THD carpani (0.2..1.5)   O <deg> th0'i dogrudan ayarla   D olu bolge telafisi ac/kapa
//   W th0'i NVS'e yaz (BEKLE iken)   G <carpan> LQR kazanc carpani (0.5..1.5)   Y sapma kontrolu ac/kapa
// Kurallar: controlTask'ta Serial/delay/malloc yok (1), I2C yalniz controlTask (2),
// veri yalniz Setpoint/Snapshot + portMUX (3), loop bos (4), egim > TILT_CUTOFF_DEG ayni adimda kes (5).
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <driver/pulse_cnt.h>
#include <esp_timer.h>
#include "../config.h"
#ifdef WITH_COMM
#include "../iletisim/comm.h"   // adim 7: Wi-Fi SoftAP + WebSocket telemetri, ESP-NOW eldiven (cekirdek 0)
#endif

// ---------- Test parametreleri ----------
constexpr float SIGN_TEST_VMAX = 3.0f;   // V, isaret testinde
constexpr int   WDT_MS        = 15;
constexpr int   IMU_LOST_MS   = 20;
constexpr int   LOG_HZ        = 50;

constexpr int   PWM_MAX = (1 << PWM_BITS) - 1;
constexpr float RAD2DEG = 57.29578f, DEG2RAD = 0.01745329f;
constexpr float ENC_RAD = 2.0f * PI / ENC_CPR;   // sayim -> teker acisi [rad]

// ---------- MPU6050 ----------
constexpr uint8_t MPU_ADDR = 0x68;
constexpr float ACC_LSB_PER_G = 8192.0f, GYRO_LSB_PER_DPS = 65.5f;
constexpr int BIAS_SAMPLES = 400;
constexpr float BIAS_P2P_DPS = 6.0f, BIAS_HALF_DPS = 0.5f;   // bu kadar oynarsa gyro sifiri bastan olculur
// Gyro sifirini surekli duzelt (24.12: elde olculen sifir 0,2 deg/s kaydi, robot dakikada ~12 deg dondu)
constexpr int ZB_N_IDLE = 400, ZB_N_BAL = 800;               // pencere: motorlar kapaliyken 2 s, dengede 4 s
constexpr float ZB_P2P_IDLE = 1.5f, ZB_P2P_BAL = 6.0f;       // deg/s, pencerede bundan cok oynarsa kullanma
constexpr int ZB_CNT = 1;                                    // pencerede tekerler en cok bu kadar sayim oynasin
constexpr float ZB_GAIN = 0.5f, ZB_STEP = 0.2f, ZB_MAX = 1.0f;   // dengede: oran, pencere basina ve toplam sinir [deg/s]

enum Mode : uint8_t { M_IDLE = 0, M_SIGN, M_ARMED, M_BAL, M_FALLEN };
static const char* modeName(uint8_t m) {
  switch (m) { case M_IDLE: return "BEKLE"; case M_SIGN: return "ISARET"; case M_ARMED: return "HAZIR";
               case M_BAL: return "DENGE"; default: return "XDUSTU"; }   // log harfi X (DENGE ile karismasin)
}
enum MoveState : uint8_t { MV_NONE = 0, MV_RUN, MV_DONE, MV_NOENC, MV_ABORT, MV_BUSY, MV_STOP, MV_STOPPED };
enum MoveKind : uint8_t { MK_STOP = 0, MK_LIN, MK_TURN };
enum CutReason : uint8_t { CUT_NONE = 0, CUT_TILT, CUT_WDT, CUT_IMU, CUT_ROLL, CUT_NOPWR };
static const char* cutName(uint8_t r) {
  switch (r) { case CUT_TILT: return "EGIM"; case CUT_WDT: return "WATCHDOG"; case CUT_IMU: return "IMU KAYBI"; case CUT_ROLL: return "YANA YATMA"; case CUT_NOPWR: return "MOTOR GUCU YOK ya da teker sikisik: acil stop/pil bak"; default: return "-"; }
}

// ---------- Cekirdekler arasi veri (kural 3) ----------
struct Setpoint {             // cekirdek 0 -> 1
  uint8_t  modeReq;           // M_IDLE / M_SIGN / M_ARMED
  uint32_t modeSeq;           // her istekte artar
  float    th0Deg;            // denge noktasi (ivmeolcer ham egimi)
  float    gainScale;
  bool     yawOn;
  bool     dbOn;              // olu bolge telafisi
  float    thdScale;          // yalniz K_THD carpani (deneme)
  float    uLpfHz;            // u0 alcak geciren kesim frekansi, 0 = kapali (deneme)
  float    dbRampV;           // olu bolge telafisinin tam devreye girdigi |u| (seri 'R')
  bool     restOn;            // durgun mod (seri 'N')
  uint8_t  moveKind;          // MK_*
  float    moveD;             // MK_LIN: [m], + ileri; MK_TURN: [rad], + sola
  uint32_t moveSeq;           // her hareket isteginde artar
};
struct Snapshot {             // cekirdek 1 -> 0
  uint32_t steps;
  uint8_t  mode, cutReason;
  float th, thd, thAccRaw;    // deg, deg/s, deg (th0 cikarilmamis)
  float x, v;                 // m, m/s (denge basindan)
  float aFwd, aUp;            // ham ivme [g] (telemetri)
  float psi, yawRate;         // deg, deg/s
  float u0, uL, uR;           // V
  float wL, wR;               // teker bagil hizi rad/s
  bool  ready;
  uint32_t stepMaxUs, imuTimeouts, i2cErrors, staleReads;
  uint32_t thdCross, balSteps;  // DENGE'de thd isaret degisimi sayisi ve adim sayisi (titresim frekansi)
  uint16_t imuPwr;            // IMU kayipken okunan PWR_MGMT_1 (0x40 = uyku: MPU sifirlandi), 0xFFFF = I2C cevap yok
  uint8_t  imuIntPin;         // IMU kayipken INT pini seviyesi
  uint32_t imuReinit;         // kayiptan sonra yeniden ayar sayisi
  uint32_t busResets;         // I2C hat kurtarma sayisi
  bool     rest;              // DENGE icinde durgun mod (motorlar frende)
  int32_t  encL, encR;        // toplam sayim, ileri +
  float    xr;                // konum referansi [m]
  uint8_t  moveSt;            // MV_*
  uint8_t  moveKind;          // suren hareket MK_*
  float    moveD;             // suren hareketin hedefi
  float    psiCmd;            // deg
  uint8_t  encDead;           // 0 ikisi de, 1 sol yok, 2 sag yok
  uint32_t encBadCnt;         // gyro-enkoder uyusmazligi sayisi
  float    yawBias;           // kullanilan sapma gyro sifiri [deg/s]
  uint32_t restSteps, restExits;  // durgun adim ve uyanma sayisi
};
static Setpoint sp = {M_IDLE, 0, IMU_TH0_DEG_INIT, GAIN_SCALE_INIT, true, DB_ON_INIT, THD_SCALE_INIT, 0.0f, DB_RAMP_V_INIT, REST_ON_INIT, MK_STOP, 0.0f, 0};
static Snapshot snap = {};
static portMUX_TYPE spMux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE snapMux = portMUX_INITIALIZER_UNLOCKED;

static volatile uint32_t ctrlBeatUs = 0;
static volatile bool wdtTripped = false;
static volatile bool updating = false;         // flash yaziliyor (kablosuz yukleme): motorlar kapali tutulur, denetleyici duraklayabilir
static volatile bool ctrlStarted = false;
static volatile int initErr = -1;
static volatile int initTries = 0;   // basarisiz MPU acma denemesi sayisi (acilista)

// ---------- Motor cikisi ----------
static void motorPinsOff() {
  const int enPins[]  = {PIN_MOT_L_EN, PIN_MOT_R_EN};
  const int pwmPins[] = {PIN_MOT_L_RPWM, PIN_MOT_L_LPWM, PIN_MOT_R_RPWM, PIN_MOT_R_LPWM};
  for (int p : enPins)  { digitalWrite(p, LOW); pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  for (int p : pwmPins) { digitalWrite(p, LOW); pinMode(p, OUTPUT); digitalWrite(p, LOW); }
}
static inline void enOff() { digitalWrite(PIN_MOT_L_EN, LOW); digitalWrite(PIN_MOT_R_EN, LOW); }
static void motorsCoast() {
  enOff();
  ledcWrite(PIN_MOT_L_RPWM, 0); ledcWrite(PIN_MOT_L_LPWM, 0);
  ledcWrite(PIN_MOT_R_RPWM, 0); ledcWrite(PIN_MOT_R_LPWM, 0);
}
static void motorVolt(int rpwm, int lpwm, float dir, float u, float vbat) {  // u: teker ileri yonunde [V]
  float raw = dir * u / vbat;   // kural 7
  if (raw > 1) raw = 1;
  if (raw < -1) raw = -1;
  uint32_t d = (uint32_t)(fabsf(raw) * PWM_MAX + 0.5f);
  if (raw >= 0) { ledcWrite(lpwm, 0); ledcWrite(rpwm, d); }
  else          { ledcWrite(rpwm, 0); ledcWrite(lpwm, d); }
}
static inline float clampf(float a, float lo, float hi) { return a < lo ? lo : (a > hi ? hi : a); }
// Olu bolge telafisi (docs/03): u += Vdb * clip(u / ramp, -1, 1); Vdb teker ve yone gore.
// Genis ramp: kucuk duzeltmelerde motora "tekme" gitmez (titresim azalir), buyuk komutta tam telafi.
static inline float dbComp(float u, float vdbFwd, float vdbBwd, float ramp) {
  float s = clampf(u / ramp, -1.0f, 1.0f);
  return u + s * (s >= 0 ? vdbFwd : vdbBwd);
}

// ---------- Hareket profili (docs/03): hiz 0 -> vm -> 0, s(t) = 126t^5 - 420t^6 + 540t^7 - 315t^8 + 70t^9 ----------
static void rampPoly(float t, float& s0, float& s1, float& s2, float& s3) {
  if (t <= 0) { s0 = s1 = s2 = s3 = 0; return; }
  if (t >= 1) { s0 = 1; s1 = s2 = s3 = 0; return; }
  float t2 = t * t, t3 = t2 * t, t4 = t3 * t;
  s0 = t4 * t * (126 + t * (-420 + t * (540 + t * (-315 + t * 70))));
  s1 = t4 * (630 + t * (-2520 + t * (3780 + t * (-2520 + t * 630))));
  s2 = t3 * (2520 + t * (-12600 + t * (22680 + t * (-17640 + t * 5040))));
  s3 = t2 * (7560 + t * (-50400 + t * (113400 + t * (-105840 + t * 35280))));
}

// ---------- Enkoder ----------
// Acilista hat denetimi: ic yukari/asagi cekmeye ikisine de uyan hat bosta demektir (kopuk kablo ya da enkoder beslemesiz).
static char encLine[4] = {'?', '?', '?', '?'};   // sol A, sol B, sag A, sag B: 0/1 surulen seviye, X bosta
static void encLineTest() {
  const int pins[4] = {PIN_ENC_L_A, PIN_ENC_L_B, PIN_ENC_R_A, PIN_ENC_R_B};
  for (int i = 0; i < 4; i++) {
    pinMode(pins[i], INPUT_PULLUP);   delay(2); int up = digitalRead(pins[i]);
    pinMode(pins[i], INPUT_PULLDOWN); delay(2); int dn = digitalRead(pins[i]);
    pinMode(pins[i], INPUT);
    encLine[i] = (up == dn) ? (up ? '1' : '0') : 'X';
  }
}
static pcnt_unit_handle_t makeQuadUnit(int pinA, int pinB) {
  pcnt_unit_config_t uc = {};
  uc.low_limit = -30000; uc.high_limit = 30000; uc.flags.accum_count = 1;
  pcnt_unit_handle_t u = nullptr;
  ESP_ERROR_CHECK(pcnt_new_unit(&uc, &u));
  pcnt_glitch_filter_config_t fc = {}; fc.max_glitch_ns = ENC_GLITCH_NS;
  ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(u, &fc));
  pcnt_chan_config_t ca = {}; ca.edge_gpio_num = pinA; ca.level_gpio_num = pinB;
  pcnt_chan_config_t cb = {}; cb.edge_gpio_num = pinB; cb.level_gpio_num = pinA;
  pcnt_channel_handle_t chA = nullptr, chB = nullptr;
  ESP_ERROR_CHECK(pcnt_new_channel(u, &ca, &chA));
  ESP_ERROR_CHECK(pcnt_new_channel(u, &cb, &chB));
  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(chA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(chB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(u, uc.low_limit));
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(u, uc.high_limit));
  gpio_pullup_en((gpio_num_t)pinA); gpio_pullup_en((gpio_num_t)pinB);
  ESP_ERROR_CHECK(pcnt_unit_enable(u));
  ESP_ERROR_CHECK(pcnt_unit_clear_count(u));
  ESP_ERROR_CHECK(pcnt_unit_start(u));
  return u;
}
static pcnt_unit_handle_t unitL = nullptr, unitR = nullptr;

// ---------- I2C ----------
static bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
static bool readRegs(uint8_t reg, uint8_t* buf, size_t n) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, (int)n) != (int)n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

// saat + 200 Hz, DLPF 3, +-500 dps, +-4 g, INT = DATA_RDY. Yalniz controlTask cagirir (kural 2).
static bool mpuConfig() {
  return writeReg(0x6B, 0x01) && writeReg(0x19, 4) && writeReg(0x1A, 3) && writeReg(0x1B, 1 << 3) &&
         writeReg(0x1C, 1 << 3) && writeReg(0x37, 0x00) && writeReg(0x38, 0x01);
}

static TaskHandle_t ctrlHandle = nullptr;
static volatile int64_t lastIntUs = 0;
static void IRAM_ATTR onImuInt() {
  int64_t now = esp_timer_get_time();
  if (now - lastIntUs < IMU_INT_MIN_US) return;   // cift tetik suzgeci
  lastIntUs = now;
  BaseType_t hp = pdFALSE;
  vTaskNotifyGiveFromISR(ctrlHandle, &hp);
  if (hp) portYIELD_FROM_ISR();
}

// I2C kurtarma: ESP32 okuma ortasinda sifirlanirsa ya da gurultu gelirse MPU SDA'yi LOW tutabilir.
// 9 SCL darbesi + STOP, sonra Wire yeniden. Yalniz controlTask cagirir (kural 2); ~150 us.
static void i2cRecover(bool wasStarted) {
  if (wasStarted) Wire.end();
  pinMode(PIN_I2C_SDA, INPUT_PULLUP); pinMode(PIN_I2C_SCL, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; i++) {
    digitalWrite(PIN_I2C_SCL, LOW); delayMicroseconds(5); digitalWrite(PIN_I2C_SCL, HIGH); delayMicroseconds(5);
  }
  pinMode(PIN_I2C_SDA, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_I2C_SDA, LOW); delayMicroseconds(5); digitalWrite(PIN_I2C_SDA, HIGH); delayMicroseconds(5);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_HZ);
  Wire.setTimeOut(5);
}

// ---------- controlTask (cekirdek 1) ----------
static void controlTask(void*) {
  bool ok = false;
  for (int attempt = 0; attempt < 3 && !ok; attempt++) {
    i2cRecover(attempt > 0);
    uint8_t who = 0;
    ok = readRegs(0x75, &who, 1);
    ok = ok && writeReg(0x6B, 0x80); vTaskDelay(pdMS_TO_TICKS(100));
    ok = ok && writeReg(0x6B, 0x01); vTaskDelay(pdMS_TO_TICKS(10));
    ok = ok && mpuConfig();
    if (!ok) { initTries = attempt + 1; vTaskDelay(pdMS_TO_TICKS(50)); }
  }
  initErr = ok ? 0 : 1;
  if (!ok) { vTaskDelete(nullptr); return; }
  pinMode(PIN_IMU_INT, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_IMU_INT), onImuInt, RISING);

  const float vbat = VBAT_NOM;                 // DOGRULA: bolucu takilinca ADC'den, 50 ms suzulmus
  const float vMax = 0.98f * vbat;
  const float rTot = MOT_R + R_DRV;
  // durum
  uint8_t mode = M_IDLE, cutReason = CUT_NONE;
  float th = 0, thd = 0, thAccRaw = 0; bool thInit = false;
  float bias[3] = {0, 0, 0}; double bsum[3] = {0, 0, 0}; int nb = 0;
  float zSum[3] = {0, 0, 0}, zMin[3] = {0, 0, 0}, zMax[3] = {0, 0, 0}, zTot = 0; int zN = 0, zcL = 0, zcR = 0; bool zBal = false;
  float yawRate = 0, psi = 0, psiCmd = 0, yawI = 0;
  float x = 0, v = 0, x0 = 0;
  float roll = 0;                     // yana yatma [deg], yalniz ivmeolcer
  float aFwd = 0, aUp = 0;            // ham ivme [g]
  float uF = 0;                       // suzulmus u0
  uint32_t thdCross = 0, balSteps = 0; bool thdPos = false;
  uint16_t imuPwr = 0x01; uint8_t imuIntPin = 0; uint32_t imuReinit = 0, busResets = 0; int64_t lastDiagUs = 0;
  float yawMis = 0, psiEncP = 0; bool encBad = false; uint32_t encBadCnt = 0; uint8_t encDead = 0; float sW = 0, movL = 0, movR = 0;
  uint32_t noPwr = 0;
  float yb = 0, y = 0, y1 = 0, y2 = 0, y3 = 0, y4 = 0, mvT = 0, mvVm = 0, mvTa = 1, mvTc = 0, mvD = 0, pL = 0, pR = 0;
  uint8_t mvKind = MK_STOP, pendK = MK_STOP; float pendD = 0, psiR = 0, psi0 = 0, xE0 = 0; bool pend = false;   // psiR: sapma hizi referansi [rad/s]
  float gMin[3] = {0, 0, 0}, gMax[3] = {0, 0, 0}, half[3] = {0, 0, 0};
  uint8_t moveSt = MV_NONE; uint32_t lastMove = 0, trvL = 0, trvR = 0; int tcL = 0, tcR = 0;
  bool rest = false; float thS = 0, xS = 0, vS = 0; uint32_t calmSteps = 0, restRun = 0, restSteps = 0, restExits = 0;
  float xHist[VEL_WIN + 1] = {0}; int xIdx = 0;
  int cL0 = 0, cR0 = 0, cLp = 0, cRp = 0;
  float wL = 0, wR = 0;
  float u0 = 0, uL = 0, uR = 0;
  uint32_t steps = 0, imuTimeouts = 0, i2cErrors = 0, i2cRun = 0, stepMaxUs = 0, staleReads = 0;
  uint32_t uprightSteps = 0;
  int64_t lastGoodUs = esp_timer_get_time();
  uint32_t lastSeq = 0;
  Setpoint my = {};
  uint8_t b[14];
  pcnt_unit_get_count(unitL, &cLp); pcnt_unit_get_count(unitR, &cRp);

  ctrlBeatUs = (uint32_t)esp_timer_get_time();
  ctrlStarted = true;
  for (;;) {
    bool gotInt = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10)) != 0;
    int64_t t0 = esp_timer_get_time();
    ctrlBeatUs = (uint32_t)t0;
    steps++;
    if (!gotInt) imuTimeouts++;
    portENTER_CRITICAL(&spMux); my = sp; portEXIT_CRITICAL(&spMux);

    // ---- olcum ----
    uint8_t bb[15];                                   // bb[0] = INT_STATUS (0x3A), okununca temizlenir
    bool readOk = gotInt && readRegs(0x3A, bb, 15);
    if (gotInt && !readOk) { i2cErrors++; i2cRun++; }
    if (readOk && (bb[0] & 0x01) == 0) staleReads++;  // INT geldi ama yeni veri yok
    bool imuOk = readOk && (bb[0] & 0x01);
    memcpy(b, bb + 1, 14);
    const float th0r = my.th0Deg * DEG2RAD;
    if (imuOk) {
      i2cRun = 0; lastGoodUs = t0;
      int16_t r[7];
      for (int i = 0; i < 7; i++) r[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
      float a[3] = {r[0] / ACC_LSB_PER_G, r[1] / ACC_LSB_PER_G, r[2] / ACC_LSB_PER_G};
      aFwd = -IMU_FWD_SIGN * a[IMU_AX_FWD]; aUp = a[IMU_AX_UP];
      float g[3] = {r[4] / GYRO_LSB_PER_DPS, r[5] / GYRO_LSB_PER_DPS, r[6] / GYRO_LSB_PER_DPS};
      if (nb < BIAS_SAMPLES) {
        // Robot hareketliyken olculen sifir egimi kaydirir (24.12: 12 deg/s -> 12 deg): kipirdarsa bastan basla
        for (int i = 0; i < 3; i++) {
          if (nb == 0) { bsum[i] = 0; gMin[i] = gMax[i] = g[i]; }
          bsum[i] += g[i]; gMin[i] = fminf(gMin[i], g[i]); gMax[i] = fmaxf(gMax[i], g[i]);
        }
        nb++;
        if (nb == BIAS_SAMPLES / 2) for (int i = 0; i < 3; i++) half[i] = bsum[i] / nb;
        bool moved = false;
        for (int i = 0; i < 3; i++) {
          moved |= gMax[i] - gMin[i] > BIAS_P2P_DPS;
          if (nb == BIAS_SAMPLES) moved |= fabsf((float)(2.0 * bsum[i] / nb) - 2.0f * half[i]) > BIAS_HALF_DPS;   // ikinci yari - ilk yari
        }
        if (moved) nb = 0;
        else if (nb == BIAS_SAMPLES) { for (int i = 0; i < 3; i++) bias[i] = bsum[i] / nb; thInit = false; }
      }
      else {
        // Teker sabitken gercek donus sifirdir: pencere ortalamasi gyro sifiridir. Dengede yalniz sapma ekseni duzeltilir.
        const bool bal = mode == M_BAL, use = (bal && moveSt != MV_RUN && moveSt != MV_STOP) || mode == M_IDLE || mode == M_FALLEN;
        if (!use || bal != zBal || abs(cLp - zcL) > ZB_CNT || abs(cRp - zcR) > ZB_CNT) zN = 0;
        zBal = bal;
        if (use) {
          if (zN == 0) { zcL = cLp; zcR = cRp; for (int i = 0; i < 3; i++) { zSum[i] = 0; zMin[i] = zMax[i] = g[i]; } }
          bool quiet = true;
          for (int i = 0; i < 3; i++) {
            zSum[i] += g[i]; zMin[i] = fminf(zMin[i], g[i]); zMax[i] = fmaxf(zMax[i], g[i]);
            if (!bal || i == IMU_GYRO_YAW) quiet &= zMax[i] - zMin[i] < (bal ? ZB_P2P_BAL : ZB_P2P_IDLE);
          }
          zN++;
          if (!quiet) zN = 0;
          else if (!bal && zN >= ZB_N_IDLE) { for (int i = 0; i < 3; i++) bias[i] = zSum[i] / zN; zTot = 0; zN = 0; }
          else if (bal && zN >= ZB_N_BAL) {
            const float d = clampf(ZB_GAIN * (zSum[IMU_GYRO_YAW] / zN - bias[IMU_GYRO_YAW]), -ZB_STEP, ZB_STEP);
            const float n = clampf(zTot + d, -ZB_MAX, ZB_MAX);
            bias[IMU_GYRO_YAW] += n - zTot; zTot = n; zN = 0;
          }
        }
      }
      for (int i = 0; i < 3; i++) g[i] -= bias[i];
      thAccRaw = atan2f(-IMU_FWD_SIGN * a[IMU_AX_FWD], a[IMU_AX_UP]) * RAD2DEG;
      float thAcc = atan2f(aFwd + y2 / 9.81f, aUp) * RAD2DEG - my.th0Deg;   // hareket ivmesi cikarilir (docs/03)
      thd = IMU_PITCH_SIGN * g[IMU_GYRO_PITCH];
      constexpr int AX_SIDE = 3 - IMU_AX_UP - IMU_AX_FWD;
      float rollAcc = atan2f(a[AX_SIDE], a[IMU_AX_UP]) * RAD2DEG;
      roll = thInit ? 0.9f * roll + 0.1f * rollAcc : rollAcc;    // ~50 ms suzgec (titresim)
      if (!thInit) { th = thAcc; thInit = true; }
      else th = CF_ALPHA * (th + thd * TS) + (1.0f - CF_ALPHA) * thAcc;
      // sapma hizi: X tam dusey degil, th0 kadar dondur (config.h notu)
      yawRate = IMU_YAW_SIGN * (cosf(th0r) * g[IMU_GYRO_YAW] - sinf(th0r) * IMU_FWD_SIGN * g[IMU_AX_FWD]);  // gyro ileri ekseni
    }
    int cL = 0, cR = 0;
    pcnt_unit_get_count(unitL, &cL); pcnt_unit_get_count(unitR, &cR);
    wL = (cL - cLp) * ENC_L_DIR * ENC_RAD / TS;   // teker govdeye gore [rad/s] (1 adim, akim siniri icin)
    wR = (cR - cRp) * ENC_R_DIR * ENC_RAD / TS;
    // Bir hatti kopuk enkoder yerinde +-1 sayar: yol yalniz 4 sayimlik net ilerlemelerle toplanir
    if (abs(cL - tcL) >= 4) { trvL += abs(cL - tcL); tcL = cL; }
    if (abs(cR - tcR) >= 4) { trvR += abs(cR - tcR); tcR = cR; }
    cLp = cL; cRp = cR;
    float aL = (cL - cL0) * ENC_L_DIR * ENC_RAD, aR = (cR - cR0) * ENC_R_DIR * ENC_RAD;
    float thRad = th * DEG2RAD, thdRad = thd * DEG2RAD;
    // docs/03: x = r (alpha_ort + th). Bir enkoder susarsa orta nokta saglam teker + gyro donusunden: xL = x - psi d/2, xR = x + psi d/2
    float dL = WHEEL_R * wL * TS, dR = WHEEL_R * wR * TS, dPsi = yawRate * DEG2RAD * TS;
    movL += dL - movL * (TS / YAW_MIS_TAU_S); movR += dR - movR * (TS / YAW_MIS_TAU_S);   // net yol (titreyen kopuk hat sayilmasin)
    if (encBad && encDead == 0) encDead = (fabsf(movL) < 0.3f * fabsf(movR)) ? 1 : (fabsf(movR) < 0.3f * fabsf(movL)) ? 2 : 0;
    sW += (encDead == 1) ? dR - dPsi * TRACK_D * 0.5f : (encDead == 2) ? dL + dPsi * TRACK_D * 0.5f : 0.5f * (dL + dR);
    x = sW + WHEEL_R * thRad - x0;
    xIdx = (xIdx + 1) % (VEL_WIN + 1);
    float xOld = xHist[xIdx];                                   // VEL_WIN adim onceki
    xHist[xIdx] = x;
    v = (x - xOld) / (VEL_WIN * TS);
    float psiEnc = WHEEL_R * (aR - aL) / TRACK_D;               // rad
    // Enkoder denetimi: gyro donusu ile enkoder donusu uyusmazsa (kopuk enkoder, kayan teker) sapmada enkodere guvenme.
    // 24.12: sol enkoder saymayinca psi ~0 gorundu, robot 125 deg dondu.
    yawMis += (yawRate * DEG2RAD * TS - (psiEnc - psiEncP)) - yawMis * (TS / YAW_MIS_TAU_S);
    psiEncP = psiEnc;
    if (mode != M_BAL) { yawMis = 0; encBad = false; }
    else if (!encBad && fabsf(yawMis) > YAW_MIS_LIM) { encBad = true; encBadCnt++; }
    psi += dPsi;                                              // sapma yalniz gyrodan (24.12: enkoder kopmasi donmeye yol acti)

    // ---- guvenlik: once kes (kural 5) ----
    bool imuLost = (t0 - lastGoodUs) > IMU_LOST_MS * 1000 || i2cRun >= 3;
    uint8_t cutNow = wdtTripped ? CUT_WDT : imuLost ? CUT_IMU
                   : (thInit && fabsf(th) > TILT_CUTOFF_DEG) ? CUT_TILT
                   : (thInit && fabsf(roll) > ROLL_CUTOFF_DEG) ? CUT_ROLL : CUT_NONE;
    if (cutNow != CUT_NONE) {
      enOff();
    }
    // IMU 100 ms'dir yoksa (motorlar zaten kapali): nedenini oku, MPU uyuduysa yeniden ayarla
    if (!gotInt && (t0 - lastGoodUs) > 100000 && (t0 - lastDiagUs) > 100000) {
      lastDiagUs = t0;
      uint8_t pm = 0;
      imuPwr = readRegs(0x6B, &pm, 1) ? pm : 0xFFFF;
      imuIntPin = digitalRead(PIN_IMU_INT);
      if (imuPwr == 0xFFFF) { i2cRecover(true); busResets++; }        // hat takildi: kurtar
      else if ((pm & 0x40) && mpuConfig()) imuReinit++;              // MPU sifirlanmis: yeniden ayarla
      else if (!(pm & 0x40)) mpuConfig();                            // cevap var ama INT yok: ayari tazele
    }
    if (cutNow != CUT_NONE) {
      if (mode == M_BAL || mode == M_SIGN || mode == M_ARMED) {
        if (mode != M_ARMED || (cutNow != CUT_TILT && cutNow != CUT_ROLL)) { mode = M_FALLEN; cutReason = cutNow; }
      }
    }

    // ---- mod istekleri ----
    if (my.modeSeq != lastSeq) {
      lastSeq = my.modeSeq;
      bool ready = thInit && nb >= BIAS_SAMPLES;
      if (my.modeReq == M_IDLE) { mode = M_IDLE; cutReason = CUT_NONE; }
      else if (ready && cutNow == CUT_NONE && (mode == M_IDLE)) { mode = my.modeReq; uprightSteps = 0; }
    }
    if (mode == M_ARMED) {
      uprightSteps = (fabsf(th) < TILT_START_DEG) ? uprightSteps + 1 : 0;
      if (uprightSteps * TS >= START_HOLD_S) {               // DENGE'ye gec: referanslari sifirla
        mode = M_BAL;
        cL0 = cL; cR0 = cR; x0 = WHEEL_R * thRad;
        x = 0; v = 0; for (float& h : xHist) h = 0;
        psi = 0; psiCmd = 0; yawI = 0; psiEncP = 0; yawMis = 0; encBad = false; sW = 0;
        // acilistan beri yalniz bir teker saydiysa (elle yuvarlama) otekini bastan kullanma
        encDead = (trvR >= MOVE_ENC_MIN && trvL * 10 < trvR) ? 1 : (trvL >= MOVE_ENC_MIN && trvR * 10 < trvL) ? 2 : 0;
        uF = 0;
        rest = false; calmSteps = 0; thS = th; xS = 0; vS = 0;
      }
    }

    // ---- hareket referansi ----
    if (my.moveSeq != lastMove) {
      lastMove = my.moveSeq;
      pend = false;
      if (my.moveKind != MK_STOP) {
        if (mode != M_BAL) moveSt = MV_BUSY;
        else { pend = true; pendK = my.moveKind; pendD = my.moveD; }
      }
      if (moveSt == MV_RUN) moveSt = MV_STOP;                 // DUR ya da yeni yon: once yumusak dur
    }
    if (pend && mode == M_BAL && moveSt != MV_RUN && moveSt != MV_STOP) {
      pend = false;
      // Kendi basina acilista tekerler elle cevrilmez: sayim yoksa hareketin MOVE_CHK_M denetimi birakir (en cok 6 cm)
      if (!AUTO_BALANCE && trvL < MOVE_ENC_MIN && trvR < MOVE_ENC_MIN) moveSt = MV_NOENC;    // en az bir enkoderin saydigi gorulmeden hareket yok (kacar)
      else {
        mvKind = pendK;
        if (encDead == 0) encDead = (trvR >= MOVE_ENC_MIN && trvL * 10 < trvR) ? 1 : (trvL >= MOVE_ENC_MIN && trvR * 10 < trvL) ? 2 : 0;
        const bool lin = mvKind == MK_LIN;
        mvD = lin ? clampf(pendD, -MOVE_D_MAX, MOVE_D_MAX) : clampf(pendD, -PI, PI);
        const float d = fabsf(mvD), aM = lin ? MOVE_A_MAX : TURN_A_MAX;
        mvVm = fminf(lin ? MOVE_V_MAX : TURN_W_MAX, sqrtf(d * aM / 2.461f)); mvTa = 2.461f * mvVm / aM; mvTc = d / mvVm - mvTa;
        if (mvTc < 0) mvTc = 0;
        mvVm = copysignf(mvVm, mvD); mvT = 0; y = 0; pL = 0; pR = 0; psiR = 0; psi0 = psiCmd; xE0 = x - yb; moveSt = MV_RUN;
      }
    }
    if (mode != M_BAL) { yb = 0; y = y1 = y2 = y3 = y4 = 0; psiR = 0; pend = false; if (moveSt == MV_RUN || moveSt == MV_STOP) moveSt = MV_ABORT; }
    else if (moveSt == MV_STOP) {                             // referans hizi soner, varilan yer yeni referans
      constexpr float K = 1.0f - TS / MOVE_STOP_TAU_S;
      y1 *= K; y += y1 * TS; y2 = y3 = y4 = 0;
      psiR *= K; psiCmd += psiR * TS;
      if (fabsf(y1) < 0.005f && fabsf(psiR) < 0.02f) { yb += y; y = y1 = 0; psiR = 0; moveSt = MV_STOPPED; }
    }
    else if (moveSt == MV_RUN && mvKind == MK_TURN) {         // yerinde donus: konum referansi sabit, sapma referansi yurur
      mvT += TS;
      float a0, b0, q1, q2, q3;
      rampPoly(mvT / mvTa, a0, q1, q2, q3); rampPoly((mvT - mvTa - mvTc) / mvTa, b0, q1, q2, q3);
      psiR = mvVm * (a0 - b0); psiCmd += psiR * TS;
      if (fabsf(psiCmd - psi) > TURN_ERR_RAD) { psiCmd = psi; psiR = 0; moveSt = MV_ABORT; }
      else if (mvT >= 2 * mvTa + mvTc) { psiCmd = psi0 + mvD; psiR = 0; moveSt = MV_DONE; }
    }
    else if (moveSt == MV_RUN) {
      mvT += TS; pL += dL; pR += dR;
      float a0, a1, a2, a3, b0, b1, b2, b3;
      rampPoly(mvT / mvTa, a0, a1, a2, a3); rampPoly((mvT - mvTa - mvTc) / mvTa, b0, b1, b2, b3);
      y1 = mvVm * (a0 - b0); y2 = mvVm / mvTa * (a1 - b1); y3 = mvVm / (mvTa * mvTa) * (a2 - b2); y4 = mvVm / (mvTa * mvTa * mvTa) * (a3 - b3);
      y += y1 * TS;
      // referans ilerledi ama tekerlerden biri saymiyor: hareketi birak, bulundugun yerde tut
      // Yalniz biri saymiyor ama gyro donus gormuyorsa enkoder kopmustur: saglam teker + gyro ile surdur (24.12: sol A hatti)
      if (encDead == 0 && fabsf(y) > MOVE_CHK_M && fabsf(psi - psiCmd) < MOVE_PSI_OK_RAD) {
        const float lim = 0.2f * fabsf(y), aL = fabsf(pL), aR = fabsf(pR);
        if ((aL < lim) != (aR < lim)) {
          encDead = aL < lim ? 1 : 2;
          const float dx = 0.5f * (encDead == 1 ? pR - pL : pL - pR);   // eksik sayilan yol; hiz sicramasin diye gecmis de kayar
          sW += dx; x += dx; for (float& h : xHist) h += dx;
        }
      }
      bool noEnc = fabsf(y) > MOVE_CHK_M && (encDead == 1 ? fabsf(pR) : encDead == 2 ? fabsf(pL) : fminf(fabsf(pL), fabsf(pR))) < 0.2f * fabsf(y);
      if (noEnc || fabsf(x - (yb + y) - xE0) > MOVE_ERR_M) { yb = x; y = y1 = y2 = y3 = y4 = 0; moveSt = MV_ABORT; }
      else if (mvT >= 2 * mvTa + mvTc) { yb += mvD; y = y1 = y2 = y3 = y4 = 0; moveSt = MV_DONE; }
    }
    const float xr = yb + y - FL_X3 * y2, vr = y1 - FL_X3 * y3, thr = FL_TH2 * y2, thdr = FL_TH2 * y3;
    const float uff = FL_U1 * y1 + FL_U2 * y2 + FL_U3 * y3 + FL_U4 * y4;

    // ---- durgun mod: robot dik ve sakinken motorlar frende, disliler bosluk icinde vurmaz ----
    if (mode == M_BAL && my.restOn && moveSt != MV_RUN && moveSt != MV_STOP) {
      constexpr float A = TS / REST_TAU_S;                    // giris karari suzulmus degerle: titrerken de girebilsin
      thS += A * (th - thS); xS += A * (x - xS); vS += A * (v - vS);
      if (!rest) {
        bool calm = fabsf(thS) < REST_TH_IN_DEG && fabsf(th) < REST_TH_OUT_DEG &&
                    fabsf(xS) < REST_X_IN_M && fabsf(vS) < REST_V_IN_MPS;
        calmSteps = calm ? calmSteps + 1 : 0;
        if (calmSteps * TS >= REST_HOLD_S) { rest = true; restRun = 0; }
      } else {
        restRun++; restSteps++;
        // hiz esigi REST_BLANK_S sonra: girerken kalan titresim hemen uyandirmasin (egim esigi hep acik)
        if (fabsf(th) > REST_TH_OUT_DEG || fabsf(x) > REST_X_OUT_M ||
            (restRun * TS > REST_BLANK_S && fabsf(thd) > REST_THD_OUT_DPS)) {
          rest = false; calmSteps = 0; restExits++; uF = 0;
        }
      }
    } else { rest = false; calmSteps = 0; }

    // ---- kontrol ----
    u0 = 0; uL = 0; uR = 0;
    float gs = my.gainScale;
    if (mode == M_SIGN) {
      u0 = -gs * (K_TH * thRad + K_THD * thdRad);            // yalniz egim: havada x/v geri beslemesi kacar
      u0 = clampf(u0, -SIGN_TEST_VMAX, SIGN_TEST_VMAX);
      uL = u0; uR = u0;
    } else if (mode == M_BAL && !rest) {                       // durgunken u = 0, EN = 1: fren
      u0 = -gs * (K_X * (x - xr) + K_V * (v - vr) + K_TH * (thRad - thr) + my.thdScale * K_THD * (thdRad - thdr)) + uff;
      if (my.uLpfHz > 0.0f) {                                  // birinci derece alcak geciren (deneme)
        float a = 1.0f - expf(-2.0f * PI * my.uLpfHz * TS);
        uF += a * (u0 - uF); u0 = uF;
      } else uF = u0;
      balSteps++;
      bool pos = thd > 0.0f;
      if (balSteps > 1 && pos != thdPos) thdCross++;
      thdPos = pos;
      float delta = 0;
      if (my.yawOn) {
        float ePsi = clampf(psiCmd - psi, -YAW_E_LIM, YAW_E_LIM);
        yawI = clampf(yawI + ePsi * TS, -YAW_I_LIM, YAW_I_LIM);
        delta = YAW_KP * ePsi + YAW_KD * (psiR - yawRate * DEG2RAD) + YAW_KI * yawI;
        delta = clampf(delta, -YAW_U_LIM, YAW_U_LIM);
      }
      uL = u0 - delta; uR = u0 + delta;
      if (my.dbOn) {
        uL = dbComp(uL, V_DB_L_FWD, V_DB_L_BWD, my.dbRampV);
        uR = dbComp(uR, V_DB_R_FWD, V_DB_R_BWD, my.dbRampV);
      }
      uL = clampf(uL, -vMax, vMax); uR = clampf(uR, -vMax, vMax);
      // akim siniri: |u - Ke*w| <= (R + Rdrv) * I_LIM
      uL = clampf(uL, MOT_KE * wL - rTot * I_LIM, MOT_KE * wL + rTot * I_LIM);
      uR = clampf(uR, MOT_KE * wR - rTot * I_LIM, MOT_KE * wR + rTot * I_LIM);
    }

    // Komut buyuk ama robot hic kipirdamiyor: motor gucu yok (acil stop basili) ya da teker sikisik. Guc aniden
    // gelirse savrulmasin, sikisik motor isinmasin diye kes. Tek adimda enOff asagida (mode DENGE degil).
    bool still = fabsf(thd) < 5.0f && fabsf(yawRate) < 3.0f && fabsf(wL) + fabsf(wR) < 0.5f;
    noPwr = (mode == M_BAL && still && (fabsf(uL) > NOPWR_U_V || fabsf(uR) > NOPWR_U_V)) ? noPwr + 1 : 0;
    if (noPwr * TS > NOPWR_T_S) { mode = M_FALLEN; cutReason = CUT_NOPWR; noPwr = 0; }

    // ---- cikis ----
    if ((mode == M_SIGN || mode == M_BAL) && !wdtTripped && cutNow == CUT_NONE) {
      motorVolt(PIN_MOT_L_RPWM, PIN_MOT_L_LPWM, MOT_L_DIR, uL, vbat);
      motorVolt(PIN_MOT_R_RPWM, PIN_MOT_R_LPWM, MOT_R_DIR, uR, vbat);
      digitalWrite(PIN_MOT_L_EN, HIGH); digitalWrite(PIN_MOT_R_EN, HIGH);
    } else {
      motorsCoast();
    }

    uint32_t stepUs = (uint32_t)(esp_timer_get_time() - t0);
    if (steps > 10 && stepUs > stepMaxUs) stepMaxUs = stepUs;

    Snapshot s;
    s.steps = steps; s.mode = mode; s.cutReason = cutReason;
    s.th = th; s.thd = thd; s.thAccRaw = thAccRaw; s.aFwd = aFwd; s.aUp = aUp;
    s.x = x; s.v = v; s.psi = psi * RAD2DEG; s.yawRate = yawRate;
    s.u0 = u0; s.uL = uL; s.uR = uR; s.wL = wL; s.wR = wR;
    s.ready = thInit && nb >= BIAS_SAMPLES;
    s.stepMaxUs = stepMaxUs; s.imuTimeouts = imuTimeouts; s.i2cErrors = i2cErrors; s.staleReads = staleReads;
    s.thdCross = thdCross; s.balSteps = balSteps;
    s.encL = (int32_t)(cL * ENC_L_DIR); s.encR = (int32_t)(cR * ENC_R_DIR); s.encBadCnt = encBadCnt; s.yawBias = bias[IMU_GYRO_YAW];
    s.encDead = encDead; s.xr = xr; s.moveSt = moveSt; s.moveKind = mvKind; s.moveD = mvD; s.psiCmd = psiCmd * RAD2DEG;
    s.rest = rest; s.restSteps = restSteps; s.restExits = restExits;
    s.imuPwr = imuPwr; s.imuIntPin = imuIntPin; s.imuReinit = imuReinit; s.busResets = busResets;
    portENTER_CRITICAL(&snapMux); snap = s; portEXIT_CRITICAL(&snapMux);
  }
}

// ---------- supervisor (cekirdek 0) ----------
static void supervisorTask(void*) {
  while (!ctrlStarted) vTaskDelay(1);
  for (;;) {
    // Once damga, sonra saat: arada kesme gelip controlTask damgayi yenilerse fark eksiye dusmesin
    // (24.12: Wi-Fi acikken uint32 farki tasip yanlis WATCHDOG verdi).
    uint32_t beat = ctrlBeatUs;
    int32_t gap = (int32_t)((uint32_t)esp_timer_get_time() - beat);
    if (gap > WDT_MS * 1000 && !wdtTripped && !updating) {   // updating: motorlar zaten kapali, flash yazimi donguyu duraklatir
      enOff(); wdtTripped = true; }
    vTaskDelay(1);
  }
}

// ---------- seri (cekirdek 0) ----------
static Preferences prefs;
static void sendMode(uint8_t m) {
  portENTER_CRITICAL(&spMux); sp.modeReq = m; sp.modeSeq++; portEXIT_CRITICAL(&spMux);
}
static uint8_t lastMv = MV_NONE;              // serialTask: son yazilan hareket durumu
static void sendMove(uint8_t kind, float d) {  // cekirdek 0
  portENTER_CRITICAL(&spMux); sp.moveKind = kind; sp.moveD = d; sp.moveSeq++; portEXIT_CRITICAL(&spMux);
  lastMv = MV_NONE;
}
static Snapshot getSnap() { Snapshot s; portENTER_CRITICAL(&snapMux); s = snap; portEXIT_CRITICAL(&snapMux); return s; }

// Seri cikti: Serial'e yazar; Wi-Fi surumunde ayni satirlar WebSocket'ten metin olarak da gider (cekirdek 0).
class TeeOut : public Print {
 public:
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t* d, size_t n) override {
#ifdef WITH_COMM
    commLogWrite(d, n);
#endif
    return Serial.write(d, n);
  }
};
static TeeOut Out;

#ifdef WITH_COMM
// ---------- iletisim baglantisi (hepsi cekirdek 0) ----------
static QueueHandle_t commQ = nullptr;          // httpd / Wi-Fi gorevi -> serialTask (yalniz cekirdek 0)
static volatile bool phoneEstop = false;       // telefondan acil stop (B/T reddedilir)

bool commUpdateBegin() {                       // httpd gorevi
  uint8_t m = getSnap().mode;
  if (m != M_IDLE && m != M_FALLEN) return false;
  updating = true;                             // once kilit, sonra kapat: arada verilmis B/OTO istegi de duser
  sendMode(M_IDLE);
  vTaskDelay(pdMS_TO_TICKS(50));
  return true;
}
void commUpdateEnd() { vTaskDelay(pdMS_TO_TICKS(50)); updating = false; }   // once kontrol dongusu taze damga bassin

void commOnCommand(const CommCmd& c) {         // kisa: yalniz kuyruga koy
  if (!commQ) return;
  if (c.type == CC_DRIVE && c.a != 0 && uxQueueSpacesAvailable(commQ) < 4) return;   // ust uste hareket istegi durdurma komutlarinin yerini almasin
  xQueueSend(commQ, &c, 0);
}

void commFillTelemetry(TelemFrame& f) {        // telemetryTask (cekirdek 0), Snapshot kopyasindan
  Snapshot s = getSnap();
  f.tMs = millis();
  f.thDeg = s.th; f.thdDps = s.thd; f.accFwdG = s.aFwd; f.accUpG = s.aUp;
  f.vMps = s.v; f.psiDeg = s.psi;
  const bool moving = s.mode == M_BAL && (s.moveSt == MV_RUN || s.moveSt == MV_STOP), turning = moving && s.moveKind == MK_TURN;
  f.motion = s.mode != M_BAL ? 0 : turning ? 3 : moving ? 2 : 1;
  f.dir = !moving ? 0 : turning ? (s.moveD > 0 ? 3 : 4) : (s.moveD > 0 ? 1 : 2);
  f.vbat = VBAT_NOM; f.vbatValid = VBAT_FITTED; f.charging = false; f.lowBatt = false;
  f.fallen = s.mode == M_FALLEN;
  f.estop = phoneEstop;
  f.imuFault = s.mode == M_FALLEN && s.cutReason == CUT_IMU;
  f.armed = s.mode == M_ARMED || s.mode == M_BAL;
  f.watchdog = wdtTripped;
  if (!s.ready) f.state = RS_KALIBRASYON;
  else if (phoneEstop) f.state = RS_ACIL_STOP;
  else if (s.mode == M_BAL) f.state = turning ? RS_DONUS : moving ? RS_HAREKET : RS_DENGE_TUT;
  else if (s.mode == M_FALLEN) f.state = RS_DUSTU;
  else if (s.mode == M_SIGN) f.state = RS_TEST;
  else f.state = RS_BEKLEME;
}

static const char* gloveName(uint8_t c) {
  static const char* n[] = {"DUR", "ILERI", "GERI", "SOL", "SAG"};
  return c < 5 ? n[c] : "?";
}
static void gloveApply(uint8_t c) {            // eldiven yalniz hareket ettirir, dengeyi acmaz
  Out.printf(">> ELDIVEN: %s\n", gloveName(c));
  switch (c) {
    case 1: sendMove(MK_LIN, GLOVE_MOVE_M); break;
    case 2: sendMove(MK_LIN, -GLOVE_MOVE_M); break;
    case 3: sendMove(MK_TURN, GLOVE_TURN_DEG * DEG2RAD); break;    // sapma + sola
    case 4: sendMove(MK_TURN, -GLOVE_TURN_DEG * DEG2RAD); break;
    default: sendMove(MK_STOP, 0); break;
  }
}

// Telefondan hareket: eldivenle ayni yol (sendMove); dengede degilken kontrol dongusu reddeder.
static bool phoneMove = false;                 // son hareket istegi telefondan: baglanti koparsa durdurulur
static void phoneDrive(uint8_t c, int v) {
  if (c == 0) { Out.println(">> TELEFON: DUR"); sendMove(MK_STOP, 0); return; }
  const bool lin = c <= 2;
  if (phoneEstop) { Out.println("?? TELEFON: hareket reddedildi, acil stop acik ('birak')"); return; }
  if (lin ? (v < 2 || v > lroundf(MOVE_D_MAX * 100)) : (v < 5 || v > 180)) { Out.printf("?? TELEFON: hareket reddedildi, %s %d sinir disi\n", gloveName(c), v); return; }
  Out.printf(">> TELEFON: %s %d %s\n", gloveName(c), v, lin ? "cm" : "deg");
  const float d = lin ? v * 0.01f : v * DEG2RAD;                  // + ileri, + sola
  sendMove(lin ? MK_LIN : MK_TURN, (c == 1 || c == 3) ? d : -d);
  phoneMove = true;
}

static void commPoll() {                       // serialTask dongusunden
  CommCmd c;
  while (commQ && xQueueReceive(commQ, &c, 0) == pdTRUE) {
    if (c.type == CC_ESTOP) { phoneEstop = true; sendMode(M_IDLE); Out.println(">> TELEFON: ACIL STOP (motorlar kapali, 'birak' ile coz)"); }
    else if (c.type == CC_RELEASE) { phoneEstop = false; Out.println(">> TELEFON: acil stop birakildi"); }
    else if (c.type == CC_GLOVE) { phoneMove = false; gloveApply(c.a); }
    else if (c.type == CC_DRIVE) phoneDrive(c.a, c.v);
  }
  if (phoneMove && millis() - commLastPhoneMs() > PHONE_LINK_TIMEOUT_MS) {
    phoneMove = false;
    const uint8_t st = getSnap().moveSt;
    if (st == MV_RUN || st == MV_STOP) { Out.println(">> TELEFON: baglanti koptu, hareket durduruluyor"); sendMove(MK_STOP, 0); }
  }
  static uint32_t noteSeq = 0;
  char buf[96];
  while (commNoteRead(noteSeq, buf, sizeof(buf))) Out.printf(">> %s\n", buf);
}
#endif

static void serialTask(void*) {
  while (initErr < 0) vTaskDelay(pdMS_TO_TICKS(10));
  Out.println();
#ifdef WITH_COMM
  Out.println("=== ADIM 7: denge + Wi-Fi/WebSocket telemetri + ESP-NOW ===");
#else
  Out.println("=== ADIM 6: denge ===");
#endif
  if (initErr) { Out.println("HATA: MPU6050 acilmadi."); vTaskDelete(nullptr); return; }
  if (initTries) Out.printf("UYARI: MPU %d kez acilamadi, I2C kurtarmayla acildi\n", initTries);
  float th0, gs; bool yawOn;
  portENTER_CRITICAL(&spMux); th0 = sp.th0Deg; gs = sp.gainScale; yawOn = sp.yawOn; portEXIT_CRITICAL(&spMux);
  Out.printf("K = [%.2f %.2f %.2f %.3f] x %.2f, K_THD x %.2f | th0 %.2f deg | sapma %s | olu bolge telafisi %s | egim kesme %.0f | Vpil %.1f (sabit)\n",
                K_X, K_V, K_TH, K_THD, gs, THD_SCALE_INIT, th0, yawOn ? "acik" : "kapali", DB_ON_INIT ? "acik" : "kapali", TILT_CUTOFF_DEG, VBAT_NOM);
  Out.println("Komut: T isaret | B denge | S dur | Z th0 olc | +/- th0 | W kaydet | G <k> | P <k> | F <Hz> | Y sapma | D olu bolge | R <V> olu bolge rampasi | N <0/1> durgun mod | M <m> hareket (0 dur) | L <deg> donus | E <0..4> eldiven taklidi");
  Out.printf("Enkoder hatlari: sol A %c B %c | sag A %c B %c (X = bosta: kablo/besleme yok)\n", encLine[0], encLine[1], encLine[2], encLine[3]);
  Out.println("ROBOTU 2 s KIPIRDATMA (gyro sifir hatasi)...");
  Out.println("Sutun: t_ms mod th thd[deg,deg/s] x[mm] v[mm/s] psi yaw[deg,deg/s] u0 uL uR[V]");

  char line[24]; int n = 0;
  uint32_t lastEncBad = 0;
  bool readyRep = false, wdtRep = false;
  bool autoOn = AUTO_BALANCE; uint32_t upMs = 0, armMs = 0, offMs = 0, retryMs = AUTO_RETRY_MS;   // kendi kendine dengeye gecme
  uint8_t lastMode = 255;
  uint32_t lastLog = 0, lastSlow = 0, lastCross = 0, lastBal = 0, lastTo = 0, lastI2c = 0;
  for (;;) {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\r') continue;
      if (c != '\n') { if (n < 23) line[n++] = c; continue; }
      line[n] = 0; n = 0;
      char k = toupper(line[0]);
      Snapshot s = getSnap();
#ifdef WITH_COMM
      if (updating) continue;
      if ((k == 'T' || k == 'B') && phoneEstop) { Out.println("?? telefon acil stopu acik ('birak')"); continue; }
#endif
      if (k == 'T') sendMode(M_SIGN);
      else if (k == 'B') { autoOn = AUTO_BALANCE; sendMode(M_ARMED); }
      else if (k == 'S') { autoOn = false; sendMode(M_IDLE); if (wdtTripped) { wdtTripped = false; wdtRep = false; } }
      else if (k == 'Z') {
        double sum = 0; int cnt = 0; uint32_t lastStep = 0;
        uint32_t tEnd = millis() + 500;
        while (millis() < tEnd) {
          Snapshot q = getSnap();
          if (q.steps != lastStep) { sum += q.thAccRaw; cnt++; lastStep = q.steps; }
          vTaskDelay(1);
        }
        float v = sum / cnt;
        portENTER_CRITICAL(&spMux); sp.th0Deg = v; portEXIT_CRITICAL(&spMux);
        Out.printf(">> th0 = %.2f deg (%d ornek). Kaydetmek icin W\n", v, cnt);
      }
      else if (k == '+' || k == '-') {
        float d = (k == '+') ? 0.2f : -0.2f;
        portENTER_CRITICAL(&spMux); sp.th0Deg += d; th0 = sp.th0Deg; portEXIT_CRITICAL(&spMux);
        Out.printf(">> th0 = %.2f deg\n", th0);
      }
      else if (k == 'W') {
        if (s.mode == M_BAL || s.mode == M_SIGN) { Out.println("?? once S (flash yazimi kontrolu durdurur)"); continue; }
        portENTER_CRITICAL(&spMux); th0 = sp.th0Deg; portEXIT_CRITICAL(&spMux);
        prefs.putFloat("th0", th0);
        Out.printf(">> NVS: th0 = %.2f deg\n", th0);
      }
      else if (k == 'G') {
        float g = atof(line + 1);
        if (g < 0.5f || g > 1.5f) { Out.println("?? G 0.5..1.5"); continue; }
        portENTER_CRITICAL(&spMux); sp.gainScale = g; portEXIT_CRITICAL(&spMux);
        Out.printf(">> kazanc carpani %.2f\n", g);
      }
      else if (k == 'O') {
        float d = atof(line + 1);
        if (d < -40 || d > 0) { Out.println("?? O -40..0"); continue; }
        portENTER_CRITICAL(&spMux); sp.th0Deg = d; portEXIT_CRITICAL(&spMux);
        Out.printf(">> th0 = %.2f deg\n", d);
      }
      else if (k == 'P') {
        float g = atof(line + 1);
        if (g < 0.2f || g > 1.5f) { Out.println("?? P 0.2..1.5"); continue; }
        portENTER_CRITICAL(&spMux); sp.thdScale = g; portEXIT_CRITICAL(&spMux);
        Out.printf(">> K_THD carpani %.2f\n", g);
      }
      else if (k == 'F') {
        float f = atof(line + 1);
        if (f != 0.0f && (f < 3.0f || f > 50.0f)) { Out.println("?? F 0 (kapali) ya da 3..50 Hz"); continue; }
        portENTER_CRITICAL(&spMux); sp.uLpfHz = f; portEXIT_CRITICAL(&spMux);
        Out.printf(">> u suzgeci %s %.1f Hz\n", f > 0 ? "acik" : "kapali", f);
      }
      else if (k == 'R') {
        float r = atof(line + 1);
        if (r < 0.05f || r > 2.0f) { Out.println("?? R 0.05..2 V"); continue; }
        portENTER_CRITICAL(&spMux); sp.dbRampV = r; portEXIT_CRITICAL(&spMux);
        Out.printf(">> olu bolge telafisi rampasi %.2f V\n", r);
      }
      else if (k == 'D') {
        bool on;
        portENTER_CRITICAL(&spMux); sp.dbOn = !sp.dbOn; on = sp.dbOn; portEXIT_CRITICAL(&spMux);
        Out.printf(">> olu bolge telafisi %s\n", on ? "acik" : "kapali");
      }
      else if (k == 'M') {
        float d = atof(line + 1);
        if (d != 0 && (fabsf(d) < 0.02f || fabsf(d) > MOVE_D_MAX)) { Out.printf("?? M +-0.02..%.2f m, M 0 dur\n", MOVE_D_MAX); continue; }
        sendMove(d == 0 ? MK_STOP : MK_LIN, d);
        Out.printf(">> hareket istegi %+.2f m\n", d);
      }
      else if (k == 'L') {
        float d = atof(line + 1);
        if (fabsf(d) < 5 || fabsf(d) > 180) { Out.println("?? L +-5..180 derece (+ sola)"); continue; }
        sendMove(MK_TURN, d * DEG2RAD);
        Out.printf(">> donus istegi %+.0f deg\n", d);
      }
#ifdef WITH_COMM
      else if (k == 'E') {                                    // eldivensiz deneme: E 0..4
        int c = atoi(line + 1);
        if (c < 0 || c > 4) { Out.println("?? E 0..4"); continue; }
        gloveApply(c);
      }
#endif
      else if (k == 'N') {
        bool on = atoi(line + 1) != 0;
        portENTER_CRITICAL(&spMux); sp.restOn = on; portEXIT_CRITICAL(&spMux);
        Out.printf(">> durgun mod %s\n", on ? "acik" : "kapali");
      }
      else if (k == 'Y') {
        portENTER_CRITICAL(&spMux); sp.yawOn = !sp.yawOn; yawOn = sp.yawOn; portEXIT_CRITICAL(&spMux);
        Out.printf(">> sapma kontrolu %s\n", yawOn ? "acik" : "kapali");
      }
      else if (line[0]) Out.println("?? komut: T B S Z + - O W G P F Y D R N");
    }

#ifdef WITH_COMM
    commPoll();
#endif
    Snapshot s = getSnap();
    if (s.ready && !readyRep) { Out.println(">> hazir"); readyRep = true; }
    if (wdtTripped && !wdtRep) { Out.println(">> WATCHDOG kesti"); wdtRep = true; }
    if (s.mode != lastMode) {
      Out.printf(">> mod: %s", modeName(s.mode));
      if (s.mode == M_FALLEN) Out.printf(" (%s)", cutName(s.cutReason));
      if (s.mode == M_ARMED) Out.printf(" (robotu dik tut: |th| < %.0f deg, %.2f s)", TILT_START_DEG, START_HOLD_S);
      Out.println();
      lastMode = s.mode;
    }
    if (s.moveSt != lastMv) {
      lastMv = s.moveSt;
      static const char* mvN[] = {"-", "basladi", "BITTI", "RED: enkoderler henuz saymadi (tekerleri elle cevir)", "BIRAKILDI: teker saymiyor ya da konum hatasi buyuk", "RED: once denge (B)", "durduruluyor", "DURDU"};
      if (lastMv) Out.printf(">> hareket %s | x %+.0f mm, ref %+.0f mm | psi %+.1f, ref %+.1f deg | enk L %ld R %ld\n", mvN[lastMv], s.x * 1000, s.xr * 1000, s.psi, s.psiCmd, (long)s.encL, (long)s.encR);
    }
    if (s.encBadCnt != lastEncBad) {
      lastEncBad = s.encBadCnt;
      Out.printf(">> UYARI: gyro ile enkoder donusu uyusmuyor (enk L %ld R %ld), konum saglam teker + gyrodan\n", (long)s.encL, (long)s.encR);
    }
    uint32_t now = millis();
    // Bilgisayarsiz calisma: robot dik ve sakin tutulunca dengeye gec; dusunce AUTO_RETRY_MS (motor gucu yoktuysa AUTO_RETRY_NOPWR_MS) bekle, yine dik tutulunca devam et.
    // Seri 'S' ve telefon acil stopu bunu kapatir ('B' yeniden acar). Kart acilirken robot dikse motorlar kendiliginden calisir!
    if (autoOn) {
      bool off = s.mode == M_IDLE || s.mode == M_FALLEN, hold = false;
#ifdef WITH_COMM
      hold = phoneEstop || updating;
#endif
      if (!off) offMs = now;
      if (s.mode == M_FALLEN) retryMs = s.cutReason == CUT_NOPWR ? AUTO_RETRY_NOPWR_MS : AUTO_RETRY_MS;
      if (!off || hold || !s.ready || wdtTripped || fabsf(s.th) > AUTO_TH_DEG || fabsf(s.thd) > AUTO_THD_DPS) upMs = now;
      if (off && now - upMs >= AUTO_STILL_MS && (offMs == 0 || now - offMs >= retryMs)) {
        if (s.mode == M_FALLEN) { sendMode(M_IDLE); vTaskDelay(pdMS_TO_TICKS(20)); }
        else { Out.println(">> OTO: robot dik, dengeye geciliyor"); sendMode(M_ARMED); armMs = upMs = now; vTaskDelay(pdMS_TO_TICKS(20)); }
      }
      if (s.mode == M_ARMED && now - armMs > 4000) { sendMode(M_IDLE); armMs = now; }
    }
    bool active = (s.mode == M_BAL || s.mode == M_SIGN || s.mode == M_ARMED);
    if (now - lastLog >= (active ? 1000 / LOG_HZ : 500)) {
      lastLog = now;
      Out.printf("%lu %c %+6.2f %+7.1f %+6.0f %+6.0f %+6.1f %+6.1f %+5.2f %+5.2f %+5.2f\n",
                    (unsigned long)now, (s.mode == M_BAL && s.rest) ? 'd' : modeName(s.mode)[0], s.th, s.thd, s.x * 1000, s.v * 1000,
                    s.psi, s.yawRate, s.u0, s.uL, s.uR);
    }
    if (now - lastSlow >= 5000) {
      lastSlow = now;
      uint32_t dc = s.thdCross - lastCross, db = s.balSteps - lastBal;
      lastCross = s.thdCross; lastBal = s.balSteps;
      float fOsc = db ? 0.5f * dc / (db * TS) : 0.0f;   // DENGE'deki thd isaret degisimi -> Hz
      Out.printf("# adim_max %lu us | imu_kacan %lu | i2c_hata %lu | bos_int %lu | adim %lu | titresim %.1f Hz | durgun %.1f s, uyanma %lu | gyro_z %+.2f | enk L %ld R %ld%s\n",
                    (unsigned long)s.stepMaxUs, (unsigned long)s.imuTimeouts, (unsigned long)s.i2cErrors,
                    (unsigned long)s.staleReads, (unsigned long)s.steps, fOsc,
                    s.restSteps * TS, (unsigned long)s.restExits, s.yawBias, (long)s.encL, (long)s.encR, s.encDead == 1 ? " (sol yok)" : s.encDead == 2 ? " (sag yok)" : "");
      if (s.imuTimeouts != lastTo || s.imuReinit || s.busResets || s.i2cErrors != lastI2c) {
        Out.printf("# IMU teshis: PWR_MGMT_1 %s0x%02X | INT pini %u | yeniden ayar %lu | hat kurtarma %lu\n",
                      s.imuPwr == 0xFFFF ? "CEVAP YOK " : "", s.imuPwr & 0xFF, s.imuIntPin, (unsigned long)s.imuReinit,
                      (unsigned long)s.busResets);
      }
      lastTo = s.imuTimeouts; lastI2c = s.i2cErrors;
#ifdef WITH_COMM
      bool gLock = false; uint8_t gRaw = commGloveRaw(gLock);
      Out.printf("# iletisim: WebSocket istemci %lu | eldiven %s, %lu paket, ham komut %s%s | bos yigin %lu B\n", (unsigned long)commClientCount(),
                    commGloveLinked() ? "bagli" : "yok", (unsigned long)commGlovePackets(), gloveName(gRaw),
                    gLock ? " (kilitli: once DUR)" : "", (unsigned long)ESP.getFreeHeap());
#endif
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void setup() {
  motorPinsOff();  // ilk is (kural 10)
  Serial.begin(115200);
  delay(300);
  encLineTest();
  prefs.begin("denge", false);
  float th0 = prefs.getFloat("th0", IMU_TH0_DEG_INIT);   // kalibrasyon NVS'de (kural 6)
  sp.th0Deg = th0;
  ledcAttach(PIN_MOT_L_RPWM, PWM_FREQ, PWM_BITS); ledcAttach(PIN_MOT_L_LPWM, PWM_FREQ, PWM_BITS);
  ledcAttach(PIN_MOT_R_RPWM, PWM_FREQ, PWM_BITS); ledcAttach(PIN_MOT_R_LPWM, PWM_FREQ, PWM_BITS);
  motorsCoast();
  unitL = makeQuadUnit(PIN_ENC_L_A, PIN_ENC_L_B);
  unitR = makeQuadUnit(PIN_ENC_R_A, PIN_ENC_R_B);
  xTaskCreatePinnedToCore(controlTask, "ctrl", 4096, nullptr, configMAX_PRIORITIES - 1, &ctrlHandle, 1);
  xTaskCreatePinnedToCore(supervisorTask, "sup", 2048, nullptr, configMAX_PRIORITIES - 2, nullptr, 0);
#ifdef WITH_COMM
  commQ = xQueueCreate(8, sizeof(CommCmd));
#endif
  xTaskCreatePinnedToCore(serialTask, "ser", 4096, nullptr, 1, nullptr, 0);
#ifdef WITH_COMM
  commStart();                                  // commTask + telemetryTask, cekirdek 0
#endif
}

void loop() {
  vTaskDelete(nullptr);  // loop bos (kural 4)
}
