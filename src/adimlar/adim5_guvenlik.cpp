// ADIM 5 - Guvenlik  (pio run -e adim5 -t upload)
// Amac: son firmware'in iskeleti (controlTask + supervisor) ve uc koruma:
//   (a) egim kesmesi: |th| > TILT_CUTOFF_DEG -> AYNI adimda EN = 0, kilitlenir (yeniden 'A' ister)
//   (b) watchdog: controlTask 15 ms adim atmazsa supervisor (cekirdek 0) EN = 0 yapar
//   (c) IMU kaybi: 20 ms veri yok ya da 3 ardisik I2C hatasi -> EN = 0
// Motor: 'A' ile iki teker yavasca ILERI (TEST_V volt, pil gerilimiyle olceklenir), en cok ARM_S saniye.
// Seri komut (115200, \n):
//   A   motorlari ac (|th| < ARM_MAX_DEG olmali)      S   durdur
//   Z   robot dikken th0'i olc (yalniz RAM; config.h'ye elle yazilacak)
//   H   watchdog testi: controlTask 300 ms takilir (motorlar donerken)
// Kurallar: controlTask'ta Serial/delay/malloc yok (1), I2C yalniz controlTask (2),
// veri yalniz Setpoint/Snapshot + portMUX (3), loop bos (4).
#include <Arduino.h>
#include <Wire.h>
#include <driver/pulse_cnt.h>
#include <esp_timer.h>
#include "../config.h"

// ---------- Test parametreleri ----------
constexpr float TEST_V        = 1.2f;    // V (~%10 gorev @ 12 V, ~80 dev/dk)
constexpr float ARM_MAX_DEG   = 10.0f;   // acmak icin |th| siniri
constexpr float ARM_S         = 20.0f;   // s, motorlar en cok bu kadar acik kalir
constexpr int   WDT_MS        = 15;      // supervisor esigi
constexpr int   IMU_LOST_MS   = 20;
constexpr int   HANG_MS       = 300;

constexpr int   PWM_MAX = (1 << PWM_BITS) - 1;
constexpr float RAD2DEG = 57.29578f;

// ---------- MPU6050 ----------
constexpr uint8_t MPU_ADDR = 0x68;
constexpr float ACC_LSB_PER_G = 8192.0f, GYRO_LSB_PER_DPS = 65.5f;
constexpr int BIAS_SAMPLES = 400;

// ---------- Durum / neden kodlari ----------
enum CutReason : uint8_t { CUT_NONE = 0, CUT_TILT, CUT_WDT, CUT_IMU, CUT_TIMEOUT, CUT_USER };
static const char* cutName(uint8_t r) {
  switch (r) { case CUT_TILT: return "EGIM"; case CUT_WDT: return "WATCHDOG"; case CUT_IMU: return "IMU KAYBI";
               case CUT_TIMEOUT: return "SURE DOLDU"; case CUT_USER: return "KULLANICI"; default: return "-"; }
}

// ---------- Cekirdekler arasi veri (kural 3) ----------
struct Setpoint {            // cekirdek 0 -> 1
  uint32_t armSeq;           // her 'A' bir artirir
  uint32_t stopSeq;          // her 'S' bir artirir
  uint32_t zeroSeq;          // her 'Z' bir artirir
  uint32_t hangSeq;          // her 'H' bir artirir
};
struct Snapshot {            // cekirdek 1 -> 0
  float th, thAcc, thd;      // deg, deg, deg/s
  float th0;                 // deg
  float wL, wR;              // dev/dk (ileri +)
  bool  ready, armed, en;
  uint8_t cutReason;
  float cutTh;               // kesildigi adimdaki egim
  uint32_t steps, imuTimeouts, i2cErrors;
  uint32_t stepMaxUs, latMaxUs;  // adim suresi, INT -> PWM gecikmesi (en buyuk)
  uint32_t armRejects;
};
static Setpoint sp = {};
static Snapshot snap = {};
static portMUX_TYPE spMux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE snapMux = portMUX_INITIALIZER_UNLOCKED;

// Watchdog: controlTask her adimda yazar, supervisor okur (32 bit hizali yazma atomik).
static volatile uint32_t ctrlBeatUs = 0;
static volatile bool wdtTripped = false;      // supervisor kurar, controlTask kilit olarak gorur
static volatile uint32_t wdtGapUs = 0;
static volatile bool ctrlStarted = false;

// ---------- Motor cikisi ----------
static void motorPinsOff() {
  const int enPins[]  = {PIN_MOT_L_EN, PIN_MOT_R_EN};
  const int pwmPins[] = {PIN_MOT_L_RPWM, PIN_MOT_L_LPWM, PIN_MOT_R_RPWM, PIN_MOT_R_LPWM};
  for (int p : enPins)  { digitalWrite(p, LOW); pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  for (int p : pwmPins) { digitalWrite(p, LOW); pinMode(p, OUTPUT); digitalWrite(p, LOW); }
}
static inline void enOff() {                 // her iki cekirdekten cagrilabilir (GPIO W1TC, atomik)
  digitalWrite(PIN_MOT_L_EN, LOW);
  digitalWrite(PIN_MOT_R_EN, LOW);
}
static void motorsCoast() {
  enOff();
  ledcWrite(PIN_MOT_L_RPWM, 0); ledcWrite(PIN_MOT_L_LPWM, 0);
  ledcWrite(PIN_MOT_R_RPWM, 0); ledcWrite(PIN_MOT_R_LPWM, 0);
}
// u: teker ileri yonunde volt. Gorev = u / Vpil (kural 7).
static void motorVolt(int rpwm, int lpwm, float dir, float u, float vbat) {
  float raw = dir * u / vbat;
  if (raw > 1) raw = 1;
  if (raw < -1) raw = -1;
  uint32_t d = (uint32_t)(fabsf(raw) * PWM_MAX + 0.5f);
  if (raw >= 0) { ledcWrite(lpwm, 0); ledcWrite(rpwm, d); }
  else          { ledcWrite(rpwm, 0); ledcWrite(lpwm, d); }
}

// ---------- Enkoder ----------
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

static TaskHandle_t ctrlHandle = nullptr;
static volatile int64_t intUs = 0;
static void IRAM_ATTR onImuInt() {
  intUs = esp_timer_get_time();
  BaseType_t hp = pdFALSE;
  vTaskNotifyGiveFromISR(ctrlHandle, &hp);
  if (hp) portYIELD_FROM_ISR();
}

static volatile int initErr = -1;   // -1 suruyor, 0 tamam, >0 hata

// ---------- controlTask (cekirdek 1, en yuksek oncelik) ----------
static void controlTask(void*) {
  // Acilis (bir kez): I2C + MPU ayari. Burada vTaskDelay serbest: dongu henuz baslamadi.
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  Wire.setTimeOut(5);
  uint8_t who = 0;
  bool ok = readRegs(0x75, &who, 1);
  ok = ok && writeReg(0x6B, 0x80); vTaskDelay(pdMS_TO_TICKS(100));
  ok = ok && writeReg(0x6B, 0x01); vTaskDelay(pdMS_TO_TICKS(10));
  ok = ok && writeReg(0x19, 4) && writeReg(0x1A, 3) && writeReg(0x1B, 1 << 3) && writeReg(0x1C, 1 << 3);
  ok = ok && writeReg(0x37, 0x00) && writeReg(0x38, 0x01);
  initErr = ok ? 0 : 1;
  if (!ok) { vTaskDelete(nullptr); return; }
  pinMode(PIN_IMU_INT, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_IMU_INT), onImuInt, RISING);

  const float vbat = VBAT_NOM;  // DOGRULA: bolucu takilinca ADC'den oku (VBAT_FITTED)
  float th0 = IMU_TH0_DEG_INIT;
  float th = 0;
  bool thInit = false;
  float bias[3] = {0, 0, 0};
  double bsum[3] = {0, 0, 0};
  int nb = 0;
  bool armed = false;
  uint8_t cutReason = CUT_NONE;
  float cutTh = 0;
  uint32_t steps = 0, imuTimeouts = 0, i2cErrors = 0, i2cRun = 0, armRejects = 0;
  uint32_t stepMaxUs = 0, latMaxUs = 0, armStartStep = 0;
  int64_t lastGoodUs = esp_timer_get_time();
  Setpoint mySp = {};
  uint32_t lastArm = 0, lastStop = 0, lastZero = 0, lastHang = 0;
  bool firstSp = true;
  int encPrevL = 0, encPrevR = 0;
  float wL = 0, wR = 0;
  float thAcc = 0, thd = 0;
  uint8_t b[14];

  ctrlBeatUs = (uint32_t)esp_timer_get_time();
  ctrlStarted = true;
  for (;;) {
    // 10 ms bekle: INT gelmezse yine de adim at (watchdog 15 ms'den once, IMU kaybi 20 ms'de)
    bool gotInt = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10)) != 0;
    int64_t t0 = esp_timer_get_time();
    ctrlBeatUs = (uint32_t)t0;
    steps++;
    if (!gotInt) imuTimeouts++;

    // --- Setpoint al (kural 3) ---
    portENTER_CRITICAL(&spMux); mySp = sp; portEXIT_CRITICAL(&spMux);
    if (firstSp) { lastArm = mySp.armSeq; lastStop = mySp.stopSeq; lastZero = mySp.zeroSeq; lastHang = mySp.hangSeq; firstSp = false; }

    // --- Olcum ---
    bool imuOk = gotInt && readRegs(0x3B, b, 14);
    if (gotInt && !imuOk) { i2cErrors++; i2cRun++; }
    if (imuOk) {
      i2cRun = 0;
      lastGoodUs = t0;
      int16_t r[7];
      for (int i = 0; i < 7; i++) r[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
      float a[3] = {r[0] / ACC_LSB_PER_G, r[1] / ACC_LSB_PER_G, r[2] / ACC_LSB_PER_G};
      float g[3] = {r[4] / GYRO_LSB_PER_DPS, r[5] / GYRO_LSB_PER_DPS, r[6] / GYRO_LSB_PER_DPS};
      if (nb < BIAS_SAMPLES) {
        for (int i = 0; i < 3; i++) bsum[i] += g[i];
        if (++nb == BIAS_SAMPLES) for (int i = 0; i < 3; i++) bias[i] = bsum[i] / nb;
      }
      float thAccRaw = atan2f(-IMU_FWD_SIGN * a[IMU_AX_FWD], a[IMU_AX_UP]) * RAD2DEG;
      thAcc = thAccRaw - th0;
      thd = IMU_PITCH_SIGN * (g[IMU_GYRO_PITCH] - bias[IMU_GYRO_PITCH]);
      if (!thInit) { th = thAcc; thInit = true; }
      else th = CF_ALPHA * (th + thd * TS) + (1.0f - CF_ALPHA) * thAcc;
      if (mySp.zeroSeq != lastZero) {           // 'Z': dik dururken th0 = ivmeolcer egimi
        lastZero = mySp.zeroSeq;
        th0 = thAccRaw; th = 0; thAcc = 0;
      }
    }
    int cL = 0, cR = 0;
    pcnt_unit_get_count(unitL, &cL); pcnt_unit_get_count(unitR, &cR);
    float kW = 60.0f / (ENC_CPR * TS);
    wL = 0.9f * wL + 0.1f * (cL - encPrevL) * ENC_L_DIR * kW;
    wR = 0.9f * wR + 0.1f * (cR - encPrevR) * ENC_R_DIR * kW;
    encPrevL = cL; encPrevR = cR;

    // --- Guvenlik: ONCE kes, sonra baska is (kural 5) ---
    bool imuLost = (t0 - lastGoodUs) > IMU_LOST_MS * 1000 || i2cRun >= 3;
    uint8_t cutNow = CUT_NONE;
    if (wdtTripped)                                   cutNow = CUT_WDT;
    else if (imuLost)                                 cutNow = CUT_IMU;
    else if (thInit && fabsf(th) > TILT_CUTOFF_DEG)   cutNow = CUT_TILT;
    else if (mySp.stopSeq != lastStop)                cutNow = CUT_USER;
    else if (armed && (steps - armStartStep) * TS > ARM_S) cutNow = CUT_TIMEOUT;
    lastStop = mySp.stopSeq;
    if (cutNow != CUT_NONE) {
      enOff();                                        // EN = 0 bu adimda
      if (armed) { cutReason = cutNow; cutTh = th; }
      armed = false;
    }

    // --- Acma istegi ---
    if (mySp.armSeq != lastArm) {
      lastArm = mySp.armSeq;
      if (cutNow == CUT_NONE && thInit && nb >= BIAS_SAMPLES && fabsf(th) < ARM_MAX_DEG) {
        armed = true; armStartStep = steps; cutReason = CUT_NONE;
      } else armRejects++;
    }

    // --- Watchdog testi: 'H' -> motorlar donerken 300 ms takil ---
    bool hung = false;
    if (mySp.hangSeq != lastHang) {
      lastHang = mySp.hangSeq;
      hung = true;
      int64_t until = esp_timer_get_time() + HANG_MS * 1000;
      while (esp_timer_get_time() < until) { /* bilerek takiliyoruz */ }
    }

    // --- Cikis ---
    if (armed && !wdtTripped) {
      motorVolt(PIN_MOT_L_RPWM, PIN_MOT_L_LPWM, MOT_L_DIR, TEST_V, vbat);
      motorVolt(PIN_MOT_R_RPWM, PIN_MOT_R_LPWM, MOT_R_DIR, TEST_V, vbat);
      digitalWrite(PIN_MOT_L_EN, HIGH);
      digitalWrite(PIN_MOT_R_EN, HIGH);
    } else {
      motorsCoast();
    }

    // --- Olcum: sure ve gecikme ---
    int64_t t1 = esp_timer_get_time();
    uint32_t stepUs = (uint32_t)(t1 - t0);
    if (!hung && steps > 10) {                        // takilma testi adimini sayma (bilerek uzun)
      if (stepUs > stepMaxUs) stepMaxUs = stepUs;
      if (gotInt) {
        uint32_t lat = (uint32_t)(t1 - intUs);
        if (lat > latMaxUs) latMaxUs = lat;
      }
    }

    // --- Snapshot (kural 3) ---
    Snapshot s;
    s.th = th; s.thAcc = thAcc; s.thd = thd; s.th0 = th0; s.wL = wL; s.wR = wR;
    s.ready = thInit && nb >= BIAS_SAMPLES; s.armed = armed;
    s.en = digitalRead(PIN_MOT_L_EN) || digitalRead(PIN_MOT_R_EN);
    s.cutReason = cutReason; s.cutTh = cutTh;
    s.steps = steps; s.imuTimeouts = imuTimeouts; s.i2cErrors = i2cErrors;
    s.stepMaxUs = stepMaxUs; s.latMaxUs = latMaxUs; s.armRejects = armRejects;
    portENTER_CRITICAL(&snapMux); snap = s; portEXIT_CRITICAL(&snapMux);
  }
}

// ---------- supervisor (cekirdek 0): watchdog ----------
static void supervisorTask(void*) {
  while (!ctrlStarted) vTaskDelay(1);
  for (;;) {
    uint32_t gap = (uint32_t)esp_timer_get_time() - ctrlBeatUs;
    if (gap > WDT_MS * 1000 && !wdtTripped) {
      enOff();                    // controlTask'i beklemeden kes
      wdtGapUs = gap;
      wdtTripped = true;          // kilit: yeniden acilis 'A' ile
    }
    vTaskDelay(1);                // 1 ms (FreeRTOS tik 1 kHz)
  }
}

// ---------- seri (cekirdek 0) ----------
static void serialTask(void*) {
  while (initErr < 0) vTaskDelay(pdMS_TO_TICKS(10));
  Serial.println();
  Serial.println("=== ADIM 5: guvenlik ===");
  if (initErr) { Serial.println("HATA: MPU6050 acilmadi (adim 2'ye don)."); vTaskDelete(nullptr); return; }
  Serial.printf("Egim kesme %.0f deg | watchdog %d ms | IMU kaybi %d ms | test %.1f V, en cok %.0f s\n",
                TILT_CUTOFF_DEG, WDT_MS, IMU_LOST_MS, TEST_V, ARM_S);
  Serial.println("Komut: A ac | S durdur | Z th0 olc (dik tut) | H watchdog testi");
  Serial.println("ROBOTU 2 s KIPIRDATMA (gyro sifir hatasi)...");
  Serial.println("Sutun: th thAcc [deg] thd [deg/s] | EN | wL wR [dev/dk] | son kesme | adim_max gecikme_max [us] | imu_kacan i2c_hata");

  char line[16]; int n = 0;
  uint32_t lastPrint = 0;
  bool wdtReported = false, readyReported = false;
  bool lastArmed = false;
  uint32_t lastRejects = 0;
  for (;;) {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\r') continue;
      if (c != '\n') { if (n < 15) line[n++] = c; continue; }
      line[n] = 0; n = 0;
      char k = toupper(line[0]);
      if (k == 'A') {
        if (wdtTripped) { wdtTripped = false; wdtReported = false; }  // watchdog kilidini 'A' cozer
        portENTER_CRITICAL(&spMux); sp.armSeq++; portEXIT_CRITICAL(&spMux);
      } else if (k == 'S') { portENTER_CRITICAL(&spMux); sp.stopSeq++; portEXIT_CRITICAL(&spMux); }
      else if (k == 'Z') { portENTER_CRITICAL(&spMux); sp.zeroSeq++; portEXIT_CRITICAL(&spMux); Serial.println(">> th0 olculdu"); }
      else if (k == 'H') { portENTER_CRITICAL(&spMux); sp.hangSeq++; portEXIT_CRITICAL(&spMux); Serial.printf(">> controlTask %d ms takilacak\n", HANG_MS); }
      else if (line[0]) Serial.println("?? komut: A | S | Z | H");
    }
    Snapshot s;
    portENTER_CRITICAL(&snapMux); s = snap; portEXIT_CRITICAL(&snapMux);

    if (s.ready && !readyReported) { Serial.printf(">> hazir. th0 = %.1f deg\n", s.th0); readyReported = true; }
    if (s.armed && !lastArmed) Serial.println(">> MOTORLAR ACIK");
    if (!s.armed && lastArmed)
      Serial.printf(">> KESILDI: %s (th = %+.1f deg)\n", cutName(s.cutReason), s.cutTh);
    if (wdtTripped && !wdtReported) {
      Serial.printf(">> WATCHDOG: controlTask %.1f ms sessiz kaldi -> supervisor EN = 0 yapti\n", wdtGapUs / 1000.0f);
      wdtReported = true;
    }
    if (s.armRejects != lastRejects) {
      Serial.println(">> A REDDEDILDI: |th| > 10 deg, ya da henuz hazir degil / bir koruma aktif");
      lastRejects = s.armRejects;
    }
    lastArmed = s.armed;

    uint32_t now = millis();
    if (now - lastPrint >= 200) {
      lastPrint = now;
      Serial.printf("%+6.1f %+6.1f %+7.1f | %s | %+4.0f %+4.0f | %-10s | %4lu %4lu | %lu %lu\n",
                    s.th, s.thAcc, s.thd, s.en ? "ON " : "off", s.wL, s.wR, cutName(s.cutReason),
                    (unsigned long)s.stepMaxUs, (unsigned long)s.latMaxUs,
                    (unsigned long)s.imuTimeouts, (unsigned long)s.i2cErrors);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void setup() {
  motorPinsOff();  // ilk is (kural 10)
  Serial.begin(115200);
  delay(300);
  ledcAttach(PIN_MOT_L_RPWM, PWM_FREQ, PWM_BITS); ledcAttach(PIN_MOT_L_LPWM, PWM_FREQ, PWM_BITS);
  ledcAttach(PIN_MOT_R_RPWM, PWM_FREQ, PWM_BITS); ledcAttach(PIN_MOT_R_LPWM, PWM_FREQ, PWM_BITS);
  motorsCoast();
  unitL = makeQuadUnit(PIN_ENC_L_A, PIN_ENC_L_B);
  unitR = makeQuadUnit(PIN_ENC_R_A, PIN_ENC_R_B);
  xTaskCreatePinnedToCore(controlTask, "ctrl", 4096, nullptr, configMAX_PRIORITIES - 1, &ctrlHandle, 1);
  xTaskCreatePinnedToCore(supervisorTask, "sup", 2048, nullptr, configMAX_PRIORITIES - 2, nullptr, 0);
  xTaskCreatePinnedToCore(serialTask, "ser", 4096, nullptr, 1, nullptr, 0);
}

void loop() {
  vTaskDelete(nullptr);  // loop bos (kural 4)
}
