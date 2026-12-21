// ADIM 2 - MPU6050 okuma  (pio run -e adim2 -t upload)
// Amac: I2C baglantisi, WHO_AM_I, INT pini (200 Hz), ham ivme/gyro, eksen yonleri.
// Motor donmez (EN pinleri LOW). I2C'yi yalniz cekirdek 1'deki imuTask kullanir (kural 2);
// seri cikti cekirdek 0'da, veri portMUX ile kopyalanir (kural 3).
#include <Arduino.h>
#include <Wire.h>
#include <esp_timer.h>
#include "../config.h"

// ---------- MPU6050 kayitlari ----------
constexpr uint8_t MPU_ADDR      = 0x68;
constexpr uint8_t REG_SMPLRT    = 0x19;
constexpr uint8_t REG_CONFIG    = 0x1A;
constexpr uint8_t REG_GYRO_CFG  = 0x1B;
constexpr uint8_t REG_ACCEL_CFG = 0x1C;
constexpr uint8_t REG_INT_PIN   = 0x37;
constexpr uint8_t REG_INT_EN    = 0x38;
constexpr uint8_t REG_ACCEL_X_H = 0x3B;
constexpr uint8_t REG_PWR1      = 0x6B;
constexpr uint8_t REG_WHO_AM_I  = 0x75;

constexpr float ACC_LSB_PER_G   = 8192.0f;  // +-4 g
constexpr float GYRO_LSB_PER_DPS = 65.5f;   // +-500 deg/s
constexpr int   BIAS_SAMPLES    = 400;      // 2 s @ 200 Hz

static void motorPinsOff() {
  const int enPins[]  = {PIN_MOT_L_EN, PIN_MOT_R_EN};
  const int pwmPins[] = {PIN_MOT_L_RPWM, PIN_MOT_L_LPWM, PIN_MOT_R_RPWM, PIN_MOT_R_LPWM};
  for (int p : enPins)  { digitalWrite(p, LOW); pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  for (int p : pwmPins) { digitalWrite(p, LOW); pinMode(p, OUTPUT); digitalWrite(p, LOW); }
}

// ---------- Paylasilan veri (cekirdek 1 -> 0) ----------
struct ImuSnap {
  float ax, ay, az;      // g
  float gx, gy, gz;      // deg/s, sifir hatasi cikarilmis
  float bx, by, bz;      // gyro sifir hatasi, deg/s
  float tempC;
  uint32_t samples, intTimeouts, i2cErrors, staleReads;
  bool biasDone;
};
static ImuSnap snap = {};
static portMUX_TYPE snapMux = portMUX_INITIALIZER_UNLOCKED;

// Acilis sonuclari (imuTask yazar, bir kez)
static volatile bool initDone = false;
static volatile uint8_t whoAmI = 0;
static volatile int initErr = 0;
static uint8_t foundAddr[16];
static volatile int foundCount = 0;

static TaskHandle_t imuTaskHandle = nullptr;
static volatile uint32_t intCount = 0;

static volatile int64_t lastIntUs = 0;
static void IRAM_ATTR onImuInt() {
  int64_t now = esp_timer_get_time();
  if (now - lastIntUs < IMU_INT_MIN_US) return;   // cift tetik suzgeci
  lastIntUs = now;
  intCount = intCount + 1;
  BaseType_t hp = pdFALSE;
  vTaskNotifyGiveFromISR(imuTaskHandle, &hp);
  if (hp) portYIELD_FROM_ISR();
}

static bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool readRegs(uint8_t reg, uint8_t* buf, size_t n) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, (int)n) != (int)n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

static void imuTask(void*) {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  Wire.setTimeOut(5);

  // 1) I2C taramasi
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0 && foundCount < 16) foundAddr[foundCount++] = a;
  }

  // 2) WHO_AM_I + ayarlar (docs/04: MPU6050 ayarlari)
  uint8_t w = 0;
  if (!readRegs(REG_WHO_AM_I, &w, 1)) initErr = 1;
  whoAmI = w;
  bool ok = (initErr == 0);
  ok = ok && writeReg(REG_PWR1, 0x80);            // reset
  vTaskDelay(pdMS_TO_TICKS(100));
  ok = ok && writeReg(REG_PWR1, 0x01);            // uyan, saat: gyro X
  vTaskDelay(pdMS_TO_TICKS(10));
  ok = ok && writeReg(REG_SMPLRT, 4);             // 1 kHz / (1+4) = 200 Hz
  ok = ok && writeReg(REG_CONFIG, 3);             // DLPF 42-44 Hz
  ok = ok && writeReg(REG_GYRO_CFG, 1 << 3);      // +-500 deg/s
  ok = ok && writeReg(REG_ACCEL_CFG, 1 << 3);     // +-4 g
  ok = ok && writeReg(REG_INT_PIN, 0x00);         // aktif yuksek, push-pull, 50 us darbe
  ok = ok && writeReg(REG_INT_EN, 0x01);          // DATA_RDY
  if (!ok && initErr == 0) initErr = 2;
  initDone = true;
  if (initErr) { vTaskDelete(nullptr); return; }

  pinMode(PIN_IMU_INT, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_IMU_INT), onImuInt, RISING);

  // 3) Olcum dongusu: INT ile tetiklenir, 20 ms'de INT gelmezse yine de okur (zaman asimi sayilir)
  double sx = 0, sy = 0, sz = 0;
  int nb = 0;
  float bx = 0, by = 0, bz = 0;
  uint32_t samples = 0, timeouts = 0, errs = 0, stale = 0;
  uint8_t bb[15];
  uint8_t* b = bb + 1;   // bb[0] = INT_STATUS (0x3A): okununca temizlenir
  for (;;) {
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20)) == 0) timeouts++;
    if (!readRegs(REG_ACCEL_X_H - 1, bb, 15)) { errs++; continue; }
    if ((bb[0] & 0x01) == 0) stale++;   // INT geldi ama yeni veri yok (cift tetik)
    samples++;
    int16_t r[7];
    for (int i = 0; i < 7; i++) r[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    float gxr = r[4] / GYRO_LSB_PER_DPS, gyr = r[5] / GYRO_LSB_PER_DPS, gzr = r[6] / GYRO_LSB_PER_DPS;
    if (nb < BIAS_SAMPLES) {
      sx += gxr; sy += gyr; sz += gzr;
      if (++nb == BIAS_SAMPLES) { bx = sx / nb; by = sy / nb; bz = sz / nb; }
    }
    ImuSnap s;
    s.ax = r[0] / ACC_LSB_PER_G; s.ay = r[1] / ACC_LSB_PER_G; s.az = r[2] / ACC_LSB_PER_G;
    s.tempC = r[3] / 340.0f + 36.53f;
    s.gx = gxr - bx; s.gy = gyr - by; s.gz = gzr - bz;
    s.bx = bx; s.by = by; s.bz = bz;
    s.samples = samples; s.intTimeouts = timeouts; s.i2cErrors = errs; s.staleReads = stale;
    s.biasDone = (nb >= BIAS_SAMPLES);
    portENTER_CRITICAL(&snapMux);
    snap = s;
    portEXIT_CRITICAL(&snapMux);
  }
}

static void printTask(void*) {
  while (!initDone) vTaskDelay(pdMS_TO_TICKS(10));
  Serial.println();
  Serial.println("=== ADIM 2: MPU6050 ===");
  Serial.printf("I2C taramasi (SDA %d, SCL %d): %d cihaz:", PIN_I2C_SDA, PIN_I2C_SCL, (int)foundCount);
  for (int i = 0; i < foundCount; i++) Serial.printf(" 0x%02X", foundAddr[i]);
  Serial.println(foundCount ? "" : "  (YOK! SDA/SCL/3V3/GND kablolarini kontrol et)");
  if (initErr == 1) { Serial.println("HATA: 0x68 okunamadi (AD0 HIGH ise adres 0x69 olur)."); vTaskDelete(nullptr); return; }
  Serial.printf("WHO_AM_I : 0x%02X %s\n", whoAmI,
                whoAmI == 0x68 ? "(MPU6050, dogru)" : "(beklenen 0x68: kopya ya da farkli cip olabilir)");
  if (initErr == 2) { Serial.println("HATA: ayar kayitlari yazilamadi."); vTaskDelete(nullptr); return; }
  Serial.println("Ayar     : 200 Hz, DLPF 44 Hz, +-500 deg/s, +-4 g, INT=DATA_RDY");
  Serial.println("ROBOTU 2 s KIPIRDATMA: gyro sifir hatasi olculuyor...");
  Serial.println("Sutunlar: ax ay az [g] |a| | gx gy gz [deg/s] | T [C] | int_hz ornek_hz | int_kacan i2c_hata | bos_okuma (INT'siz veri yok)");

  uint32_t lastInt = intCount, lastSamples = 0;
  uint32_t lastMs = millis();
  bool biasPrinted = false;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(200));
    ImuSnap s;
    portENTER_CRITICAL(&snapMux);
    s = snap;
    portEXIT_CRITICAL(&snapMux);
    uint32_t now = millis(), ic = intCount;
    float dt = (now - lastMs) / 1000.0f;
    float intHz = (ic - lastInt) / dt, smpHz = (s.samples - lastSamples) / dt;
    lastInt = ic; lastSamples = s.samples; lastMs = now;

    if (s.biasDone && !biasPrinted) {
      Serial.printf(">> gyro sifir hatasi: gx %.2f  gy %.2f  gz %.2f deg/s\n", s.bx, s.by, s.bz);
      biasPrinted = true;
    }
    float an = sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
    Serial.printf("%+6.3f %+6.3f %+6.3f %5.3f | %+7.1f %+7.1f %+7.1f | %4.1f | %5.0f %5.0f | %lu %lu | %lu\n",
                  s.ax, s.ay, s.az, an, s.gx, s.gy, s.gz, s.tempC, intHz, smpHz,
                  (unsigned long)s.intTimeouts, (unsigned long)s.i2cErrors, (unsigned long)s.staleReads);
  }
}

void setup() {
  motorPinsOff();  // ilk is (kural 10)
  Serial.begin(115200);
  delay(300);
  xTaskCreatePinnedToCore(imuTask, "imu", 4096, nullptr, configMAX_PRIORITIES - 1, &imuTaskHandle, 1);
  xTaskCreatePinnedToCore(printTask, "print", 4096, nullptr, 1, nullptr, 0);
}

void loop() {
  vTaskDelete(nullptr);  // loop bos (kural 4)
}
