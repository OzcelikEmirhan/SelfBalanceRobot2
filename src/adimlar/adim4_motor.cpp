// ADIM 4 - Motorlar, TEKERLER HAVADA  (pio run -e adim4 -t upload)
// Amac: dogru motor mu donuyor, ham PWM yonu ile enkoder (ileri) yonu -> MOT_*_DIR.
// Seri komut (115200, satir sonu \n):
//   L <yuzde>   sol motor ham yonde (+: RPWM, -: LPWM), 1.5 s.   ornek: "L 20", "L -20"
//   R <yuzde>   sag motor ayni sekilde
//   K           karakterizasyon: olu bolge + hiz taramasi, iki motor, iki yon (~1 dk)
//   F <Hz>      PWM frekansi (test, 1000..25000)
//   S           hepsini durdur
// Guvenlik: |yuzde| <= 30, sure 1.5 s, sonra PWM = 0 ve EN = 0 (serbest). Komut yoksa EN = 0.
// Bu bir test programi: denge kurallari (controlTask) burada yok.
#include <Arduino.h>
#include <driver/pulse_cnt.h>
#include "../config.h"

constexpr int   MAX_PCT  = 30;
constexpr int   RUN_MS   = 1500;
constexpr int   PWM_MAX  = (1 << PWM_BITS) - 1;

static void motorPinsOff() {
  const int enPins[]  = {PIN_MOT_L_EN, PIN_MOT_R_EN};
  const int pwmPins[] = {PIN_MOT_L_RPWM, PIN_MOT_L_LPWM, PIN_MOT_R_RPWM, PIN_MOT_R_LPWM};
  for (int p : enPins)  { digitalWrite(p, LOW); pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  for (int p : pwmPins) { digitalWrite(p, LOW); pinMode(p, OUTPUT); digitalWrite(p, LOW); }
}

// ---------- Enkoder (adim 3 ile ayni) ----------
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
static int readEnc(pcnt_unit_handle_t u) { int c = 0; pcnt_unit_get_count(u, &c); return c; }

// ---------- IBT-2 ----------
struct Motor { int rpwm, lpwm, en; const char* name; pcnt_unit_handle_t* enc; float encDir; };
static Motor motL = {PIN_MOT_L_RPWM, PIN_MOT_L_LPWM, PIN_MOT_L_EN, "SOL", &unitL, ENC_L_DIR};
static Motor motR = {PIN_MOT_R_RPWM, PIN_MOT_R_LPWM, PIN_MOT_R_EN, "SAG", &unitR, ENC_R_DIR};

static void motorAttach(const Motor& m) {
  ledcAttach(m.rpwm, PWM_FREQ, PWM_BITS); ledcWrite(m.rpwm, 0);
  ledcAttach(m.lpwm, PWM_FREQ, PWM_BITS); ledcWrite(m.lpwm, 0);
}
static void motorCoast(const Motor& m) {        // serbest: once PWM 0, sonra EN 0
  ledcWrite(m.rpwm, 0); ledcWrite(m.lpwm, 0);
  digitalWrite(m.en, LOW);
}
static void motorRaw(const Motor& m, int pct) { // +: RPWM, -: LPWM
  uint32_t d = (uint32_t)(abs(pct) * PWM_MAX / 100);
  if (pct >= 0) { ledcWrite(m.lpwm, 0); ledcWrite(m.rpwm, d); }
  else          { ledcWrite(m.rpwm, 0); ledcWrite(m.lpwm, d); }
  digitalWrite(m.en, HIGH);
}

static void runTest(Motor& m, int pct) {
  if (pct > MAX_PCT) pct = MAX_PCT;
  if (pct < -MAX_PCT) pct = -MAX_PCT;
  int other0 = readEnc(&m == &motL ? unitR : unitL);
  int c0 = readEnc(*m.enc);
  Serial.printf(">> %s motor, ham %+d%% (%s), %d ms ...\n", m.name, pct, pct >= 0 ? "RPWM" : "LPWM", RUN_MS);
  motorRaw(m, pct);
  vTaskDelay(pdMS_TO_TICKS(RUN_MS - 500));
  int cMid = readEnc(*m.enc);
  vTaskDelay(pdMS_TO_TICKS(500));
  int cEnd = readEnc(*m.enc);
  motorCoast(m);
  vTaskDelay(pdMS_TO_TICKS(600));                 // durana kadar bekle
  int cStop = readEnc(*m.enc);
  int otherD = readEnc(&m == &motL ? unitR : unitL) - other0;

  int raw = cStop - c0;
  float fwd = raw * m.encDir;                     // ileri yonde sayim
  float rpm = (cEnd - cMid) * m.encDir / ENC_CPR / 0.5f * 60.0f;
  float suggested = (pct == 0 || fwd == 0) ? 0 : ((fwd > 0) == (pct > 0) ? 1.0f : -1.0f);
  Serial.printf("   enkoder ham %+d, ileri %+.0f (%.2f tur), son 0.5 s hiz %+.0f dev/dk; diger teker %+d\n",
                raw, fwd, fwd / ENC_CPR, rpm, otherD);
  if (abs(raw) < 20) Serial.println("   !! TEKER DONMEDI (acil stop basili mi? pil? EN/PWM kablolari?)");
  else Serial.printf("   -> ham +%% teker %s cevirir => MOT_%c_DIR = %+.0f\n",
                     ((fwd > 0) == (pct > 0)) ? "ILERI" : "GERI", m.name[1] == 'O' ? 'L' : 'R', suggested);
  if (abs(otherD) > 20) Serial.println("   !! DIGER TEKER DE DONDU: kablolar karismis olabilir");
}

// ---------- Karakterizasyon: olu bolge (kalkis / durma) + hiz-gorev orani ----------
// Gorev orani 0.1 % adimla (10 bit: 1 LSB ~ 0.1 %). Hareket: 100 ms'de >= 4 sayim (~5 dev/dk).
static void motorDuty(const Motor& m, float pct) {   // isaretli, yuzde
  uint32_t d = (uint32_t)(fabsf(pct) * PWM_MAX / 100.0f + 0.5f);
  if (pct >= 0) { ledcWrite(m.lpwm, 0); ledcWrite(m.rpwm, d); }
  else          { ledcWrite(m.rpwm, 0); ledcWrite(m.lpwm, d); }
  digitalWrite(m.en, HIGH);
}

static void characterize(Motor& m, int sgn) {
  // 1) kalkis: 0'dan yukari, 0.5 % / 100 ms
  float startPct = -1;
  int prev = readEnc(*m.enc);
  for (float p = 0; p <= MAX_PCT; p += 0.5f) {
    motorDuty(m, sgn * p);
    vTaskDelay(pdMS_TO_TICKS(100));
    int c = readEnc(*m.enc);
    if (abs(c - prev) >= 4) { startPct = p; break; }
    prev = c;
  }
  if (startPct < 0) { motorCoast(m); Serial.printf("   %s %c: %%%d'e kadar DONMEDI\n", m.name, sgn > 0 ? '+' : '-', MAX_PCT); return; }
  // 2) hiz tarama: 10..30 %, her biri 1 s, son 0.5 s olcum
  float rpm[5];
  for (int i = 0; i < 5; i++) {
    float p = 10 + 5 * i;
    motorDuty(m, sgn * p);
    vTaskDelay(pdMS_TO_TICKS(500));
    int a = readEnc(*m.enc);
    vTaskDelay(pdMS_TO_TICKS(500));
    int b = readEnc(*m.enc);
    rpm[i] = (b - a) * m.encDir / ENC_CPR / 0.5f * 60.0f;
  }
  // 3) durma: 20 %'den asagi, 0.5 % / 150 ms
  motorDuty(m, sgn * 20.0f);
  vTaskDelay(pdMS_TO_TICKS(500));
  float stopPct = 0;
  prev = readEnc(*m.enc);
  for (float p = 20; p >= 0; p -= 0.5f) {
    motorDuty(m, sgn * p);
    vTaskDelay(pdMS_TO_TICKS(150));
    int c = readEnc(*m.enc);
    if (abs(c - prev) < 3) { stopPct = p; break; }
    prev = c;
  }
  motorCoast(m);
  vTaskDelay(pdMS_TO_TICKS(500));
  Serial.printf("   %s %c | kalkis %%%.1f  durma %%%.1f | dev/dk @10..30%%: %+.0f %+.0f %+.0f %+.0f %+.0f\n",
                m.name, sgn > 0 ? '+' : '-', startPct, stopPct, rpm[0], rpm[1], rpm[2], rpm[3], rpm[4]);
}

static void cmdTask(void*) {
  char line[32]; int n = 0;
  for (;;) {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\r') continue;
      if (c != '\n') { if (n < 31) line[n++] = c; continue; }
      line[n] = 0; n = 0;
      char which = toupper(line[0]);
      int pct = atoi(line + 1);
      if (which == 'L') runTest(motL, pct);
      else if (which == 'R') runTest(motR, pct);
      else if (which == 'K') {
        Serial.println(">> karakterizasyon (her motor, her yon ~15 s)");
        characterize(motL, +1); characterize(motL, -1);
        characterize(motR, +1); characterize(motR, -1);
        Serial.println(">> bitti");
      }
      else if (which == 'F') {               // PWM frekansi (test): F 10000
        int f = atoi(line + 1);
        if (f < 1000 || f > 25000) { Serial.println("?? F 1000..25000"); continue; }
        motorCoast(motL); motorCoast(motR);
        const int pins[] = {PIN_MOT_L_RPWM, PIN_MOT_L_LPWM, PIN_MOT_R_RPWM, PIN_MOT_R_LPWM};
        for (int p : pins) ledcChangeFrequency(p, f, PWM_BITS);
        Serial.printf(">> PWM frekansi %d Hz\n", f);
      }
      else if (which == 'S') { motorCoast(motL); motorCoast(motR); Serial.println(">> durduruldu"); }
      else if (line[0]) Serial.println("?? komut: L <yuzde> | R <yuzde> | S");
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void setup() {
  motorPinsOff();  // ilk is (kural 10)
  Serial.begin(115200);
  delay(300);
  unitL = makeQuadUnit(PIN_ENC_L_A, PIN_ENC_L_B);
  unitR = makeQuadUnit(PIN_ENC_R_A, PIN_ENC_R_B);
  motorAttach(motL); motorAttach(motR);
  motorCoast(motL); motorCoast(motR);
  Serial.println();
  Serial.println("=== ADIM 4: motorlar (TEKERLER HAVADA) ===");
  Serial.printf("PWM %d Hz, %d bit, en cok %%%d, %d ms. Komut: L <yuzde> | R <yuzde> | K | F <Hz> | S\n",
                PWM_FREQ, PWM_BITS, MAX_PCT, RUN_MS);
  xTaskCreatePinnedToCore(cmdTask, "cmd", 4096, nullptr, 2, nullptr, 0);
}

void loop() {
  vTaskDelete(nullptr);  // loop bos (kural 4)
}
