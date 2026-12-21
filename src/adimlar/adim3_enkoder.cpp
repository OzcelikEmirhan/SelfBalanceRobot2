// ADIM 3 - Enkoderler  (pio run -e adim3 -t upload)
// Amac: iki enkoderin iki kanali da calisiyor mu, hangi yone sayiyor, teker turu basina sayim (ENC_CPR).
// Motor donmez (EN pinleri LOW). Tekerler ELLE cevrilir.
// PCNT, 4x kuadratur (A ve B'nin her iki kenari): JGB37 icin beklenen ~440 sayim / teker turu.
#include <Arduino.h>
#include <driver/pulse_cnt.h>
#include <driver/gpio.h>
#include "../config.h"

static void motorPinsOff() {
  const int enPins[]  = {PIN_MOT_L_EN, PIN_MOT_R_EN};
  const int pwmPins[] = {PIN_MOT_L_RPWM, PIN_MOT_L_LPWM, PIN_MOT_R_RPWM, PIN_MOT_R_LPWM};
  for (int p : enPins)  { digitalWrite(p, LOW); pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  for (int p : pwmPins) { digitalWrite(p, LOW); pinMode(p, OUTPUT); digitalWrite(p, LOW); }
}

// ---------- PCNT kuadratur birimi ----------
static pcnt_unit_handle_t makeQuadUnit(int pinA, int pinB) {
  pcnt_unit_config_t uc = {};
  uc.low_limit = -30000;
  uc.high_limit = 30000;
  uc.flags.accum_count = 1;               // tasmada sayim kaybolmasin
  pcnt_unit_handle_t u = nullptr;
  ESP_ERROR_CHECK(pcnt_new_unit(&uc, &u));

  pcnt_glitch_filter_config_t fc = {};
  fc.max_glitch_ns = ENC_GLITCH_NS;       // config.h: bu sureden kisa darbeler gurultu
  ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(u, &fc));

  pcnt_chan_config_t ca = {};
  ca.edge_gpio_num = pinA;
  ca.level_gpio_num = pinB;
  pcnt_channel_handle_t chA = nullptr;
  ESP_ERROR_CHECK(pcnt_new_channel(u, &ca, &chA));
  pcnt_chan_config_t cb = {};
  cb.edge_gpio_num = pinB;
  cb.level_gpio_num = pinA;
  pcnt_channel_handle_t chB = nullptr;
  ESP_ERROR_CHECK(pcnt_new_channel(u, &cb, &chB));

  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(chA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(chB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(u, uc.low_limit));
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(u, uc.high_limit));

  // DOGRULA: enkoder kartinda pull-up var mi bilinmiyor; ic pull-up (~45k) zarar vermez.
  gpio_pullup_en((gpio_num_t)pinA);
  gpio_pullup_en((gpio_num_t)pinB);

  ESP_ERROR_CHECK(pcnt_unit_enable(u));
  ESP_ERROR_CHECK(pcnt_unit_clear_count(u));
  ESP_ERROR_CHECK(pcnt_unit_start(u));
  return u;
}

// ---------- Her pinin kenar sayisi (kanal olu mu?) ----------
static volatile uint32_t edges[4] = {0, 0, 0, 0};  // LA, LB, RA, RB
static void IRAM_ATTR isrLA() { edges[0] = edges[0] + 1; }
static void IRAM_ATTR isrLB() { edges[1] = edges[1] + 1; }
static void IRAM_ATTR isrRA() { edges[2] = edges[2] + 1; }
static void IRAM_ATTR isrRB() { edges[3] = edges[3] + 1; }

static pcnt_unit_handle_t unitL = nullptr, unitR = nullptr;

static void printTask(void*) {
  Serial.println();
  Serial.println("=== ADIM 3: enkoderler ===");
  Serial.printf("Sol A/B: GPIO%d/%d   Sag A/B: GPIO%d/%d   ENC_CPR (tahmin) = %.0f\n",
                PIN_ENC_L_A, PIN_ENC_L_B, PIN_ENC_R_A, PIN_ENC_R_B, ENC_CPR);
  Serial.println("Sutunlar: sayim_sol sayim_sag | tur_sol tur_sag | hiz_sol hiz_sag [sayim/s] | kenar LA LB RA RB | seviye LA LB RA RB");
  int lastL = 0, lastR = 0;
  uint32_t lastMs = millis();
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(200));
    int cL = 0, cR = 0;
    pcnt_unit_get_count(unitL, &cL);
    pcnt_unit_get_count(unitR, &cR);
    uint32_t now = millis();
    float dt = (now - lastMs) / 1000.0f;
    float vL = (cL - lastL) / dt, vR = (cR - lastR) / dt;
    lastL = cL; lastR = cR; lastMs = now;
    Serial.printf("%+7d %+7d | %+6.2f %+6.2f | %+6.0f %+6.0f | %lu %lu %lu %lu | %d %d %d %d\n",
                  cL, cR, cL / ENC_CPR, cR / ENC_CPR, vL, vR,
                  (unsigned long)edges[0], (unsigned long)edges[1], (unsigned long)edges[2], (unsigned long)edges[3],
                  gpio_get_level((gpio_num_t)PIN_ENC_L_A), gpio_get_level((gpio_num_t)PIN_ENC_L_B),
                  gpio_get_level((gpio_num_t)PIN_ENC_R_A), gpio_get_level((gpio_num_t)PIN_ENC_R_B));
  }
}

void setup() {
  motorPinsOff();  // ilk is (kural 10)
  Serial.begin(115200);
  delay(300);
  unitL = makeQuadUnit(PIN_ENC_L_A, PIN_ENC_L_B);
  unitR = makeQuadUnit(PIN_ENC_R_A, PIN_ENC_R_B);
  attachInterrupt(PIN_ENC_L_A, isrLA, CHANGE);
  attachInterrupt(PIN_ENC_L_B, isrLB, CHANGE);
  attachInterrupt(PIN_ENC_R_A, isrRA, CHANGE);
  attachInterrupt(PIN_ENC_R_B, isrRB, CHANGE);
  xTaskCreatePinnedToCore(printTask, "print", 4096, nullptr, 1, nullptr, 0);
}

void loop() {
  vTaskDelete(nullptr);  // loop bos (kural 4)
}
