// sahte_telemetri.cpp - YEDEK KART: MPU ve motor yok. Wi-Fi SoftAP + WebSocket (comm.cpp, asil robotla
// ayni modul ve ayni mesaj bicimi) sahte veriyle calisir; telefon uygulamasini robotsuz gelistirmek icin.
//   pio run -e sahte -t upload      Ag: "DengeRobotu-Sahte" (sifre config.h WIFI_PASS), http://192.168.4.1
//
// Sahte senaryo (40 s'lik dongu):
//   0-3 s KALIBRASYON, 3-8 s BEKLEME, 8-30 s DENGE_TUT (egim ~0,5 deg salinim + gurultu, yavas kayma),
//   30-33 s DUSTU (egim 60 deg), 33-40 s BEKLEME. Pil 12,4 V'tan yavasca iner, 9,9 V'ta tekrar dolar.
//   Telefondan "acil" -> ACIL_STOP (bayrak b1), "birak" -> donguye doner.
// Seri porta asil robotla ayni sutunlarda satir basar; ayni satirlar WebSocket'ten metin olarak da gider.
// Gorev yerlesimi asil robotla ayni: veri ureteci cekirdek 1 (200 Hz), seri + iletisim cekirdek 0.
#include <Arduino.h>
#include <math.h>
#include "../config.h"
#include "../iletisim/comm.h"

namespace {

struct Snapshot {
  uint32_t tMs;
  float th, thd, accFwd, accUp, x, v, psi, yawRate, u0, uL, uR, vbat;
  uint8_t state;
  bool charging;
};
Snapshot snap = {};
portMUX_TYPE snapMux = portMUX_INITIALIZER_UNLOCKED;

volatile bool estop = false;      // yalniz cekirdek 0 yazar, uretec okur (tek bayt)
QueueHandle_t commQ = nullptr;

Snapshot getSnap() {
  Snapshot s;
  portENTER_CRITICAL(&snapMux); s = snap; portEXIT_CRITICAL(&snapMux);
  return s;
}

// Basit sozde rastgele gurultu (uretec gorevinde, malloc yok).
uint32_t rng = 12345;
float noise() {
  rng = rng * 1664525u + 1013904223u;
  return ((rng >> 8) / 16777216.0f) - 0.5f;   // -0,5..0,5
}

void fakeTask(void*) {            // cekirdek 1, 200 Hz
  const float DEG = 57.2957795f;
  float x = 0, psi = 0, vbat = 12.4f, thPrev = 0;
  bool charging = false;
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(5));
    uint32_t ms = millis();
    float t = ms * 0.001f;
    float c = fmodf(t, 40.0f);
    uint8_t st;
    float th, v = 0, u0 = 0, yawRate = 0;
    if (estop)        { st = RS_ACIL_STOP; th = 1.0f + 0.05f * noise(); }
    else if (c < 3)   { st = RS_KALIBRASYON; th = 0.2f * noise(); }
    else if (c < 8)   { st = RS_BEKLEME; th = 0.1f * noise(); }
    else if (c < 30)  {
      st = RS_DENGE_TUT;
      th = 0.5f * sinf(2 * PI * 1.3f * t) + 0.15f * sinf(2 * PI * 13.0f * t) + 0.1f * noise();
      v = 0.03f * sinf(2 * PI * 0.15f * t);
      yawRate = 3.0f * sinf(2 * PI * 0.05f * t);
      u0 = -0.8f * th + 0.2f * noise();
    }
    else if (c < 33)  { st = RS_DUSTU; th = 60.0f + 0.3f * noise(); }
    else              { st = RS_BEKLEME; th = 0.1f * noise(); }
    if (st != RS_DENGE_TUT) x *= 0.999f;
    x += v * TS;
    psi += yawRate * TS;
    float thd = (th - thPrev) / TS;
    thPrev = th;
    if (!charging) { vbat -= 0.0005f * TS; if (vbat < 9.9f) charging = true; }
    else           { vbat += 0.01f * TS;   if (vbat > 12.6f) charging = false; }

    Snapshot s;
    s.tMs = ms; s.th = th; s.thd = thd; s.x = x; s.v = v; s.psi = psi; s.yawRate = yawRate;
    s.accFwd = sinf(th / DEG) + 0.01f * noise();
    s.accUp = cosf(th / DEG) + 0.01f * noise();
    s.u0 = u0; s.uL = u0 + 0.05f * yawRate; s.uR = u0 - 0.05f * yawRate;
    s.vbat = vbat; s.state = st; s.charging = charging;
    portENTER_CRITICAL(&snapMux); snap = s; portEXIT_CRITICAL(&snapMux);
  }
}

// Seri cikti: Serial'e ve WebSocket metin karesine (asil robottaki gibi).
class TeeOut : public Print {
 public:
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t* d, size_t n) override { commLogWrite(d, n); return Serial.write(d, n); }
};
TeeOut Out;

const char* stateName(uint8_t s) {
  static const char* n[] = {"KALIBRASYON", "BEKLEME", "DENGE_TUT", "HAREKET", "DONUS",
                            "YANASMA", "SARJ", "DUSTU", "ACIL_STOP", "TEST"};
  return s < 10 ? n[s] : "?";
}
char modeLetter(uint8_t s) {      // asil robotun log harfleriyle ayni anlam
  switch (s) { case RS_DENGE_TUT: return 'D'; case RS_DUSTU: return 'X'; default: return 'B'; }
}

void serialTask(void*) {          // cekirdek 0
  Out.println();
  Out.println("=== SAHTE TELEMETRI (yedek kart, MPU/motor yok) ===");
  Out.println("Sutun: t_ms mod th thd[deg,deg/s] x[mm] v[mm/s] psi yaw[deg,deg/s] u0 uL uR[V]");
  uint8_t lastState = 0xFF;
  uint32_t lastLog = 0, lastSlow = 0, noteSeq = 0;
  char buf[96];
  for (;;) {
    CommCmd c;
    while (xQueueReceive(commQ, &c, 0) == pdTRUE) {
      if (c.type == CC_ESTOP) { estop = true; Out.println(">> TELEFON: ACIL STOP ('birak' ile coz)"); }
      else if (c.type == CC_RELEASE) { estop = false; Out.println(">> TELEFON: acil stop birakildi"); }
      else if (c.type == CC_GLOVE) Out.printf(">> ELDIVEN: komut %u\n", c.a);
      else if (c.type == CC_DRIVE) Out.printf(">> TELEFON: hareket %u, %d (sahte kart: hareket yok)\n", c.a, c.v);
    }
    while (commNoteRead(noteSeq, buf, sizeof(buf))) Out.printf(">> %s\n", buf);

    Snapshot s = getSnap();
    if (s.state != lastState) { Out.printf(">> durum: %s\n", stateName(s.state)); lastState = s.state; }
    uint32_t now = millis();
    if (now - lastLog >= (s.state == RS_DENGE_TUT ? 20u : 500u)) {
      lastLog = now;
      Out.printf("%lu %c %+6.2f %+7.1f %+6.0f %+6.0f %+6.1f %+6.1f %+5.2f %+5.2f %+5.2f\n",
                 (unsigned long)now, modeLetter(s.state), s.th, s.thd, s.x * 1000, s.v * 1000,
                 s.psi, s.yawRate, s.u0, s.uL, s.uR);
    }
    if (now - lastSlow >= 5000) {
      lastSlow = now;
      Out.printf("# iletisim: WebSocket istemci %lu | eldiven %s | bos yigin %lu B | pil %.2f V (sahte)\n",
                 (unsigned long)commClientCount(), commGloveLinked() ? "bagli" : "yok",
                 (unsigned long)ESP.getFreeHeap(), s.vbat);
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

}  // namespace

// ---- comm.h arayuzu ----
void commFillTelemetry(TelemFrame& f) {     // telemetryTask (cekirdek 0)
  Snapshot s = getSnap();
  f = {};
  f.tMs = s.tMs;
  f.thDeg = s.th; f.thdDps = s.thd;
  f.accFwdG = s.accFwd; f.accUpG = s.accUp;
  f.vMps = s.v; f.psiDeg = s.psi;
  f.state = s.state;
  f.motion = s.state == RS_DENGE_TUT ? 1 : 0;
  f.dir = 0;
  f.vbat = s.vbat; f.vbatValid = true; f.charging = s.charging;
  f.fallen = s.state == RS_DUSTU;
  f.estop = s.state == RS_ACIL_STOP;
  f.armed = s.state == RS_DENGE_TUT;
  f.lowBatt = s.vbat < 10.2f;
}

bool commUpdateBegin() { return true; }     // sahte kartta motor yok
void commUpdateEnd() {}

void commOnCommand(const CommCmd& c) {      // httpd / Wi-Fi gorevi: kisa
  if (commQ) xQueueSend(commQ, &c, 0);
}

void setup() {
  // Yedek kartta motor yok ama ayni karta ileride surucu takilirsa diye EN pinleri yine LOW (kural 10).
  pinMode(PIN_MOT_L_EN, OUTPUT); digitalWrite(PIN_MOT_L_EN, LOW);
  pinMode(PIN_MOT_R_EN, OUTPUT); digitalWrite(PIN_MOT_R_EN, LOW);
  Serial.begin(115200);
  delay(300);
  commQ = xQueueCreate(8, sizeof(CommCmd));
  xTaskCreatePinnedToCore(fakeTask, "fake", 3072, nullptr, configMAX_PRIORITIES - 1, nullptr, 1);
  xTaskCreatePinnedToCore(serialTask, "ser", 4096, nullptr, 1, nullptr, 0);
  commStart();
}

void loop() { vTaskDelete(nullptr); }
