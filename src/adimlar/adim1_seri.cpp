// ADIM 1 - Seri port + bos program  (pio run -e adim1 -t upload)
// Amac: kart aciliyor mu, seri port calisiyor mu, gorevler dogru cekirdekte mi?
// Motor surucu pinleri acilista LOW yapilir (kural 10). Motor donmez, I2C kullanilmaz.
// Beklenen cikti: acilis bilgisi bir kez, sonra her saniye bir "kalp atisi" satiri.
#include <Arduino.h>
#include <esp_system.h>
#include <esp_chip_info.h>
#include <esp_flash.h>
#include "../config.h"

static void motorPinsOff() {
  // Once EN pinleri (surucu kapali), sonra PWM pinleri.
  const int enPins[]  = {PIN_MOT_L_EN, PIN_MOT_R_EN};
  const int pwmPins[] = {PIN_MOT_L_RPWM, PIN_MOT_L_LPWM, PIN_MOT_R_RPWM, PIN_MOT_R_LPWM};
  for (int p : enPins)  { digitalWrite(p, LOW); pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  for (int p : pwmPins) { digitalWrite(p, LOW); pinMode(p, OUTPUT); digitalWrite(p, LOW); }
}

static const char* resetReasonStr(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "POWERON (guc verildi)";
    case ESP_RST_EXT:      return "EXT (dis reset)";
    case ESP_RST_SW:       return "SW (yazilim)";
    case ESP_RST_PANIC:    return "PANIC (cokme!)";
    case ESP_RST_INT_WDT:  return "INT_WDT (kesme bekci kopegi!)";
    case ESP_RST_TASK_WDT: return "TASK_WDT (gorev bekci kopegi!)";
    case ESP_RST_WDT:      return "WDT (bekci kopegi!)";
    case ESP_RST_DEEPSLEEP:return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT (besleme dustu!)";
    default:               return "diger";
  }
}

static void printBootInfo() {
  esp_chip_info_t ci;
  esp_chip_info(&ci);
  uint32_t flashSize = 0;
  esp_flash_get_size(NULL, &flashSize);
  uint64_t m = ESP.getEfuseMac();  // fabrika MAC'i (bayt sirasi: dusuk bayt ilk)
  uint8_t mac[6];
  for (int i = 0; i < 6; i++) mac[i] = (uint8_t)(m >> (8 * i));

  Serial.println();
  Serial.println("=== ADIM 1: seri + bos program ===");
  Serial.printf("Cip      : %s rev v%d.%d, %d cekirdek\n", ESP.getChipModel(), ci.revision / 100, ci.revision % 100, ci.cores);
  Serial.printf("CPU      : %u MHz\n", (unsigned)ESP.getCpuFreqMHz());
  Serial.printf("Flash    : %u MB\n", (unsigned)(flashSize / (1024 * 1024)));
  Serial.printf("Bos RAM  : %u bayt\n", (unsigned)ESP.getFreeHeap());
  Serial.printf("MAC      : %02X:%02X:%02X:%02X:%02X:%02X\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  Serial.printf("Reset    : %s\n", resetReasonStr(esp_reset_reason()));
  Serial.printf("Motor EN : GPIO%d, GPIO%d LOW (surucu kapali)\n", PIN_MOT_L_EN, PIN_MOT_R_EN);
  Serial.printf("Pil bolucu: %s, acil stop bolucu: %s\n",
                VBAT_FITTED ? "takili" : "yok (11.1 V sabit)",
                ESTOP_FITTED ? "takili" : "yok (algi kapali)");
  Serial.println("==================================");
}

// Cekirdek 1: ileride controlTask burada calisacak. Simdilik yalniz sayac artirir.
static volatile uint32_t ctrlTicks = 0;
static void controlTaskStub(void*) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    ctrlTicks = ctrlTicks + 1;  // tek yazar: bu gorev
    vTaskDelayUntil(&last, pdMS_TO_TICKS(5));  // 200 Hz
  }
}

// Cekirdek 0: dusuk oncelikli, seri port cikisi yalniz burada.
static void heartbeatTask(void*) {
  uint32_t n = 0;
  for (;;) {
    Serial.printf("[%lu] calisiyor  t=%lu ms  cekirdek=%d  ctrl_tick=%lu (~200/s)  bos_RAM=%u\n",
                  (unsigned long)n++, (unsigned long)millis(), xPortGetCoreID(),
                  (unsigned long)ctrlTicks, (unsigned)ESP.getFreeHeap());
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

void setup() {
  motorPinsOff();  // ilk is: surucu kapali (kural 10)
  Serial.begin(115200);
  delay(300);
  printBootInfo();
  xTaskCreatePinnedToCore(controlTaskStub, "ctrl", 2048, nullptr, 5, nullptr, 1);
  xTaskCreatePinnedToCore(heartbeatTask, "hb", 4096, nullptr, 1, nullptr, 0);
}

void loop() {
  vTaskDelete(nullptr);  // loop bos (kural 4)
}
