// comm.h - telefon (Wi-Fi SoftAP + WebSocket) ve eldiven (ESP-NOW) iletisimi.
// SelfBalanceRobot (ilk depo) comm_wifi.cpp / comm_espnow.cpp'den tasindi (24.12.2026).
//
// Cekirdek yerlesimi (performans):
//   cekirdek 1: yalniz controlTask (en yuksek oncelik). Bu modul cekirdek 1'de hicbir sey calistirmaz.
//   cekirdek 0: commTask (oncelik 2), HTTP/WebSocket sunucusu (2), telemetryTask (1),
//               ESP-IDF Wi-Fi ve lwIP gorevleri (sdkconfig: CPU0), ESP-NOW geri cagirmasi (Wi-Fi gorevi).
// Bu modul controlTask'a hic dokunmaz: veriyi ana programin cekirdek 0'daki fonksiyonundan alir
// (commFillTelemetry, Snapshot kopyasindan doldurulur) ve komutlari commOnCommand ile verir.
#pragma once
#include <stdint.h>
#include <stddef.h>

// Telemetri cercevesi: docs/04 "Robot -> telefon" alanlari.
struct TelemFrame {
  uint32_t tMs;
  float thDeg, thdDps;        // egim, egim hizi
  float accFwdG, accUpG;      // ham ivme [g]
  float vMps;                 // hiz
  float psiDeg;               // sapma
  uint8_t state;              // RobotState (asagida)
  uint8_t motion;             // 0 yok, 1 statik denge, 2 hareket, 3 donus, 4 toparlanma
  uint8_t dir;                // 0 yok, 1 ileri, 2 geri, 3 sol, 4 sag
  float vbat;                 // V
  bool vbatValid, charging;
  bool fallen, estop, imuFault, armed, watchdog, lowBatt;
};

// Durum kodlari (telefon uygulamasi ile ayni sayilar; ilk depodaki RobotState)
enum : uint8_t {
  RS_KALIBRASYON = 0, RS_BEKLEME = 1, RS_DENGE_TUT = 2, RS_HAREKET = 3, RS_DONUS = 4,
  RS_YANASMA = 5, RS_SARJ = 6, RS_DUSTU = 7, RS_ACIL_STOP = 8, RS_TEST = 9
};

// Gelen komutlar
enum CommCmdType : uint8_t {
  CC_GLOVE = 0,     // a = eldiven kodu: 0 DUR, 1 ILERI, 2 GERI, 3 SOL, 4 SAG (yalniz komut degisince)
  CC_ESTOP,         // telefondan acil stop
  CC_RELEASE,       // acil stop birak
  CC_DRIVE,         // telefondan hareket (uygulamanin hareket testi): a = eldiven kodu gibi 0..4, v = ILERI/GERI [cm], SOL/SAG [deg]
};
struct CommCmd { CommCmdType type; uint8_t a; int16_t v = 0; };

// ---- ana programin saglayacaklari (cekirdek 0'dan cagrilir) ----
void commFillTelemetry(TelemFrame& f);   // telemetryTask, TELEM_HZ
bool commUpdateBegin();                  // flash yazilacak: motorlar calisiyorsa false; true ise commUpdateEnd'e (ya da yeniden baslamaya) kadar kapali tutulur
void commUpdateEnd();
void commOnCommand(const CommCmd& c);    // httpd / Wi-Fi gorevi: KISA tut (kuyruga koy)

// ---- modulun verdikleri ----
void commStart();                        // commTask + telemetryTask (cekirdek 0)
bool commGloveLinked();                  // son GLOVE_LINK_TIMEOUT_MS icinde eldiven paketi geldi mi
uint32_t commGlovePackets();             // acilistan beri gelen eldiven paketi
uint8_t commGloveRaw(bool& locked);      // son gelen ham komut; locked: baglantidan beri DUR gorulmedi, hareket kabul edilmiyor
uint32_t commLastPhoneMs();              // telefondan / kopruden son metin mesaji (millis)
uint32_t commClientCount();              // bagli WebSocket istemcisi
bool commNoteRead(uint32_t& seq, char* out, size_t n);   // olay notlari (seri porta basmak icin)
void commLogWrite(const uint8_t* d, size_t n);           // seri cikti kopyasi -> WebSocket metin (satir satir)
