// comm.cpp - Wi-Fi SoftAP + WebSocket (ESP-IDF esp_http_server) + ESP-NOW eldiven alicisi.
// SelfBalanceRobot (ilk depo) comm_wifi.cpp ve comm_espnow.cpp'den tasindi; mesaj bicimi ayni (MsgStatus 27 bayt).
// Degisiklik: ana programa bagimlilik shared.h yerine comm.h arayuzu; 200 Hz ayar kaydi (tip 2) tasinmadi
// (kural 3: cekirdekler arasi yalniz Setpoint/Snapshot).
#include "comm.h"
#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <esp_http_server.h>
#include <esp_ota_ops.h>
#include <lwip/sockets.h>
#include <stdarg.h>
#include "../config.h"

// Arduino cekirdegi yeni yazilimi acilir acilmaz onaylamasin; commTask OTA_CONFIRM_MS sonra onaylar.
extern "C" bool verifyRollbackLater() { return true; }

namespace {

constexpr int TELEM_PERIOD_MS = 1000 / TELEM_HZ;

// ---------------- olay notlari (8'lik halka) ----------------
constexpr int NOTE_N = 8, NOTE_LEN = 80;
char s_notes[NOTE_N][NOTE_LEN];
uint32_t s_noteSeq = 0;
portMUX_TYPE s_noteMux = portMUX_INITIALIZER_UNLOCKED;

void note(const char* fmt, ...) {
  char buf[NOTE_LEN];
  va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof(buf), fmt, ap); va_end(ap);
  portENTER_CRITICAL(&s_noteMux);
  memcpy(s_notes[s_noteSeq % NOTE_N], buf, NOTE_LEN);
  s_noteSeq++;
  portEXIT_CRITICAL(&s_noteMux);
}

// ---------------- seri cikti kopyasi (WebSocket metin) ----------------
constexpr int LOGL_N = 32, LOGL_LEN = 160;
char s_logLines[LOGL_N][LOGL_LEN];
uint32_t s_logHead = 0, s_logTail = 0, s_logDrop = 0;
char s_logPart[LOGL_LEN];
size_t s_logPartLen = 0;
portMUX_TYPE s_logMux = portMUX_INITIALIZER_UNLOCKED;

// ---------------- Mesaj bicimi (docs/04) ----------------
#pragma pack(push, 1)
struct MsgHeader {
  uint8_t  type;      // 1 durum
  uint8_t  ver;       // 1
  uint16_t seq;
  uint32_t tMs;
};
struct MsgStatus {
  MsgHeader h;
  int16_t  th;        // 0,01 derece
  int16_t  thd;       // 0,1 derece/s
  int16_t  accFwd;    // mg
  int16_t  accUp;     // mg
  int16_t  v;         // mm/s
  int16_t  psi;       // 0,1 derece
  uint8_t  state;
  uint8_t  motion;
  uint8_t  dir;
  uint16_t vbatMv;
  uint8_t  charging;
  uint8_t  flags;
};
struct GloveMsg {
  uint8_t cmd;     // 0 DUR, 1 ILERI, 2 GERI, 3 SOL, 4 SAG
  uint8_t seq;     // sira sayaci (kullanilmiyor: karar komut degisimine gore)
};
#pragma pack(pop)
static_assert(sizeof(GloveMsg) == 2, "eldiven paketi 2 bayt (eldiven-alici deposu ile ayni)");
static_assert(sizeof(MsgStatus) == 27, "MsgStatus 27 bayt olmali (dokumanla ayni)");

enum : uint8_t {
  F_DUSTU = 1 << 0, F_ACIL = 1 << 1, F_DUSUK_PIL = 1 << 2, F_IMU_HATA = 1 << 3,
  F_PIL_YOK = 1 << 4, F_DENGE_ACIK = 1 << 5, F_ELDIVEN = 1 << 6, F_WATCHDOG = 1 << 7,
};

// ---------------- Eldiven (ESP-NOW) ----------------
portMUX_TYPE s_gloveMux = portMUX_INITIALIZER_UNLOCKED;
uint32_t s_gloveLastMs = 0, s_gloveCount = 0;
uint8_t s_gloveRaw = 0;        // son gelen komut (kilitliyken de)
uint8_t s_gloveCmd = 0;        // son iletilen komut
bool s_gloveLocked = true;     // baglanti (yeniden) kurulunca once DUR gorulmeli: robot habersiz yurumesin

bool macAllowed(const uint8_t* mac) {
  bool any = true;
  for (int i = 0; i < 6; i++) if (GLOVE_MAC[i] != 0) any = false;
  return any || memcmp(mac, GLOVE_MAC, 6) == 0;
}

// Wi-Fi gorevinde (cekirdek 0) calisir: kisa tut, yalniz dogrula ve ana programa ver.
void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (!info || len != (int)sizeof(GloveMsg)) return;
  if (!macAllowed(info->src_addr)) return;
  GloveMsg m;
  memcpy(&m, data, sizeof(m));
  if (m.cmd > 4) return;
  portENTER_CRITICAL(&s_gloveMux);
  s_gloveLastMs = millis(); s_gloveCount++;          // baglanti canli (kalp atisi dahil)
  s_gloveRaw = m.cmd;
  if (m.cmd == 0) s_gloveLocked = false;
  bool fresh = !s_gloveLocked && m.cmd != s_gloveCmd; // ayni komut surerken yeniden baslatilmaz
  if (fresh) s_gloveCmd = m.cmd;
  portEXIT_CRITICAL(&s_gloveMux);
  if (fresh) commOnCommand({CC_GLOVE, m.cmd});
}

// ---------------- WebSocket istemcileri ----------------
httpd_handle_t s_server = nullptr;
portMUX_TYPE s_cliMux = portMUX_INITIALIZER_UNLOCKED;
int s_clients[WS_MAX_CLIENTS];

void clientsInit() { for (int i = 0; i < WS_MAX_CLIENTS; i++) s_clients[i] = -1; }

bool addClient(int fd) {
  bool ok = false;
  portENTER_CRITICAL(&s_cliMux);
  for (int i = 0; i < WS_MAX_CLIENTS; i++) if (s_clients[i] == fd) ok = true;
  for (int i = 0; i < WS_MAX_CLIENTS && !ok; i++)
    if (s_clients[i] < 0) { s_clients[i] = fd; ok = true; }
  portEXIT_CRITICAL(&s_cliMux);
  return ok;
}

// Listede yoksa ekler; yeni eklendiyse true.
bool addClientNew(int fd) {
  bool had = false;
  portENTER_CRITICAL(&s_cliMux);
  for (int i = 0; i < WS_MAX_CLIENTS; i++) if (s_clients[i] == fd) had = true;
  portEXIT_CRITICAL(&s_cliMux);
  return !had && addClient(fd);
}

void removeClient(int fd) {
  portENTER_CRITICAL(&s_cliMux);
  for (int i = 0; i < WS_MAX_CLIENTS; i++) if (s_clients[i] == fd) s_clients[i] = -1;
  portEXIT_CRITICAL(&s_cliMux);
}

int copyClients(int* out) {
  int n = 0;
  portENTER_CRITICAL(&s_cliMux);
  for (int i = 0; i < WS_MAX_CLIENTS; i++) if (s_clients[i] >= 0) out[n++] = s_clients[i];
  portEXIT_CRITICAL(&s_cliMux);
  return n;
}

void onClose(httpd_handle_t, int fd) {
  removeClient(fd);
  close(fd);
}

// "ileri 15" / "geri 15" [cm], "sol 90" / "sag 90" [deg], "dur". Sinirlar komutu uygulayan tarafta denetlenir.
bool parseDrive(char* s, CommCmd& c) {
  static const char* const names[] = {"dur", "ileri", "geri", "sol", "sag"};
  if (!strcmp(s, names[0])) { c = {CC_DRIVE, 0, 0}; return true; }
  char* arg = strchr(s, ' ');
  if (!arg || !isdigit((unsigned char)arg[1])) return false;
  char* end;
  long v = strtol(arg + 1, &end, 10);
  if (*end || v < 1 || v > 180) return false;
  for (uint8_t i = 1; i < 5; i++)
    if (strlen(names[i]) == (size_t)(arg - s) && !strncmp(s, names[i], arg - s)) { c = {CC_DRIVE, i, (int16_t)v}; return true; }
  return false;
}

// Telefon -> robot: acil stop / birak ve hareket (uygulamadaki hareket testi).
void handleText(char* s) {
  for (char* p = s; *p; p++) *p = tolower(*p);
  if (!strcmp(s, "acil") || !strcmp(s, "estop")) commOnCommand({CC_ESTOP, 0});
  else if (!strcmp(s, "birak")) commOnCommand({CC_RELEASE, 0});
  else { CommCmd c; if (parseDrive(s, c)) commOnCommand(c); }
}

volatile uint32_t s_lastPhoneMs = 0;

esp_err_t wsHandler(httpd_req_t* req) {
  if (req->method == HTTP_GET) {      // el sikisma
    int fd = httpd_req_to_sockfd(req);
    if (!addClient(fd)) {
      note("WebSocket: en fazla %d istemci, yeni baglanti kapatildi", WS_MAX_CLIENTS);
      httpd_sess_trigger_close(req->handle, fd);
    } else {
      note("WebSocket istemcisi baglandi (fd %d)", fd);
    }
    return ESP_OK;
  }
  httpd_ws_frame_t f = {};
  if (httpd_ws_recv_frame(req, &f, 0) != ESP_OK) return ESP_FAIL;   // once uzunluk
  if (f.len == 0 || f.len > 63) return ESP_OK;
  uint8_t buf[64];
  f.payload = buf;
  if (httpd_ws_recv_frame(req, &f, f.len) != ESP_OK) return ESP_FAIL;
  if (f.type == HTTPD_WS_TYPE_TEXT) {
    buf[f.len] = 0;
    s_lastPhoneMs = millis();
    int fd = httpd_req_to_sockfd(req);
    if (addClientNew(fd)) note("WebSocket istemcisi mesajla tanindi (fd %d)", fd);
    handleText((char*)buf);
  }
  return ESP_OK;
}

const char INDEX_HTML[] = R"HTML(<!doctype html><html><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1"><title>Denge Robotu</title>
<style>body{font-family:sans-serif;margin:16px;background:#111;color:#eee}td{padding:2px 10px}
button{font-size:17px;margin:4px;padding:8px 14px}canvas{width:100%;height:160px;background:#222}</style>
</head><body><h3>Denge Robotu</h3><div id=c>baglaniyor...</div><table id=t></table>
<canvas id=g width=600 height=160></canvas>
<p><label><input type=checkbox id=lk checked> seri cikti</label></p>
<pre id=l style="font-size:11px;height:260px;overflow:auto;background:#000;padding:6px;margin:0"></pre>
<p><button onclick="s('acil')" style="background:#c33;color:#fff">ACIL STOP</button>
<button onclick="s('birak')">Birak</button></p>
<script>
const D=['KALIBRASYON','BEKLEME','DENGE_TUT','HAREKET','DONUS','YANASMA','SARJ','DUSTU','ACIL_STOP','TEST'],
H=['yok','statik denge','hareket','donus','toparlanma'],Y=['yok','ileri','geri','sol','sag'];
let w,th=[],last=0,L=[];
function s(m){if(w&&w.readyState==1)w.send(m)}
function con(){w=new WebSocket('ws://'+location.host+'/ws');w.binaryType='arraybuffer';
w.onopen=()=>{c.textContent='bagli';s('p')};w.onclose=()=>{c.textContent='koptu, yeniden baglaniyor';setTimeout(con,1000)};
w.onmessage=e=>{if(typeof e.data==='string'){last=Date.now();if(lk.checked){L.push(...e.data.trimEnd().split('\n'));
if(L.length>60)L.splice(0,L.length-60);l.textContent=L.join('\n');l.scrollTop=l.scrollHeight}return}
const d=new DataView(e.data);last=Date.now();if(d.getUint8(0)!=1)return;
const r={'egim':(d.getInt16(8,true)/100).toFixed(2)+' deg','egim hizi':(d.getInt16(10,true)/10).toFixed(1)+' deg/s',
'ivme ileri':d.getInt16(12,true)+' mg','ivme yukari':d.getInt16(14,true)+' mg','hiz':d.getInt16(16,true)+' mm/s',
'sapma':(d.getInt16(18,true)/10).toFixed(1)+' deg','durum':D[d.getUint8(20)],'hareket':H[d.getUint8(21)],
'yon':Y[d.getUint8(22)],'pil':(d.getUint16(23,true)/1000).toFixed(2)+' V','sarj':d.getUint8(25)?'evet':'hayir',
'bayraklar':'0x'+d.getUint8(26).toString(16)};
t.innerHTML=Object.entries(r).map(([k,v])=>'<tr><td>'+k+'</td><td>'+v+'</td></tr>').join('');
th.push(d.getInt16(8,true)/100);if(th.length>200)th.shift();draw()}}
function draw(){const x=g.getContext('2d');x.clearRect(0,0,600,160);x.strokeStyle='#555';x.beginPath();
x.moveTo(0,80);x.lineTo(600,80);x.stroke();x.strokeStyle='#4af';x.beginPath();
th.forEach((v,i)=>{const y=80-v*4;i?x.lineTo(i*3,y):x.moveTo(0,y)});x.stroke()}
setInterval(()=>{if(w&&w.readyState==1){s('p');c.textContent=Date.now()-last>2000?'2 s veri yok':'bagli'}},1000);
con();
</script></body></html>)HTML";

esp_err_t rootHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

// ---------------- kablosuz yazilim yukleme (tools/wifi_yukle.py) ----------------
// POST /guncelle, baslik X-Sifre: OTA_PASS, govde firmware.bin. Calisan yazilim silinmez: digere bolume yazilir.
// Yazma basladiktan sonra sonuc ne olursa olsun kart yeniden baslar (flash yazarken kontrol dongusu duraklar).
esp_err_t updateError(httpd_req_t* req, const char* status, const char* msg) {
  note("Guncelleme: %s", msg);
  httpd_resp_set_hdr(req, "Connection", "close");
  httpd_resp_set_status(req, status);
  httpd_resp_sendstr(req, msg);
  return ESP_FAIL;                  // govdenin kalani okunmadan baglanti kapanir
}

void restartSoon() { vTaskDelay(pdMS_TO_TICKS(700)); esp_restart(); }

esp_err_t updateHandler(httpd_req_t* req) {
  static uint8_t buf[2048];
  char pass[64] = "";
  httpd_req_get_hdr_value_str(req, "X-Sifre", pass, sizeof(pass));
  if (strcmp(pass, OTA_PASS) != 0) return updateError(req, "403 Forbidden", "sifre yanlis");
  const esp_partition_t* part = esp_ota_get_next_update_partition(nullptr);
  if (!part || req->content_len < 100000 || req->content_len > part->size) return updateError(req, "400 Bad Request", "dosya boyu uygun degil");
  if (!commUpdateBegin()) return updateError(req, "409 Conflict", "robot dengede: once yatir, acil stopa bas");

  note("Guncelleme basladi: %u bayt -> %s", (unsigned)req->content_len, part->label);
  esp_ota_handle_t h = 0;
  esp_err_t e = esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &h);
  size_t left = req->content_len;
  int stalls = 0;
  while (e == ESP_OK && left) {
    int n = httpd_req_recv(req, (char*)buf, left < sizeof(buf) ? left : sizeof(buf));
    if (n == HTTPD_SOCK_ERR_TIMEOUT && ++stalls < 4) continue;
    if (n <= 0) { e = ESP_ERR_TIMEOUT; break; }
    stalls = 0;
    e = esp_ota_write(h, buf, n);
    left -= n;
  }
  if (e == ESP_OK) e = esp_ota_end(h);                    // butunluk (SHA-256) burada denetlenir
  else if (h) esp_ota_abort(h);
  if (e == ESP_OK) e = esp_ota_set_boot_partition(part);
  if (e != ESP_OK) {
    updateError(req, "500 Internal Server Error", esp_err_to_name(e));
    restartSoon();
  }
  httpd_resp_sendstr(req, "TAMAM");
  restartSoon();
  return ESP_OK;
}

// GET /surum: calisan yazilimin kimligi (ELF SHA-256'nin ilk 16 hanesi) ve kalici olup olmadigi
void versionText(char* out, size_t n) {
  const esp_partition_t* run = esp_ota_get_running_partition();
  const uint8_t* sha = esp_app_get_description()->app_elf_sha256;
  esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
  esp_ota_get_state_partition(run, &st);
  char hex[17];
  for (int i = 0; i < 8; i++) snprintf(hex + 2 * i, 3, "%02x", sha[i]);
  snprintf(out, n, "%s %s %s", hex, run->label, st == ESP_OTA_IMG_PENDING_VERIFY ? "deneniyor" : "kalici");
}

esp_err_t versionHandler(httpd_req_t* req) {
  char t[48];
  versionText(t, sizeof(t));
  return httpd_resp_sendstr(req, t);
}

bool startServer() {
  clientsInit();
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = WS_PORT;
  cfg.core_id = 0;                  // cekirdek 1 yalniz controlTask'in
  cfg.task_priority = 2;
  cfg.stack_size = 8192;            // esp_ota_* icin (varsayilan 4096)
  cfg.max_open_sockets = 4;
  cfg.lru_purge_enable = true;
  cfg.close_fn = onClose;
  if (httpd_start(&s_server, &cfg) != ESP_OK) { s_server = nullptr; return false; }

  httpd_uri_t root = {};
  root.uri = "/";
  root.method = HTTP_GET;
  root.handler = rootHandler;
  httpd_register_uri_handler(s_server, &root);

  httpd_uri_t ws = {};
  ws.uri = "/ws";
  ws.method = HTTP_GET;
  ws.handler = wsHandler;
  ws.is_websocket = true;
  httpd_register_uri_handler(s_server, &ws);

  httpd_uri_t ver = {};
  ver.uri = "/surum";
  ver.method = HTTP_GET;
  ver.handler = versionHandler;
  httpd_register_uri_handler(s_server, &ver);

  httpd_uri_t upd = {};
  upd.uri = "/guncelle";
  upd.method = HTTP_POST;
  upd.handler = updateHandler;
  httpd_register_uri_handler(s_server, &upd);
  return true;
}

// Telefon neden baglanamiyor: her katilma / ayrilma / yanlis sifre nota yazilir (olay gorevi, cekirdek 0).
void onApEvent(void*, esp_event_base_t base, int32_t id, void* data) {
  if (!data) return;
  if (base == IP_EVENT && id == IP_EVENT_ASSIGNED_IP_TO_CLIENT) {
    auto* e = (ip_event_assigned_ip_to_client_t*)data;
    note("Wi-Fi: ..%02X:%02X adres aldi " IPSTR, e->mac[4], e->mac[5], IP2STR(&e->ip));
  } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
    auto* e = (wifi_event_ap_staconnected_t*)data;
    note("Wi-Fi: ..%02X:%02X katildi", e->mac[4], e->mac[5]);
  } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STADISCONNECTED) {
    auto* e = (wifi_event_ap_stadisconnected_t*)data;
    note("Wi-Fi: ..%02X:%02X ayrildi, neden %u", e->mac[4], e->mac[5], e->reason);
  } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_WRONG_PASSWORD) {
    auto* e = (wifi_event_ap_wrong_password_t*)data;
    note("Wi-Fi: ..%02X:%02X YANLIS SIFRE", e->mac[4], e->mac[5]);
  }
}

// Kablosuz yuklemeden sonraki ilk acilis: motorlar onaya kadar (OTA_CONFIRM_MS) kapali, cunku onay flash'a yazar
// ve kontrol dongusunu duraklatir (25.12: watchdog kesti). USB ile yuklenende onay yok, bekleme de yok.
bool updatePending() {
  esp_ota_img_states_t st;
  return esp_ota_get_state_partition(esp_ota_get_running_partition(), &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY;
}

void commTask(void*) {
  bool pending = updatePending();
  if (pending) commUpdateBegin();
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP_STA);                    // AP: telefon; STA: yalniz eldivenin gonderdigi sabit adres (hicbir aga baglanmaz)
  bool macOk = esp_wifi_set_mac(WIFI_IF_STA, GLOVE_RX_MAC) == ESP_OK;
  esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, onApEvent, nullptr);
  esp_event_handler_register(IP_EVENT, IP_EVENT_ASSIGNED_IP_TO_CLIENT, onApEvent, nullptr);
  const bool openAp = WIFI_PASS[0] == '\0';
  bool apOk = WiFi.softAP(WIFI_SSID, openAp ? nullptr : WIFI_PASS, WIFI_CHANNEL, 0, 4);
  esp_wifi_set_max_tx_power(WIFI_TX_QDBM);   // tepe akimi dusur (brownout)
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  bool nowOk = esp_now_init() == ESP_OK && esp_now_register_recv_cb(onEspNowRecv) == ESP_OK;
  bool srvOk = startServer();
  note("Wi-Fi %s: '%s' kanal %d, %s, http://%s", apOk ? "acik" : "HATA", WIFI_SSID, WIFI_CHANNEL,
       openAp ? "sifresiz" : "WPA2 sifreli", WiFi.softAPIP().toString().c_str());
  int8_t txq = 0; esp_wifi_get_max_tx_power(&txq);
  note("Verici gucu %.1f dBm", txq * 0.25f);
  uint8_t mac[6] = {0}, ch = 0; wifi_second_chan_t ch2;
  esp_wifi_get_mac(WIFI_IF_STA, mac); esp_wifi_get_channel(&ch, &ch2);
  macOk = macOk && memcmp(mac, GLOVE_RX_MAC, 6) == 0;
  note("Eldiven alicisi %s: MAC %02X:%02X:%02X:%02X:%02X:%02X kanal %u", macOk && nowOk ? "hazir" : "HATA",
       mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], ch);
  if (!nowOk) note("ESP-NOW baslatilamadi");
  if (!srvOk) note("HTTP/WebSocket sunucusu baslatilamadi");

  char ver[48];
  versionText(ver, sizeof(ver));
  note("Yazilim %s", ver);

  bool linked = false;
  for (;;) {
    if (pending && millis() > OTA_CONFIRM_MS) {
      pending = false;
      if (!apOk || !srvOk) esp_ota_mark_app_invalid_rollback_and_reboot();   // Wi-Fi acilmadi: eski yazilima don
      esp_ota_mark_app_valid_cancel_rollback();
      commUpdateEnd();
      versionText(ver, sizeof(ver));
      note("Yazilim %s", ver);
    }
    bool now = commGloveLinked();
    if (now != linked) {
      linked = now;
      note("Eldiven %s", linked ? "baglandi" : "sustu -> DUR (robot dengede kalir)");
    }
    if (!now) {                                // sustu: suren hareketi durdur, yeniden DUR gorulene kadar kilitle
      portENTER_CRITICAL(&s_gloveMux);
      bool stop = s_gloveCmd != 0 && (millis() - s_gloveLastMs) >= GLOVE_LINK_TIMEOUT_MS;
      if (stop) s_gloveCmd = 0;
      if ((millis() - s_gloveLastMs) >= GLOVE_LINK_TIMEOUT_MS) s_gloveLocked = true;
      portEXIT_CRITICAL(&s_gloveMux);
      if (stop) commOnCommand({CC_GLOVE, 0});
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

inline int16_t sat16(float x) {
  if (x > 32767.0f) return 32767;
  if (x < -32768.0f) return -32768;
  return (int16_t)lroundf(x);
}

// Gonderim httpd gorevinde yapilir (httpd_queue_work): soket islemleri tek gorevden.
uint8_t s_txBuf[sizeof(MsgStatus)];
char s_txText[1500];
size_t s_txTextLen = 0;
volatile bool s_txBusy = false;
uint32_t s_txFail = 0, s_txSkip = 0;

void sendWork(void*) {
  int fds[WS_MAX_CLIENTS];
  int nc = copyClients(fds);
  for (int i = 0; i < nc; i++) {
    int fd = fds[i];
    httpd_ws_client_info_t ci = httpd_ws_get_fd_info(s_server, fd);
    if (ci != HTTPD_WS_CLIENT_WEBSOCKET) {
      removeClient(fd);
      note("WebSocket fd %d listeden cikti (durum %d)", fd, (int)ci);
      continue;
    }
    httpd_ws_frame_t f = {};
    f.type = HTTPD_WS_TYPE_BINARY;
    f.payload = s_txBuf;
    f.len = sizeof(s_txBuf);
    f.final = true;
    esp_err_t e = httpd_ws_send_frame_async(s_server, fd, &f);
    if (e == ESP_OK && s_txTextLen) {
      httpd_ws_frame_t t = {};
      t.type = HTTPD_WS_TYPE_TEXT;
      t.payload = (uint8_t*)s_txText;
      t.len = s_txTextLen;
      t.final = true;
      e = httpd_ws_send_frame_async(s_server, fd, &t);
    }
    if (e != ESP_OK) {
      s_txFail++;
      removeClient(fd);
      note("WebSocket fd %d gonderim hatasi %d, kapatiliyor", fd, (int)e);
      httpd_sess_trigger_close(s_server, fd);
    }
  }
  s_txBusy = false;
}

void telemetryTask(void*) {
  uint16_t seq = 0;
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(TELEM_PERIOD_MS));
    int fds[WS_MAX_CLIENTS];
    int nc = s_server ? copyClients(fds) : 0;
    if (nc == 0) continue;

    TelemFrame f = {};
    commFillTelemetry(f);
    MsgStatus m = {};
    m.h = {1, 1, seq++, f.tMs};
    m.th = sat16(f.thDeg * 100);
    m.thd = sat16(f.thdDps * 10);
    m.accFwd = sat16(f.accFwdG * 1000);
    m.accUp = sat16(f.accUpG * 1000);
    m.v = sat16(f.vMps * 1000);
    m.psi = sat16(f.psiDeg * 10);
    m.state = f.state;
    m.motion = f.motion;
    m.dir = f.dir;
    m.vbatMv = (uint16_t)constrain(f.vbat * 1000.0f, 0.0f, 65535.0f);
    m.charging = f.charging;
    uint8_t fl = 0;
    if (f.fallen) fl |= F_DUSTU;
    if (f.estop) fl |= F_ACIL;
    if (f.lowBatt) fl |= F_DUSUK_PIL;
    if (f.imuFault) fl |= F_IMU_HATA;
    if (!f.vbatValid) fl |= F_PIL_YOK;
    if (f.armed) fl |= F_DENGE_ACIK;
    if (commGloveLinked()) fl |= F_ELDIVEN;
    if (f.watchdog) fl |= F_WATCHDOG;
    m.flags = fl;
    if (s_txBusy) { s_txSkip++; continue; }   // onceki gonderim bitmedi, bu kare atlanir
    memcpy(s_txBuf, &m, sizeof(m));
    size_t tl = 0;                             // bekleyen seri satirlarini tek metin karesinde topla
    portENTER_CRITICAL(&s_logMux);
    while (s_logTail != s_logHead) {
      const char* ln = s_logLines[s_logTail % LOGL_N];
      size_t k = strlen(ln);
      if (tl + k + 1 > sizeof(s_txText)) break;
      memcpy(s_txText + tl, ln, k);
      tl += k;
      s_txText[tl++] = '\n';
      s_logTail++;
    }
    portEXIT_CRITICAL(&s_logMux);
    s_txTextLen = tl;
    s_txBusy = true;
    if (httpd_queue_work(s_server, sendWork, nullptr) != ESP_OK) s_txBusy = false;
  }
}

}  // namespace

bool commGloveLinked() {
  portENTER_CRITICAL(&s_gloveMux);
  uint32_t lastMs = s_gloveLastMs, cnt = s_gloveCount;
  portEXIT_CRITICAL(&s_gloveMux);
  return cnt > 0 && (millis() - lastMs) < GLOVE_LINK_TIMEOUT_MS;
}

uint32_t commGlovePackets() {
  portENTER_CRITICAL(&s_gloveMux); uint32_t n = s_gloveCount; portEXIT_CRITICAL(&s_gloveMux);
  return n;
}

uint8_t commGloveRaw(bool& locked) {
  portENTER_CRITICAL(&s_gloveMux); uint8_t c = s_gloveRaw; locked = s_gloveLocked; portEXIT_CRITICAL(&s_gloveMux);
  return c;
}

uint32_t commLastPhoneMs() { return s_lastPhoneMs; }
uint32_t commClientCount() {
  int fds[WS_MAX_CLIENTS];
  return s_server ? copyClients(fds) : 0;
}

bool commNoteRead(uint32_t& readerSeq, char* out, size_t n) {
  bool got = false;
  portENTER_CRITICAL(&s_noteMux);
  if (s_noteSeq - readerSeq > (uint32_t)NOTE_N) readerSeq = s_noteSeq - NOTE_N;
  if (readerSeq != s_noteSeq) {
    strlcpy(out, s_notes[readerSeq % NOTE_N], n);
    readerSeq++;
    got = true;
  }
  portEXIT_CRITICAL(&s_noteMux);
  return got;
}

// serialTask (cekirdek 0) cagirir. Istemci yokken hicbir sey biriktirmez.
void commLogWrite(const uint8_t* d, size_t n) {
  if (commClientCount() == 0) { s_logPartLen = 0; return; }
  for (size_t i = 0; i < n; i++) {
    char c = (char)d[i];
    if (c == '\r') continue;
    if (c != '\n' && s_logPartLen < LOGL_LEN - 1) { s_logPart[s_logPartLen++] = c; continue; }
    if (c != '\n') continue;                   // satir cok uzun: fazlasi atilir
    s_logPart[s_logPartLen] = 0;
    portENTER_CRITICAL(&s_logMux);
    if (s_logHead - s_logTail >= (uint32_t)LOGL_N) { s_logTail++; s_logDrop++; }   // en eskisi atilir
    memcpy(s_logLines[s_logHead % LOGL_N], s_logPart, s_logPartLen + 1);
    s_logHead++;
    portEXIT_CRITICAL(&s_logMux);
    s_logPartLen = 0;
  }
}

void commStart() {
  xTaskCreatePinnedToCore(commTask, "comm", 4096, nullptr, 2, nullptr, 0);
  xTaskCreatePinnedToCore(telemetryTask, "telem", 4096, nullptr, 1, nullptr, 0);
}
