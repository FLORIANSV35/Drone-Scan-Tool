// Voir IntBackpack.h. Ce fichier n'a PAS la macro "#define Serial IO" du .ino : IO est le flux texte (BLE + USB).
#include "IntBackpack.h"
#include "C5Link.h"
#include "RaceCtl.h"
#include "BleUart.h"
#include "msp.h"
#include "msptypes.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <MD5Builder.h>
#include <Preferences.h>

#define IBP_CHANNEL        1            // canal ESP-NOW des backpacks ExpressLRS
#define IBP_WAKE_MS        3000         // la radio reste sur le canal 1 après une commande
#define IBP_BIND_MS        120000UL
#define IBP_DEFAULT_PHRASE "CHANGE-ME"

enum IbpMode : uint8_t { IBP_EXT = 0, IBP_INT = 1, IBP_NONE = 2 };
enum IbpCmdKind : uint8_t { CMD_OSD, CMD_VTX, CMD_PHRASE, CMD_BIND };
struct IbpCmd { uint8_t kind; uint8_t quiet; char phrase[65]; char text[160]; };
struct IbpOut { char s[96]; };

static volatile uint8_t s_mode = IBP_EXT;
static uint8_t  s_group[6] = {0};        // UID du timer (dérivé de la bind phrase)
static char     s_phrase[65] = IBP_DEFAULT_PHRASE;
static uint8_t  s_origMac[6] = {0};
static bool     s_radioOn = false;
static uint32_t s_wakeUntil = 0, s_bindUntil = 0;
static volatile bool s_sendDone = false, s_sendOk = false;
static int      s_lastMacErr = 0, s_lastNowErr = 0;
static uint8_t  s_snifferChannel = 6;
static void   (*s_restoreSniffer)(uint8_t) = nullptr;
static QueueHandle_t s_cmdQ = nullptr, s_rxQ = nullptr, s_outQ = nullptr;
static MSP      s_msp;

static void out(const char *fmt, ...) {
  IbpOut o; va_list ap; va_start(ap, fmt); vsnprintf(o.s, sizeof(o.s), fmt, ap); va_end(ap);
  if (s_outQ) xQueueSend(s_outQ, &o, 0);
}

// Même calcul que l'ExpressLRS Configurator : MD5('-DMY_BINDING_PHRASE="<phrase>"')[0:6], adresse unicast.
static void phraseToUid(const char *phrase, uint8_t uid[6]) {
  char buf[112];
  snprintf(buf, sizeof(buf), "-DMY_BINDING_PHRASE=\"%s\"", phrase);
  MD5Builder md5; md5.begin(); md5.add((uint8_t *)buf, (uint16_t)strlen(buf)); md5.calculate();
  uint8_t d[16]; md5.getBytes(d);
  memcpy(uid, d, 6);
  uid[0] &= ~0x01;
}

static void save() {
  Preferences p; p.begin("backpack", false);
  p.putUChar("mode", s_mode);
  p.putString("phrase", s_phrase);
  p.putBytes("uid", s_group, 6);
  p.end();
}

// Adresse MAC d'émission du S3 : le radio parle au timer à son UID ; pour un pilote, le S3 prend l'UID du
// pilote (comme le backpack officiel) car les lunettes n'acceptent que les trames venant de leur UID.
static bool setMac(const uint8_t *mac) {
  esp_err_t e = esp_wifi_set_mac(WIFI_IF_STA, mac);
  if (e != ESP_OK) {                       // certaines versions exigent une radio arrêtée
    esp_wifi_stop();
    e = esp_wifi_set_mac(WIFI_IF_STA, mac);
    esp_wifi_start();
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR);
    esp_wifi_set_channel(IBP_CHANNEL, WIFI_SECOND_CHAN_NONE);
  }
  s_lastMacErr = e;
  return e == ESP_OK;
}

static void registerPeer(const uint8_t *addr) {
  esp_now_del_peer(addr);
  esp_now_peer_info_t pi; memset(&pi, 0, sizeof(pi));
  memcpy(pi.peer_addr, addr, 6);
  pi.channel = 0; pi.encrypt = false; pi.ifidx = WIFI_IF_STA;
  s_lastNowErr = esp_now_add_peer(&pi);
}

static void onSent(const wifi_tx_info_t *, esp_now_send_status_t status) {
  s_sendOk = (status == ESP_NOW_SEND_SUCCESS); s_sendDone = true;
}
static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  static MSP rx;
  bool known = (millis() < s_bindUntil) || memcmp(info->src_addr, s_group, 6) == 0;
  for (int i = 0; i < len; i++) {
    if (rx.processReceivedByte(data[i])) {
      if (known && s_rxQ) xQueueSend(s_rxQ, rx.getReceivedPacket(), 0);
      rx.markPacketReceived();
    }
  }
}

static void radioStart() {
  esp_wifi_set_channel(IBP_CHANNEL, WIFI_SECOND_CHAN_NONE);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR);
  setMac(s_group);
  esp_wifi_set_channel(IBP_CHANNEL, WIFI_SECOND_CHAN_NONE);
  s_lastNowErr = esp_now_init();
  esp_now_register_recv_cb(onRecv);
  esp_now_register_send_cb(onSent);
  registerPeer(s_group);
  s_radioOn = true;
}

static void radioStop() {
  esp_now_deinit();
  setMac(s_origMac);
  esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
  if (s_restoreSniffer) s_restoreSniffer(s_snifferChannel);
  s_radioOn = false;
}

static bool sendOnce(const uint8_t *addr, uint8_t *buf, size_t n, wifi_phy_rate_t rate) {
  esp_wifi_config_espnow_rate(WIFI_IF_STA, rate);
  s_sendDone = false; s_sendOk = false;
  esp_err_t e = esp_now_send(addr, buf, n);
  if (e != ESP_OK) { s_lastNowErr = e; return false; }
  uint32_t t0 = millis();
  while (!s_sendDone && millis() - t0 < 100) vTaskDelay(1);
  return s_sendOk;
}
// Chaque trame part au débit normal (récepteurs sans LR) puis en Long Range ; réussie si l'un des deux est acquitté.
static bool sendPacket(const uint8_t *addr, mspPacket_t *pkt) {
  uint8_t n = s_msp.getTotalPacketSize(pkt);
  uint8_t buf[256];
  if (!s_msp.convertToByteArray(pkt, buf)) return false;
  bool a = sendOnce(addr, buf, n, WIFI_PHY_RATE_1M_L);
  bool b = sendOnce(addr, buf, n, WIFI_PHY_RATE_LORA_500K);
  return a || b;
}

static bool sendOsd(const uint8_t *addr, const char *text) {
  const int MAXL = 4;
  const char *ls[MAXL]; size_t ll[MAXL]; int nl = 0;
  for (const char *c = text; nl < MAXL;) {
    const char *sep = strchr(c, '~');
    ls[nl] = c; ll[nl] = sep ? (size_t)(sep - c) : strlen(c); nl++;
    if (!sep) break;
    c = sep + 1;
  }
  mspPacket_t pkt; bool ok = true;
  pkt.reset(); pkt.makeCommand(); pkt.function = MSP_ELRS_SET_OSD; pkt.addByte(MSP_DP_CLEAR_SCREEN);
  ok &= sendPacket(addr, &pkt);
  for (int i = 0; i < nl; i++) {
    size_t len = ll[i] > 50 ? 50 : ll[i];      // canevas OSD ELRS : 50 colonnes
    if (!len) continue;
    int row = 14 - 4 * (nl - 1 - i); if (row < 0) row = 0;
    pkt.reset(); pkt.makeCommand(); pkt.function = MSP_ELRS_SET_OSD; pkt.addByte(MSP_DP_WRITE_STRING);
    pkt.addByte((uint8_t)row); pkt.addByte((uint8_t)((50 - len) / 2)); pkt.addByte(0);
    for (size_t k = 0; k < len; k++) pkt.addByte((uint8_t)ls[i][k]);
    ok &= sendPacket(addr, &pkt);
  }
  pkt.reset(); pkt.makeCommand(); pkt.function = MSP_ELRS_SET_OSD; pkt.addByte(MSP_DP_DRAW_SCREEN);
  ok &= sendPacket(addr, &pkt);
  return ok;
}

// Vers un pilote : MAC et pair temporairement ceux du pilote, puis retour à l'UID du timer (pour entendre le radio).
static bool toPilot(const IbpCmd &c, uint8_t uid[6]) {
  phraseToUid(c.phrase, uid);
  bool same = memcmp(uid, s_group, 6) == 0;
  if (!same) { if (!setMac(uid)) { setMac(s_group); return false; } registerPeer(uid); }
  bool ok;
  if (c.kind == CMD_OSD) ok = sendOsd(uid, c.text);
  else {
    mspPacket_t pkt; pkt.reset(); pkt.makeCommand(); pkt.function = MSP_SET_VTX_CONFIG; pkt.addByte((uint8_t)atoi(c.text));
    ok = sendPacket(uid, &pkt);
  }
  if (!same) { esp_now_del_peer(uid); setMac(s_group); }
  return ok;
}

bool ibpIsRadioPhrase(const char *phrase) {
  uint8_t uid[6]; phraseToUid(phrase, uid);
  return memcmp(uid, s_group, 6) == 0;
}

static void handleRadioPacket(mspPacket_t &p) {
  if (millis() < s_bindUntil) {
    if (p.function == MSP_ELRS_BIND && p.payloadSize >= 6) {
      memcpy(s_group, p.payload, 6); s_group[0] &= ~0x01;
      s_bindUntil = 0; save();
      setMac(s_group); registerPeer(s_group);
      out("ACK:BIND=OK,UID=%02X%02X%02X%02X%02X%02X\n", s_group[0], s_group[1], s_group[2], s_group[3], s_group[4], s_group[5]);
    }
    return;
  }
  if (p.function == MSP_ELRS_BACKPACK_SET_RECORDING_STATE && p.payloadSize >= 1) {
    out("BP,DVR,%d\n", p.payload[0] ? 1 : 0);
    raceOnDvr(p.payload[0] != 0);          // le S3 lance / arrête la course si elle est autonome
  }
  else if (p.function == MSP_SET_VTX_CONFIG) {
    if (p.payloadSize >= 1 && p.payload[0] < 48) raceOnVtx(p.payload[0]);
    char hex[33]; int n = p.payloadSize > 16 ? 16 : p.payloadSize;
    for (int i = 0; i < n; i++) snprintf(hex + i * 2, 3, "%02X", p.payload[i]);
    hex[n * 2] = 0;
    out("BP,VTX,%s\n", hex);
  }
}

static void ibpTask(void *) {
  static IbpCmd c; static mspPacket_t rx;
  bool wasBinding = false;
  for (;;) {
    uint32_t now = millis();
    bool binding = now < s_bindUntil;
    if (wasBinding && !binding && s_bindUntil) { s_bindUntil = 0; out("ACK:BIND=TIMEOUT\n"); }
    wasBinding = binding;

    bool have = xQueueReceive(s_cmdQ, &c, pdMS_TO_TICKS(20)) == pdTRUE;
    if (have) s_wakeUntil = millis() + IBP_WAKE_MS;
    bool want = s_mode == IBP_INT && (c5LinkPilotsActive() || millis() < s_bindUntil || millis() < s_wakeUntil);
    if (want && !s_radioOn) radioStart();
    else if (!want && s_radioOn) radioStop();

    if (have && s_mode == IBP_INT) {
      if (c.kind == CMD_PHRASE) {
        strncpy(s_phrase, c.phrase, sizeof(s_phrase) - 1); s_phrase[sizeof(s_phrase) - 1] = 0;
        phraseToUid(s_phrase, s_group); save();
        if (s_radioOn) { setMac(s_group); registerPeer(s_group); }
        out("ACK:PHRASE=%s,UID=%02X%02X%02X%02X%02X%02X\n", s_phrase, s_group[0], s_group[1], s_group[2], s_group[3], s_group[4], s_group[5]);
      } else if (c.kind == CMD_BIND) {
        s_bindUntil = millis() + IBP_BIND_MS;
        out("ACK:BIND=START\n");
      } else if (s_radioOn) {
        uint8_t uid[6]; bool ok = toPilot(c, uid);
        if (!c.quiet) out("ACK:%s=%s,UID=%02X%02X%02X%02X%02X%02X\n", c.kind == CMD_OSD ? "OSD" : "VTX", ok ? "SENT" : "ESPNOW_FAIL",
            uid[0], uid[1], uid[2], uid[3], uid[4], uid[5]);
      }
    }
    while (s_rxQ && xQueueReceive(s_rxQ, &rx, 0) == pdTRUE) handleRadioPacket(rx);
  }
}

void ibpBegin(void (*restoreSniffer)(uint8_t), uint8_t snifferChannel) {
  s_restoreSniffer = restoreSniffer; s_snifferChannel = snifferChannel;
  esp_wifi_get_mac(WIFI_IF_STA, s_origMac);
  Preferences p; p.begin("backpack", true);
  s_mode = p.getUChar("mode", IBP_EXT);
  String ph = p.getString("phrase", IBP_DEFAULT_PHRASE);
  strncpy(s_phrase, ph.c_str(), sizeof(s_phrase) - 1);
  if (p.getBytes("uid", s_group, 6) != 6) phraseToUid(s_phrase, s_group);
  p.end();
  s_cmdQ = xQueueCreate(12, sizeof(IbpCmd));
  s_rxQ  = xQueueCreate(8, sizeof(mspPacket_t));
  s_outQ = xQueueCreate(16, sizeof(IbpOut));
  xTaskCreatePinnedToCore(ibpTask, "intbackpack", 8192, nullptr, 2, nullptr, 1);
}

void ibpPoll() {
  if (!s_outQ) return;
  IbpOut o;
  while (xQueueReceive(s_outQ, &o, 0) == pdTRUE) IO.print(o.s);
}

static const char *modeName() { return s_mode == IBP_INT ? "INT" : s_mode == IBP_NONE ? "NONE" : "EXT"; }

static bool push(uint8_t kind, const char *phrase, size_t plen, const char *text) {
  static IbpCmd c; memset(&c, 0, sizeof(c));
  c.kind = kind;
  if (plen > 64) plen = 64;
  if (phrase) memcpy(c.phrase, phrase, plen);
  if (text) strncpy(c.text, text, sizeof(c.text) - 1);
  return s_cmdQ && xQueueSend(s_cmdQ, &c, 0) == pdTRUE;
}

bool ibpHandleCommand(const char *cmd) {
  if (strncmp(cmd, "BACKPACK:MODE", 13) == 0) {
    if (cmd[13] == '=') {
      const char *m = cmd + 14;
      uint8_t nm = strcmp(m, "INT") == 0 ? IBP_INT : strcmp(m, "NONE") == 0 ? IBP_NONE : IBP_EXT;
      if (nm != s_mode) { s_mode = nm; save(); }
    }
    IO.printf("ACK:BACKPACK=MODE,%s\n", modeName());
    return true;
  }
  if (strcmp(cmd, "BACKPACK:STATUS?") == 0) {
    uint8_t mac[6] = {0}; uint8_t ch = 0; wifi_second_chan_t sc;
    esp_wifi_get_mac(WIFI_IF_STA, mac); esp_wifi_get_channel(&ch, &sc);
    IO.printf("ACK:BACKPACK=STATUS,%s,radio=%d,ch=%u,mac=%02X%02X%02X%02X%02X%02X,uid=%02X%02X%02X%02X%02X%02X,macerr=%d,nowerr=%d\n",
              modeName(), s_radioOn ? 1 : 0, ch, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
              s_group[0], s_group[1], s_group[2], s_group[3], s_group[4], s_group[5], s_lastMacErr, s_lastNowErr);
    return true;
  }
  if (s_mode != IBP_INT) return false;   // backpack C3 ou aucun : ces commandes ne sont pas pour le S3
  if (strncmp(cmd, "BACKPACK:PHRASE:", 16) == 0) { push(CMD_PHRASE, cmd + 16, strlen(cmd + 16), nullptr); return true; }
  if (strcmp(cmd, "BACKPACK:PHRASE?") == 0) {
    IO.printf("ACK:PHRASE=%s,UID=%02X%02X%02X%02X%02X%02X\n", s_phrase, s_group[0], s_group[1], s_group[2], s_group[3], s_group[4], s_group[5]);
    return true;
  }
  if (strcmp(cmd, "BACKPACK:BIND") == 0) { push(CMD_BIND, nullptr, 0, nullptr); return true; }
  bool osd = strncmp(cmd, "LAPTIMER:OSD:", 13) == 0, vtx = strncmp(cmd, "BACKPACK:VTX:", 13) == 0;
  if (osd || vtx) {
    const char *p = cmd + 13, *sep = strchr(p, '|');
    if (!sep || sep == p) { IO.println(osd ? "ACK:OSD=ERR_NO_PHRASE" : "ACK:VTX=ERR_NO_PHRASE"); return true; }
    if (!push(osd ? CMD_OSD : CMD_VTX, p, sep - p, sep + 1)) IO.println("ACK:BACKPACK=BUSY");
    return true;
  }
  return false;
}

bool ibpOsdAvailable() { return s_mode == IBP_INT && s_cmdQ != nullptr; }

void ibpQueueOsd(const char *phrase, const char *text) {
  if (!s_cmdQ || !phrase || !phrase[0]) return;
  IbpCmd c; memset(&c, 0, sizeof(c));
  c.kind = CMD_OSD; c.quiet = 1;
  strncpy(c.phrase, phrase, sizeof(c.phrase) - 1);
  strncpy(c.text, text ? text : "", sizeof(c.text) - 1);
  xQueueSend(s_cmdQ, &c, 0);
}
