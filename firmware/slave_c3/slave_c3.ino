// Scanner secondaire « slave » : ESP32-C3 Pro Mini + ESP32-C5 (C5MK, comme sur
// le chrono mais avec d'autres broches : platformio_local_slave.ini). Il mesure
// le niveau de la fréquence demandée par le chrono et le lui renvoie en
// Bluetooth longue portée (voir SlaveProto.h).
//
// Câblage : C3 GPIO5 <- C5 « TX » (GPIO11) ; C3 GPIO6 -> C5 « RX » (GPIO12) ;
//           GND -> GND ; 5V -> 5V. Alimentation par l'USB du C3.
// LED du C3 : clignote = attend le chrono ; allumée = connecté.
//
// Compilation (build_opt.h active la longue portée) :
//   arduino-cli compile --fqbn "esp32:esp32:esp32c3:CDCOnBoot=cdc,PartitionScheme=huge_app" .
#include <NimBLEDevice.h>
#include "C5Parser.h"
#include "LocMeter.h"
#include "SlaveProto.h"

#define PIN_C5_TX 6
#define PIN_C5_RX 5
#define PIN_LED   8                 // LED de la carte C3, allumée à l'état bas
#define C5_BAUD   921600
#define COMMAND_TIMEOUT_MS 8000     // sans nouvelles du chrono, on arrête de mesurer

static NimBLECharacteristic *s_chr = nullptr;
static char s_name[16];
static volatile bool     s_connected = false;
static volatile uint16_t s_wantMhz = 0;   // demandé par le chrono
static volatile uint32_t s_cmdAt = 0;

static uint16_t s_mhz = 0;                // fréquence en cours sur le C5
static uint32_t s_recordAt = 0, s_c5At = 0;
static LocMeter s_meter;

static void notifyLine(const char *s) {
  if (!s_connected) return;
  s_chr->setValue((const uint8_t *)s, strlen(s));
  s_chr->notify();
}

static void c5Send(const char *payload) {
  char buf[104];
  size_t n = C5Parser::makeLine(payload, buf);
  Serial1.write((const uint8_t *)buf, n);
}

static void c5Tune() {
  char p[40];
  snprintf(p, sizeof(p), "P,%u,0,0,0,0,0,0,0", s_mhz);
  c5Send(p);
}

static void onRecord(const C5Record &r, void *) {
  s_c5At = s_recordAt = millis();
  if (!s_mhz || r.mask != 1 || r.failed[0]) return;
  uint16_t level;
  if (!s_meter.add(r.value[0], r.t[0] / 1000, &level)) return;
  char line[32];
  snprintf(line, sizeof(line), "M,%u,%u\n", s_mhz, level);
  notifyLine(line);
  Serial.print(line);
}

static void onLine(const char *, void *) { s_c5At = millis(); }

static C5Parser s_parser(onRecord, onLine, nullptr);

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *, NimBLEConnInfo &) override {
    s_cmdAt = millis();
    s_connected = true;
  }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int reason) override {
    s_connected = false;
    s_wantMhz = 0;
    Serial.printf("déconnecté (0x%02X)\n", reason & 0xFF);
    NimBLEDevice::startAdvertising(0);
  }
};

class CommandCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override {
    NimBLEAttValue v = c->getValue();
    if (v.size() < 3 || strncmp(v.c_str(), "F,", 2) != 0) return;
    long f = atol(v.c_str() + 2);
    if (f != 0 && (f < 5180 || f > 5917)) return;
    s_wantMhz = (uint16_t)f;
    s_cmdAt = millis();
  }
};

static void bleBegin() {
  NimBLEDevice::init(s_name);
  NimBLEDevice::setPower(20);       // maximum du C3 : c'est la portée qui compte
  static ServerCallbacks serverCallbacks;
  static CommandCallbacks commandCallbacks;
  NimBLEServer *server = NimBLEDevice::createServer();
  server->setCallbacks(&serverCallbacks);
  NimBLEService *service = server->createService(SLAVE_SERVICE_UUID);
  s_chr = service->createCharacteristic(SLAVE_CHAR_UUID,
                                        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR | NIMBLE_PROPERTY::NOTIFY);
  s_chr->setCallbacks(&commandCallbacks);
  service->start();

  NimBLEExtAdvertisement data(BLE_HCI_LE_PHY_CODED, BLE_HCI_LE_PHY_CODED);
  data.setConnectable(true);
  data.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  data.setCompleteServices(NimBLEUUID(SLAVE_SERVICE_UUID));
  data.setName(s_name);
  NimBLEExtAdvertising *adv = NimBLEDevice::getAdvertising();
  adv->setInstanceData(0, data);
  adv->start(0);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  Serial1.setRxBufferSize(4096);
  Serial1.begin(C5_BAUD, SERIAL_8N1, PIN_C5_RX, PIN_C5_TX);
  // L'identifiant du slave : les deux derniers octets de son adresse.
  snprintf(s_name, sizeof(s_name), SLAVE_NAME_PREFIX "%04X", (unsigned)((ESP.getEfuseMac() >> 32) & 0xFFFF));
  bleBegin();
}

void loop() {
  uint8_t chunk[256];
  int n;
  while ((n = Serial1.available()) > 0) {
    n = Serial1.read(chunk, n < (int)sizeof(chunk) ? n : (int)sizeof(chunk));
    for (int i = 0; i < n; i++) s_parser.feed(chunk[i]);
  }

  uint32_t now = millis();
  static uint32_t tunedAt = 0, helloAt = 0;
  uint16_t want = (s_connected && now - s_cmdAt < COMMAND_TIMEOUT_MS) ? s_wantMhz : 0;
  if (want != s_mhz) {
    s_mhz = want;
    s_meter.reset();
    c5Tune();
    tunedAt = now;
  } else if (s_mhz && now - s_recordAt > 500 && now - tunedAt > 500) {
    c5Tune();                       // commande perdue, ou le C5 a redémarré
    tunedAt = now;
  }

  if (now - helloAt >= 2000) {
    helloAt = now;
    c5Send("Q");
    bool alive = s_c5At && now - s_c5At < 3000;
    notifyLine(alive ? "H,1\n" : "H,0\n");
    Serial.printf("%s %s, C5 %s, f=%u\n", s_name, s_connected ? "connecté" : "en attente",
                  alive ? "ok" : "muet", s_mhz);
  }
  digitalWrite(PIN_LED, s_connected || (now / 500) % 2 ? LOW : HIGH);
  delay(1);
}
