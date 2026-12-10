// Voir Slaves.h. Ce fichier n'a pas la macro "#define Serial IO" du .ino.
#include "Slaves.h"

#include <NimBLEDevice.h>

#include "BleUart.h"
#include "C5Link.h"
#include "SlaveProto.h"

#define SLAVES_MAX      2
#define LOC_TIMEOUT_MS  15000
#define SCAN_MS         2000
#define SCAN_PAUSE_MS   3000     // entre deux recherches, tant qu'il manque un slave

struct Slave {
  NimBLEClient *client;
  NimBLERemoteCharacteristic *chr;
  volatile bool ready;
  volatile bool c5ok;
  volatile int8_t rssi;
  char id[5];
  uint16_t sentMhz;
  uint32_t sentAt;
};
struct Line { char s[40]; };

static Slave s_slaves[SLAVES_MAX];
static volatile bool     s_active = false;
static volatile uint16_t s_mhz = 0;
static volatile uint32_t s_wantedAt = 0;
static QueueHandle_t     s_lines = nullptr;

// Appelé par la pile Bluetooth : on ne fait que mettre la ligne de côté.
static void onNotify(NimBLERemoteCharacteristic *chr, uint8_t *data, size_t len, bool) {
  for (Slave &s : s_slaves) {
    if (!s.ready || s.chr != chr) continue;
    char in[32];
    size_t n = len < sizeof(in) - 1 ? len : sizeof(in) - 1;
    memcpy(in, data, n);
    in[n] = 0;
    unsigned mhz, level;
    if (sscanf(in, "M,%u,%u", &mhz, &level) == 2) {
      Line out;
      snprintf(out.s, sizeof(out.s), "LOC,%u,%s,%u\n", mhz, s.id, level);
      xQueueSend(s_lines, &out, 0);
    } else if (in[0] == 'H' && in[1] == ',') {
      s.c5ok = in[2] == '1';
    }
  }
}

static void drop(Slave &s) {
  s.ready = false;
  if (s.client) NimBLEDevice::deleteClient(s.client);
  s.client = nullptr;
  s.chr = nullptr;
}

static void connectTo(const NimBLEAdvertisedDevice *device) {
  Slave *slot = nullptr;
  for (Slave &s : s_slaves)
    if (!s.client) { slot = &s; break; }
  if (!slot) return;
  NimBLEClient *client = NimBLEDevice::createClient();
  if (!client) return;
  client->setConnectPhy(BLE_GAP_LE_PHY_CODED_MASK);
  client->setConnectTimeout(5000);
  client->setConnectionParams(40, 80, 0, 600);   // un échange tous les 50 à 100 ms, lien perdu après 6 s
  NimBLERemoteCharacteristic *chr = nullptr;
  if (client->connect(device)) {
    NimBLERemoteService *service = client->getService(SLAVE_SERVICE_UUID);
    if (service) chr = service->getCharacteristic(SLAVE_CHAR_UUID);
  }
  if (!chr) { NimBLEDevice::deleteClient(client); return; }
  // L'identifiant : la fin du nom annoncé (« DST-S-1A2B »).
  std::string name = device->getName();
  if (name.size() < 4) name = "????";
  snprintf(slot->id, sizeof(slot->id), "%s", name.c_str() + name.size() - 4);
  slot->client = client;
  slot->chr = chr;
  slot->c5ok = false;
  slot->rssi = 0;
  slot->sentAt = 0;
  slot->ready = true;
  if (!chr->subscribe(true, onNotify)) drop(*slot);
}

static void search() {
  NimBLEScan *scan = NimBLEDevice::getScan();
  scan->setPhy(NimBLEScan::SCAN_CODED);
  scan->setActiveScan(false);
  scan->setInterval(100);
  scan->setWindow(60);                          // laisse du temps radio au Wi-Fi et au téléphone
  NimBLEScanResults found = scan->getResults(SCAN_MS, false);
  for (int i = 0; i < found.getCount() && s_active; i++) {
    const NimBLEAdvertisedDevice *d = found.getDevice(i);
    if (d->isAdvertisingService(NimBLEUUID(SLAVE_SERVICE_UUID))) connectTo(d);
  }
  scan->clearResults();
}

// Les connexions bloquent plusieurs secondes : elles ont leur propre tâche.
static void slaveTask(void *) {
  uint32_t searchedAt = 0;
  for (;;) {
    if (!s_active) {
      for (Slave &s : s_slaves)
        if (s.client) drop(s);
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }
    int connected = 0;
    for (Slave &s : s_slaves) {
      if (!s.client) continue;
      if (!s.client->isConnected()) { drop(s); continue; }
      connected++;
      uint16_t mhz = s_mhz;
      if (s.sentMhz != mhz || millis() - s.sentAt >= 2000) {
        char line[16];
        int n = snprintf(line, sizeof(line), "F,%u\n", (unsigned)mhz);
        s.chr->writeValue((const uint8_t *)line, n, false);
        s.sentMhz = mhz;
        s.sentAt = millis();
        s.rssi = (int8_t)s.client->getRssi();
      }
    }
    if (connected < SLAVES_MAX && millis() - searchedAt >= SCAN_PAUSE_MS) {
      search();
      searchedAt = millis();
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

static void stop() {
  s_active = false;
  s_mhz = 0;
  c5LocSet(0);
}

void slavesBegin() {
  s_lines = xQueueCreate(24, sizeof(Line));
  xTaskCreatePinnedToCore(slaveTask, "slaves", 6144, nullptr, 1, nullptr, 0);
}

void slavesPoll() {
  if (!s_active) return;
  if (millis() - s_wantedAt > LOC_TIMEOUT_MS) { stop(); return; }
  Line l;
  while (xQueueReceive(s_lines, &l, 0) == pdTRUE) IO.print(l.s);
  static uint32_t statusAt = 0;
  if (millis() - statusAt < 1000) return;
  statusAt = millis();
  char line[64];
  int n = snprintf(line, sizeof(line), "SL");
  for (Slave &s : s_slaves)
    if (s.ready) n += snprintf(line + n, sizeof(line) - n, ",%s:%d:%d", s.id, s.c5ok ? 1 : 0, (int)s.rssi);
  IO.println(line);
  if (s_mhz && c5LinkPilotsActive()) IO.printf("LOC,%u,BUSY\n", (unsigned)s_mhz);
}

bool slavesHandleCommand(const char *cmd) {
  if (strncmp(cmd, "LOC:", 4) != 0) return false;
  if (strcmp(cmd + 4, "OFF") == 0) {
    stop();
    IO.println("ACK:LOC=OFF");
    return true;
  }
  long f = atol(cmd + 4);
  if (f != 0 && (f < 5180 || f > 5917)) { IO.printf("LOC,%ld,ERR_FREQ\n", f); return true; }
  s_wantedAt = millis();
  s_mhz = (uint16_t)f;
  s_active = true;
  c5LocSet((uint16_t)f);
  return true;
}
