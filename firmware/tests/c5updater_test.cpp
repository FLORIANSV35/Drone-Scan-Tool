// Test de drone_scan_tool/C5Updater.h (côté S3) contre le vrai code du C5, avec des pertes
// simulées. Il faut les sources de C5MK (voir ../c5mk_ident/README.md), patch appliqué :
//   M=<FPVGateC5MK>/multipilot/src
//   c++ -std=c++17 -I $M -I firmware/drone_scan_tool firmware/tests/c5updater_test.cpp $M/node_core.cpp -o /tmp/otatest && /tmp/otatest
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <string>
#include <vector>
#include <deque>
#include "node_core.h"
#include "C5Updater.h"

struct Radio : node::RadioPort {
  bool tune(int, int) override { return true; }
  void setGain(int) override {}
  void hop(int, int) override {}
  bool measure(float *db, uint32_t *t) override { *db = 0; *t = 0; return true; }
  int gainMax() override { return 89; }
};
struct Wire : node::Io {            // C5 -> S3
  std::deque<std::string> lines;
  std::string cur;
  void write(const char *p, size_t n) override {
    for (size_t i = 0; i < n; i++) { if (p[i] == '\n') { if (cur.size() > 3) lines.push_back(cur.substr(0, cur.size() - 3)); cur.clear(); } else cur += p[i]; }
  }
  bool rxPending() override { return false; }
};
struct Flash : node::UpdatePort {
  std::vector<uint8_t> got; uint8_t sha[32]; uint32_t size = 0; bool restarted = false, finished = false;
  const std::vector<uint8_t> *want;
  bool begin(uint32_t s, const uint8_t h[32]) override { got.clear(); size = s; memcpy(sha, h, 32); return true; }
  bool write(const uint8_t *d, size_t n) override { got.insert(got.end(), d, d + n); return true; }
  bool finish() override { finished = got == *want; return finished; }
  void abort() override {}
  void restart() override { restarted = true; }
};

static Radio radio; static Wire wire; static Flash flash;
static node::Core *core;
static uint32_t nowMs = 1000;
static int loss = 0, frames = 0, lost = 0, bad = 0;
static void toC5(const uint8_t *d, size_t n, void *) {
  frames++;
  std::vector<uint8_t> v(d, d + n);
  if (loss && rand() % 100 < loss) {
    if (rand() % 2) { lost++; return; }              // perdu
    v[rand() % v.size()] ^= 0x40; bad++;              // abîmé
  }
  for (uint8_t b : v) core->onByte((char)b, nowMs * 1000);
}

static bool run(int lossPercent, uint32_t size, bool dropAcks) {
  std::vector<uint8_t> image(size);
  for (auto &b : image) b = (uint8_t)rand();
  flash = Flash(); flash.want = &image; wire = Wire();
  delete core; core = new node::Core(radio, wire, &flash); core->setIdentity("1.2.6+c5zero", "c5zero"); core->boot(0, 30, true);
  wire.lines.clear();
  loss = lossPercent; frames = lost = bad = 0;
  C5Updater up(toC5, nullptr);
  std::string sha(64, 'a');
  uint32_t t0 = nowMs;
  up.start(image.data(), size, sha.c_str(), nowMs);
  bool rebooted = false;
  while (up.busy() && nowMs - t0 < 600000) {
    core->step(nowMs * 1000);
    if (flash.restarted && !rebooted) { rebooted = true; nowMs += 700; delete core; core = new node::Core(radio, wire, &flash); core->setIdentity("1.2.6+c5zero", "c5zero"); loss = 0; core->boot(nowMs * 1000, 30, true); }
    while (!wire.lines.empty()) {
      std::string l = wire.lines.front(); wire.lines.pop_front();
      if (dropAcks && l.rfind("u,ack", 0) == 0 && rand() % 100 < lossPercent) continue;
      up.onLine(l.c_str(), nowMs);
    }
    up.poll(nowMs);
    nowMs += 1;
  }
  bool ok = up.state() == C5Updater::DONE && flash.finished && flash.got == image;
  printf("%s  %u octets, %d %% de pertes%s : %s %s, %d envois (%d perdus, %d abîmés)\n", ok ? "ok " : "ECHEC", size, lossPercent, dropAcks ? " et réponses perdues" : "",
         up.state() == C5Updater::DONE ? "terminé" : "échec", up.error(), frames, lost, bad);
  return ok;
}

int main() {
  srand(3);
  bool ok = true;
  ok &= run(0, 853488, false);
  ok &= run(0, 250, false);
  ok &= run(0, 251, false);
  ok &= run(3, 100000, false);
  ok &= run(10, 50000, true);
  printf(ok ? "OK\n" : "FAIL\n");
  return !ok;
}
// Filtre des mesures du C5, sans rapport avec la mise à jour.
float mp::PilotFilter::push(float v, float) { return v; }
