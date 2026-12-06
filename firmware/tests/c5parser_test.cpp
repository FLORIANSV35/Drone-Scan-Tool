// Test hôte du lecteur de protocole C5 : g++ -std=c++11 -Wall -I../drone_scan_tool c5parser_test.cpp -o /tmp/c5test && /tmp/c5test
#include "C5Parser.h"
#include <vector>
#include <cassert>
#include <cstdio>

static std::vector<C5Record> recs;
static std::vector<std::string> lines;
static std::vector<std::pair<uint32_t, std::vector<uint16_t>>> wins;
static void onRec(const C5Record &r, void *) { recs.push_back(r); }
static void onLine(const char *l, void *) { lines.push_back(l); }

static uint8_t crc8(const std::vector<uint8_t> &d) {
  uint8_t c = 0;
  for (uint8_t b : d) { c ^= b; for (int i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1); }
  return c;
}
// Enregistrement : slots (value, dt) pour les bits du mask
static std::vector<uint8_t> makeRecord(uint8_t seq, uint32_t t0, uint8_t mask, const std::vector<std::pair<uint16_t, uint16_t>> &s, bool badCrc = false) {
  std::vector<uint8_t> pl = {'M', seq, (uint8_t)t0, (uint8_t)(t0 >> 8), (uint8_t)(t0 >> 16), (uint8_t)(t0 >> 24), mask};
  for (auto &p : s) { pl.push_back(p.first & 0xFF); pl.push_back(p.first >> 8); pl.push_back(p.second & 0xFF); pl.push_back(p.second >> 8); }
  std::vector<uint8_t> body = {(uint8_t)pl.size()};
  body.insert(body.end(), pl.begin(), pl.end());
  std::vector<uint8_t> out = {0xA5};
  out.insert(out.end(), body.begin(), body.end());
  out.push_back(crc8(body) ^ (badCrc ? 0xFF : 0));
  return out;
}

int main() {
  C5Parser p(onRec, onLine, nullptr);
  char buf[32];

  // 1) commandes : "Q" doit donner Q*51 (valeur de la doc)
  size_t n = C5Parser::makeLine("Q", buf); assert(std::string(buf, n) == "Q*51\n");
  n = C5Parser::makeLine("P,5658,5695", buf); printf("makeLine P -> %s", buf);

  // 2) flux mélangé : texte valide, texte à mauvais checksum, record 8 slots, record à mauvais CRC, record 2 slots
  std::vector<uint8_t> stream;
  auto add = [&](const std::string &s) { stream.insert(stream.end(), s.begin(), s.end()); };
  add("S,0,30,SCAN,2,1.2.6,c5zero*"); // checksum calculé ci-dessous
  { uint8_t x = 0; std::string s = "S,0,30,SCAN,2,1.2.6,c5zero"; for (char c : s) x ^= (uint8_t)c; stream.clear(); add(s); char h[8]; snprintf(h, sizeof(h), "*%02X\n", x); add(h); }
  add("S,0,30,SCAN,2,1.2.6,c5zero*00\n"); // faux checksum
  std::vector<std::pair<uint16_t, uint16_t>> eight;
  for (int i = 0; i < 8; i++) eight.push_back({(uint16_t)(100 + i * 10), (uint16_t)(i * 120)});
  auto r1 = makeRecord(7, 1000000, 0xFF, eight); stream.insert(stream.end(), r1.begin(), r1.end());
  auto bad = makeRecord(8, 1001000, 0xFF, eight, true); stream.insert(stream.end(), bad.begin(), bad.end());
  auto r3 = makeRecord(9, 1002000, 0x05, {{0x8000 | 55, 10}, {777, 20}}); stream.insert(stream.end(), r3.begin(), r3.end());
  for (uint8_t b : stream) p.feed(b);

  assert(lines.size() == 1 && lines[0] == "S,0,30,SCAN,2,1.2.6,c5zero");
  assert(p.badLines == 1);
  assert(recs.size() == 2 && p.badCrc == 1);
  assert(recs[0].seq == 7 && recs[0].t0 == 1000000 && recs[0].mask == 0xFF);
  assert(recs[0].value[3] == 130 && recs[0].t[3] == 1000000 + 360 && !recs[0].failed[3]);
  assert(recs[1].mask == 0x05 && recs[1].failed[0] && recs[1].value[0] == 55 && recs[1].value[2] == 777 && recs[1].t[2] == 1002020);
  assert(p.seqGaps == 1); // 7 -> 9 : le record 8 (CRC faux) a été rejeté
  printf("analyseur : OK (%u records, %u CRC faux, %u gaps, %u lignes, %u lignes rejetées)\n", p.records, p.badCrc, p.seqGaps, p.lines, p.badLines);

  // 3) décimation : fenêtre 20 ms, pic par slot, datation C5
  struct Ctx { std::vector<std::pair<uint32_t, std::vector<uint16_t>>> w; } ctx;
  C5Decimator d([](uint32_t ms, const uint16_t pk[C5_SLOTS], void *u) { ((Ctx *)u)->w.push_back({ms, std::vector<uint16_t>(pk, pk + C5_SLOTS)}); }, &ctx, 20);
  for (int k = 0; k < 100; k++) {           // 100 cycles à 1 ms = 100 ms
    C5Record r; memset(&r, 0, sizeof(r)); r.mask = 0x03; r.seq = k;
    r.t[0] = r.t[1] = 5000000 + k * 1000;   // 5000 ms ...
    r.value[0] = (k == 33) ? 900 : 120;     // pic sur le slot 0 à t = 5033 ms
    r.value[1] = 200;
    d.add(r);
  }
  assert(ctx.w.size() >= 4);
  assert(ctx.w[0].first == 5000);
  bool found = false; for (auto &w : ctx.w) if (w.first == 5020) { assert(w.second[0] == 900 && w.second[1] == 200 && w.second[2] == 0); found = true; }
  assert(found);
  printf("décimation : OK (%zu fenêtres, pic 900 vu dans la fenêtre 5020 ms)\n", ctx.w.size());
  return 0;
}
