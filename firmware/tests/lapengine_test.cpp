// Test hôte du détecteur de passages : g++ -std=c++11 -Wall -I../drone_scan_tool lapengine_test.cpp -o /tmp/laptest && /tmp/laptest
#include "LapEngine.h"
#include <vector>
#include <string>
#include <cassert>
#include <cstdio>

struct Ev { char type; int slot; int idx; uint32_t t, end, peakT; uint16_t peakV; uint32_t t0; };
static std::vector<Ev> evs;
static void onEv(void *, char type, uint8_t slot, uint16_t idx, const LapPass &p, uint32_t t0) {
  evs.push_back({type, slot, idx, p.t, p.end, p.peakT, p.peakV, t0});
}
static int countType(char t) { int n = 0; for (auto &e : evs) if (e.type == t) n++; return n; }

static const uint16_t PASSCAP = 16;
static const uint32_t HISTCAP = 600;   // 60 s

// Bruit de fond à 100, un passage = +500 points (~31 dB, soit 100+) pendant ~300 ms
static uint16_t signalAt(uint32_t ms, const std::vector<uint32_t> &bumps) {
  for (uint32_t b : bumps) if (ms >= b && ms < b + 300) return 100 + 500;
  return 100;
}
static void feed(LapEngine &e, uint32_t from, uint32_t to, const std::vector<uint32_t> &bumps0, const std::vector<uint32_t> &bumps1 = {}) {
  for (uint32_t ms = from; ms < to; ms += 20) {
    uint16_t pk[LAP_SLOTS] = {0};
    pk[0] = signalAt(ms, bumps0);
    pk[1] = bumps1.empty() ? 0 : signalAt(ms, bumps1);
    e.onWindow(ms, pk);
  }
}

int main() {
  std::vector<LapPass> pm(LAP_SLOTS * PASSCAP);
  std::vector<uint8_t> hm((size_t)LAP_SLOTS * HISTCAP);
  LapEngine e(onEv, nullptr, pm.data(), PASSCAP, hm.data(), HISTCAP);
  e.setSpanDb(30);   // les mesures de ce test supposent 100 = 30 dB
  e.setThresholds(0, 70, 50);
  e.setThresholds(1, 70, 50);
  for (int i = 2; i < LAP_SLOTS; i++) e.setThresholds(i, 101, 100);

  // 1) Avant le départ : on suit le bruit de fond mais rien n'est enregistré.
  feed(e, 100000, 101000, {100500});
  assert(e.count(0) == 0 && !e.running());

  // 2) Départ : t0 = dernière fenêtre reçue.
  e.start();
  assert(e.running() && e.anchored());
  uint32_t t0 = e.t0();
  assert(t0 == 100980);
  assert(countType('S') == 1);

  // Passages du slot 0 à +2000, +5000, +5400 (rebond rapproché), +9000 ; slot 1 à +3000
  uint32_t base = 101000;
  feed(e, base, base + 12000, {t0 + 2000, t0 + 5000, t0 + 5400, t0 + 9000}, {t0 + 3000});
  assert(e.count(0) == 4);
  assert(e.count(1) == 1);
  const LapPass *p0 = e.pass(0, 0);
  assert(p0 && p0->t >= 1980 && p0->t <= 2040);
  assert(p0->end != LAP_NO_END && p0->end > p0->t);
  assert(p0->peakV >= 900);
  const LapPass *p1 = e.pass(0, 1), *p2 = e.pass(0, 2);
  assert(p2->t - p1->t >= 380 && p2->t - p1->t <= 420);   // la liste est brute : le rebond est bien là
  assert(e.pass(1, 0)->t >= 2980 && e.pass(1, 0)->t <= 3040);
  assert(countType('P') == 5 && countType('E') == 5);
  printf("passes slot0: ");
  for (int i = 0; i < 4; i++) printf("%u ", (unsigned)e.pass(0, i)->t);
  printf("\n");

  // 3) Historique : pic par tranche de 100 ms, 255 = pas de mesure (slot 2 éteint).
  assert(e.histAt(0, 20) >= 90);          // tranche 2000-2100 : dans le passage
  assert(e.histAt(0, 10) < 10);           // 1000-1100 : bruit
  assert(e.histAt(2, 20) == LAP_NO_DATA); // slot éteint
  assert(e.histLen() > 100);

  // 4) Arrêt : les données restent lisibles, plus rien n'est enregistré.
  e.stop();
  assert(!e.running() && countType('X') == 1);
  feed(e, base + 12000, base + 14000, {t0 + 12500});
  assert(e.count(0) == 4);

  // 5) Départ pendant que le drone est AU-DESSUS d'Entry : ce passage-là ne compte pas.
  evs.clear();
  uint32_t now = base + 14000;
  feed(e, now, now + 200, {now - 100});   // signal haut en ce moment même
  e.start();
  uint32_t t1 = e.t0();
  feed(e, now + 200, now + 400, {now - 100});   // toujours haut, puis retombe à now+200
  feed(e, now + 400, now + 3000, {t1 + 1500});
  assert(e.count(0) == 1);
  assert(e.pass(0, 0)->t >= 1480 && e.pass(0, 0)->t <= 1540);

  // 6) Seuil changé en cours de route (Entry trop haut → plus de passage).
  e.setThresholds(0, 101, 100);
  uint32_t n2 = now + 3000;
  feed(e, n2, n2 + 2000, {n2 + 500});
  assert(e.count(0) == 1);
  e.setThresholds(0, 70, 50);

  // 7) Changement de fréquence : le bruit de fond repart de zéro, pas de faux passage.
  e.setSlotFreq(0, 5800);
  e.setSlotFreq(0, 5840);
  uint32_t n3 = n2 + 2000;
  feed(e, n3, n3 + 1000, {});
  assert(e.count(0) == 1);

  // 8) Débordement : au-delà de PASSCAP les passages sont comptés comme perdus.
  e.start();
  uint32_t n4 = e.t0();
  std::vector<uint32_t> many;
  for (int i = 0; i < 20; i++) many.push_back(n4 + 500 + i * 800);
  feed(e, n4 + 20, n4 + 20000, many);
  assert(e.count(0) == PASSCAP && e.overflowed(0));

  // 9) Horloge du C5 qui repart de zéro pendant la course : la timeline continue.
  e.start();
  uint32_t t5 = e.t0();
  feed(e, t5 + 20, t5 + 2000, {});
  uint16_t pk[LAP_SLOTS] = {0};
  uint32_t before = e.lastMs() - e.t0();
  pk[0] = 700; e.onWindow(5, pk);            // le C5 vient de redémarrer
  uint32_t resumed = e.lastMs() - e.t0();
  assert(e.t0() != t5 && resumed == before);

  // 10) Départ avant la 1re fenêtre : ancré sur la première qui arrive.
  std::vector<LapPass> pm2(LAP_SLOTS * PASSCAP);
  std::vector<uint8_t> hm2((size_t)LAP_SLOTS * HISTCAP);
  LapEngine f(onEv, nullptr, pm2.data(), PASSCAP, hm2.data(), HISTCAP);
  f.setSpanDb(30);   // les mesures de ce test supposent 100 = 30 dB
  evs.clear();
  f.start();
  assert(f.running() && !f.anchored() && countType('S') == 0);
  uint16_t pk2[LAP_SLOTS] = {100, 0, 0, 0, 0, 0, 0, 0};
  f.onWindow(7000, pk2);
  assert(f.anchored() && f.t0() == 7000 && countType('S') == 1);

  // 11) Départ à un instant précis (le bip) : le zéro est cet instant, même dans le futur.
  std::vector<LapPass> pm3(LAP_SLOTS * PASSCAP);
  std::vector<uint8_t> hm3((size_t)LAP_SLOTS * HISTCAP);
  LapEngine g(onEv, nullptr, pm3.data(), PASSCAP, hm3.data(), HISTCAP);
  g.setSpanDb(30);   // les mesures de ce test supposent 100 = 30 dB
  g.setThresholds(0, 70, 50);
  feed(g, 500000, 501000, {});
  g.startAt(501300);                              // le bip aura lieu 300 ms plus tard
  assert(g.anchored() && g.t0() == 501300);
  feed(g, 501000, 501300, {501100});              // un passage AVANT le bip : ne compte pas
  assert(g.count(0) == 0);
  feed(g, 501300, 504000, {501300 + 2000});
  assert(g.count(0) == 1 && g.pass(0, 0)->t >= 1980 && g.pass(0, 0)->t <= 2040);
  // un t0 absurde (loin de l'horloge du C5) est ignoré : on retombe sur la dernière fenêtre
  g.startAt(900000);
  assert(g.t0() == g.lastMs());
  g.startAt(g.lastMs() - 5000);
  assert(g.t0() == g.lastMs());

  // 12) Signal fort et soutenu (30 s) : le bruit de fond ne le suit pas, un passage garde son amplitude.
  std::vector<LapPass> pm4(LAP_SLOTS * PASSCAP);
  std::vector<uint8_t> hm4((size_t)LAP_SLOTS * HISTCAP);
  LapEngine h(onEv, nullptr, pm4.data(), PASSCAP, hm4.data(), HISTCAP);
  h.setSpanDb(30);   // les mesures de ce test supposent 100 = 30 dB
  h.setThresholds(0, 70, 50);
  uint32_t tt = 700000;
  for (int i = 0; i < 500; i++, tt += 20) { uint16_t q[LAP_SLOTS] = {147}; h.onWindow(tt, q); }
  float f0 = h.floor(0);
  for (int i = 0; i < 1500; i++, tt += 20) { uint16_t q[LAP_SLOTS] = {447}; h.onWindow(tt, q); }   // +300 pendant 30 s
  float after = h.floor(0);
  printf("bruit de fond : %.1f -> %.1f apres 30 s de signal fort\n", f0, after);
  assert(after - f0 < 40);                        // avant le correctif : +165 environ
  for (int i = 0; i < 50; i++, tt += 20) { uint16_t q[LAP_SLOTS] = {147}; h.onWindow(tt, q); }    // le signal s'arrête
  assert(h.floor(0) < f0 + 20);                   // et le bruit de fond revient vite
  // un bruit de fond qui monte durablement finit quand même par être suivi (interférence permanente)
  for (int i = 0; i < 60 * 50 * 10; i++, tt += 20) { uint16_t q[LAP_SLOTS] = {447}; h.onWindow(tt, q); }  // 10 min
  assert(h.floor(0) > 300);

  // 13) Bruit de fond figé : aucun suivi automatique, même sous un signal fort soutenu.
  std::vector<LapPass> pm5(LAP_SLOTS * PASSCAP);
  std::vector<uint8_t> hm5((size_t)LAP_SLOTS * HISTCAP);
  LapEngine k(onEv, nullptr, pm5.data(), PASSCAP, hm5.data(), HISTCAP);
  k.setSpanDb(30);   // les mesures de ce test supposent 100 = 30 dB
  k.setThresholds(0, 70, 50);
  k.setFixedFloor(0, 140.0f);
  assert(k.floorFixed(0) && k.floor(0) == 140.0f);
  uint32_t t6 = 900000;
  for (int i = 0; i < 3000; i++, t6 += 20) { uint16_t q[LAP_SLOTS] = {447}; k.onWindow(t6, q); }   // 60 s de signal fort
  assert(k.floor(0) == 140.0f);
  for (int i = 0; i < 100; i++, t6 += 20) { uint16_t q[LAP_SLOTS] = {100}; k.onWindow(t6, q); }    // sous le bruit : toujours figé
  assert(k.floor(0) == 140.0f);
  k.setSlotFreq(0, 5800);                               // autre fréquence : l'analyse ne vaut plus
  assert(!k.floorFixed(0));
  k.setFixedFloor(0, 150.0f); k.setFixedFloor(0, 0);    // 0 = retour au suivi automatique
  assert(!k.floorFixed(0));

  // 14) Échelle réglable : le même signal donne un niveau plus bas quand 100 représente plus de dB.
  std::vector<LapPass> pm6(LAP_SLOTS * PASSCAP);
  std::vector<uint8_t> hm6((size_t)LAP_SLOTS * HISTCAP);
  LapEngine m(onEv, nullptr, pm6.data(), PASSCAP, hm6.data(), HISTCAP);
  assert(m.spanDb() == 45.0f);                           // défaut
  m.setThresholds(0, 90, 70);
  uint32_t t7 = 1100000;
  for (int i = 0; i < 200; i++, t7 += 20) { uint16_t q[LAP_SLOTS] = {150}; m.onWindow(t7, q); }
  m.start();
  uint32_t t8 = m.t0();
  for (int i = 0; i < 100; i++, t8 += 20) { uint16_t q[LAP_SLOTS] = {150 + 450}; m.onWindow(t8, q); }   // +450 comptes = 28 dB
  assert(m.count(0) == 1 || m.count(0) == 0);
  // +450 comptes = 28 dB : à 45 dB d'échelle ≈ 62 (< 90 : pas de passage) ; à 30 dB d'échelle ≈ 94 (≥ 90 : passage)
  assert(m.count(0) == 0);
  m.setSpanDb(30);
  assert(m.spanDb() == 30.0f);
  for (int i = 0; i < 20; i++, t8 += 20) { uint16_t q[LAP_SLOTS] = {150}; m.onWindow(t8, q); }
  for (int i = 0; i < 100; i++, t8 += 20) { uint16_t q[LAP_SLOTS] = {150 + 450}; m.onWindow(t8, q); }
  assert(m.count(0) == 1);
  m.setSpanDb(5); assert(m.spanDb() == 30.0f);           // hors limites : ignoré

  printf("lapengine_test OK\n");
  return 0;
}
