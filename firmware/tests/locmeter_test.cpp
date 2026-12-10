// Test sur un ordinateur de drone_scan_tool/LocMeter.h.
//   c++ -std=c++17 -Wall -I firmware/drone_scan_tool firmware/tests/locmeter_test.cpp -o /tmp/locmeter && /tmp/locmeter
#include <stdio.h>
#include <stdlib.h>
#include "LocMeter.h"

static int fails = 0;
static void check(bool ok, const char *what, int got) {
  printf("%s  %s (%d)\n", ok ? "ok " : "RATE", what, got);
  if (!ok) fails++;
}

// Une mesure par ms pendant `ms` ; renvoie le dernier niveau et compte les niveaux produits.
static int run(LocMeter &m, uint32_t &t, int ms, int (*signal)(uint32_t), int *count) {
  uint16_t out = 0;
  int last = -1;
  for (int i = 0; i < ms; i++, t++)
    if (m.add((uint16_t)signal(t), t, &out)) { last = out; if (count) (*count)++; }
  return last;
}

int main() {
  LocMeter m;
  uint32_t t = 1000;
  int count = 0;
  int v = run(m, t, 2010, [](uint32_t) { return 500; }, &count);
  check(v == 500, "porteuse constante : son niveau", v);
  check(count >= 7 && count <= 8, "environ 4 niveaux par seconde", count);
  // Émetteur numérique : une salve de 2 ms toutes les 10 ms au-dessus d'un bruit à 100.
  m.reset();
  v = run(m, t, 1000, [](uint32_t t) { return t % 10 < 2 ? 600 : 100; }, nullptr);
  check(v == 600, "salves : le niveau des salves, pas la moyenne", v);
  m.reset();
  v = run(m, t, 1000, [](uint32_t) { return 120; }, nullptr);
  check(v == 120, "après remise à zéro, rien ne reste d'avant", v);
  printf(fails ? "ÉCHEC\n" : "tout est bon\n");
  return fails != 0;
}
