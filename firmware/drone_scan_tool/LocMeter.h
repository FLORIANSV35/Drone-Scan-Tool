// Niveau d'une fréquence pour la localisation, le même sur les trois scanners :
// toutes les 250 ms, la moyenne des pics de chaque tranche de 25 ms. Le pic
// garde les salves des émetteurs numériques (DJI, HDZero), la moyenne lisse le
// bruit. C++ pur, testable sur un ordinateur (../tests/locmeter_test.cpp).
#pragma once
#include <stdint.h>

class LocMeter {
public:
  static const uint32_t SLICE_MS = 25;
  static const uint32_t PERIOD_MS = 250;

  void reset() { _have = false; }

  // Une mesure du C5 (0..1023) et son instant. Retourne true quand un niveau est prêt dans *out.
  bool add(uint16_t v, uint32_t ms, uint16_t *out) {
    if (!_have) { _have = true; _start = _slice = ms; _peak = 0; _sum = 0; _n = 0; }
    bool ready = false;
    if (ms - _slice >= SLICE_MS) {
      _sum += _peak; _n++;
      _peak = 0; _slice = ms;
      if (ms - _start >= PERIOD_MS) {
        *out = (uint16_t)((_sum + _n / 2) / _n);
        ready = true;
        _start = ms; _sum = 0; _n = 0;
      }
    }
    if (v > _peak) _peak = v;
    return ready;
  }

private:
  bool _have = false;
  uint32_t _start = 0, _slice = 0, _sum = 0;
  uint16_t _peak = 0, _n = 0;
};
