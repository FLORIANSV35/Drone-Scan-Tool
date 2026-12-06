// Lecteur du protocole UART d'un récepteur ESP32-C5 « C5MK » (firmware du
// projet FPVGate C5MK, https://github.com/LouisHitchcock/FPVGateC5MK) — écrit
// d'après sa documentation de protocole (docs/LINK_PROTOCOL.md), pas d'après son
// code (licence CC BY-NC-SA 4.0, incompatible avec celle de ce dépôt).
//
// C++ pur, sans dépendance Arduino : testable sur un ordinateur (voir
// firmware/tests/c5parser_test.cpp). Deux familles de données sur le même fil :
//   - lignes texte "<payload>*<HH>\n" (HH = XOR des octets du payload, hexa
//     majuscules), dans les deux sens ;
//   - enregistrements binaires du C5 vers l'hôte :
//       0xA5, len, payload[len], crc8   (crc8 poly 0x07, init 0, sur len+payload)
//       payload : 'M', seq u8, t0 u32 LE (µs, horloge du C5), mask u8,
//                 puis pour chaque bit du mask (dans l'ordre des slots) :
//                 value u16 LE (bits 0-9 = RSSI 0..1023, bit 15 = capture ratée),
//                 dt u16 LE (µs après t0).
#pragma once
#include <stdint.h>
#include <string.h>
#include <stdio.h>

#define C5_SLOTS 8

struct C5Record {
  uint8_t  seq;
  uint32_t t0;               // µs, horloge du C5
  uint8_t  mask;             // bit i = le slot i est dans cet enregistrement
  uint16_t value[C5_SLOTS];  // RSSI 0..1023 (valide si !failed[i])
  uint32_t t[C5_SLOTS];      // t0 + dt, µs
  bool     failed[C5_SLOTS];
};

class C5Parser {
public:
  typedef void (*RecordCb)(const C5Record &r, void *user);
  typedef void (*LineCb)(const char *payload, void *user);

  C5Parser(RecordCb onRecord, LineCb onLine, void *user)
    : _onRecord(onRecord), _onLine(onLine), _user(user) {}

  uint32_t records = 0, badCrc = 0, badRecords = 0, lines = 0, badLines = 0, seqGaps = 0;

  void feed(uint8_t b) {
    switch (_state) {
      case IDLE:
        if (b == 0xA5) _state = LEN;
        else textByte(b);
        break;
      case LEN:
        if (b < 8 || b > sizeof(_pl)) { badRecords++; _state = IDLE; break; } // 8 = taille mini ('M'+seq+t0+mask)
        _len = b; _n = 0; _state = PAYLOAD;
        break;
      case PAYLOAD:
        _pl[_n++] = b;
        if (_n == _len) _state = CRC;
        break;
      case CRC:
        _state = IDLE;
        if (b == crc8()) decode(); else badCrc++;
        break;
    }
  }

  // Construit "<payload>*<HH>\n" dans out (taille >= strlen(payload)+5). Retourne la longueur.
  static size_t makeLine(const char *payload, char *out) {
    uint8_t x = 0;
    size_t n = 0;
    for (const char *p = payload; *p; p++) { x ^= (uint8_t)*p; out[n++] = *p; }
    n += snprintf(out + n, 5, "*%02X\n", x);
    return n;
  }

private:
  enum State { IDLE, LEN, PAYLOAD, CRC } _state = IDLE;
  RecordCb _onRecord; LineCb _onLine; void *_user;
  uint8_t _pl[64];
  uint8_t _len = 0, _n = 0;
  char    _line[100];
  uint8_t _ln = 0;
  int     _lastSeq = -1;

  uint8_t crc8() const {
    uint8_t c = 0;
    auto step = [&c](uint8_t d) { c ^= d; for (int i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1); };
    step(_len);
    for (uint8_t i = 0; i < _len; i++) step(_pl[i]);
    return c;
  }

  void decode() {
    if (_pl[0] != 'M') { badRecords++; return; }
    C5Record r;
    memset(&r, 0, sizeof(r));
    r.seq = _pl[1];
    r.t0 = (uint32_t)_pl[2] | ((uint32_t)_pl[3] << 8) | ((uint32_t)_pl[4] << 16) | ((uint32_t)_pl[5] << 24);
    r.mask = _pl[6];
    uint8_t slots = 0;
    for (int i = 0; i < C5_SLOTS; i++) if (r.mask & (1u << i)) slots++;
    if (_len != 7 + 4 * slots) { badRecords++; return; }
    const uint8_t *p = _pl + 7;
    for (int i = 0; i < C5_SLOTS; i++) {
      if (!(r.mask & (1u << i))) continue;
      uint16_t v  = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
      uint16_t dt = (uint16_t)p[2] | ((uint16_t)p[3] << 8);
      p += 4;
      r.failed[i] = (v & 0x8000) != 0;
      r.value[i]  = v & 0x03FF;
      r.t[i]      = r.t0 + dt;
    }
    if (_lastSeq >= 0 && (uint8_t)(_lastSeq + 1) != r.seq) seqGaps++;
    _lastSeq = r.seq;
    records++;
    if (_onRecord) _onRecord(r, _user);
  }

  // Octets hors enregistrement : lignes texte terminées par '\n'.
  void textByte(uint8_t b) {
    if (b == '\r') return;
    if (b != '\n') {
      if (_ln < sizeof(_line) - 1) _line[_ln++] = (char)b; else _ln = sizeof(_line); // trop longue : sera rejetée
      return;
    }
    size_t n = _ln; _ln = 0;
    if (n >= sizeof(_line) - 1 || n < 4 || _line[n - 3] != '*') { badLines++; return; }
    uint8_t x = 0;
    for (size_t i = 0; i < n - 3; i++) x ^= (uint8_t)_line[i];
    char hex[3] = { _line[n - 2], _line[n - 1], 0 };
    char want[3]; snprintf(want, sizeof(want), "%02X", x);
    if (strcmp(hex, want) != 0) { badLines++; return; }
    _line[n - 3] = '\0';
    lines++;
    if (_onLine) _onLine(_line, _user);
  }
};

// Réduit le flux ~1 kHz du C5 en une ligne par fenêtre de `windowMs` ms :
// pic du RSSI de chaque slot sur la fenêtre, daté par l'horloge du C5
// (« peak hold » : une fenêtre courte suffit à voir un passage, et le débit
// Bluetooth reste raisonnable). Une fenêtre est émise quand un échantillon
// d'une fenêtre plus récente arrive.
class C5Decimator {
public:
  typedef void (*EmitCb)(uint32_t windowStartMs, const uint16_t peak[C5_SLOTS], void *user);
  C5Decimator(EmitCb emit, void *user, uint32_t windowMs = 20) : _emit(emit), _user(user), _w(windowMs) {}
  void setWindowMs(uint32_t ms) { _w = ms < 5 ? 5 : ms; reset(); }
  void reset() { _have = false; memset(_peak, 0, sizeof(_peak)); }

  void add(const C5Record &r) {
    for (int i = 0; i < C5_SLOTS; i++) {
      if (!(r.mask & (1u << i)) || r.failed[i]) continue;
      uint32_t ms = r.t[i] / 1000;
      uint32_t win = ms - (ms % _w);
      if (!_have) { _start = win; _have = true; }
      if (win != _start && (int32_t)(win - _start) > 0) flush(win);
      if (win == _start && r.value[i] > _peak[i]) _peak[i] = r.value[i];
    }
  }

private:
  EmitCb _emit; void *_user; uint32_t _w;
  bool _have = false; uint32_t _start = 0; uint16_t _peak[C5_SLOTS] = {0};
  void flush(uint32_t next) {
    if (_emit) _emit(_start, _peak, _user);
    memset(_peak, 0, sizeof(_peak));
    _start = next;
  }
};
