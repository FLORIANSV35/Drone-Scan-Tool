// Envoi d'un nouveau programme au C5 par la liaison série déjà câblée (« Firmware
// update » du protocole C5MK, docs/LINK_PROTOCOL.md) — écrit d'après sa
// documentation, pas d'après son code (licence différente).
//
//   S3 -> C5  U,<octets>,<sha256>       le C5 efface sa seconde partition, puis "u,ready"
//             0xA6, long, 'W', position u32, données (250 max), crc8   -> "u,ack,<position suivante>"
//             E                          le C5 vérifie, répond "u,done" et redémarre dessus
//             A                          abandon
// Un morceau à la fois. S'il ne démarre pas bien, le C5 revient seul à l'ancien
// programme au bout de 60 s.
//
// C++ pur, sans dépendance Arduino : testable sur un ordinateur.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "C5Parser.h"

class C5Updater {
public:
  static const uint32_t CHUNK = 250;

  enum State { IDLE, STARTING, SENDING, ENDING, REBOOTING, DONE, FAILED };
  typedef void (*WriteFn)(const uint8_t *data, size_t n, void *user);

  C5Updater(WriteFn write, void *user) : _write(write), _user(user) {}

  State state() const { return _state; }
  bool busy() const { return _state != IDLE && _state != DONE && _state != FAILED; }
  const char *error() const { return _error; }
  int percent() const { return _size ? (int)((uint64_t)_offset * 100 / _size) : 0; }

  // image doit rester en mémoire jusqu'à la fin.
  void start(const uint8_t *image, uint32_t size, const char *sha256hex, uint32_t now) {
    _image = image;
    _size = size;
    _offset = 0;
    _tries = 0;
    _error = "";
    char p[96];
    snprintf(p, sizeof(p), "U,%lu,%.64s", (unsigned long)size, sha256hex);
    _state = STARTING;
    _at = now;
    line(p);
  }

  void abort() {
    if (!busy()) return;
    if (_state != REBOOTING) line("A");
    fail("ABORT");
  }

  // Une ligne reçue du C5 (sans la somme de contrôle).
  void onLine(const char *l, uint32_t now) {
    const bool error = strncmp(l, "u,err", 5) == 0;
    if (_state == STARTING) {
      if (strcmp(l, "u,ready") == 0) { _state = SENDING; sendChunk(now); }
      else if (error) fail("REFUSED");
    } else if (_state == SENDING) {
      if (error) { fail("WRITE"); return; }
      if (strncmp(l, "u,ack,", 6) != 0) return;
      uint32_t next = strtoul(l + 6, nullptr, 10);
      // La même position qu'on vient d'envoyer : réponse en double, on attend la suite.
      if (next > _size || next == _offset) return;
      _offset = next;
      _tries = 0;
      if (_offset < _size) sendChunk(now);
      else { _state = ENDING; _at = now; line("E"); }
    } else if (_state == ENDING) {
      if (strcmp(l, "u,done") == 0) { _state = REBOOTING; _at = _askedAt = now; }
      else if (error) fail("VERIFY");
    } else if (_state == REBOOTING) {
      // Un statut une fois redémarré : le programme tourne (notre « Q » le lui confirme aussi).
      if (l[0] == 'S' && l[1] == ',' && now - _at > 500) _state = DONE;
    }
  }

  void poll(uint32_t now) {
    switch (_state) {
      case STARTING:
        if (now - _at > 30000) fail("NOREPLY");          // C5 muet, ou son programme ne sait pas se mettre à jour
        break;
      case SENDING:
        if (now - _at <= 300) break;
        if (++_tries > 10) fail("LOST");
        else sendChunk(now);
        break;
      case ENDING:
        if (now - _at > 10000) fail("NOEND");
        break;
      case REBOOTING:
        if (now - _at > 30000) fail("NOREBOOT");
        else if (now - _askedAt >= 500) { _askedAt = now; line("Q"); }
        break;
      default:
        break;
    }
  }

private:
  WriteFn _write;
  void *_user;
  State _state = IDLE;
  const char *_error = "";
  const uint8_t *_image = nullptr;
  uint32_t _size = 0, _offset = 0, _at = 0, _askedAt = 0;
  int _tries = 0;

  void fail(const char *why) { _state = FAILED; _error = why; }

  void line(const char *payload) {
    char buf[104];
    size_t n = C5Parser::makeLine(payload, buf);
    _write((const uint8_t *)buf, n, _user);
  }

  void sendChunk(uint32_t now) {
    uint8_t frame[2 + 5 + CHUNK + 1];
    uint32_t n = _size - _offset < CHUNK ? _size - _offset : CHUNK;
    frame[0] = 0xA6;
    frame[1] = (uint8_t)(5 + n);
    frame[2] = 'W';
    for (int i = 0; i < 4; i++) frame[3 + i] = (uint8_t)(_offset >> (8 * i));
    memcpy(frame + 7, _image + _offset, n);
    uint8_t crc = 0;                                      // sur la longueur et le contenu
    for (uint32_t i = 1; i < 7 + n; i++) {
      crc ^= frame[i];
      for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
    frame[7 + n] = crc;
    _at = now;
    _write(frame, 8 + n, _user);
  }
};

// La version inscrite dans une image ESP32 (« 1.2.6+c5zero » : numéro et modèle de carte).
// Faux si ce n'est pas une image de programme ESP32-C5.
inline bool c5ImageVersion(const uint8_t *image, uint32_t size, char out[32]) {
  // Octet 0 : 0xE9 (image ESP32) ; octets 12-13 : puce visée (23 = ESP32-C5) ;
  // octet 32 : marque de la description d'application (0xABCD5432), version en 48.
  if (size < 144 || image[0] != 0xE9 || image[12] != 23 || image[13] != 0) return false;
  if (image[32] != 0x32 || image[33] != 0x54 || image[34] != 0xCD || image[35] != 0xAB) return false;
  memcpy(out, image + 48, 31);
  out[31] = 0;
  return true;
}
