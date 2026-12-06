// Détecteur de passages du Laptimer, côté S3 (voir C5Link.h pour le protocole).
//
// Il reçoit les mêmes fenêtres de 20 ms que l'appli web (pic brut du RSSI de
// chaque slot, 0..1023, ~16 points par dB, horloge du C5), les ramène à 0..100
// par rapport au bruit de fond de chaque slot, applique la détection à
// hystérésis (Entry / Exit) et mémorise les passages. Comme tout est daté par
// l'horloge du C5, ni la gigue Bluetooth ni une coupure de liaison n'ont
// d'effet sur les temps : à la reconnexion l'appli relit simplement la liste.
//
// Ce que le moteur garde pour la course en cours :
//   - les passages de chaque slot : début (franchissement d'Entry), pic, fin ;
//   - l'historique du signal par tranches de 100 ms (pic 0..100, 255 = pas de
//     mesure), pour pouvoir corriger les seuils après coup dans l'appli.
// Il ne filtre PAS les passages trop proches ou trop tôt : l'appli applique
// ses règles (temps mini du 1er tour, anti-rebond, passages retirés à la main)
// sur la liste brute — c'est ce qui permet de les changer après coup.
//
// Pas de dépendance à Arduino : testé sur PC (tests/lapengine_test.cpp). La
// mémoire des passages et de l'historique est fournie par l'appelant (PSRAM
// sur le S3).
#pragma once
#include <stdint.h>
#include <string.h>

#define LAP_SLOTS        8
#define LAP_HIST_MS      100          // largeur d'une tranche d'historique
#define LAP_COUNTS_PER_DB 16          // même échelle que l'appli (C5 : ~16 points/dB)
#define LAP_SPAN_DB      45           // échelle par défaut : 100 = 45 dB au-dessus du bruit de fond (réglable par l'appli : setSpanDb)
// Bruit de fond. Deux modes par slot :
//   - figé : valeur mesurée une fois par « Analyse du bruit » (setFixedFloor) — plus aucun ajustement ;
//   - automatique (tant qu'aucune analyse n'existe pour la fréquence du slot) : descend vite, remonte lentement. Mais un signal fort et soutenu (un drone qui
// reste allumé près du récepteur…) ne doit pas faire monter le bruit de fond avec lui : le niveau
// relatif (0..100) de tous les passages s'écraserait au fil du temps, comme si le récepteur perdait
// en sensibilité. Au-dessus du bruit (marge ci-dessous) il ne remonte donc que 10 fois plus lentement.
#define LAP_FLOOR_RISE        0.0005f                      // dans le bruit : ~40 s de constante de temps (fenêtres de 20 ms)
#define LAP_FLOOR_RISE_SIGNAL 0.00005f                     // au-dessus de bruit + marge : ~7 min
#define LAP_FLOOR_MARGIN      (3 * LAP_COUNTS_PER_DB)      // ~3 dB
#define LAP_NO_END       0xFFFFFFFFu  // fin de passage inconnue (passage en cours)
#define LAP_NO_DATA      255          // tranche d'historique sans mesure

struct LapPass {
  uint32_t t;       // ms depuis le départ : franchissement d'Entry
  uint32_t peakT;   // ms depuis le départ : pic du signal pendant ce passage
  uint32_t end;     // ms depuis le départ : redescente sous Exit (LAP_NO_END tant qu'en cours)
  uint16_t peakV;   // pic, en dixièmes de l'échelle 0..100 (0..1000)
};

class LapEngine {
public:
  // type : 'S' départ ancré (t0 valable), 'P' début de passage, 'E' fin de
  // passage, 'X' course arrêtée. slot/idx/pass ne valent que pour P et E.
  typedef void (*EventCb)(void *user, char type, uint8_t slot, uint16_t idx, const LapPass &p, uint32_t t0);

  LapEngine(EventCb cb, void *user, LapPass *passMem, uint16_t passCap, uint8_t *histMem, uint32_t histCap)
    : _cb(cb), _user(user), _pass(passMem), _passCap(passCap), _hist(histMem), _histCap(histCap) {
    for (int i = 0; i < LAP_SLOTS; i++) { _entry[i] = 70; _exit[i] = 50; _freq[i] = 0; _count[i] = 0; _overflow[i] = false; resetSlot(i); }
  }

  // Échelle du niveau relatif : 100 = <db> dB au-dessus du bruit de fond (10..90). L'appli la règle selon
  // les antennes du timer ; c'est la même que celle des seuils Entry/Exit qu'elle envoie.
  void setSpanDb(float db) { if (db >= 10.0f && db <= 90.0f) _spanDb = db; }
  float spanDb() const { return _spanDb; }
  // Seuils d'un slot, échelle 0..100. Entry > 100 : ce slot ne détecte rien.
  void setThresholds(uint8_t slot, uint8_t entry, uint8_t exit) {
    if (slot >= LAP_SLOTS) return;
    _entry[slot] = entry; _exit[slot] = exit;
  }
  // Bruit de fond figé d'un slot (comptes bruts du C5), mesuré par l'analyse du bruit. 0 = retour
  // au suivi automatique. Il n'est plus ajusté ensuite, jusqu'à un changement de fréquence.
  void setFixedFloor(uint8_t slot, float counts) {
    if (slot >= LAP_SLOTS) return;
    if (counts > 0) { _floor[slot] = counts; _floorSet[slot] = true; _floorFixed[slot] = true; }
    else { _floorFixed[slot] = false; _floorSet[slot] = false; }
  }
  // Fréquence du slot (0 = éteint). Un changement remet son bruit de fond à zéro.
  void setSlotFreq(uint8_t slot, uint16_t mhz) {
    if (slot >= LAP_SLOTS || _freq[slot] == mhz) return;
    _freq[slot] = mhz;
    closeOpenPass(slot);
    resetSlot(slot);
  }

  // Départ : les temps sont comptés depuis la dernière fenêtre reçue (ou la
  // prochaine s'il n'y en a pas encore). Efface la course précédente.
  void start() { begin(false, 0); }
  // Départ à un instant précis de l'horloge du C5, éventuellement dans les
  // prochaines secondes : c'est ce qui permet de faire coïncider le zéro de la
  // course avec le bip, que la commande arrive avant ou après. Un instant trop
  // éloigné de l'horloge du C5 (de plus de 1 s dans le passé, 10 s dans le
  // futur) est ignoré : départ à la dernière fenêtre, comme start().
  void startAt(uint32_t t0) { begin(true, t0); }
  // Arrêt : les passages encore en cours sont clos à cet instant. Les données restent lisibles.
  void stop() {
    if (!_running) return;
    for (int i = 0; i < LAP_SLOTS; i++) closeOpenPass(i);
    _running = false;
    emit('X', 255, 0, _none, _t0);
  }

  // Une fenêtre de mesure : ms = horloge du C5 au début de la fenêtre, pk = pic brut de chaque slot.
  void onWindow(uint32_t ms, const uint16_t pk[LAP_SLOTS]) {
    // Horloge du C5 repartie de zéro (redémarrage) : la course continue sans trou.
    if (_haveMs && (int32_t)(ms - _lastMs) < -1000) _t0 = ms - (_lastMs - _t0);
    _lastMs = ms; _haveMs = true;
    if (_running && !_anchored) { _t0 = ms; _anchored = true; emit('S', 255, 0, _none, _t0); }
    const bool rec = _running && _anchored && (int32_t)(ms - _t0) >= 0;
    const uint32_t rel = rec ? (ms - _t0) : 0;

    for (int i = 0; i < LAP_SLOTS; i++) {
      const uint16_t raw = pk[i];
      if (raw == 0) continue;                       // slot éteint / pas de mesure
      // Bruit de fond : figé par l'analyse du bruit, sinon suivi automatique (descend vite, remonte lentement).
      if (!_floorFixed[i]) {
        if (!_floorSet[i]) { _floor[i] = raw; _floorSet[i] = true; }
        if (raw < _floor[i]) _floor[i] += ((float)raw - _floor[i]) * 0.2f;
        else _floor[i] += ((float)raw - _floor[i]) * (((float)raw > _floor[i] + LAP_FLOOR_MARGIN) ? LAP_FLOOR_RISE_SIGNAL : LAP_FLOOR_RISE);
      }
      float v = ((float)raw - _floor[i]) / (LAP_COUNTS_PER_DB * _spanDb) * 100.0f;
      if (v < 0) v = 0; else if (v > 100) v = 100;

      if (rec) recordHist(i, rel, v);

      // Détecteur à hystérésis : il faut redescendre sous Exit avant qu'un nouveau
      // passage au-dessus d'Entry ne compte.
      if (!_above[i] && v >= (float)_entry[i]) {
        _above[i] = true;
        if (rec) beginPass(i, rel, v);
      } else if (_above[i]) {
        if (v <= (float)_exit[i]) { _above[i] = false; if (rec) endPass(i, rel); }
        else if (rec) updatePeak(i, rel, v);
      }
    }
  }

  bool     running() const { return _running; }
  bool     anchored() const { return _running && _anchored; }
  uint32_t t0() const { return _t0; }
  bool     haveClock() const { return _haveMs; }
  uint32_t lastMs() const { return _lastMs; }
  uint16_t count(uint8_t slot) const { return slot < LAP_SLOTS ? _count[slot] : 0; }
  bool     overflowed(uint8_t slot) const { return slot < LAP_SLOTS && _overflow[slot]; }
  const LapPass *pass(uint8_t slot, uint16_t idx) const {
    return (slot < LAP_SLOTS && idx < _count[slot]) ? &_pass[(size_t)slot * _passCap + idx] : nullptr;
  }
  float    floor(uint8_t slot) const { return slot < LAP_SLOTS ? _floor[slot] : 0; }   // bruit de fond utilisé (comptes bruts)
  bool     floorFixed(uint8_t slot) const { return slot < LAP_SLOTS && _floorFixed[slot]; }
  uint32_t histLen() const { return _histLen; }            // nombre de tranches écrites (toutes pistes)
  uint8_t  histAt(uint8_t slot, uint32_t bucket) const {
    return (_hist && slot < LAP_SLOTS && bucket < _histCap) ? _hist[(size_t)slot * _histCap + bucket] : LAP_NO_DATA;
  }

private:
  EventCb _cb; void *_user;
  LapPass *_pass; uint16_t _passCap;
  uint8_t *_hist; uint32_t _histCap;
  uint8_t  _entry[LAP_SLOTS], _exit[LAP_SLOTS];
  uint16_t _freq[LAP_SLOTS];
  float    _floor[LAP_SLOTS]; bool _floorSet[LAP_SLOTS]; bool _floorFixed[LAP_SLOTS];
  bool     _above[LAP_SLOTS];
  int32_t  _cur[LAP_SLOTS];            // index du passage en cours (-1 : aucun)
  uint16_t _count[LAP_SLOTS];
  bool     _overflow[LAP_SLOTS];
  float    _spanDb = LAP_SPAN_DB;
  bool     _running = false, _anchored = false, _haveMs = false;
  uint32_t _t0 = 0, _lastMs = 0, _histLen = 0;
  LapPass  _none = {0, 0, 0, 0};

  void begin(bool explicitT0, uint32_t t0) {
    for (int i = 0; i < LAP_SLOTS; i++) { _count[i] = 0; _cur[i] = -1; _overflow[i] = false; }
    if (_hist && _histCap) memset(_hist, LAP_NO_DATA, (size_t)_histCap * LAP_SLOTS);
    _histLen = 0;
    _running = true;
    if (explicitT0) {
      int32_t d = (int32_t)(t0 - _lastMs);
      if (!_haveMs || (d >= -1000 && d <= 10000)) { _t0 = t0; _anchored = true; emit('S', 255, 0, _none, _t0); return; }
    }
    if (_haveMs) { _t0 = _lastMs; _anchored = true; emit('S', 255, 0, _none, _t0); }
    else _anchored = false;
  }
  void emit(char type, uint8_t slot, uint16_t idx, const LapPass &p, uint32_t t0) {
    if (_cb) _cb(_user, type, slot, idx, p, t0);
  }
  void resetSlot(uint8_t i) { _floorSet[i] = false; _floorFixed[i] = false; _floor[i] = 0; _above[i] = false; _cur[i] = -1; }
  LapPass &at(uint8_t slot, uint16_t idx) { return _pass[(size_t)slot * _passCap + idx]; }

  void recordHist(uint8_t slot, uint32_t rel, float v) {
    uint32_t b = rel / LAP_HIST_MS;
    if (!_hist || b >= _histCap) return;
    uint8_t q = (uint8_t)(v + 0.5f);
    uint8_t &cell = _hist[(size_t)slot * _histCap + b];
    if (cell == LAP_NO_DATA || q > cell) cell = q;
    if (b + 1 > _histLen) _histLen = b + 1;
  }
  void beginPass(uint8_t slot, uint32_t rel, float v) {
    if (_count[slot] >= _passCap) { _overflow[slot] = true; return; }
    uint16_t idx = _count[slot]++;
    LapPass &p = at(slot, idx);
    p.t = rel; p.peakT = rel; p.end = LAP_NO_END; p.peakV = (uint16_t)(v * 10.0f + 0.5f);
    _cur[slot] = idx;
    emit('P', slot, idx, p, _t0);
  }
  void updatePeak(uint8_t slot, uint32_t rel, float v) {
    if (_cur[slot] < 0) return;
    LapPass &p = at(slot, (uint16_t)_cur[slot]);
    uint16_t q = (uint16_t)(v * 10.0f + 0.5f);
    if (q > p.peakV) { p.peakV = q; p.peakT = rel; }
  }
  void endPass(uint8_t slot, uint32_t rel) {
    if (_cur[slot] < 0) return;
    uint16_t idx = (uint16_t)_cur[slot];
    LapPass &p = at(slot, idx);
    p.end = rel;
    _cur[slot] = -1;
    emit('E', slot, idx, p, _t0);
  }
  void closeOpenPass(uint8_t slot) {
    if (_cur[slot] < 0) return;
    uint32_t rel = _haveMs ? (uint32_t)((int32_t)(_lastMs - _t0) > 0 ? _lastMs - _t0 : 0) : 0;
    endPass(slot, rel);
  }
};
