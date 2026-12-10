// Voir C5Link.h. Ce fichier n'a PAS la macro "#define Serial IO" du .ino : Serial
// y est l'USB réel, Serial1 l'UART vers le C5, et IO le flux texte (BLE + USB).
#include "C5Link.h"
#include "LocMeter.h"
#include "C5Update.h"
#include "C5Parser.h"
#include "LapEngine.h"
#include "RaceCtl.h"
#include "BleUart.h"
#include "config.h"

#define C5_LINE_MAX 96

struct C5Item { char s[C5_LINE_MAX]; };

static QueueHandle_t   s_q = nullptr;
static TaskHandle_t    s_task = nullptr;
static volatile uint32_t s_statusSeq = 0;     // +1 à chaque ligne "S,…" reçue (réponse à P/G/Q ou heartbeat)
static C5Parser       *s_parser = nullptr;
static C5Decimator    *s_dec = nullptr;
static volatile bool   s_streaming = false;   // au moins un slot allumé
// Identification d'une fréquence (C5:ID:) : le C5 prend la radio environ 0,4 s, le balayage attend sa réponse.
static volatile uint16_t s_idMhz = 0;      // fréquence demandée, 0 = aucune demande en cours
static volatile uint32_t s_idSentAt = 0;
#define ID_TIMEOUT_MS 1500
// Photo d'un signal analogique (C5:PIC:) : le C5 prend la radio quelques secondes puis envoie
// l'image par morceaux. Le S3 la garde en entier puis la transmet au rythme du Bluetooth ;
// le balayage reste suspendu pendant ce temps.
#define PIC_TIMEOUT_MS 8000
#define PIC_MAX_W      240
#define PIC_MAX_H      180
#define PIC_CHUNK      80                  // pixels par ligne "d,<n>,…" du C5
static volatile uint16_t s_picMhz = 0;     // photo attendue du C5, 0 = aucune
static volatile uint32_t s_picSeenAt = 0;  // dernière nouvelle de cette photo
static volatile bool     s_picReady = false; // image reçue, en cours d'envoi à l'appli
static bool     s_picToBle = false;        // photo demandée en Bluetooth : envoyée là seulement
static uint8_t  *s_picBuf = nullptr;       // 1 caractère par pixel, tel que reçu
static uint16_t  s_picW = 0, s_picH = 0;
static uint16_t  s_picSendMhz = 0, s_picStep = 0;  // 0 = en-tête, 1..H = rangées, H+1 = fin
static uint16_t        s_pilots[C5_SLOTS] = {0};
static char            s_status[C5_LINE_MAX] = "";  // dernière ligne "S,…" du C5
static uint32_t        s_statusAt = 0;              // quand elle est arrivée
static volatile bool   s_inScan = false;
static volatile uint32_t s_drops = 0;
static portMUX_TYPE    s_mux = portMUX_INITIALIZER_UNLOCKED;

// ── Détection des passages (LapEngine.h) ────────────────────────────
// Le moteur tourne dans la tâche du C5 (une fenêtre toutes les 20 ms) ; les
// commandes LAP: arrivent, elles, par loop() : un mutex protège l'accès. Les
// événements (début/fin de passage) partent par la même file que les lignes R,….
#define LAP_PASS_CAP      400            // passages mémorisés par slot
#define LAP_HIST_CAP      72000          // tranches de 100 ms par slot (2 h)
static LapEngine        *s_lap = nullptr;
static SemaphoreHandle_t s_lapMtx = nullptr;
static LapPass          *s_lapPassMem = nullptr;
static uint8_t          *s_lapHistMem = nullptr;
static uint32_t          s_lapHistCap = 0;
static void enqueue(const char *s);       // définie plus bas
static void (*s_passCb)(uint8_t slot, uint32_t tMs) = nullptr;

// Ligne d'événement : voir C5Link.h
static void lapOnEvent(void *, char type, uint8_t slot, uint16_t idx, const LapPass &p, uint32_t t0) {
  char line[C5_LINE_MAX];
  switch (type) {
    case 'S': snprintf(line, sizeof(line), "L,A,START,%lu\n", (unsigned long)t0); break;
    case 'X': snprintf(line, sizeof(line), "L,A,STOP,%lu\n", (unsigned long)t0); break;
    case 'P': if (s_passCb) s_passCb(slot, p.t); snprintf(line, sizeof(line), "L,P,%u,%u,%lu\n", slot, idx, (unsigned long)p.t); break;
    case 'E': snprintf(line, sizeof(line), "L,E,%u,%u,%lu,%u,%lu\n", slot, idx, (unsigned long)p.peakT, p.peakV, (unsigned long)p.end); break;
    default: return;
  }
  enqueue(line);
}

static void sendLine(const char *payload) {
  char buf[C5_LINE_MAX + 8];
  size_t n = C5Parser::makeLine(payload, buf);
  Serial1.write((const uint8_t *)buf, n);
}

static void sendPilots() {
  char p[80];
  int n = snprintf(p, sizeof(p), "P");
  for (int i = 0; i < C5_SLOTS; i++) n += snprintf(p + n, sizeof(p) - n, ",%u", (unsigned)s_pilots[i]);
  sendLine(p);
}

// ── Vérification des fréquences des pilotes ─────────────────────────
// Le C5 ne renvoie pas sa liste de fréquences. Mais chaque enregistrement qu'il
// envoie dit quels slots il mesure (mask) : si chaque slot demandé (fréquence ≠ 0)
// revient bien dans les mesures, c'est que le C5 a pris notre liste. Toutes les
// 500 ms le S3 compare, l'annonce à l'appli (ligne « V,… ») et, si le C5 ne suit
// pas, lui renvoie la liste (au plus 1 fois par seconde).
//   V,<état>,<slots vus par le C5, hexa>,<f0>,...,<f7>   (f = la liste que le S3 a)
//   état : 0 aucun pilote · 1 OK (le C5 mesure chaque slot demandé) · 2 en cours (liste
//          changée il y a moins de 1,5 s) · 3 le C5 ne mesure pas tous les slots · 4 le C5 est muet
static volatile uint8_t  s_seenMask = 0;       // slots mesurés par le C5 depuis la dernière évaluation
static uint32_t          s_pilotsChangedAt = 0;
static char              s_lastV[C5_LINE_MAX] = "V,0,00,0,0,0,0,0,0,0,0";
static void verifyTick(uint32_t now);
static void enqueue(const char *s);

// v,<MHz>,B,<l>,<h> (début) · v,<MHz>,E (fin) · v,<MHz>,NONE (pas de vidéo analogique)
static void picOnHeader(const char *payload) {
  uint16_t mhz = (uint16_t)atoi(payload + 2);
  const char *p = strchr(payload + 2, ',');
  if (!p || !mhz || mhz != s_picMhz) return;
  p++;
  int w = 0, h = 0;
  if (sscanf(p, "B,%d,%d", &w, &h) == 2 && w > 0 && h > 0 && w <= PIC_MAX_W && h <= PIC_MAX_H) {
    memset(s_picBuf, '0', (size_t)w * h);    // un morceau perdu reste noir
    s_picW = (uint16_t)w; s_picH = (uint16_t)h;
    s_picSeenAt = millis();
  } else if (*p == 'E' && s_picW) {
    s_picSendMhz = mhz; s_picStep = 0;
    s_picReady = true;                       // avant de libérer s_picMhz : le balayage reste suspendu
    s_picMhz = 0;
  } else {
    char line[24]; snprintf(line, sizeof(line), "PIC,%u,NONE\n", (unsigned)mhz);
    s_picMhz = 0;
    enqueue(line);
  }
}

// d,<n>,<pixels> : le morceau n commence au pixel 80 n
static void picOnData(const char *payload) {
  if (!s_picMhz || !s_picW) return;
  const char *data = strchr(payload + 2, ',');
  if (!data) return;
  data++;
  size_t at = (size_t)atoi(payload + 2) * PIC_CHUNK, len = strlen(data);
  if (len > PIC_CHUNK || at + len > (size_t)s_picW * s_picH) return;
  memcpy(s_picBuf + at, data, len);
  s_picSeenAt = millis();
}

// Depuis loop() : "PIC,<MHz>,B,<l>,<h>", une ligne "PIC,<MHz>,R,<rangée>,<pixels>" par rangée,
// puis "PIC,<MHz>,E". On n'écrit que s'il reste de la place en Bluetooth (sinon la ligne se perd).
static void picPoll() {
  bleUartKick();                  // sinon l'image reste parfois coincée en route, fin comprise
  if (!s_picReady) return;
  char line[PIC_MAX_W + 40];
  for (int budget = 0; budget < 4 && s_picReady; budget++) {
    if (!bleUartRoom(sizeof(line))) return;
    int n;
    if (s_picStep == 0) {
      n = snprintf(line, sizeof(line), "PIC,%u,B,%u,%u\n", (unsigned)s_picSendMhz, (unsigned)s_picW, (unsigned)s_picH);
    } else if (s_picStep <= s_picH) {
      n = snprintf(line, sizeof(line), "PIC,%u,R,%u,", (unsigned)s_picSendMhz, (unsigned)(s_picStep - 1));
      memcpy(line + n, s_picBuf + (size_t)(s_picStep - 1) * s_picW, s_picW);
      n += s_picW;
      line[n++] = '\n';
    } else {
      n = snprintf(line, sizeof(line), "PIC,%u,E\n", (unsigned)s_picSendMhz);
      s_picReady = false;
    }
    if (s_picToBle) bleUartWrite((const uint8_t *)line, (size_t)n);
    else IO.write((const uint8_t *)line, (size_t)n);
    s_picStep++;
  }
}

static void onLine(const char *payload, void *) {
  if (payload[0] == 'u' && payload[1] == ',') { c5UpdateOnLine(payload); return; }
  if (payload[0] == 'v' && payload[1] == ',') { picOnHeader(payload); return; }
  if (payload[0] == 'd' && payload[1] == ',') { picOnData(payload); return; }
  if (payload[0] == 'i' && payload[1] == ',') {          // i,<MHz>,<type>,<votes>,<mesures>,<dBm>
    char line[C5_LINE_MAX];
    snprintf(line, sizeof(line), "ID,%s\n", payload + 2);
    s_idMhz = 0;
    enqueue(line);
    return;
  }
  if (payload[0] == 'S' && payload[1] == ',') {
    c5UpdateOnLine(payload);
    portENTER_CRITICAL(&s_mux);
    strncpy(s_status, payload, sizeof(s_status) - 1); s_status[sizeof(s_status) - 1] = 0;
    s_statusAt = millis();
    portEXIT_CRITICAL(&s_mux);
    // S,<MHz>,<gain>,<state>,... : state = 4e champ
    const char *p = payload; int field = 0;
    while (*p && field < 3) { if (*p == ',') field++; p++; }
    s_inScan = (strncmp(p, "SCAN", 4) == 0);
    s_statusSeq++;
  }
}

// ── Balayage de bande (vue « Scanner » de l'appli) ───────────────────
// Le C5 mesure 8 fréquences à la fois : on balaie la plage par groupes de 8
// (commande P), en attendant que la nouvelle liste soit active, en jetant les
// premières mesures, puis en moyennant ~10 ms par fréquence. Flux de sortie
// identique à l'ancien RX5808 : "<MHz>:<valeur>" puis "EOS" à chaque balayage.
// Les pilotes du Laptimer (C5:PILOTS) ont priorité : le balayage est suspendu
// tant qu'au moins un pilote est actif.
#define SW_MAX_FREQ        800
#define SW_DROP_RECORDS    3
#define SW_COLLECT_RECORDS 10
#define SW_MIN_PERIOD_MS   100   // pause entre deux balayages (débit Bluetooth)
static uint16_t s_swList[SW_MAX_FREQ];
static uint16_t s_swN = 0;
static volatile uint32_t s_swCfgVersion = 0;
static uint16_t s_swRangeMin = 5645, s_swRangeMax = 5917, s_swStep = 5;
static uint16_t s_swFocus[SW_MAX_FREQ]; static uint16_t s_swFocusN = 0;

enum SwState { SW_IDLE, SW_WAIT_STATUS, SW_DROP, SW_COLLECT };
static SwState  s_swState = SW_IDLE;
static uint16_t s_swIdx = 0;            // début du groupe courant dans la liste
static uint16_t s_swGroup[C5_SLOTS]; static uint8_t s_swGn = 0, s_swMask = 0;
static uint32_t s_swSum[C5_SLOTS]; static uint16_t s_swCnt[C5_SLOTS];
static uint8_t  s_swDrop = 0, s_swRecs = 0;
static uint32_t s_swStatusAt = 0, s_swSentAt = 0, s_swNextAt = 0;

static void enqueue(const char *s) {
  C5Item it; strncpy(it.s, s, sizeof(it.s) - 1); it.s[sizeof(it.s) - 1] = 0;
  if (xQueueSend(s_q, &it, 0) != pdTRUE) s_drops++;
}

static void swRebuild() {
  portENTER_CRITICAL(&s_mux);
  uint16_t mn = s_swRangeMin < C5_FMIN ? C5_FMIN : s_swRangeMin;
  uint16_t mx = s_swRangeMax > C5_FMAX ? C5_FMAX : s_swRangeMax;
  uint16_t n = 0;
  if (s_swFocusN) { for (uint16_t i = 0; i < s_swFocusN && n < SW_MAX_FREQ; i++) s_swList[n++] = s_swFocus[i]; }
  else if (mx >= mn && s_swStep) { for (uint32_t f = mn; f <= mx && n < SW_MAX_FREQ; f += s_swStep) s_swList[n++] = (uint16_t)f; }
  s_swN = n;
  portEXIT_CRITICAL(&s_mux);
  s_swIdx = 0; s_swState = SW_IDLE;
}

static void swSendGroup() {
  s_swGn = 0; s_swMask = 0;
  for (int i = 0; i < C5_SLOTS; i++) s_swGroup[i] = 0;
  for (uint16_t k = s_swIdx; k < s_swN && s_swGn < C5_SLOTS; k++) { s_swGroup[s_swGn] = s_swList[k]; s_swMask |= (1u << s_swGn); s_swGn++; }
  char p[80]; int n = snprintf(p, sizeof(p), "P");
  for (int i = 0; i < C5_SLOTS; i++) n += snprintf(p + n, sizeof(p) - n, ",%u", (unsigned)s_swGroup[i]);
  sendLine(p);
  s_swStatusAt = s_statusSeq; s_swSentAt = millis(); s_swState = SW_WAIT_STATUS;
}

static void swOnRecord(const C5Record &r) {
  if (r.mask != s_swMask) return; // reste de l'ancienne liste
  if (s_swState == SW_DROP) { if (++s_swRecs >= SW_DROP_RECORDS) { s_swState = SW_COLLECT; s_swRecs = 0; memset(s_swSum, 0, sizeof(s_swSum)); memset(s_swCnt, 0, sizeof(s_swCnt)); } return; }
  if (s_swState != SW_COLLECT) return;
  for (int i = 0; i < s_swGn; i++) if (!r.failed[i]) { s_swSum[i] += r.value[i]; s_swCnt[i]++; }
  if (++s_swRecs >= SW_COLLECT_RECORDS) {
    char line[24];
    for (int i = 0; i < s_swGn; i++) {
      unsigned v = s_swCnt[i] ? (unsigned)(s_swSum[i] / s_swCnt[i]) : 0;
      snprintf(line, sizeof(line), "%u:%u\n", (unsigned)s_swGroup[i], v);
      enqueue(line);
    }
    s_swIdx += s_swGn;
    if (s_swIdx >= s_swN) { enqueue("EOS\n"); s_swIdx = 0; s_swNextAt = millis() + SW_MIN_PERIOD_MS; }
    s_swState = SW_IDLE;
  }
}

// ── Localisation (Slaves.h) : le C5 reste sur une seule fréquence ─────
// Son niveau part en "LOC,<MHz>,0,<niveau>" (0 = ce scanner, les slaves donnent leur identifiant).
static volatile uint16_t s_locMhz = 0;      // demandée, 0 = pas de localisation
static uint16_t s_locTuned = 0;             // donnée au C5
static uint32_t s_locSentAt = 0, s_locRecordAt = 0;
static LocMeter s_locMeter;

void c5LocSet(uint16_t mhz) { s_locMhz = mhz; }

static void locStep(uint32_t now) {
  // (Re)donne l'ordre au C5 si la fréquence change ou s'il ne mesure plus.
  if (s_locTuned == s_locMhz && (now - s_locRecordAt <= 500 || now - s_locSentAt <= 500)) return;
  s_locTuned = s_locMhz;
  s_locSentAt = now;
  s_locMeter.reset();
  char p[40]; snprintf(p, sizeof(p), "P,%u,0,0,0,0,0,0,0", (unsigned)s_locTuned);
  sendLine(p);
}

static void locOnRecord(const C5Record &r) {
  // Les premiers enregistrements après l'ordre peuvent encore être ceux d'avant.
  if (r.mask != 1 || r.failed[0] || s_locTuned != s_locMhz || millis() - s_locSentAt < 50) return;
  s_locRecordAt = millis();
  uint16_t level;
  if (!s_locMeter.add(r.value[0], r.t[0] / 1000, &level)) return;
  char line[32]; snprintf(line, sizeof(line), "LOC,%u,0,%u\n", (unsigned)s_locTuned, level);
  enqueue(line);
}

static void swStep(uint32_t now) {
  if (s_idMhz) {
    if (millis() - s_idSentAt <= ID_TIMEOUT_MS) { s_swState = SW_IDLE; return; }   // on reprendra au même groupe
    char line[24]; snprintf(line, sizeof(line), "ID,%u,NOREPLY\n", (unsigned)s_idMhz);   // C5 sans cette fonction, ou muet
    s_idMhz = 0;
    enqueue(line);
  }
  if (s_picMhz) {
    if (millis() - s_picSeenAt <= PIC_TIMEOUT_MS) { s_swState = SW_IDLE; return; }
    char line[24]; snprintf(line, sizeof(line), "PIC,%u,NOREPLY\n", (unsigned)s_picMhz);
    s_picMhz = 0;
    enqueue(line);
  }
  if (s_picReady) { s_swState = SW_IDLE; return; }   // le Bluetooth est occupé par l'image
  if (!s_streaming && s_locMhz) { locStep(now); s_swState = SW_IDLE; return; }
  if (!s_locMhz) s_locTuned = 0;
  if (s_streaming || s_swN == 0) { s_swState = SW_IDLE; s_swIdx = 0; return; }
  switch (s_swState) {
    case SW_IDLE:
      if (now < s_swNextAt) return;
      swSendGroup();
      break;
    case SW_WAIT_STATUS:
      if (s_statusSeq != s_swStatusAt) { s_swState = SW_DROP; s_swRecs = 0; }
      else if (now - s_swSentAt > 60) swSendGroup(); // commande perdue : on la renvoie
      break;
    default:
      if (now - s_swSentAt > 400) swSendGroup();     // plus de mesures : on repart
      break;
  }
}

static void onRecord(const C5Record &r, void *) {
  uint8_t m = 0;
  for (int i = 0; i < C5_SLOTS; i++) if ((r.mask & (1u << i)) && !r.failed[i]) m |= (uint8_t)(1u << i);
  s_seenMask |= m;
  if (s_streaming) { if (s_dec) s_dec->add(r); }
  else if (s_locMhz) locOnRecord(r);
  else swOnRecord(r);
}

static void onWindow(uint32_t ms, const uint16_t pk[C5_SLOTS], void *) {
  if (s_lap && xSemaphoreTake(s_lapMtx, pdMS_TO_TICKS(20)) == pdTRUE) { s_lap->onWindow(ms, pk); xSemaphoreGive(s_lapMtx); }
  char line[C5_LINE_MAX];
  int n = snprintf(line, sizeof(line), "R,%lu", (unsigned long)ms);
  for (int i = 0; i < C5_SLOTS; i++) n += snprintf(line + n, sizeof(line) - n, ",%u", (unsigned)pk[i]);
  snprintf(line + n, sizeof(line) - n, "\n");
  enqueue(line);
}

static void verifyTick(uint32_t now) {
  static uint32_t last = 0, lastEmit = 0, lastResend = 0;
  static int lastState = -1; static uint8_t lastSeenEmit = 0xFF;
  if (now - last < 500) return;
  last = now;
  uint16_t f[C5_SLOTS];
  portENTER_CRITICAL(&s_mux); memcpy(f, s_pilots, sizeof(f)); portEXIT_CRITICAL(&s_mux);
  uint8_t expected = 0;
  for (int i = 0; i < C5_SLOTS; i++) if (f[i]) expected |= (uint8_t)(1u << i);
  uint8_t seen = s_seenMask; s_seenMask = 0;
  int st;
  if (!expected) st = 0;
  else if (now - s_pilotsChangedAt < 1500) st = 2;
  else if ((seen & expected) == expected) st = 1;
  else st = seen ? 3 : 4;
  // Le C5 ne suit pas notre liste : on la lui renvoie.
  if ((st == 3 || st == 4) && s_streaming && now - lastResend > 1000) { lastResend = now; sendPilots(); }
  char line[C5_LINE_MAX];
  int n = snprintf(line, sizeof(line), "V,%d,%02X", st, seen);
  for (int i = 0; i < C5_SLOTS; i++) n += snprintf(line + n, sizeof(line) - n, ",%u", (unsigned)f[i]);
  portENTER_CRITICAL(&s_mux); strncpy(s_lastV, line, sizeof(s_lastV) - 1); s_lastV[sizeof(s_lastV) - 1] = 0; portEXIT_CRITICAL(&s_mux);
  // Annoncé quand ça change, puis toutes les 2 s tant que des pilotes sont actifs.
  bool changed = (st != lastState) || (st != 0 && seen != lastSeenEmit);
  if (changed || (st != 0 && now - lastEmit > 2000)) {
    lastState = st; lastSeenEmit = seen; lastEmit = now;
    strncat(line, "\n", sizeof(line) - strlen(line) - 1);
    enqueue(line);
  }
}

static void c5Task(void *) {
  uint32_t lastResend = 0, lastQ = 0;
  for (;;) {
    // Lecture par blocs : avec peu de pilotes le C5 envoie jusqu'à ~60 Ko/s, et un
    // read() par octet (mutex + file à chaque appel) ne suivait plus : octets perdus
    // (CRC faux, trous) puis plantage de la tâche.
    int got = 0;
    uint8_t chunk[256];
    for (;;) {
      int avail = Serial1.available();
      if (avail <= 0 || got >= 4096) break;
      if (avail > (int)sizeof(chunk)) avail = sizeof(chunk);
      int n = Serial1.read(chunk, avail);
      if (n <= 0) break;
      for (int i = 0; i < n; i++) s_parser->feed(chunk[i]);
      got += n;
    }
    uint32_t now = millis();
    // Mise à jour du C5 : le fil ne sert qu'à elle.
    if (c5UpdateActive()) {
      c5UpdateStep(now);
      s_swState = SW_IDLE;
      if (!got) vTaskDelay(1);
      continue;
    }
    // Tant que le C5 n'est pas en mode SCAN avec notre liste (il a redémarré, ou
    // la commande s'est perdue), on la renvoie toutes les 250 ms.
    if (s_streaming && !s_inScan && now - lastResend > 250) { lastResend = now; sendPilots(); }
    if (now - lastQ > 2000) { lastQ = now; sendLine("Q"); }
    static uint32_t seenCfg = 0xFFFFFFFF;
    if (seenCfg != s_swCfgVersion) { seenCfg = s_swCfgVersion; swRebuild(); }
    swStep(now);
    verifyTick(now);
    if (!got) vTaskDelay(1);
  }
}

static void lapBegin() {
  // Passages et historique en PSRAM (8 Mo sur la carte N16R8) ; sans PSRAM, une
  // version réduite en RAM interne.
  uint16_t passCap = LAP_PASS_CAP;
  uint32_t histCap = LAP_HIST_CAP;
  bool ps = psramFound();
  if (!ps) { passCap = 100; histCap = 3000; }
  size_t passBytes = sizeof(LapPass) * LAP_SLOTS * passCap, histBytes = (size_t)histCap * LAP_SLOTS;
  s_lapPassMem = (LapPass *)(ps ? ps_malloc(passBytes) : malloc(passBytes));
  s_lapHistMem = (uint8_t *)(ps ? ps_malloc(histBytes) : malloc(histBytes));
  if (!s_lapPassMem || !s_lapHistMem) { // pas assez de mémoire : le Laptimer détecte alors côté appli
    if (s_lapPassMem) free(s_lapPassMem);
    if (s_lapHistMem) free(s_lapHistMem);
    s_lapPassMem = nullptr; s_lapHistMem = nullptr;
    return;
  }
  s_lapHistCap = histCap;
  s_lapMtx = xSemaphoreCreateMutex();
  s_lap = new LapEngine(lapOnEvent, nullptr, s_lapPassMem, passCap, s_lapHistMem, histCap);
}

void c5LinkBegin() {
  s_q = xQueueCreate(96, sizeof(C5Item));
  lapBegin();
  s_parser = new C5Parser(onRecord, onLine, nullptr);
  s_dec = new C5Decimator(onWindow, nullptr, 20);
  Serial1.setRxBufferSize(8192);
  Serial1.begin(C5_UART_BAUD, SERIAL_8N1, C5_UART_RX, C5_UART_TX);
  // Pile de 12 Ko : le chemin de lecture enchaîne parseur -> décimation -> snprintf, et
  // 4 Ko débordaient (le S3 redémarrait ~5 s après le début du flux pilotes).
  xTaskCreatePinnedToCore(c5Task, "c5link", 12288, nullptr, 3, &s_task, 0);
}

// ── Relecture de la course (commandes LAP:DUMP / LAP:HIST) ─────────────
// Les réponses sont longues (tous les passages, des centaines de tranches
// d'historique) : elles sont produites par petits paquets à chaque passage de
// loop(), pour ne pas bloquer le reste ni saturer le lien Bluetooth.
struct LapJob { uint8_t kind; uint8_t slot; uint32_t a, b; };  // kind 1 = passages (a = prochain index), 2 = historique (a..b = tranches)
#define LAP_JOBS 8
static LapJob  s_jobs[LAP_JOBS];
static uint8_t s_jobHead = 0, s_jobN = 0;
static bool lapPushJob(uint8_t kind, uint8_t slot, uint32_t a, uint32_t b) {
  if (s_jobN >= LAP_JOBS) return false;
  s_jobs[(s_jobHead + s_jobN) % LAP_JOBS] = { kind, slot, a, b };
  s_jobN++;
  return true;
}
#define LAP_JOB_LINES   6    // lignes émises par appel
#define LAP_HIST_PER_LINE 24 // tranches par ligne d'historique
static void lapPollJobs() {
  if (!s_lap || s_jobN == 0) return;
  LapJob &j = s_jobs[s_jobHead];
  bool done = false;
  for (int budget = 0; budget < LAP_JOB_LINES && !done; budget++) {
    if (j.kind == 1) {
      LapPass cp; bool have = false; uint16_t n = 0;
      xSemaphoreTake(s_lapMtx, portMAX_DELAY);
      n = s_lap->count(j.slot);
      const LapPass *p = s_lap->pass(j.slot, (uint16_t)j.a);
      if (p) { cp = *p; have = true; }
      xSemaphoreGive(s_lapMtx);
      if (!have) { IO.printf("L,DEND,%u,%u\n", j.slot, n); done = true; break; }
      IO.printf("L,D,%u,%lu,%lu,%lu,%u,%lu\n", j.slot, (unsigned long)j.a, (unsigned long)cp.t,
                (unsigned long)cp.peakT, cp.peakV, (unsigned long)cp.end);
      j.a++;
    } else {
      uint8_t buf[LAP_HIST_PER_LINE]; uint32_t cnt = 0, hl;
      xSemaphoreTake(s_lapMtx, portMAX_DELAY);
      hl = s_lap->histLen();
      uint32_t last = (j.b < hl) ? j.b : (hl ? hl - 1 : 0);   // jusqu'à la fin des données
      if (hl && j.a <= last) {
        for (; cnt < LAP_HIST_PER_LINE && j.a + cnt <= last; cnt++) buf[cnt] = s_lap->histAt(j.slot, j.a + cnt);
      }
      xSemaphoreGive(s_lapMtx);
      if (cnt == 0) { IO.printf("L,HEND,%u\n", j.slot); done = true; break; }
      char hex[LAP_HIST_PER_LINE * 2 + 1];
      for (uint32_t i = 0; i < cnt; i++) snprintf(hex + i * 2, 3, "%02X", buf[i]);
      IO.printf("L,H,%u,%lu,%s\n", j.slot, (unsigned long)j.a, hex);
      j.a += cnt;
    }
  }
  if (done) { s_jobHead = (s_jobHead + 1) % LAP_JOBS; s_jobN--; }
}

void c5LinkPoll() {
  if (!s_q) return;
  C5Item it;
  while (xQueueReceive(s_q, &it, 0) == pdTRUE) IO.print(it.s);
  lapPollJobs();
  picPoll();
}

// ── Commandes LAP:… (détection des passages côté S3) ─────────────────
//   LAP:CFG:<e0>,<x0>,...,<e7>,<x7>   seuils Entry/Exit (0..100) des 8 slots ; Entry > 100 = slot sans détection
//   LAP:START[:<t0>] / LAP:STOP       départ / arrêt de la course ; t0 = instant du bip (ms, horloge du C5), sinon la dernière fenêtre reçue
//   LAP:STATE?                        état -> "L,T,<0 arrêtée|1 départ en attente|2 en cours>,<t0>,<ms C5>,<n0>..<n7>"
//   LAP:DUMP:<slot>,<depuis>          passages à partir de l'index <depuis> -> "L,D,…" puis "L,DEND,<slot>,<n>"
//   LAP:HIST:<slot>,<de>,<à>          historique 100 ms (tranches <de>..<à>) -> "L,H,…" puis "L,HEND,<slot>"
// Événements en direct : "L,A,START,<t0>", "L,A,STOP,<t0>",
//   "L,P,<slot>,<idx>,<t>" (début d'un passage), "L,E,<slot>,<idx>,<tPic>,<pic*10>,<tFin>" (fin).
// Tous les temps sont en ms depuis le départ (horloge du C5), sauf t0 / ms C5.
static void lapHandleCommand(const char *c) {
  if (!s_lap) { IO.println("L,A,NONE"); return; }
  if (strncmp(c, "CFG:", 4) == 0) {
    const char *p = c + 4;
    xSemaphoreTake(s_lapMtx, portMAX_DELAY);
    for (int i = 0; i < LAP_SLOTS && *p; i++) {
      long e = atol(p); p = strchr(p, ','); if (!p) break; p++;
      long x = atol(p); p = strchr(p, ','); 
      if (e < 0) e = 0;
      if (e > 255) e = 255;
      if (x < 0) x = 0;
      if (x > 255) x = 255;
      s_lap->setThresholds((uint8_t)i, (uint8_t)e, (uint8_t)x);
      raceNoteThresholds((uint8_t)i, (uint8_t)e, (uint8_t)x);
      if (!p) break; p++;
    }
    xSemaphoreGive(s_lapMtx);
  } else if (strncmp(c, "SPAN:", 5) == 0) {
    // LAP:SPAN:<dB> : échelle du niveau relatif (100 = <dB> au-dessus du bruit), la même que celle des seuils
    xSemaphoreTake(s_lapMtx, portMAX_DELAY); s_lap->setSpanDb((float)atof(c + 5)); xSemaphoreGive(s_lapMtx);
    raceNoteSpan((float)atof(c + 5));
  } else if (strncmp(c, "NOISE:", 6) == 0) {
    // LAP:NOISE:<v0>,...,<v7> : bruit de fond figé de chaque slot, en dixièmes de comptes (0 = suivi automatique)
    const char *p = c + 6;
    xSemaphoreTake(s_lapMtx, portMAX_DELAY);
    for (int i = 0; i < LAP_SLOTS && *p; i++) {
      long v = atol(p);
      s_lap->setFixedFloor((uint8_t)i, v > 0 ? (float)v / 10.0f : 0.0f);
      raceNoteNoise((uint8_t)i, (int)v);
      p = strchr(p, ','); if (!p) break; p++;
    }
    xSemaphoreGive(s_lapMtx);
  } else if (strncmp(c, "START", 5) == 0 && (c[5] == 0 || c[5] == ':')) {
    // START ou START:<t0> (t0 = instant du bip, en ms de l'horloge du C5)
    xSemaphoreTake(s_lapMtx, portMAX_DELAY);
    if (c[5] == ':') s_lap->startAt((uint32_t)strtoul(c + 6, nullptr, 10)); else s_lap->start();
    xSemaphoreGive(s_lapMtx);
  } else if (strcmp(c, "STOP") == 0) {
    xSemaphoreTake(s_lapMtx, portMAX_DELAY); s_lap->stop(); xSemaphoreGive(s_lapMtx);
  } else if (strcmp(c, "STATE?") == 0) {
    char line[C5_LINE_MAX]; int n;
    xSemaphoreTake(s_lapMtx, portMAX_DELAY);
    int st = s_lap->running() ? (s_lap->anchored() ? 2 : 1) : 0;
    n = snprintf(line, sizeof(line), "L,T,%d,%lu,%lu", st, (unsigned long)s_lap->t0(), (unsigned long)s_lap->lastMs());
    for (int i = 0; i < LAP_SLOTS; i++) n += snprintf(line + n, sizeof(line) - n, ",%u", s_lap->count((uint8_t)i));
    n += snprintf(line + n, sizeof(line) - n, ",%d", (int)(s_lap->spanDb() + 0.5f));   // échelle en dB (14e champ)
    xSemaphoreGive(s_lapMtx);
    IO.println(line);
  } else if (strncmp(c, "DUMP:", 5) == 0) {
    int slot = atoi(c + 5); const char *q = strchr(c + 5, ',');
    long from = q ? atol(q + 1) : 0;
    if (slot < 0 || slot >= LAP_SLOTS || from < 0 || !lapPushJob(1, (uint8_t)slot, (uint32_t)from, 0)) IO.println("L,A,BUSY");
  } else if (strncmp(c, "HIST:", 5) == 0) {
    int slot = atoi(c + 5); const char *q = strchr(c + 5, ',');
    long from = q ? atol(q + 1) : 0; const char *q2 = q ? strchr(q + 1, ',') : nullptr;
    long to = q2 ? atol(q2 + 1) : 0x7FFFFFFF;
    if (slot < 0 || slot >= LAP_SLOTS || from < 0 || to < from || !lapPushJob(2, (uint8_t)slot, (uint32_t)from, (uint32_t)to)) IO.println("L,A,BUSY");
  } else {
    IO.println("L,A,ERR");
  }
}

bool c5LinkPilotsActive() { return s_streaming; }
bool c5LinkIdle() { return !s_streaming && !s_idMhz && !s_picMhz && !s_picReady && !s_locMhz; }

// « S,<MHz>,<gain>,<état>,<fw>,<version>,<carte> » : les deux derniers champs, si le C5 a parlé récemment.
bool c5Identity(char *version, size_t versionSize, char *board, size_t boardSize) {
  char st[sizeof(s_status)];
  portENTER_CRITICAL(&s_mux);
  memcpy(st, s_status, sizeof(st));
  uint32_t at = s_statusAt;
  portEXIT_CRITICAL(&s_mux);
  if (!st[0] || millis() - at > 3000) return false;
  const char *p = st;
  for (int i = 0; i < 5 && p; i++) { p = strchr(p, ','); if (p) p++; }
  const char *comma = p ? strchr(p, ',') : nullptr;
  if (!comma) return false;
  snprintf(version, versionSize, "%.*s", (int)(comma - p), p);
  snprintf(board, boardSize, "%s", comma + 1);
  return true;
}

// ── Interface avec RaceCtl ──
void c5LinkSetPassListener(void (*cb)(uint8_t, uint32_t)) { s_passCb = cb; }
bool c5ApplyPilots(const uint16_t f[8]) {
  bool changedList;
  portENTER_CRITICAL(&s_mux);
  changedList = memcmp(s_pilots, f, sizeof(uint16_t) * C5_SLOTS) != 0;
  memcpy(s_pilots, f, sizeof(uint16_t) * C5_SLOTS);
  if (changedList) s_pilotsChangedAt = millis();
  portEXIT_CRITICAL(&s_mux);
  if (s_lap) { xSemaphoreTake(s_lapMtx, portMAX_DELAY); for (int i = 0; i < C5_SLOTS; i++) s_lap->setSlotFreq((uint8_t)i, f[i]); xSemaphoreGive(s_lapMtx); }
  bool any = false; for (int i = 0; i < C5_SLOTS; i++) if (f[i]) any = true;
  if (s_dec) s_dec->reset();
  s_streaming = any;
  sendPilots();
  return any;
}
bool c5LapAvailable() { return s_lap != nullptr; }
bool c5LapClock(uint32_t *lastMs) {
  if (!s_lap) return false;
  xSemaphoreTake(s_lapMtx, portMAX_DELAY);
  bool have = s_lap->haveClock(); if (have) *lastMs = s_lap->lastMs();
  xSemaphoreGive(s_lapMtx);
  return have;
}
void c5LapStartAt(uint32_t t0) { if (!s_lap) return; xSemaphoreTake(s_lapMtx, portMAX_DELAY); s_lap->startAt(t0); xSemaphoreGive(s_lapMtx); }
void c5LapStop() { if (!s_lap) return; xSemaphoreTake(s_lapMtx, portMAX_DELAY); s_lap->stop(); xSemaphoreGive(s_lapMtx); }
void c5LapSetThresholds(uint8_t slot, uint8_t e, uint8_t x) { if (!s_lap) return; xSemaphoreTake(s_lapMtx, portMAX_DELAY); s_lap->setThresholds(slot, e, x); xSemaphoreGive(s_lapMtx); }
void c5LapSetSpan(float db) { if (!s_lap) return; xSemaphoreTake(s_lapMtx, portMAX_DELAY); s_lap->setSpanDb(db); xSemaphoreGive(s_lapMtx); }
void c5LapSetFixedFloor(uint8_t slot, float counts) { if (!s_lap) return; xSemaphoreTake(s_lapMtx, portMAX_DELAY); s_lap->setFixedFloor(slot, counts); xSemaphoreGive(s_lapMtx); }

bool c5LinkHandleCommand(const char *cmd) {
  if (strncmp(cmd, "LAP:", 4) == 0) { lapHandleCommand(cmd + 4); return true; }
  if (strncmp(cmd, "C5:", 3) != 0) return false;
  const char *c = cmd + 3;
  if (strncmp(c, "PILOTS:", 7) == 0) {
    uint16_t f[C5_SLOTS] = {0};
    const char *p = c + 7;
    for (int i = 0; i < C5_SLOTS && *p; i++) {
      long v = atol(p);
      if (v != 0 && (v < 5180 || v > 5917)) { IO.println("ACK:C5=ERR_FREQ"); return true; } // limites du C5
      f[i] = (uint16_t)v;
      p = strchr(p, ',');
      if (!p) break;
      p++;
    }
    bool any = c5ApplyPilots(f);
    raceNoteFreqs(f);
    IO.printf("ACK:C5=PILOTS,%d\n", any ? 1 : 0);
  } else if (strcmp(c, "OFF") == 0) {
    portENTER_CRITICAL(&s_mux); memset(s_pilots, 0, sizeof(s_pilots)); s_pilotsChangedAt = millis(); portEXIT_CRITICAL(&s_mux);
    s_streaming = false; sendPilots();
    if (s_lap) { xSemaphoreTake(s_lapMtx, portMAX_DELAY); for (int i = 0; i < C5_SLOTS; i++) s_lap->setSlotFreq((uint8_t)i, 0); xSemaphoreGive(s_lapMtx); }
    IO.println("ACK:C5=OFF");
  } else if (strncmp(c, "ID:", 3) == 0) {
    long f = atol(c + 3);
    if (f < 5180 || f > 5917) IO.printf("ID,%ld,ERR_FREQ\n", f);
    else if (s_streaming || s_idMhz || s_picMhz || s_picReady) IO.printf("ID,%ld,BUSY\n", f);   // le chrono a la priorité
    else {
      s_idSentAt = millis(); s_idMhz = (uint16_t)f;
      char p[16]; snprintf(p, sizeof(p), "I,%ld", f); sendLine(p);
    }
  } else if (strncmp(c, "PIC:", 4) == 0) {
    long f = atol(c + 4);
    const bool longExposure = strstr(c + 4, ",OSD") != nullptr;   // pose longue, pour lire l'OSD
    if (!s_picBuf) s_picBuf = (uint8_t *)ps_malloc(PIC_MAX_W * PIC_MAX_H);
    if (f < 5180 || f > 5917) IO.printf("PIC,%ld,ERR_FREQ\n", f);
    else if (s_streaming || s_idMhz || s_picMhz || s_picReady) IO.printf("PIC,%ld,BUSY\n", f);
    else if (!s_picBuf) IO.printf("PIC,%ld,ERR\n", f);
    else {
      s_picToBle = bleUartLastInputBle();
      s_picW = 0; s_picSeenAt = millis(); s_picMhz = (uint16_t)f;
      char p[16]; snprintf(p, sizeof(p), "%c,%ld", longExposure ? 'W' : 'V', f); sendLine(p);
    }
  } else if (strncmp(c, "GAIN:", 5) == 0) {
    char p[24]; snprintf(p, sizeof(p), "G,%d", atoi(c + 5)); sendLine(p);
    IO.println("ACK:C5=GAIN");
  } else if (strncmp(c, "RATE:", 5) == 0) {
    long ms = atol(c + 5);
    if (ms < 5 || ms > 200) { IO.println("ACK:C5=ERR_RATE"); return true; }
    s_dec->setWindowMs((uint32_t)ms);
    IO.printf("ACK:C5=RATE,%ld\n", ms);
  } else if (strcmp(c, "SYNC?") == 0) {
    char v[C5_LINE_MAX];
    portENTER_CRITICAL(&s_mux); strncpy(v, s_lastV, sizeof(v)); v[sizeof(v) - 1] = 0; portEXIT_CRITICAL(&s_mux);
    IO.println(v);
  } else if (strcmp(c, "STATUS?") == 0) {
    char st[C5_LINE_MAX];
    portENTER_CRITICAL(&s_mux); strncpy(st, s_status, sizeof(st)); st[sizeof(st) - 1] = 0; portEXIT_CRITICAL(&s_mux);
    IO.printf("ACK:C5=%s\n", st[0] ? st : "NO_STATUS");
    IO.printf("ACK:C5STATS=rec %lu,crc %lu,badrec %lu,gaps %lu,lines %lu,badlines %lu,drops %lu,stackfree %u\n",
              (unsigned long)s_parser->records, (unsigned long)s_parser->badCrc, (unsigned long)s_parser->badRecords,
              (unsigned long)s_parser->seqGaps, (unsigned long)s_parser->lines, (unsigned long)s_parser->badLines,
              (unsigned long)s_drops, s_task ? (unsigned)uxTaskGetStackHighWaterMark(s_task) : 0u);
  } else {
    IO.println("ACK:C5=ERR_CMD");
  }
  return true;
}

void c5SweepConfigure(uint16_t rangeMin, uint16_t rangeMax, uint8_t step) {
  portENTER_CRITICAL(&s_mux);
  s_swRangeMin = rangeMin; s_swRangeMax = rangeMax; s_swStep = step ? step : 5;
  portEXIT_CRITICAL(&s_mux);
  s_swCfgVersion++;
}
void c5SweepSetFocus(const uint16_t *freqs, uint8_t n) {
  portENTER_CRITICAL(&s_mux);
  s_swFocusN = 0;
  for (uint8_t i = 0; i < n && s_swFocusN < SW_MAX_FREQ; i++)
    if (freqs[i] >= C5_FMIN && freqs[i] <= C5_FMAX) s_swFocus[s_swFocusN++] = freqs[i];
  portEXIT_CRITICAL(&s_mux);
  s_swCfgVersion++;
}
uint16_t c5SweepChannelCount() {
  // Même calcul que swRebuild(), sans attendre la tâche (utilisé pour la ligne BOOT).
  if (s_swFocusN) return s_swFocusN;
  uint16_t mn = s_swRangeMin < C5_FMIN ? C5_FMIN : s_swRangeMin;
  uint16_t mx = s_swRangeMax > C5_FMAX ? C5_FMAX : s_swRangeMax;
  return (mx >= mn && s_swStep) ? (uint16_t)((mx - mn) / s_swStep + 1) : 0;
}
