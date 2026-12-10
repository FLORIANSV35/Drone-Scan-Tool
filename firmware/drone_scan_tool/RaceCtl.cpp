// Voir RaceCtl.h. Pas de « #define Serial IO » ici : IO est le flux texte (BLE + USB).
#include "RaceCtl.h"
#include "RaceCore.h"
#include "C5Link.h"
#include "IntBackpack.h"
#include "BleUart.h"
#include "config.h"
#include <Preferences.h>
#include <stdarg.h>

#define RC_CFG_MAGIC   0x52434647u   // "RCFG"
#define RC_PASS_MIN_C5 5180
#define RC_PASS_MAX_C5 5917
#define RC_STAGE_MIN_MS 1000
#define RC_STAGE_SPAN_MS 4000        // délai de départ aléatoire : 1 à 5 s
#define RC_COUNTDOWN_S 5             // décompte silencieux sur l'OSD, avant le délai aléatoire
#define RC_PILOT_OSD 1               // options d'un pilote : OSD activé
#define RC_PILOT_NO_FOLLOW 2         //                       ne pas suivre le canal envoyé par la radio
#define RC_VTX_OSD_DELAY_MS 1000     // « TIMER SET TO … » : laisse les lunettes changer de canal
#define RC_BOOT_PILOTS_MS 3000       // sans appli, les pilotes sont activés après l'allumage
#define RC_OSD_CLEAR_MS 3000
#define RC_SAVE_DELAY_MS 2000

struct RcCfg {
  uint32_t   magic;
  uint8_t    nPilots;
  uint8_t    autoMode;
  uint8_t    spanDb;
  uint8_t    pad;
  uint16_t   noiseX10[RC_SLOTS];    // bruit de fond figé de chaque slot (dixièmes de comptes, 0 = automatique)
  uint16_t   raceNum;               // numéro de la dernière course
  RcSettings s;
  RcPilotCfg pilots[RC_SLOTS];
};

enum RcState : uint8_t { ST_IDLE = 0, ST_STAGING = 1, ST_RUNNING = 2 };
enum RcMsgKind : uint8_t { M_PASS, M_DVR_ON, M_DVR_OFF, M_START, M_STOP, M_VTX };
struct RcMsg { uint8_t kind; uint8_t slot; uint32_t v; };
struct RcLine { char s[160]; };

static RcCfg    s_cfg;
static RaceCore s_core;
static RcRecord s_rec;                         // enregistrement en cours de construction / relecture
static SemaphoreHandle_t s_mtx = nullptr;      // protège s_cfg (commandes depuis loop(), course depuis la tâche)
static QueueHandle_t s_q = nullptr, s_out = nullptr;
static volatile RcState s_state = ST_IDLE;
static uint32_t s_goAt = 0, s_t0 = 0, s_startMs = 0;
static uint32_t s_countEndAt = 0;
static int s_countShown = -1;
static uint32_t s_vtxOsdAt[RC_SLOTS] = {0};
static uint8_t s_vtxIdx[RC_SLOTS] = {0};
static uint32_t s_bootPilotsAt = 0;
static uint32_t s_clearAt[RC_SLOTS] = {0};
static bool     s_dirty = false; static uint32_t s_dirtyAt = 0;
static uint32_t s_epochBase = 0, s_epochAtMs = 0;
static Preferences s_prefs;

// ── sorties ──────────────────────────────────────────────────────────
static void out(const char *fmt, ...) {
  RcLine l; va_list ap; va_start(ap, fmt); vsnprintf(l.s, sizeof(l.s), fmt, ap); va_end(ap);
  if (s_out) xQueueSend(s_out, &l, 0);
}
static uint32_t epochNow() { return s_epochBase ? s_epochBase + (millis() - s_epochAtMs) / 1000 : 0; }

// ── configuration en flash ───────────────────────────────────────────
static void cfgDefaults() {
  memset(&s_cfg, 0, sizeof(s_cfg));
  s_cfg.magic = RC_CFG_MAGIC; s_cfg.nPilots = 1; s_cfg.spanDb = 45;
  s_cfg.s.mode = 0; s_cfg.s.laps = 3; s_cfg.s.minHoleshotMs = 1000; s_cfg.s.minLapMs = 1000;
  for (int i = 0; i < RC_SLOTS; i++) { s_cfg.pilots[i].entry = 47; s_cfg.pilots[i].exit = 33; s_cfg.pilots[i].osd = 1; snprintf(s_cfg.pilots[i].name, sizeof(s_cfg.pilots[i].name), "Pilote %d", i + 1); }
}
static void cfgSaveNow() {
  xSemaphoreTake(s_mtx, portMAX_DELAY);
  s_prefs.begin("race", false); s_prefs.putBytes("cfg", &s_cfg, sizeof(s_cfg)); s_prefs.end();
  s_dirty = false;
  xSemaphoreGive(s_mtx);
}
static void cfgDirty() { s_dirty = true; s_dirtyAt = millis(); }   // enregistré 2 s après le dernier changement

// ── OSD ──────────────────────────────────────────────────────────────
// Un message s'efface seul au bout de 3 s, sauf « keep » (l'annonce de la course reste jusqu'au GO).
static void osdTo(uint8_t slot, const char *text, bool keep) {
  if (slot >= RC_SLOTS || !ibpOsdAvailable()) return;
  RcPilotCfg pc; xSemaphoreTake(s_mtx, portMAX_DELAY); pc = s_cfg.pilots[slot]; xSemaphoreGive(s_mtx);
  if (!(pc.osd & RC_PILOT_OSD) || !pc.phrase[0]) return;
  char safe[200]; rcSanitize(text, safe, sizeof(safe));
  ibpQueueOsd(pc.phrase, safe);
  s_clearAt[slot] = keep ? 0 : millis() + RC_OSD_CLEAR_MS;
}
static void osdAll(const char *text, bool keep) { for (uint8_t i = 0; i < s_cfg.nPilots; i++) osdTo(i, text, keep); }

// ── course ───────────────────────────────────────────────────────────
static void beep() { if (PIN_BUZZER >= 0) tone(PIN_BUZZER, 1000, 450); }

static void trackAnnounce(char *buf, size_t cap) {
  rcOsdAnnounce(buf, cap, s_cfg.s.track, s_cfg.raceNum);
}

// Met le C5 sur les fréquences de la configuration. false si aucun pilote n'en a une.
static bool applyConfigPilots() {
  uint16_t f[RC_SLOTS] = {0}; bool any = false;
  xSemaphoreTake(s_mtx, portMAX_DELAY);
  for (int i = 0; i < s_cfg.nPilots && i < RC_SLOTS; i++) {
    uint16_t fr = s_cfg.pilots[i].freq;
    if (fr >= RC_PASS_MIN_C5 && fr <= RC_PASS_MAX_C5) { f[i] = fr; any = true; }
  }
  xSemaphoreGive(s_mtx);
  if (!any) return false;
  c5ApplyPilots(f);
  for (int i = 0; i < RC_SLOTS; i++) c5LapSetFixedFloor((uint8_t)i, s_cfg.noiseX10[i] ? s_cfg.noiseX10[i] / 10.0f : 0.0f);   // changer les fréquences a remis le bruit à zéro
  return true;
}

// La radio a changé de canal : le pilote qui a sa bind phrase (sinon l'unique pilote) change de fréquence.
static void onVtx(uint8_t idx) {
  uint16_t freq = rcVtxFreq(idx);
  if (freq < RC_PASS_MIN_C5 || freq > RC_PASS_MAX_C5) return;
  uint8_t targets = 0; bool changed = false;
  xSemaphoreTake(s_mtx, portMAX_DELAY);
  for (int i = 0; i < s_cfg.nPilots && i < RC_SLOTS; i++) {
    const RcPilotCfg &pc = s_cfg.pilots[i];
    if (!(pc.osd & RC_PILOT_NO_FOLLOW) && pc.phrase[0] && ibpIsRadioPhrase(pc.phrase)) targets |= 1 << i;
  }
  if (!targets && s_cfg.nPilots == 1 && !(s_cfg.pilots[0].osd & RC_PILOT_NO_FOLLOW)) targets = 1;
  for (int i = 0; i < RC_SLOTS; i++)
    if ((targets & (1 << i)) && s_cfg.pilots[i].freq != freq) { s_cfg.pilots[i].freq = freq; changed = true; }
  if (changed) cfgDirty();
  xSemaphoreGive(s_mtx);
  if (changed && c5LinkPilotsActive()) applyConfigPilots();
  if (!changed && s_state != ST_IDLE) return;   // simple rappel pendant une course : on ne couvre pas son OSD
  for (int i = 0; i < RC_SLOTS; i++)
    if (targets & (1 << i)) { s_vtxIdx[i] = idx; s_vtxOsdAt[i] = millis() + RC_VTX_OSD_DELAY_MS; }
}

static void startRace() {
  if (s_state != ST_IDLE) { out("RC,A,ERR,BUSY\n"); return; }
  if (!c5LapAvailable()) { out("RC,A,ERR,NO_ENGINE\n"); return; }
  // Pilotes : ceux de la configuration. Si la liste n'est pas déjà active, on l'active.
  if (!c5LinkPilotsActive() && !applyConfigPilots()) { out("RC,A,ERR,NO_PILOTS\n"); return; }
  uint32_t last = 0;
  for (int w = 0; w < 100 && !c5LapClock(&last); w++) vTaskDelay(pdMS_TO_TICKS(20));   // attend le flux du C5
  if (!c5LapClock(&last)) { out("RC,A,ERR,NO_SIGNAL\n"); return; }

  xSemaphoreTake(s_mtx, portMAX_DELAY);
  s_cfg.raceNum++;
  s_core.begin(s_cfg.s, s_cfg.nPilots);
  xSemaphoreGive(s_mtx);
  cfgSaveNow();

  uint32_t delay = RC_COUNTDOWN_S * 1000 + RC_STAGE_MIN_MS + (esp_random() % (RC_STAGE_SPAN_MS + 1));
  s_t0 = last + delay;                       // instant du bip, à l'horloge du C5
  c5LapStartAt(s_t0);                        // le zéro de la course est le bip
  s_goAt = millis() + delay;
  s_countEndAt = millis() + RC_COUNTDOWN_S * 1000;
  s_countShown = -1;                         // l'OSD est envoyé par countdownTick
  s_state = ST_STAGING;
  out("RC,A,STAGING,%u,%lu\n", s_cfg.raceNum, (unsigned long)delay);
}

// Annonce + décompte sur l'OSD, puis l'annonce seule pendant le délai aléatoire (reste affichée jusqu'au GO).
static void countdownTick(uint32_t now) {
  int32_t ms = (int32_t)(s_countEndAt - now);
  int left = ms > 0 ? (ms + 999) / 1000 : 0;
  if (left == s_countShown) return;
  s_countShown = left;
  char a[64], o[96]; trackAnnounce(a, sizeof(a));
  if (left) snprintf(o, sizeof(o), "%s~%d", a, left); else snprintf(o, sizeof(o), "%s", a);
  osdAll(o, true);
}

static void goRace() {
  s_state = ST_RUNNING; s_startMs = millis();
  char a[64], o[96]; trackAnnounce(a, sizeof(a));
  snprintf(o, sizeof(o), "GO~%s", a);
  osdAll(o, false);
  beep();
  out("RC,A,START,%u,%lu\n", s_cfg.raceNum, (unsigned long)s_t0);
}

// Fin de course : enregistre les 2 dernières, annonce le meilleur tour à chaque pilote.
static void finishRace(bool completed) {
  c5LapStop();
  uint32_t dur = (s_state == ST_RUNNING) ? millis() - s_startMs : 0;
  RcState was = s_state; s_state = ST_IDLE;
  if (was == ST_STAGING) {                   // annulée avant le bip : rien à enregistrer
    for (uint8_t i = 0; i < s_cfg.nPilots; i++) osdTo(i, "", false);
    out("RC,A,STOP,%u,0\n", s_cfg.raceNum);
    return;
  }
  // enregistrement (passages bruts + réglages)
  memset(&s_rec, 0, sizeof(s_rec));
  xSemaphoreTake(s_mtx, portMAX_DELAY);
  s_rec.magic = RC_RECORD_MAGIC; s_rec.raceNum = s_cfg.raceNum; s_rec.epoch = epochNow(); s_rec.durationMs = dur;
  s_rec.s = s_cfg.s; s_rec.nPilots = s_cfg.nPilots; s_rec.spanDb = s_cfg.spanDb;
  s_rec.noiseX10 = s_cfg.noiseX10[0];
  for (uint8_t i = 0; i < s_cfg.nPilots; i++) {
    RcRecordPilot &rp = s_rec.pilot[i];
    strncpy(rp.name, s_cfg.pilots[i].name, sizeof(rp.name) - 1);
    rp.freq = s_cfg.pilots[i].freq; rp.entry = s_cfg.pilots[i].entry; rp.exit = s_cfg.pilots[i].exit;
    rp.nRaw = s_core.p[i].nRaw; memcpy(rp.raw, s_core.p[i].raw, sizeof(rp.raw));
  }
  xSemaphoreGive(s_mtx);
  uint8_t idx = 0;
  xSemaphoreTake(s_mtx, portMAX_DELAY);
  s_prefs.begin("race", false);
  idx = (s_prefs.getUChar("ri", 1) + 1) & 1;                 // alterne r0 / r1 : les 2 dernières courses
  char key[4]; snprintf(key, sizeof(key), "r%u", idx);
  s_prefs.putBytes(key, &s_rec, sizeof(s_rec));
  s_prefs.putUChar("ri", idx);
  s_prefs.end();
  xSemaphoreGive(s_mtx);
  // OSD de fin
  for (uint8_t i = 0; i < s_cfg.nPilots; i++) {
    uint32_t b = 0; bool hb = s_core.best(i, &b);
    char o[96]; rcOsdEnd(o, sizeof(o), s_cfg.s.track, s_cfg.raceNum, hb, b);
    osdTo(i, o, false);
  }
  if (completed && s_core.winner >= 0) out("RC,F,%d\n", s_core.winner);
  out("RC,A,STOP,%u,%lu\n", s_cfg.raceNum, (unsigned long)dur);
}

static void onPass(uint8_t slot, uint32_t t) {
  if (s_state != ST_RUNNING) return;
  RcEvent e = s_core.onPass(slot, t);
  if (e.type == RcEvent::HOLESHOT) {
    char o[48]; rcOsdHoleshot(o, sizeof(o), e.durMs); osdTo(slot, o, false);
    out("RC,H,%u,%lu\n", slot, (unsigned long)e.durMs);
  } else if (e.type == RcEvent::LAP) {
    char o[48]; rcOsdLap(o, sizeof(o), e.lapNo, e.durMs); osdTo(slot, o, false);
    out("RC,L,%u,%u,%lu\n", slot, e.lapNo, (unsigned long)e.durMs);
    if (e.finish) finishRace(true);
  }
}

static void raceTask(void *) {
  RcMsg m;
  for (;;) {
    if (xQueueReceive(s_q, &m, pdMS_TO_TICKS(10)) == pdTRUE) {
      switch (m.kind) {
        case M_PASS: onPass(m.slot, m.v); break;
        case M_START: startRace(); break;
        case M_VTX: onVtx((uint8_t)m.v); break;
        case M_STOP: if (s_state != ST_IDLE) finishRace(false); break;
        case M_DVR_ON:  if (s_cfg.autoMode) startRace(); break;
        case M_DVR_OFF: if (s_cfg.autoMode && s_state != ST_IDLE) finishRace(false); break;
      }
    }
    uint32_t now = millis();
    if (s_state == ST_STAGING) countdownTick(now);
    if (s_state == ST_STAGING && (int32_t)(now - s_goAt) >= 0) goRace();
    for (uint8_t i = 0; i < RC_SLOTS; i++)
      if (s_clearAt[i] && (int32_t)(now - s_clearAt[i]) >= 0) { s_clearAt[i] = 0; osdTo(i, "", true); }
    for (uint8_t i = 0; i < RC_SLOTS; i++)
      if (s_vtxOsdAt[i] && (int32_t)(now - s_vtxOsdAt[i]) >= 0) {
        s_vtxOsdAt[i] = 0;
        char o[32]; rcOsdChannel(o, sizeof(o), s_vtxIdx[i]); osdTo(i, o, false);
      }
    if (s_dirty && now - s_dirtyAt > RC_SAVE_DELAY_MS) cfgSaveNow();
    // Sans appli : les pilotes doivent être actifs, sinon la radio du timer n'écoute pas l'interrupteur DVR.
    if (s_bootPilotsAt && (int32_t)(now - s_bootPilotsAt) >= 0) {
      s_bootPilotsAt = 0;
      if (!c5LinkPilotsActive()) applyConfigPilots();
    }
  }
}

static void onPassCb(uint8_t slot, uint32_t t) { RcMsg m = { M_PASS, slot, t }; if (s_q) xQueueSend(s_q, &m, 0); }

void raceBegin() {
  s_mtx = xSemaphoreCreateMutex();
  s_q = xQueueCreate(48, sizeof(RcMsg));
  s_out = xQueueCreate(24, sizeof(RcLine));
  s_prefs.begin("race", true);
  size_t n = s_prefs.getBytes("cfg", &s_cfg, sizeof(s_cfg));
  s_prefs.end();
  if (n != sizeof(s_cfg) || s_cfg.magic != RC_CFG_MAGIC) cfgDefaults();
  s_cfg.autoMode = 1;                                // le S3 mène toujours la course ; l'appli vient par-dessus
  // Applique au moteur de détection ce que le S3 a mémorisé (l'appli le renvoie de toute façon à la connexion).
  c5LapSetSpan(s_cfg.spanDb);
  for (uint8_t i = 0; i < RC_SLOTS; i++)           // les slots non utilisés ne détectent rien (Entry 101, comme l'appli)
    c5LapSetThresholds(i, i < s_cfg.nPilots ? s_cfg.pilots[i].entry : 101, i < s_cfg.nPilots ? s_cfg.pilots[i].exit : 100);
  c5LinkSetPassListener(onPassCb);
  s_bootPilotsAt = millis() + RC_BOOT_PILOTS_MS;     // laisse le C5 démarrer
  xTaskCreatePinnedToCore(raceTask, "racectl", 8192, nullptr, 2, nullptr, 1);
}

// ── notes : l'appli change un réglage → le S3 le mémorise ───────────────
void raceNoteFreqs(const uint16_t f[8]) {
  if (!s_mtx) return;
  xSemaphoreTake(s_mtx, portMAX_DELAY);
  for (int i = 0; i < RC_SLOTS; i++) if (s_cfg.pilots[i].freq != f[i]) { s_cfg.pilots[i].freq = f[i]; cfgDirty(); }
  xSemaphoreGive(s_mtx);
}
void raceNoteThresholds(uint8_t slot, uint8_t e, uint8_t x) {
  if (!s_mtx || slot >= RC_SLOTS || e > 100) return;      // 101+ = slot sans détection : on ne le mémorise pas
  xSemaphoreTake(s_mtx, portMAX_DELAY);
  if (s_cfg.pilots[slot].entry != e || s_cfg.pilots[slot].exit != x) { s_cfg.pilots[slot].entry = e; s_cfg.pilots[slot].exit = x; cfgDirty(); }
  xSemaphoreGive(s_mtx);
}
void raceNoteSpan(float db) {
  if (!s_mtx) return;
  xSemaphoreTake(s_mtx, portMAX_DELAY);
  uint8_t v = (uint8_t)(db + 0.5f);
  if (s_cfg.spanDb != v) { s_cfg.spanDb = v; cfgDirty(); }
  xSemaphoreGive(s_mtx);
}
void raceNoteNoise(uint8_t slot, int v) {
  if (!s_mtx || slot >= RC_SLOTS) return;
  xSemaphoreTake(s_mtx, portMAX_DELAY);
  if (s_cfg.noiseX10[slot] != (uint16_t)v) { s_cfg.noiseX10[slot] = (uint16_t)v; cfgDirty(); }
  xSemaphoreGive(s_mtx);
}
void raceOnVtx(uint8_t index) { RcMsg m = { M_VTX, 0, index }; if (s_q) xQueueSend(s_q, &m, 0); }
void raceOnDvr(bool on) { RcMsg m = { (uint8_t)(on ? M_DVR_ON : M_DVR_OFF), 0, 0 }; if (s_q) xQueueSend(s_q, &m, 0); }

// ── sorties vers l'appli ─────────────────────────────────────────────
// Résultats : lus dans la flash par petits paquets, pour ne pas saturer le lien.
static struct { bool active; uint8_t rec; uint8_t phase; uint8_t pilot; uint8_t off; RcRecord r; uint8_t order[2]; uint8_t nrec; } s_res;

static bool loadRecord(uint8_t idx, RcRecord *r) {
  char key[4]; snprintf(key, sizeof(key), "r%u", idx);
  s_prefs.begin("race", true);
  size_t n = s_prefs.getBytes(key, r, sizeof(*r));
  s_prefs.end();
  return n == sizeof(*r) && r->magic == RC_RECORD_MAGIC;
}

static void resultsStep() {
  if (!s_res.active) return;
  for (int budget = 0; budget < 6; budget++) {
    if (s_res.phase == 0) {                                   // charge l'enregistrement k (le plus récent d'abord)
      if (s_res.rec >= 2) { IO.println("RC,REND"); s_res.active = false; return; }
      xSemaphoreTake(s_mtx, portMAX_DELAY);
      s_prefs.begin("race", true); uint8_t newest = s_prefs.getUChar("ri", 1); s_prefs.end();
      uint8_t idx = s_res.rec == 0 ? newest : (newest ^ 1);
      bool okRec = loadRecord(idx, &s_res.r);
      xSemaphoreGive(s_mtx);
      if (!okRec) { s_res.rec++; continue; }
      const RcRecord &r = s_res.r;
      IO.printf("RC,R,%u,%u,%lu,%lu,%u,%u,%lu,%lu,%u,%u,%u,%s\n", s_res.rec, r.raceNum, (unsigned long)r.epoch, (unsigned long)r.durationMs,
                r.s.mode, r.s.laps, (unsigned long)r.s.minHoleshotMs, (unsigned long)r.s.minLapMs, r.nPilots, r.spanDb, r.noiseX10, r.s.track);
      s_res.phase = 1; s_res.pilot = 0; s_res.off = 0;
    } else if (s_res.phase == 1) {                            // un pilote : en-tête puis passages bruts
      const RcRecord &r = s_res.r;
      if (s_res.pilot >= r.nPilots) { s_res.rec++; s_res.phase = 0; continue; }
      const RcRecordPilot &p = r.pilot[s_res.pilot];
      if (s_res.off == 0) IO.printf("RC,P,%u,%u,%u,%u,%u,%u,%s\n", s_res.rec, s_res.pilot, p.freq, p.entry, p.exit, p.nRaw, p.name);
      if (s_res.off < p.nRaw) {
        char line[160]; int n = snprintf(line, sizeof(line), "RC,Q,%u,%u,%u", s_res.rec, s_res.pilot, s_res.off);
        uint8_t k = 0;
        for (; k < 12 && s_res.off + k < p.nRaw; k++) n += snprintf(line + n, sizeof(line) - n, ",%lu", (unsigned long)p.raw[s_res.off + k]);
        IO.println(line);
        s_res.off += k;
        if (s_res.off >= p.nRaw) { s_res.pilot++; s_res.off = 0; }
      } else { s_res.pilot++; s_res.off = 0; }
    }
  }
}

void racePoll() {
  if (s_out) { RcLine l; while (xQueueReceive(s_out, &l, 0) == pdTRUE) IO.print(l.s); }
  resultsStep();
}

// ── commandes ────────────────────────────────────────────────────────
static const char *nextField(const char *p) { const char *q = strchr(p, '|'); return q ? q + 1 : nullptr; }
static void copyField(char *dst, size_t cap, const char *p) {
  const char *q = strchr(p, '|'); size_t n = q ? (size_t)(q - p) : strlen(p);
  if (n >= cap) n = cap - 1;
  memcpy(dst, p, n); dst[n] = 0;
}

bool raceHandleCommand(const char *cmd) {
  if (strncmp(cmd, "RACE:", 5) != 0) return false;
  const char *c = cmd + 5;
  s_bootPilotsAt = 0;   // l'appli est là : c'est elle qui choisit entre pilotes et balayage
  if (strncmp(c, "N:", 2) == 0) {
    int n = atoi(c + 2); if (n < 1) n = 1; if (n > RC_SLOTS) n = RC_SLOTS;
    xSemaphoreTake(s_mtx, portMAX_DELAY); if (s_cfg.nPilots != n) { s_cfg.nPilots = (uint8_t)n; cfgDirty(); } xSemaphoreGive(s_mtx);
  } else if (strncmp(c, "PILOT:", 6) == 0) {
    const char *p = c + 6; int slot = atoi(p);
    if (slot < 0 || slot >= RC_SLOTS) return true;
    RcPilotCfg pc;
    xSemaphoreTake(s_mtx, portMAX_DELAY); pc = s_cfg.pilots[slot]; xSemaphoreGive(s_mtx);
    const char *f = nextField(p);
    if (f) { pc.freq = (uint16_t)atoi(f); f = nextField(f); }
    if (f) { pc.entry = (uint8_t)atoi(f); f = nextField(f); }
    if (f) { pc.exit = (uint8_t)atoi(f); f = nextField(f); }
    if (f) { pc.osd = (uint8_t)atoi(f); f = nextField(f); }
    if (f) { copyField(pc.name, sizeof(pc.name), f); f = nextField(f); }
    if (f) copyField(pc.phrase, sizeof(pc.phrase), f); else pc.phrase[0] = 0;
    xSemaphoreTake(s_mtx, portMAX_DELAY); s_cfg.pilots[slot] = pc; cfgDirty(); xSemaphoreGive(s_mtx);
    c5LapSetThresholds((uint8_t)slot, pc.entry, pc.exit);
  } else if (strncmp(c, "SET:", 4) == 0) {
    const char *p = c + 4; RcSettings st;
    xSemaphoreTake(s_mtx, portMAX_DELAY); st = s_cfg.s; xSemaphoreGive(s_mtx);
    st.mode = atoi(p) ? 1 : 0;
    const char *f = nextField(p);
    if (f) { st.laps = (uint8_t)atoi(f); if (st.laps < 1) st.laps = 1; f = nextField(f); }
    if (f) { st.minHoleshotMs = (uint32_t)atol(f); f = nextField(f); }
    if (f) { st.minLapMs = (uint32_t)atol(f); f = nextField(f); }
    if (f) copyField(st.track, sizeof(st.track), f); else st.track[0] = 0;
    xSemaphoreTake(s_mtx, portMAX_DELAY); s_cfg.s = st; cfgDirty(); xSemaphoreGive(s_mtx);
  } else if (strncmp(c, "AUTO:", 5) == 0) {
    // Ancienne option, encore envoyée par l'appli : le S3 mène toujours la course.
  } else if (strncmp(c, "TIME:", 5) == 0) {
    s_epochBase = (uint32_t)strtoul(c + 5, nullptr, 10); s_epochAtMs = millis();
  } else if (strcmp(c, "START") == 0) {
    RcMsg m = { M_START, 0, 0 }; xQueueSend(s_q, &m, 0);
  } else if (strcmp(c, "STOP") == 0) {
    RcMsg m = { M_STOP, 0, 0 }; xQueueSend(s_q, &m, 0);
  } else if (strcmp(c, "STATE?") == 0) {
    IO.printf("RC,T,%d,%u,%u,%u\n", (int)s_state, s_cfg.raceNum, s_cfg.autoMode, s_cfg.nPilots);
  } else if (strcmp(c, "CFG?") == 0) {
    RcCfg cc; xSemaphoreTake(s_mtx, portMAX_DELAY); cc = s_cfg; xSemaphoreGive(s_mtx);
    IO.printf("RC,C,S,%u,%u,%lu,%lu,%u,%u,%s\n", cc.s.mode, cc.s.laps, (unsigned long)cc.s.minHoleshotMs, (unsigned long)cc.s.minLapMs,
              cc.nPilots, cc.autoMode, cc.s.track);
    for (int i = 0; i < cc.nPilots; i++)
      IO.printf("RC,C,P,%d,%u,%u,%u,%u,%u,%s\n", i, cc.pilots[i].freq, cc.pilots[i].entry, cc.pilots[i].exit, cc.pilots[i].osd,
                (unsigned)strlen(cc.pilots[i].phrase), cc.pilots[i].name);
    IO.println("RC,C,END");
  } else if (strncmp(c, "DEL:", 4) == 0) {
    // L'appli a bien récupéré cette course : on la libère (le S3 ne garde que celles qu'elle n'a pas encore).
    unsigned num = (unsigned)atoi(c + 4); bool found = false;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    for (uint8_t idx = 0; idx < 2; idx++) {
      RcRecord r;
      if (!loadRecord(idx, &r) || r.raceNum != num) continue;
      char key[4]; snprintf(key, sizeof(key), "r%u", idx);
      s_prefs.begin("race", false);
      s_prefs.remove(key);
      // la prochaine course écrit à (ri+1) : si on libère la plus récente, il faut qu'elle prenne cette place
      // et pas celle de l'autre, qu'on garde.
      if (s_prefs.getUChar("ri", 1) == idx) s_prefs.putUChar("ri", idx ^ 1);
      s_prefs.end();
      found = true;
    }
    xSemaphoreGive(s_mtx);
    IO.printf("RC,A,DEL,%u,%u\n", num, found ? 1 : 0);
  } else if (strcmp(c, "RESULTS?") == 0) {
    memset(&s_res, 0, sizeof(s_res)); s_res.active = true;
  } else {
    IO.println("RC,A,ERR,CMD");
  }
  return true;
}
