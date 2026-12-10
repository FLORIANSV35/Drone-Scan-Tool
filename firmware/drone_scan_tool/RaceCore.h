// Logique de course du Laptimer, côté S3 : à partir des passages bruts détectés par LapEngine, applique les règles
// (hole shot, temps minimum d'un tour, fin en mode Race), tient le classement et fabrique les messages d'OSD.
// Mêmes règles que l'appli web (voir « Du passage au temps » dans le schéma docs/laptimer-schema.html) :
//   - le 1er passage compté est le HOLE SHOT (bip → 1er passage) : il doit arriver au moins « minHoleshot » après le bip ;
//   - chaque passage suivant termine un tour s'il est au moins « minLap » après le précédent compté ;
//   - en mode Race, la course s'arrête quand un pilote a fait N tours (le hole shot n'en fait pas partie).
//
// C++ pur, sans dépendance Arduino : testé sur PC (tests/racecore_test.cpp).
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>

#define RC_SLOTS 8
#define RC_MAXP  60            // passages gardés par pilote (stockage compact en flash)

struct RcPilotCfg {
  char     name[25];           // nom affiché / annoncé
  char     phrase[65];         // bind phrase des lunettes (vide = pas d'OSD)
  uint16_t freq;               // MHz (0 = slot éteint)
  uint8_t  entry, exit;        // seuils de détection (échelle 0..100)
  uint8_t  osd;                // 1 = envoyer l'OSD à ce pilote
};

struct RcSettings {
  uint8_t  mode;               // 0 practice, 1 race
  uint8_t  laps;               // nombre de tours pour finir (mode Race)
  uint32_t minHoleshotMs;      // temps minimum bip → 1er passage
  uint32_t minLapMs;           // temps minimum d'un tour
  char     track[25];          // nom du track (préfixe des messages d'OSD)
};

struct RcPilotState {
  uint16_t nRaw;               // passages bruts reçus (tronqué à RC_MAXP)
  uint32_t raw[RC_MAXP];       // instants (ms depuis le bip)
  uint16_t nCross;             // passages comptés (le 1er est le hole shot)
  uint32_t cross[RC_MAXP];
};

struct RcEvent {
  enum Type : uint8_t { NONE, HOLESHOT, LAP } type;
  uint8_t  slot;
  uint16_t lapNo;              // numéro du tour (à partir de 1)
  uint32_t durMs;              // durée du tour, ou hole shot
  uint32_t tMs;                // instant du passage
  bool     finish;             // ce passage termine la course (mode Race)
};

class RaceCore {
public:
  RcSettings   s;
  RcPilotState p[RC_SLOTS];
  uint8_t      nPilots = 0;
  bool         finished = false;
  int8_t       winner = -1;
  uint32_t     finishT = 0;

  void begin(const RcSettings &settings, uint8_t pilots) {
    s = settings; nPilots = pilots > RC_SLOTS ? RC_SLOTS : pilots;
    memset(p, 0, sizeof(p)); finished = false; winner = -1; finishT = 0;
  }

  // Un passage détecté par le S3 sur ce slot, à tMs ms du bip. Renvoie ce qu'il devient.
  RcEvent onPass(uint8_t slot, uint32_t tMs) {
    RcEvent ev = { RcEvent::NONE, slot, 0, 0, tMs, false };
    if (slot >= nPilots || finished) return ev;
    RcPilotState &q = p[slot];
    if (q.nRaw < RC_MAXP) q.raw[q.nRaw++] = tMs;
    if (q.nCross >= RC_MAXP) return ev;
    if (q.nCross == 0) {
      if (tMs < s.minHoleshotMs) return ev;
      q.cross[q.nCross++] = tMs;
      ev.type = RcEvent::HOLESHOT; ev.durMs = tMs;
      return ev;
    }
    uint32_t dur = tMs - q.cross[q.nCross - 1];
    if (dur < s.minLapMs) return ev;
    q.cross[q.nCross++] = tMs;
    ev.type = RcEvent::LAP; ev.lapNo = (uint16_t)(q.nCross - 1); ev.durMs = dur;
    if (s.mode == 1 && ev.lapNo >= s.laps) { finished = true; winner = (int8_t)slot; finishT = tMs; ev.finish = true; }
    return ev;
  }

  bool     hasHoleshot(uint8_t i) const { return i < RC_SLOTS && p[i].nCross >= 1; }
  uint32_t holeshot(uint8_t i) const { return hasHoleshot(i) ? p[i].cross[0] : 0; }
  uint16_t nLaps(uint8_t i) const { return (i < RC_SLOTS && p[i].nCross > 1) ? (uint16_t)(p[i].nCross - 1) : 0; }
  uint32_t lapMs(uint8_t i, uint16_t k) const { return p[i].cross[k + 1] - p[i].cross[k]; }   // k : 0 = tour 1
  bool     best(uint8_t i, uint32_t *ms) const {
    bool any = false; uint32_t b = 0;
    for (uint16_t k = 0; k < nLaps(i); k++) { uint32_t d = lapMs(i, k); if (!any || d < b) { b = d; any = true; } }
    if (any) *ms = b;
    return any;
  }
  // Classement : plus de passages comptés devant ; à égalité, le dernier passage le plus tôt. 0 = pas de rang
  // (aucun passage compté). Même règle que l'appli.
  uint8_t rank(uint8_t i) const {
    if (i >= nPilots || p[i].nCross == 0) return 0;
    uint8_t r = 1;
    for (uint8_t j = 0; j < nPilots; j++) {
      if (j == i || p[j].nCross == 0) continue;
      uint32_t ti = p[i].cross[p[i].nCross - 1], tj = p[j].cross[p[j].nCross - 1];
      if (p[j].nCross > p[i].nCross || (p[j].nCross == p[i].nCross && tj < ti)) r++;
    }
    return r;
  }
};

// ── Textes d'OSD ─────────────────────────────────────────────────────────────
// La police OSD HDZero n'a pas tous les caractères : majuscules sans accents, seulement lettres, chiffres, espace,
// « . : - ». Même nettoyage que ltSendOSD() de l'appli. Les lignes sont séparées par '~'.
inline void rcSanitize(const char *in, char *out, size_t cap) {
  static const struct { const char *u; char c; } MAP[] = {
    {"à",'A'},{"â",'A'},{"ä",'A'},{"á",'A'},{"é",'E'},{"è",'E'},{"ê",'E'},{"ë",'E'},{"î",'I'},{"ï",'I'},{"í",'I'},
    {"ô",'O'},{"ö",'O'},{"ó",'O'},{"ù",'U'},{"û",'U'},{"ü",'U'},{"ú",'U'},{"ç",'C'},{"ñ",'N'},
    {"À",'A'},{"Â",'A'},{"É",'E'},{"È",'E'},{"Ê",'E'},{"Î",'I'},{"Ô",'O'},{"Ù",'U'},{"Û",'U'},{"Ç",'C'} };
  size_t o = 0;
  for (size_t i = 0; in[i] && o + 1 < cap;) {
    unsigned char c = (unsigned char)in[i];
    if (c == '~') { out[o++] = '~'; i++; continue; }          // séparateur de lignes conservé
    if (c >= 0x80) {                                           // lettre accentuée UTF-8 courante, sinon espace
      char rep = ' '; size_t len = (c >= 0xF0) ? 4 : (c >= 0xE0) ? 3 : 2;
      for (size_t m = 0; m < sizeof(MAP) / sizeof(MAP[0]); m++)
        if (strncmp(in + i, MAP[m].u, strlen(MAP[m].u)) == 0) { rep = MAP[m].c; len = strlen(MAP[m].u); break; }
      out[o++] = rep; i += len; continue;
    }
    if (c >= 'a' && c <= 'z') c = (unsigned char)(c - 'a' + 'A');
    bool ok = (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == ' ' || c == '.' || c == ':' || c == '-';
    out[o++] = ok ? (char)c : ' ';
    i++;
  }
  out[o] = 0;
  // Espaces de début et de fin retirés ligne par ligne (comme .trim() côté appli).
  char tmp[256]; size_t t = 0;
  for (size_t i = 0; out[i] && t + 1 < sizeof(tmp);) {
    size_t j = i; while (out[j] && out[j] != '~') j++;
    size_t b = i, e = j;
    while (b < e && out[b] == ' ') b++;
    while (e > b && out[e - 1] == ' ') e--;
    for (size_t k = b; k < e && t + 1 < sizeof(tmp); k++) tmp[t++] = out[k];
    if (out[j] == '~') { if (t + 1 < sizeof(tmp)) tmp[t++] = '~'; j++; }
    i = j;
  }
  tmp[t] = 0;
  strncpy(out, tmp, cap - 1); out[cap - 1] = 0;
}

inline void rcTimeStr(uint32_t ms, char *out, size_t cap) { snprintf(out, cap, "%lu.%02lu", (unsigned long)(ms / 1000), (unsigned long)((ms % 1000) / 10)); }

// « <TRACK>  RACE n » (le track est tronqué à 24 caractères ; sans track : « RACE n »)
inline void rcOsdAnnounce(char *out, size_t cap, const char *track, unsigned raceNum) {
  if (track && track[0]) snprintf(out, cap, "%.24s  RACE %u", track, raceNum); else snprintf(out, cap, "RACE %u", raceNum);
}
inline void rcOsdHoleshot(char *out, size_t cap, uint32_t ms) { char t[16]; rcTimeStr(ms, t, sizeof(t)); snprintf(out, cap, "HOLE SHOT  %s", t); }
inline void rcOsdLap(char *out, size_t cap, unsigned n, uint32_t ms) { char t[16]; rcTimeStr(ms, t, sizeof(t)); snprintf(out, cap, "TOUR %u  %s", n, t); }
inline void rcOsdEnd(char *out, size_t cap, const char *track, unsigned raceNum, bool hasBest, uint32_t bestMs) {
  char a[64]; rcOsdAnnounce(a, sizeof(a), track, raceNum);
  if (hasBest) { char t[16]; rcTimeStr(bestMs, t, sizeof(t)); snprintf(out, cap, "%s  MEILLEUR %s", a, t); }
  else snprintf(out, cap, "%s  FIN", a);
}

// ── Canal VTx envoyé par la radio ─────────────────────────────────────────────
// Table standard à 48 canaux (bandes A, B, E, F, R, L), celle des radios ELRS. 0 = bande non gérée (L).
inline uint16_t rcVtxFreq(unsigned idx) {
  static const uint16_t t[5][8] = {
    {5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725},   // A
    {5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866},   // B
    {5705, 5685, 5665, 5645, 5885, 5905, 5925, 5945},   // E
    {5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880},   // F
    {5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917},   // R
  };
  return idx < 40 ? t[idx / 8][idx % 8] : 0;
}
inline void rcOsdChannel(char *out, size_t cap, unsigned idx) { snprintf(out, cap, "TIMER SET TO %c%u", "ABEFRL"[(idx / 8) % 6], idx % 8 + 1); }

// ── Résultat d'une course, gardé dans la flash (les 2 dernières) ─────────────
// Les passages bruts suffisent à tout recalculer (règles, temps minimums, passages retirés) : on ne stocke que ça
// et la configuration de la course. Format fixe, relu tel quel (même firmware).
#define RC_RECORD_MAGIC 0x52433031u   // "RC01"
struct RcRecordPilot {
  char     name[25];
  uint16_t freq;
  uint8_t  entry, exit;
  uint16_t nRaw;
  uint32_t raw[RC_MAXP];
};
struct RcRecord {
  uint32_t   magic;
  uint16_t   raceNum;
  uint32_t   epoch;              // heure de la course (secondes Unix, 0 si inconnue)
  uint32_t   durationMs;
  RcSettings s;
  uint8_t    nPilots;
  uint8_t    spanDb;
  uint16_t   noiseX10;           // bruit de fond figé (dixièmes de comptes), 0 = automatique
  RcRecordPilot pilot[RC_SLOTS];
};

// Rejoue les passages bruts d'un enregistrement avec ses réglages : même résultat que pendant la course.
inline void rcReplay(const RcRecord &r, RaceCore &core) {
  core.begin(r.s, r.nPilots);
  // dans l'ordre du temps, tous pilotes confondus (la fin de course en mode Race dépend de l'ordre)
  uint16_t idx[RC_SLOTS] = {0};
  for (;;) {
    int best = -1; uint32_t bt = 0;
    for (uint8_t i = 0; i < r.nPilots; i++)
      if (idx[i] < r.pilot[i].nRaw && (best < 0 || r.pilot[i].raw[idx[i]] < bt)) { best = i; bt = r.pilot[i].raw[idx[i]]; }
    if (best < 0) break;
    core.onPass((uint8_t)best, bt);
    idx[best]++;
  }
}
