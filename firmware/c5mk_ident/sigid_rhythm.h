// SPDX-License-Identifier: CC-BY-NC-SA-4.0
// Copie pour C5MK de ../c5_sigid/sigid_rhythm.h, réglée sur ce récepteur (voir README.md).
// Type d'un signal 5,8 GHz (analogique / HDZero / DJI) à partir de son rythme dans le temps.
// C pur, sans dépendance ESP-IDF : testé sur PC (../tests/c5_rhythm_test.c).
//
// Entrées : l'enveloppe (puissance moyenne toutes les ~25 µs pendant ~40 ms), la variation d'amplitude échantillon
// par échantillon, le niveau reçu et le nombre de lignes vidéo analogiques trouvées par le démodulateur.
// Règles :
//   1. rien au-dessus de RHY_MIN_DBM                                   → pas de signal
//   2. des lignes vidéo trouvées                                       → analogique
//   3. un motif émission/silence qui se répète toutes les 2,5 ms       → DJI (O4)
//      ou toutes les 10 ms                                             → DJI (O3)
//   4. émission continue, amplitude qui varie comme du bruit (OFDM)    → HDZero probable
//   5. émission continue, amplitude constante (FM)                     → analogique probable (synchro non trouvée)
//   6. sinon (salves sans rythme : Wi-Fi…)                             → autre
// La trame de 2,5 ms du DJI est une mesure publiée par FPVDesktopWiFiReceiver / fpvDROID (aucun code repris).
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define RHY_MIN_DBM        (-80)   // en dessous : bruit seul (mesuré vers -95 sans émetteur)
#define RHY_LEVEL_UNKNOWN  (-127)  // le récepteur n'a pas d'estimation (salves) : on juge sur l'enveloppe
#define RHY_MIN_HI         16      // sans niveau : il faut des salves nettes et au moins cette hauteur (bruit : jusqu'à 12)
#define RHY_MIN_LINES      10      // lignes vidéo par seconde (analogique mesuré : 34 à 38 ; HDZero : 0)
#define RHY_TDD_LO_US      2350
#define RHY_TDD_HI_US      2650
#define RHY_TDD_MIN_CORR   50      // % : le motif doit se répéter nettement
#define RHY_DJI_LO_US      2420    // période mesurée par C5MK sur un DJI réel (race et auto) : 2480 à 2520
#define RHY_DJI_HI_US      2560
#define RHY_DJI_MIN_CORR   20      // % : à cette période précise, un motif flou suffit (mode auto : 24 à 67)
#define RHY_CONT_DUTY      95      // % du temps en émission pour dire « continu »
#define RHY_OFDM_CV        70      // % : écart-type / moyenne de la puissance (bruit gaussien ≈ 100, FM ≈ 0..40)
#define RHY_FM_CV          55
#define RHY_OFDM_MAX_CV    175     // % : au-delà, ce sont des pics isolés, pas de l'OFDM (HDZero mesuré : 79 à 157)
#define RHY_RARE_HI        40      // enveloppe (0..255) sous laquelle on cherche des salves plus rares
#define RHY_FRAME_US       2500    // trame du DJI : il n'émet pas à chaque fois, mais toujours sur ce quadrillage
#define RHY_FRAME_TOL_US   120
#define RHY_FRAME_MIN_GAPS 3       // écarts à observer
#define RHY_FRAME_FIT_PCT  80      // part des écarts qui doivent tomber juste (au hasard : ~10 %)
#define RHY_SAME_FRAME_US  1000    // plus proches : deux morceaux de la même émission
#define RHY_O3_LO_US       9900    // DJI O3 (40 MHz) : deux salves qui reviennent toutes les 10 ms
#define RHY_O3_HI_US       10100
#define RHY_O3_MIN_CORR    40      // %
#define RHY_O3_SMOOTH      5       // O3 en pleine vidéo : salves hachées, on lisse sur 5 points (250 µs)
#define RHY_O3_SM_MIN_CORR 20      // % après lissage (80 mesures réelles sur 80 au-dessus)
#define RHY_O3_SM_CONTRAST 15      // % de plus qu'aux périodes voisines (8 à 12 ms)
#define RHY_MAX_POINTS     2048
#define RHY_MAX_CLIP       30      // % d'échantillons saturés au-delà duquel l'amplitude ne veut plus rien dire

typedef struct {
    unsigned lo, hi;          // niveaux bas (5 %) et haut (95 %) de l'enveloppe
    bool     bursty;          // de vrais silences (au moins 6 dB entre bas et haut)
    unsigned duty_pct;        // part du temps en émission
    unsigned period_us;       // période du motif (0 : aucune entre 1 et 4 ms)
    unsigned corr_pct;        // netteté de la répétition
    bool     framed;          // les écarts entre salves sont des multiples de la trame DJI
    unsigned corr10_pct;      // netteté d'une répétition toutes les 10 ms
    unsigned smooth10_pct;    // idem après lissage ; 0 si les périodes voisines font presque aussi bien
} rhythm_t;

typedef enum { SIG_NONE, SIG_ANALOG, SIG_ANALOG_WEAK, SIG_HDZERO, SIG_DJI, SIG_OTHER, SIG_TOO_STRONG } sig_kind_t;

// Vrai si les débuts de salves tombent sur un quadrillage de 2,5 ms.
static inline bool rhythm_framed(const uint8_t *env, unsigned n, unsigned dt_ns, unsigned thr)
{
    unsigned gaps = 0, fit = 0;
    uint32_t last = 0;
    bool seen = false;
    for (unsigned i = 0; i < n; i++) {
        if (env[i] <= thr || (i && env[i - 1] > thr)) continue;      // seulement les débuts de salve
        const uint32_t t = (uint32_t)((uint64_t)i * dt_ns / 1000u);
        if (seen) {
            const uint32_t gap = t - last;
            if (gap < RHY_SAME_FRAME_US) continue;
            const uint32_t off = gap % RHY_FRAME_US;
            gaps++;
            fit += off <= RHY_FRAME_TOL_US || off >= RHY_FRAME_US - RHY_FRAME_TOL_US;
        }
        last = t;
        seen = true;
    }
    return gaps >= RHY_FRAME_MIN_GAPS && fit * 100u >= gaps * RHY_FRAME_FIT_PCT;
}

// Ressemblance (en %) du motif avec lui-même décalé de lag points ; on : part du temps en émission.
static inline float rhythm_corr(const uint8_t *v, unsigned n, unsigned thr, float on, unsigned lag)
{
    unsigned both = 0;
    for (unsigned i = 0; i + lag < n; i++) both += (v[i] > thr) && (v[i + lag] > thr);
    const float var = on * (1.0f - on);
    return var > 0.001f ? 100.0f * ((float)both / (float)(n - lag) - on * on) / var : 0.0f;
}

// Répétition à 10 ms de l'enveloppe lissée.
static inline unsigned rhythm_smooth10(const uint8_t *env, unsigned n, unsigned dt_ns)
{
    static uint8_t sm[RHY_MAX_POINTS];
    if (n > RHY_MAX_POINTS || 12000000u / dt_ns >= n / 2u) return 0;
    unsigned hist[256] = {0};
    for (unsigned i = 0; i < n; i++) {
        const unsigned from = i >= RHY_O3_SMOOTH / 2 ? i - RHY_O3_SMOOTH / 2 : 0;
        const unsigned to = i + RHY_O3_SMOOTH / 2 < n ? i + RHY_O3_SMOOTH / 2 : n - 1;
        unsigned sum = 0;
        for (unsigned j = from; j <= to; j++) sum += env[j];
        sm[i] = (uint8_t)(sum / (to - from + 1));
        hist[sm[i]]++;
    }
    unsigned seen = 0, lo = 0, hi = 0;
    for (; lo < 255 && (seen += hist[lo]) * 20u < n; lo++) {}
    seen = 0;
    for (; hi < 255 && (seen += hist[hi]) * 20u < n * 19u; hi++) {}
    if (hi < 4u * lo + 4u) return 0;
    const unsigned thr = (lo + hi) / 2u;
    unsigned count = 0;
    for (unsigned i = 0; i < n; i++) count += sm[i] > thr;
    const float on = (float)count / (float)n;
    float at10 = 0.0f, around = 0.0f;
    for (unsigned lag = RHY_O3_LO_US * 1000u / dt_ns; lag <= RHY_O3_HI_US * 1000u / dt_ns; lag++) {
        const float c = rhythm_corr(sm, n, thr, on, lag);
        if (c > at10) at10 = c;
    }
    static const unsigned near_us[] = {8000, 8500, 9000, 11000, 11500, 12000};
    for (unsigned k = 0; k < sizeof near_us / sizeof near_us[0]; k++) {
        const float c = rhythm_corr(sm, n, thr, on, near_us[k] * 1000u / dt_ns);
        if (c > around) around = c;
    }
    return at10 - around >= RHY_O3_SM_CONTRAST ? (unsigned)(at10 + 0.5f) : 0u;
}

static inline rhythm_t rhythm_measure(const uint8_t *env, unsigned n, unsigned dt_ns)
{
    rhythm_t r = {0, 0, false, 100, 0, 0, false, 0, 0};
    if (!n || !dt_ns) return r;
    unsigned hist[256] = {0};
    for (unsigned i = 0; i < n; i++) hist[env[i]]++;
    unsigned seen = 0, v = 0;
    for (; v < 255 && (seen += hist[v]) * 20u < n; v++) {}
    r.lo = v;
    seen = 0;
    for (v = 0; v < 255 && (seen += hist[v]) * 20u < n * 19u; v++) {}
    r.hi = v;
    r.bursty = r.hi >= 4u * r.lo + 4u;
    if (r.hi < RHY_RARE_HI) {
        // Salves très rares (DJI en mode auto : 5 % du temps ou moins) : les 5 % les plus forts ne les voient
        // pas. On regarde les 2 % les plus forts, qui doivent alors dépasser très nettement le fond.
        seen = 0;
        for (v = 0; v < 255 && (seen += hist[v]) * 50u < n * 49u; v++) {}
        if (v >= 8u * r.lo + RHY_RARE_HI) { r.hi = v; r.bursty = true; }
    }
    if (!r.bursty) return r;
    if (r.hi >= RHY_RARE_HI) r.smooth10_pct = rhythm_smooth10(env, n, dt_ns);
    const unsigned thr = (r.lo + r.hi) / 2u;
    if (r.hi >= RHY_RARE_HI) r.framed = rhythm_framed(env, n, dt_ns, thr);
    unsigned on = 0;
    for (unsigned i = 0; i < n; i++) on += env[i] > thr;
    r.duty_pct = on * 100u / n;
    const float m = (float)on / (float)n, var = m * (1.0f - m);
    if (var <= 0.001f) return r;
    if (r.hi >= RHY_RARE_HI) {
        for (unsigned lag = RHY_O3_LO_US * 1000u / dt_ns; lag <= RHY_O3_HI_US * 1000u / dt_ns && lag < n / 2u; lag++) {
            unsigned both = 0;
            for (unsigned i = 0; i + lag < n; i++) both += (env[i] > thr) && (env[i + lag] > thr);
            const float c = ((float)both / (float)(n - lag) - m * m) / var;
            if (c * 100.0f > (float)r.corr10_pct) r.corr10_pct = (unsigned)(c * 100.0f + 0.5f);
        }
    }
    unsigned lag_lo = 1000000u / dt_ns, lag_hi = 4000000u / dt_ns;
    if (lag_hi >= n / 2u) lag_hi = n / 2u;
    // Autocorrélation du motif ; on garde le plus court décalage qui fait presque aussi bien que le meilleur.
    float best = 0.0f;
    for (int pass = 0; pass < 2; pass++) {
        for (unsigned lag = lag_lo; lag <= lag_hi; lag++) {
            unsigned both = 0;
            for (unsigned i = 0; i + lag < n; i++) both += (env[i] > thr) && (env[i + lag] > thr);
            const float c = ((float)both / (float)(n - lag) - m * m) / var;
            if (pass == 0) { if (c > best) best = c; continue; }
            if (c >= 0.92f * best) {
                // remonte jusqu'au sommet local
                float top = c; unsigned at = lag;
                for (unsigned l2 = lag + 1; l2 <= lag_hi; l2++) {
                    unsigned b2 = 0;
                    for (unsigned i = 0; i + l2 < n; i++) b2 += (env[i] > thr) && (env[i + l2] > thr);
                    const float c2 = ((float)b2 / (float)(n - l2) - m * m) / var;
                    if (c2 <= top) break;
                    top = c2; at = l2;
                }
                r.period_us = (unsigned)(((uint64_t)at * dt_ns + 500u) / 1000u);
                r.corr_pct = top > 0.0f ? (unsigned)(top * 100.0f + 0.5f) : 0u;
                return r;
            }
        }
        if (best < 0.2f) break;
    }
    return r;
}

// cv_pct : écart-type / moyenne de la puissance, en % ; clip_pct : % d'échantillons saturés.
static inline sig_kind_t sig_classify(const rhythm_t *r, int level_dbm, unsigned video_lines,
                                      unsigned cv_pct, unsigned clip_pct)
{
    const bool tdd = r->framed
                  // plus net à 10 ms qu'à une période courte, sinon ce n'est qu'un multiple (3 x 3,4 ms ≈ 10 ms)
                  || (r->corr10_pct >= RHY_O3_MIN_CORR && r->corr10_pct > r->corr_pct)
                  || (r->smooth10_pct >= RHY_O3_SM_MIN_CORR && r->smooth10_pct > r->corr_pct)
                  || (r->period_us >= RHY_TDD_LO_US && r->period_us <= RHY_TDD_HI_US && r->corr_pct >= RHY_TDD_MIN_CORR)
                  || (r->period_us >= RHY_DJI_LO_US && r->period_us <= RHY_DJI_HI_US && r->corr_pct >= RHY_DJI_MIN_CORR);
    const bool clear_bursts = r->bursty && r->hi >= RHY_MIN_HI;
    // DJI se juge avant le niveau : avec des salves courtes, le récepteur mesure surtout les silences.
    if (tdd && clear_bursts && video_lines < RHY_MIN_LINES) return SIG_DJI;
    if (level_dbm == RHY_LEVEL_UNKNOWN ? !clear_bursts : level_dbm < RHY_MIN_DBM) return SIG_NONE;
    if (video_lines >= RHY_MIN_LINES) return SIG_ANALOG;
    if (tdd) return SIG_DJI;
    if (r->bursty && r->duty_pct < RHY_CONT_DUTY) return SIG_OTHER;
    if (clip_pct > RHY_MAX_CLIP) return SIG_TOO_STRONG;
    if (cv_pct > RHY_OFDM_MAX_CV) return SIG_OTHER;
    if (cv_pct >= RHY_OFDM_CV) return SIG_HDZERO;
    if (cv_pct <= RHY_FM_CV) return SIG_ANALOG_WEAK;
    return SIG_OTHER;
}

static inline const char *sig_name(sig_kind_t k)
{
    switch (k) {
    case SIG_NONE:        return "NONE";
    case SIG_ANALOG:      return "ANALOG";
    case SIG_ANALOG_WEAK: return "ANALOG?";
    case SIG_HDZERO:      return "HDZERO";
    case SIG_DJI:         return "DJI";
    case SIG_TOO_STRONG:  return "TOO_STRONG";
    default:              return "OTHER";
    }
}
