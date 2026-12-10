// SPDX-License-Identifier: GPL-3.0-only
// Balayage des canaux : vote par canal, puis regroupement en une ligne par émetteur.
// Un émetteur déborde sur les canaux voisins (un DJI en mode auto répond sur une dizaine de canaux).
// C pur, testé sur PC (../tests/c5_scan_test.c).
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "sigid_rhythm.h"

#define SCAN_SHOTS        5    // mesures par canal occupé
#define SCAN_MIN_VOTES    3    // dont autant d'accord pour retenir le canal
#define SCAN_GAP_MHZ      25   // deux canaux du même type plus proches que ça : même émetteur
#define SCAN_SPILL_RATIO  3    // un groupe 3 fois moins confirmé qu'un voisin d'un autre type est un débordement
#define SCAN_DJI_EDGE_MHZ 15   // un « HDZero » aussi près d'un DJI est le bord du DJI (salves noyées dans le bruit)
#define SCAN_MAX_FOUND    12

typedef struct {
    const char *name;          // « R2 »
    uint16_t freq;
    uint8_t kind, votes;
    int16_t level;             // dBm ; -1 : récepteur saturé ; -127 : inconnu
} scan_hit_t;

typedef struct {
    const char *name;          // canal le plus proche de l'émetteur
    uint16_t freq, lo, hi;     // fréquence estimée, premier et dernier canal où il répond
    uint8_t kind, channels;
    uint16_t votes;
} scan_found_t;

static inline uint8_t scan_family(uint8_t kind) { return kind == SIG_ANALOG_WEAK ? (uint8_t)SIG_ANALOG : kind; }

// count[type] : nombre de mesures de chaque type sur un canal. Vrai si un type d'émetteur l'emporte.
static inline bool scan_vote(const uint8_t *count, uint8_t *kind, uint8_t *votes)
{
    const uint8_t kinds[4] = { count[SIG_ANALOG] ? SIG_ANALOG : SIG_ANALOG_WEAK, SIG_HDZERO, SIG_DJI, SIG_TOO_STRONG };
    const unsigned n[4] = { (unsigned)count[SIG_ANALOG] + count[SIG_ANALOG_WEAK], count[SIG_HDZERO], count[SIG_DJI],
                            count[SIG_TOO_STRONG] };
    unsigned best = 0;
    for (unsigned i = 1; i < 4; i++) if (n[i] > n[best]) best = i;
    *kind = kinds[best];
    *votes = (uint8_t)n[best];
    return n[best] >= SCAN_MIN_VOTES;
}

// Regroupe les canaux retenus (hits est trié sur place par fréquence). Renvoie le nombre d'émetteurs.
static inline unsigned scan_group(scan_hit_t *hits, unsigned n, scan_found_t *out)
{
    for (unsigned i = 1; i < n; i++) {
        const scan_hit_t h = hits[i];
        unsigned j = i;
        for (; j && hits[j - 1].freq > h.freq; j--) hits[j] = hits[j - 1];
        hits[j] = h;
    }
    static const uint8_t families[4] = { SIG_ANALOG, SIG_HDZERO, SIG_DJI, SIG_TOO_STRONG };
    unsigned found = 0;
    for (unsigned f = 0; f < 4; f++) {
        for (unsigned i = 0; i < n && found < SCAN_MAX_FOUND; i++) {
            if (scan_family(hits[i].kind) != families[f]) continue;
            scan_found_t g = { hits[i].name, hits[i].freq, hits[i].freq, hits[i].freq, hits[i].kind, 0, 0 };
            int top = -32768;
            unsigned last = i;
            for (unsigned j = i; j < n; j++) {
                if (scan_family(hits[j].kind) != families[f]) continue;
                if (hits[j].freq - hits[last].freq > SCAN_GAP_MHZ) break;
                last = j;
                g.hi = hits[j].freq;
                g.channels++;
                g.votes += hits[j].votes;
                if (hits[j].kind == SIG_ANALOG) g.kind = SIG_ANALOG;
                if (hits[j].level > top) top = hits[j].level;
            }
            // Canal annoncé : le plus fort, et le plus central à force égale. Le niveau d'un DJI (salves)
            // n'est pas fiable : on prend le milieu de la zone.
            const int mid = (g.lo + g.hi) / 2;
            int closest = 32767;
            for (unsigned j = i; j <= last; j++) {
                if (scan_family(hits[j].kind) != families[f]) continue;
                if (families[f] != SIG_DJI && hits[j].level != top) continue;
                const int d = hits[j].freq > mid ? hits[j].freq - mid : mid - hits[j].freq;
                if (d < closest) { closest = d; g.name = hits[j].name; g.freq = hits[j].freq; }
            }
            if (families[f] == SIG_DJI) g.freq = (uint16_t)mid;
            out[found++] = g;
            i = last;
        }
    }
    bool spill[SCAN_MAX_FOUND] = { false };
    for (unsigned a = 0; a < found; a++)
        for (unsigned b = 0; b < found; b++) {
            if (a == b) continue;
            if (out[b].votes >= SCAN_SPILL_RATIO * out[a].votes &&
                out[a].lo + SCAN_GAP_MHZ >= out[b].lo && out[a].hi <= out[b].hi + SCAN_GAP_MHZ)
                spill[a] = true;
            // La trame DJI est une signature sûre ; HDZero et « analogique probable » se déduisent par défaut.
            if (out[b].kind == SIG_DJI && (out[a].kind == SIG_HDZERO || out[a].kind == SIG_ANALOG_WEAK) &&
                out[a].lo + SCAN_DJI_EDGE_MHZ >= out[b].lo && out[a].hi <= out[b].hi + SCAN_DJI_EDGE_MHZ)
                spill[a] = true;
        }
    unsigned kept = 0;
    for (unsigned a = 0; a < found; a++) if (!spill[a]) out[kept++] = out[a];
    return kept;
}
