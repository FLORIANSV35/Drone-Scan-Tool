// SPDX-License-Identifier: GPL-3.0-only
// Test PC du regroupement des canaux (../c5_sigid/sigid_scan.h).
//   cc -std=c11 -Wall -I firmware/c5_sigid firmware/tests/c5_scan_test.c -o /tmp/scantest && /tmp/scantest
#include <stdio.h>
#include <string.h>
#include "sigid_scan.h"

static int fails;
static void check(const char *what, int ok) { if (!ok) fails++; printf("%s %s\n", ok ? "ok   " : "ECHEC", what); }

int main(void)
{
    uint8_t kind, votes;
    uint8_t c1[8] = {0}; c1[SIG_DJI] = 4; c1[SIG_OTHER] = 1;
    check("4 mesures DJI sur 5 → DJI", scan_vote(c1, &kind, &votes) && kind == SIG_DJI && votes == 4);
    uint8_t c2[8] = {0}; c2[SIG_HDZERO] = 1; c2[SIG_OTHER] = 4;
    check("1 mesure sur 5 → canal ignoré", !scan_vote(c2, &kind, &votes));
    uint8_t c3[8] = {0}; c3[SIG_ANALOG] = 1; c3[SIG_ANALOG_WEAK] = 3;
    check("analogique sûr et probable s'additionnent", scan_vote(c3, &kind, &votes) && kind == SIG_ANALOG && votes == 4);

    scan_found_t out[SCAN_MAX_FOUND];

    // DJI en mode auto : les canaux relevés sur le matériel
    scan_hit_t dji[] = {
        {"F3", 5780, SIG_DJI, 5, -69}, {"F1", 5740, SIG_DJI, 3, -76}, {"F2", 5760, SIG_DJI, 4, -66},
        {"R4", 5769, SIG_DJI, 5, -84}, {"A5", 5785, SIG_DJI, 5, -68}, {"A6", 5765, SIG_DJI, 4, -66},
        {"A7", 5745, SIG_DJI, 4, -65}, {"B3", 5771, SIG_DJI, 5, -70}, {"B4", 5790, SIG_DJI, 4, -67},
        {"B5", 5809, SIG_DJI, 3, -77}, {"B1", 5733, SIG_DJI, 3, -93},
    };
    unsigned n = scan_group(dji, 11, out);
    check("DJI large sur 11 canaux → un seul émetteur", n == 1 && out[0].kind == SIG_DJI && out[0].channels == 11);
    check("annoncé au milieu de la zone", n && out[0].freq == 5771 && !strcmp(out[0].name, "B3"));

    // Trois émetteurs en Raceband, avec débordement sur les canaux voisins
    scan_hit_t race[] = {
        {"R1", 5658, SIG_HDZERO, 5, -50}, {"E3", 5665, SIG_HDZERO, 5, -58},
        {"E2", 5685, SIG_ANALOG, 5, -60}, {"R2", 5695, SIG_ANALOG, 5, -45}, {"E1", 5705, SIG_ANALOG_WEAK, 4, -62},
        {"F4", 5800, SIG_DJI, 5, -66},
    };
    n = scan_group(race, 6, out);
    check("analogique + HDZero + DJI → trois émetteurs", n == 3);
    check("analogique annoncé sur son canal le plus fort", n == 3 && out[0].kind == SIG_ANALOG && !strcmp(out[0].name, "R2"));
    check("HDZero annoncé sur R1", n == 3 && out[1].kind == SIG_HDZERO && !strcmp(out[1].name, "R1"));

    scan_hit_t two[] = { {"R2", 5695, SIG_ANALOG, 5, -45}, {"R5", 5806, SIG_ANALOG, 5, -50} };
    check("deux analogiques éloignés → deux émetteurs", scan_group(two, 2, out) == 2);

    scan_hit_t spill[] = {
        {"R1", 5658, SIG_HDZERO, 5, -1}, {"E3", 5665, SIG_HDZERO, 5, -1}, {"E2", 5685, SIG_HDZERO, 5, -1},
        {"R2", 5695, SIG_HDZERO, 5, -1}, {"E1", 5705, SIG_HDZERO, 5, -1}, {"A8", 5725, SIG_ANALOG_WEAK, 3, -75},
    };
    n = scan_group(spill, 6, out);
    check("petit groupe parasite à côté d'un gros → écarté", n == 1 && out[0].kind == SIG_HDZERO);
    check("saturé partout → annoncé au centre", n == 1 && !strcmp(out[0].name, "E2"));

    // Relevé sur le matériel : le bord d'un DJI répond « HDZero »
    scan_hit_t edge[] = { {"E2", 5685, SIG_HDZERO, 4, -74}, {"R2", 5695, SIG_DJI, 5, -73} };
    n = scan_group(edge, 2, out);
    check("bord d'un DJI pris pour du HDZero → écarté", n == 1 && out[0].kind == SIG_DJI);
    scan_hit_t apart[] = { {"R1", 5658, SIG_HDZERO, 5, -50}, {"R2", 5695, SIG_DJI, 5, -70} };
    check("HDZero sur R1 et DJI sur R2 → les deux", scan_group(apart, 2, out) == 2);

    check("rien trouvé → rien", scan_group(NULL, 0, out) == 0);

    printf(fails ? "\nc5_scan_test ECHEC (%d)\n" : "\nc5_scan_test OK\n", fails);
    return fails ? 1 : 0;
}
