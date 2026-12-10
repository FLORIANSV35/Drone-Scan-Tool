// Test sur PC de la décision « type de signal » du C5 (c5_sigid/sigid_rhythm.h).
//   cc -std=c11 -Wall -I firmware/c5_sigid firmware/tests/c5_rhythm_test.c -o /tmp/rhytest && /tmp/rhytest
#include <stdio.h>
#include <stdlib.h>
#include "sigid_rhythm.h"

#define N 1600
#define DT_NS 25575u

static int fails;
static void check(const char *what, int ok) { if (!ok) fails++; printf("%s %s\n", ok ? "ok   " : "ECHEC", what); }

// Enveloppe périodique : segments alternés émission / silence (µs), répétés.
static void periodic(uint8_t *env, const unsigned *seg, unsigned nseg)
{
    unsigned total = 0;
    for (unsigned k = 0; k < nseg; k++) total += seg[k];
    for (unsigned i = 0; i < N; i++) {
        unsigned t = (unsigned)(((uint64_t)i * DT_NS / 1000u + 700u) % total), k = 0, acc = seg[0];
        while (t >= acc) acc += seg[++k];
        env[i] = (uint8_t)((k % 2 == 0) ? 40 + rand() % 12 : 1 + rand() % 2);
    }
}

int main(void)
{
    static uint8_t env[N];
    rhythm_t r;
    srand(7);

    // DJI avec vidéo : 1,73 ms d'émission, 0,25 ms de silence, 0,37 ms, 0,15 ms (trame de 2,5 ms)
    const unsigned dji[] = {1730, 250, 370, 150};
    periodic(env, dji, 4);
    r = rhythm_measure(env, N, DT_NS);
    printf("      DJI lié : duty %u%% période %u µs netteté %u%%\n", r.duty_pct, r.period_us, r.corr_pct);
    check("DJI lié aux lunettes → DJI", sig_classify(&r, -55, 0, 100, 0) == SIG_DJI);

    // DJI sans lunettes : 0,41 / 0,08 / 0,43 / 1,58
    const unsigned dji2[] = {410, 80, 430, 1580};
    periodic(env, dji2, 4);
    r = rhythm_measure(env, N, DT_NS);
    printf("      DJI seul : duty %u%% période %u µs netteté %u%%\n", r.duty_pct, r.period_us, r.corr_pct);
    check("DJI sans lunettes → DJI", sig_classify(&r, -55, 0, 100, 0) == SIG_DJI);

    // Continu, amplitude de type bruit (OFDM)
    for (unsigned i = 0; i < N; i++) env[i] = (uint8_t)(30 + rand() % 14);
    r = rhythm_measure(env, N, DT_NS);
    check("continu : pas de salves", !r.bursty && r.duty_pct == 100);
    check("continu + amplitude variable → HDZero", sig_classify(&r, -60, 0, 98, 1) == SIG_HDZERO);
    check("continu + amplitude constante → analogique probable", sig_classify(&r, -60, 0, 25, 1) == SIG_ANALOG_WEAK);
    check("continu + lignes vidéo → analogique", sig_classify(&r, -48, 36, 25, 1) == SIG_ANALOG);
    check("continu mais saturé → trop fort", sig_classify(&r, -30, 0, 30, 80) == SIG_TOO_STRONG);
    check("niveau de bruit → pas de signal", sig_classify(&r, -95, 0, 100, 0) == SIG_NONE);

    // Salves sans rythme (Wi-Fi)
    {
        unsigned i = 0;
        while (i < N) {
            unsigned on = 5 + (unsigned)(rand() % 60), off = 10 + (unsigned)(rand() % 300);
            for (unsigned k = 0; k < on && i < N; k++, i++) env[i] = (uint8_t)(40 + rand() % 12);
            for (unsigned k = 0; k < off && i < N; k++, i++) env[i] = (uint8_t)(1 + rand() % 2);
        }
    }
    r = rhythm_measure(env, N, DT_NS);
    printf("      Wi-Fi : duty %u%% période %u µs netteté %u%%\n", r.duty_pct, r.period_us, r.corr_pct);
    check("salves irrégulières → autre", sig_classify(&r, -60, 0, 100, 0) == SIG_OTHER);

    // Niveau inconnu (le récepteur n'a pas d'estimation) : l'enveloppe suffit
    periodic(env, dji2, 4);
    r = rhythm_measure(env, N, DT_NS);
    check("niveau inconnu + salves DJI → DJI", sig_classify(&r, RHY_LEVEL_UNKNOWN, 0, 200, 0) == SIG_DJI);
    check("niveau lu dans les silences + salves DJI → DJI", sig_classify(&r, -92, 0, 200, 0) == SIG_DJI);
    for (unsigned i = 0; i < N; i++) env[i] = (uint8_t)(5 + rand() % 7);   // bruit à fort gain, mesuré : 5 à 11
    r = rhythm_measure(env, N, DT_NS);
    check("niveau inconnu + bruit seul → pas de signal", sig_classify(&r, RHY_LEVEL_UNKNOWN, 0, 100, 0) == SIG_NONE);

    // Une autre période (4 ms) ne doit pas passer pour un DJI
    const unsigned other[] = {1500, 1900};
    periodic(env, other, 2);
    r = rhythm_measure(env, N, DT_NS);
    check("trame de 3,4 ms → pas DJI", sig_classify(&r, -60, 0, 100, 0) != SIG_DJI);

    // Valeurs relevées sur le matériel
    rhythm_t m = {1, 25, true, 60, 2457, 30};
    check("DJI mode auto, motif flou à la bonne période → DJI", sig_classify(&m, -66, 0, 125, 2) == SIG_DJI);
    m.period_us = 2600;
    check("motif flou à une autre période → pas DJI", sig_classify(&m, -66, 0, 125, 2) != SIG_DJI);
    rhythm_t spill = {0, 1, false, 100, 0, 0};
    check("pics isolés d'un canal voisin → pas HDZero", sig_classify(&spill, -71, 0, 421, 0) != SIG_HDZERO);

    printf(fails ? "\n%d ECHEC(S)\n" : "\nc5_rhythm_test OK\n", fails);
    return fails != 0;
}
