// SPDX-License-Identifier: GPL-3.0-only
// Commandes ajoutées à C5VRX.
// « K » : mesure 40 ms du signal sur le canal courant et dit son type.
//   SIGID freq=5695 kind=HDZERO level_dbm=-60 lines=0 duty=100 period_us=0 corr=0 cv=96 clip=2 lo=31 hi=43 lost=0
// « k » : balaie les bandes R, A, B, E, F (environ une minute) et donne une ligne par émetteur trouvé.
//   SCAN found kind=DJI ch=B3 freq=5771 lo=5733 hi=5809 channels=11
// « q5769 » : identifie le signal à 5769 MHz (environ 2 s).
//   ID freq=5769 kind=DJI votes=5/5 level_dbm=-68
// S'appuie sur C5VRX (par Twotoz et les contributeurs de C5VRX, github.com/Twotoz/C5VRX) pour la réception,
// l'anneau d'échantillons I/Q et la détection de vidéo analogique.
#include "receiver.h"
#include "rf.h"
#include "sigid.h"
#include "sigid_rhythm.h"
#include "sigid_scan.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <stdio.h>

#define SIGID_POINTS  1600u     /* 4 points par descripteur de ~102 µs : ~41 ms */
#define SCAN_CHANNELS 40u       /* bandes R, A, B, E, F ; la bande basse L est laissée de côté */
#define SCAN_SETTLE_MS 1200     /* après un changement de canal : niveau et lignes vidéo se mettent à jour */

typedef struct {
    sig_kind_t kind;
    int level;
    unsigned lines, cv, clip, lost;
    rhythm_t r;
} measure_t;

static bool measure(measure_t *m)
{
    static uint8_t env[SIGID_POINTS];
    envelope_stats_t st;
    if (!transport_envelope(env, SIGID_POINTS, &st) || st.points < SIGID_POINTS / 2u) return false;
    const unsigned dt_ns = (unsigned)((uint64_t)st.elapsed_us * 1000u / st.points);
    m->r = rhythm_measure(env, st.points, dt_ns);
    const float mean = (float)st.sum / (float)st.samples;
    const float var = (float)st.sum_sq / (float)st.samples - mean * mean;
    m->cv = mean > 0.0f ? (unsigned)(100.0f * sqrtf(var > 0.0f ? var : 0.0f) / mean + 0.5f) : 0u;
    m->clip = (unsigned)((uint64_t)st.clipped * 100u / st.samples);
    m->lost = (unsigned)st.lost;
    /* Le niveau est inconnu (-127) quand le gain vient de changer, ou durablement avec certaines
     * salves : on l'attend un peu, sinon sig_classify juge la présence sur l'enveloppe. */
    m->level = receiver_carrier_dbm();
    for (int tries = 0; m->level == RHY_LEVEL_UNKNOWN && tries < 5; ++tries) {
        vTaskDelay(pdMS_TO_TICKS(30));
        m->level = receiver_carrier_dbm();
    }
    vq_t vq;
    control_video_quality(&vq);
    m->lines = vq.known ? (unsigned)vq.lines : 0u;
    m->kind = sig_classify(&m->r, m->level, m->lines, m->cv, m->clip);
    return true;
}

void sigid_run(void)
{
    measure_t m;
    if (!measure(&m)) {
        printf("SIGID refused=no_samples\n");
        return;
    }
    printf("SIGID freq=%u kind=%s level_dbm=%d lines=%u duty=%u period_us=%u corr=%u cv=%u clip=%u lo=%u hi=%u lost=%u\n",
           rf_frequency_mhz(), sig_name(m.kind), m.level, m.lines, m.r.duty_pct, m.r.period_us, m.r.corr_pct, m.cv,
           m.clip, m.r.lo, m.r.hi, m.lost);
}

/* Le changement de canal passe par la tâche de contrôle, comme les touches « b » et « c ». */
static bool tune(size_t index)
{
    const int cmd = SIGID_TUNE_CMD + (int)index;
    if (xQueueSend(s_commands, &cmd, pdMS_TO_TICKS(500)) != pdTRUE) return false;
    for (int t = 0; t < 200 && rf_channel_index() != index; ++t) vTaskDelay(pdMS_TO_TICKS(10));
    if (rf_channel_index() != index) return false;
    vTaskDelay(pdMS_TO_TICKS(SCAN_SETTLE_MS));
    return true;
}

/* Plusieurs mesures sur le canal accordé : compte chaque type et garde le meilleur niveau. */
static void sample(uint8_t count[8], int *level)
{
    measure_t m;
    for (int shot = 0; shot < SCAN_SHOTS; ++shot) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (!measure(&m)) continue;
        count[m.kind]++;
        if (m.level > *level) *level = m.level;
    }
}

void sigid_identify(uint16_t mhz)
{
    const int cmd = SIGID_FREQ_CMD + mhz;
    if (xQueueSend(s_commands, &cmd, pdMS_TO_TICKS(500)) != pdTRUE) {
        printf("ID freq=%u refused=busy\n", mhz);
        return;
    }
    for (int t = 0; t < 200 && rf_frequency_mhz() != mhz; ++t) vTaskDelay(pdMS_TO_TICKS(10));
    if (rf_frequency_mhz() != mhz) {
        printf("ID freq=%u refused=tune\n", mhz);
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(SCAN_SETTLE_MS));
    uint8_t count[8] = {0};
    int level = RHY_LEVEL_UNKNOWN;
    sample(count, &level);
    uint8_t kind, votes;
    if (!scan_vote(count, &kind, &votes)) {
        kind = count[SIG_NONE] >= SCAN_MIN_VOTES ? SIG_NONE : SIG_OTHER;
        votes = count[kind];
    }
    printf("ID freq=%u kind=%s votes=%u/%u level_dbm=%d\n", mhz, sig_name((sig_kind_t)kind), votes, SCAN_SHOTS, level);
}

void sigid_scan(void)
{
    static scan_hit_t hits[SCAN_CHANNELS];
    static scan_found_t found[SCAN_MAX_FOUND];
    const size_t back = rf_channel_index();
    unsigned n = 0;
    printf("SCAN start\n");
    for (size_t i = 0; i < SCAN_CHANNELS; ++i) {
        const uint16_t freq = rf_channel_freq(i);
        bool seen = false;
        for (size_t j = 0; j < i; ++j) seen |= rf_channel_freq(j) == freq;
        if (seen || !tune(i)) continue;
        measure_t m;
        if (!measure(&m) || m.kind == SIG_NONE) continue;
        /* Quelque chose répond : on laisse passer une seconde (une rafale de passage ou un niveau pas encore
         * stabilisé disparaît), puis on mesure plusieurs fois et on vote. */
        vTaskDelay(pdMS_TO_TICKS(1000));
        uint8_t count[8] = {0};
        int level = RHY_LEVEL_UNKNOWN;
        sample(count, &level);
        uint8_t kind, votes;
        if (!scan_vote(count, &kind, &votes)) continue;
        hits[n] = (scan_hit_t){rf_channel()->name, freq, kind, votes, (int16_t)level};
        printf("SCAN ch=%s freq=%u kind=%s votes=%u/%u level_dbm=%d\n", hits[n].name, freq,
               sig_name((sig_kind_t)kind), votes, SCAN_SHOTS, level);
        ++n;
    }
    (void)tune(back);
    const unsigned total = scan_group(hits, n, found);
    for (unsigned i = 0; i < total; ++i)
        printf("SCAN found kind=%s ch=%s freq=%u lo=%u hi=%u channels=%u\n", sig_name((sig_kind_t)found[i].kind),
               found[i].name, found[i].freq, found[i].lo, found[i].hi, found[i].channels);
    printf("SCAN done found=%u\n", total);
}
