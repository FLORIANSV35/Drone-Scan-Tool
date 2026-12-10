// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    unsigned points;          /* points d'enveloppe écrits */
    uint32_t elapsed_us;      /* durée couverte */
    uint32_t samples;         /* échantillons I/Q lus */
    uint64_t sum, sum_sq;     /* de la puissance i²+q² de chaque échantillon */
    uint32_t clipped;         /* échantillons en butée */
    uint32_t lost;            /* tours d'anneau peut-être manqués */
} envelope_stats_t;

bool transport_envelope(uint8_t *env, unsigned n, envelope_stats_t *st);   /* transport.c */
int receiver_carrier_dbm(void);                                            /* receiver.c ; -127 si inconnu */
void sigid_run(void);                                                      /* console K */
void sigid_scan(void);                                                     /* console k : tous les canaux */
void sigid_identify(uint16_t mhz);                                         /* console qNNNN : une fréquence */

/* Commande interne de la file de control.c : accorder le canal d'index (c - SIGID_TUNE_CMD). */
#define SIGID_TUNE_CMD 0x100
/* Idem pour une fréquence quelconque : (c - SIGID_FREQ_CMD) MHz. */
#define SIGID_FREQ_CMD 0x10000
