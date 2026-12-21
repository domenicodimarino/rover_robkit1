/**
 * @file test_g0_ident_seq_sil.c
 * @brief Verifica SIL del codice C generato da Embedded Coder per g0_ident_seq
 *        contro i vettori di riferimento Simulink.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "g0_ident_seq.h"
#include "sil_vectors.h"

/** @brief Tolleranza ammessa fra Simulink e codice C generato (float32). */
#define SIL_ABS_TOL_F       (1.0e-6F)

/** @brief Sequenza attesa (build_g0_ident_seq.m): livelli, periodi per livello. */
#define SEQ_LIVELLI         (13U)
#define SEQ_PER_LIVELLO     (150U)
#define SEQ_CAMPIONI        (1950U)
/** @brief La prima corsa dei vettori finisce prima di questo periodo. */
#define SEQ_FINE_PRIMA      (2000U)

/**
 * @brief Controlla tempi e livelli della prima corsa (corsa completa): ogni livello
 *        dura SEQ_PER_LIVELLO periodi consecutivi con il duty della tabella.
 * @return numero di errori trovati.
 */
static uint32_t controlla_sequenza(void)
{
    static const float SEQ_DUTY[SEQ_LIVELLI] = {
        0.0F, 0.4F, 0.6F, 0.8F, 0.6F, 0.4F, 0.0F, -0.4F, -0.6F, -0.8F, -0.6F, -0.4F, 0.0F
    };
    uint32_t errori = 0U;
    uint32_t periodi[SEQ_LIVELLI];
    uint32_t registrati = 0U;
    uint8_t prec = 0U;

    for (uint32_t i = 0U; i < SEQ_LIVELLI; i++) {
        periodi[i] = 0U;
    }

    for (uint32_t k = 0U; k < SEQ_FINE_PRIMA; k++) {
        const sil_seq_sample_t *v = &SIL_SEQ_VECTORS[k];

        if (v->registra) {
            registrati++;
            if ((v->livello == 0U) || (v->livello > SEQ_LIVELLI) ||
                (v->livello < prec) || (v->livello > (uint8_t)(prec + 1U))) {
                errori++;
                (void)printf("[FAIL] periodo %u: livello %u dopo %u\n", (unsigned int)k,
                             (unsigned int)v->livello, (unsigned int)prec);
            } else {
                periodi[v->livello - 1U]++;
                if ((fabsf(v->duty_r - SEQ_DUTY[v->livello - 1U]) > SIL_ABS_TOL_F) ||
                    (fabsf(v->duty_l - SEQ_DUTY[v->livello - 1U]) > SIL_ABS_TOL_F)) {
                    errori++;
                    (void)printf("[FAIL] periodo %u: duty diverso dalla tabella\n",
                                 (unsigned int)k);
                }
            }
            prec = v->livello;
        }
    }
    for (uint32_t i = 0U; i < SEQ_LIVELLI; i++) {
        if (periodi[i] != SEQ_PER_LIVELLO) {
            errori++;
            (void)printf("[FAIL] livello %u: %u periodi invece di %u\n", (unsigned int)(i + 1U),
                         (unsigned int)periodi[i], (unsigned int)SEQ_PER_LIVELLO);
        }
    }
    if (registrati != SEQ_CAMPIONI) {
        errori++;
        (void)printf("[FAIL] %u campioni registrati invece di %u\n", (unsigned int)registrati,
                     (unsigned int)SEQ_CAMPIONI);
    }
    (void)printf("[SIL] g0_ident_seq tempi e livelli : %s\n", (errori == 0U) ? "PASS" : "FAIL");
    return errori;
}

/**
 * @brief Controlla la sequenza attesa, poi esegue il modello generato su tutti i
 *        periodi e confronta le uscite con Simulink.
 * @return 0 se tutto coincide, 1 altrimenti.
 */
int main(void)
{
    uint32_t failures = 0U;
    uint32_t errori_seq = controlla_sequenza();

    g0_ident_seq_initialize();

    for (uint32_t k = 0U; k < SIL_SEQ_LEN; k++) {
        const sil_seq_sample_t *v = &SIL_SEQ_VECTORS[k];
        bool ok;

        g0_ident_seq_U.avvia = v->avvia;
        g0_ident_seq_U.ferma = v->ferma;
        g0_ident_seq_step();

        ok = (fabsf(g0_ident_seq_Y.duty_r - v->duty_r) <= SIL_ABS_TOL_F) &&
             (fabsf(g0_ident_seq_Y.duty_l - v->duty_l) <= SIL_ABS_TOL_F) &&
             (g0_ident_seq_Y.registra == v->registra) &&
             (g0_ident_seq_Y.livello == v->livello) &&
             (g0_ident_seq_Y.fine == v->fine);
        if (!ok) {
            failures++;
            (void)printf("[FAIL] periodo %u: C = (%.3f, %.3f, %u, %u, %u), "
                         "Simulink = (%.3f, %.3f, %u, %u, %u)\n",
                         (unsigned int)k,
                         (double)g0_ident_seq_Y.duty_r, (double)g0_ident_seq_Y.duty_l,
                         (unsigned int)g0_ident_seq_Y.registra,
                         (unsigned int)g0_ident_seq_Y.livello,
                         (unsigned int)g0_ident_seq_Y.fine,
                         (double)v->duty_r, (double)v->duty_l, (unsigned int)v->registra,
                         (unsigned int)v->livello, (unsigned int)v->fine);
        }
    }

    (void)printf("[SIL] g0_ident_seq : %u/%u PASS\n",
                 (unsigned int)(SIL_SEQ_LEN - failures), (unsigned int)SIL_SEQ_LEN);

    return ((failures == 0U) && (errori_seq == 0U)) ? 0 : 1;
}
