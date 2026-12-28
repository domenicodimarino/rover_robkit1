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

/** @brief Livelli delle prove di partenza, con il segno s. */
#define PARTENZE_5(s, d) 0.0F, (s) * (d), 0.0F, (s) * (d), 0.0F, (s) * (d), 0.0F, (s) * (d), 0.0F, (s) * (d)
#define PARTENZE(s) PARTENZE_5(s, 0.4F), PARTENZE_5(s, 0.45F), PARTENZE_5(s, 0.5F)
/** @brief Livelli a zero in fondo alle tabelle. */
#define ZERI_10 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F
#define ZERI_30 ZERI_10, ZERI_10, ZERI_10

/** @brief Tolleranza ammessa fra Simulink e codice C generato (float32). */
#define SIL_ABS_TOL_F       (1.0e-6F)

/** @brief Prove del modello (build_g0_ident_seq.m) e dimensione massima di una prova. */
#define SEQ_PROVE           (9U)
/** @brief Prove con riferimenti di velocità al posto dei duty. */
#define SEQ_PROVA_CTRL      (4U)
#define SEQ_PROVA_MANOVRE   (5U)
/** @brief Partenze con la sola ruota destra. */
#define SEQ_PROVA_DX_AV     (6U)
#define SEQ_PROVA_DX_IND    (7U)
#define SEQ_MAX_LIVELLI     (30U)
#define SEQ_CAMPIONI        (1950U)
/** @brief Corse avviate nei vettori: 1, 2, 3, la 2 interrotta, da 4 a 9, poi da SW2 4, 5 e la 4
 *         interrotta, infine la 6 interrotta. */
#define SEQ_CORSE           (14U)

/** @brief Tabella attesa di una prova. */
typedef struct {
    uint8_t livelli;
    uint16_t periodi;
    float valore[SEQ_MAX_LIVELLI];
    float omega[SEQ_MAX_LIVELLI];
} prova_t;

/**
 * @brief Controlla tempi e livelli delle corse nei vettori: ogni livello dura i periodi
 *        della sua prova con i valori della tabella (duty nelle prove 1..3, velocità
 *        e rotazione nelle 4 e 5, partenze da ferma nelle altre); le corse interrotte sono solo quelle attese.
 * @return numero di errori trovati.
 */
static uint32_t controlla_sequenze(void)
{
    static const prova_t PROVE[SEQ_PROVE] = {
        { 13U, 150U, { 0.0F, 0.4F, 0.6F, 0.8F, 0.6F, 0.4F, 0.0F,
                       -0.4F, -0.6F, -0.8F, -0.6F, -0.4F, 0.0F,
                       0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
                       0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F }, { ZERI_30 } },
        { 30U, 65U, { 0.0F, 0.15F, 0.2F, 0.25F, 0.3F, 0.35F, 0.4F, 0.45F, 0.5F,
                      0.4F, 0.3F, 0.25F, 0.2F, 0.15F, 0.1F,
                      0.0F, -0.15F, -0.2F, -0.25F, -0.3F, -0.35F, -0.4F, -0.45F, -0.5F,
                      -0.4F, -0.3F, -0.25F, -0.2F, -0.15F, -0.1F }, { ZERI_30 } },
        { 13U, 150U, { 0.0F, 0.4F, 0.7F, 0.9F, 0.9F, 0.6F, 0.0F,
                       -0.4F, -0.7F, -0.9F, -0.9F, -0.6F, 0.0F,
                       0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
                       0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F }, { ZERI_30 } },
        { 10U, 195U, { 0.0F, 0.05F, 0.1F, 0.15F, 0.2F, 0.1F, 0.0F, -0.1F, -0.2F, 0.0F,
                       ZERI_10, ZERI_10 }, { ZERI_30 } },
        { 10U, 195U, { 0.0F, 0.1F, -0.1F, 0.0F, 0.0F, 0.2F, 0.2F, 0.0F, 0.2F, 0.0F,
                       ZERI_10, ZERI_10 },
          { 0.0F, 0.0F, 0.0F, 2.0F, -2.0F, 2.0F, 0.0F, 0.0F, 0.0F, 0.0F, ZERI_10, ZERI_10 } },
        { 30U, 65U, { PARTENZE(1.0F) }, { ZERI_30 } },
        { 30U, 65U, { PARTENZE(-1.0F) }, { ZERI_30 } },
        { 30U, 65U, { PARTENZE(1.0F) }, { ZERI_30 } },
        { 30U, 65U, { PARTENZE(-1.0F) }, { ZERI_30 } }
    };
    /* Prova 5: frenata dolce all'ottavo livello, di emergenza al decimo */
    static const uint8_t FRENO[SEQ_MAX_LIVELLI] = { 0U, 0U, 0U, 0U, 0U, 0U, 0U, 1U, 0U, 2U,
                                                    0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U,
                                                    0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U };
    static const uint8_t ATTESE[SEQ_CORSE] = { 1U, 2U, 3U, 2U, 4U, 5U,
                                               6U, 7U, 8U, 9U, 4U, 5U, 4U, 6U };
    static const bool INTERROTTE[SEQ_CORSE] = { false, false, false, true, false, false, false,
                                                false, false, false, false, false, true, true };
    uint32_t errori = 0U;
    uint32_t corse = 0U;
    uint32_t campioni = 0U;

    for (uint32_t i = 0U; i < SIL_SEQ_RIGHE; i++) {
        const sil_seq_sample_t *v = &SIL_SEQ_VECTORS[i];

        if (v->registra) {
            if (campioni == 0U) {
                corse++;
            }
            if ((corse > SEQ_CORSE) || (v->prova != ATTESE[(corse - 1U) % SEQ_CORSE])) {
                errori++;
                (void)printf("[FAIL] riga %u: prova %u non attesa\n", (unsigned int)i,
                             (unsigned int)v->prova);
            } else {
                const prova_t *p = &PROVE[v->prova - 1U];
                uint32_t primo = campioni / p->periodi;
                uint32_t ultimo = ((campioni + v->volte) - 1U) / p->periodi;
                const bool ctrl = (v->prova == SEQ_PROVA_CTRL) || (v->prova == SEQ_PROVA_MANOVRE);
                const bool sola_dx = (v->prova == SEQ_PROVA_DX_AV) || (v->prova == SEQ_PROVA_DX_IND);
                const float valore = p->valore[primo % SEQ_MAX_LIVELLI];

                if ((primo != ultimo) || (primo >= p->livelli) ||
                    (v->livello != (uint8_t)(primo + 1U)) || (v->livelli != p->livelli) ||
                    (v->periodi != p->periodi) ||
                    (fabsf(v->duty_r - (ctrl ? 0.0F : valore)) > SIL_ABS_TOL_F) ||
                    (fabsf(v->v_rif - (ctrl ? valore : 0.0F)) > SIL_ABS_TOL_F) ||
                    (v->freno_rif != ((v->prova == 5U) ? FRENO[primo % SEQ_MAX_LIVELLI] : 0U)) ||
                    (fabsf(v->omega_rif - p->omega[primo % SEQ_MAX_LIVELLI]) > SIL_ABS_TOL_F) ||
                    (fabsf(v->duty_l - (sola_dx ? 0.0F : v->duty_r)) > SIL_ABS_TOL_F)) {
                    errori++;
                    (void)printf("[FAIL] riga %u: livello, durata o duty diversi dalla tabella\n",
                                 (unsigned int)i);
                }
            }
            campioni += v->volte;
        } else if (campioni != 0U) {
            const bool interrotta = (campioni != SEQ_CAMPIONI);

            if (INTERROTTE[(corse - 1U) % SEQ_CORSE] != interrotta) {
                errori++;
                (void)printf("[FAIL] corsa %u: %u campioni, %s\n", (unsigned int)corse,
                             (unsigned int)campioni,
                             interrotta ? "attesa completa" : "attesa interrotta");
            }
            campioni = 0U;
        } else {
            /* fuori dalle corse */
        }
    }
    if (corse != SEQ_CORSE) {
        errori++;
        (void)printf("[FAIL] %u corse invece di %u\n", (unsigned int)corse,
                     (unsigned int)SEQ_CORSE);
    }
    (void)printf("[SIL] g0_ident_seq tempi e livelli : %s\n", (errori == 0U) ? "PASS" : "FAIL");
    return errori;
}

/**
 * @brief Controlla le corse attese, poi esegue il modello generato su tutti i periodi
 *        e confronta le uscite con Simulink.
 * @return 0 se tutto coincide, 1 altrimenti.
 */
int main(void)
{
    uint32_t failures = 0U;
    uint32_t periodi = 0U;
    uint32_t errori_seq = controlla_sequenze();

    g0_ident_seq_initialize();

    for (uint32_t i = 0U; i < SIL_SEQ_RIGHE; i++) {
        const sil_seq_sample_t *v = &SIL_SEQ_VECTORS[i];

        for (uint32_t k = 0U; k < v->volte; k++) {
            bool ok;

            g0_ident_seq_U.sw2 = v->sw2;
            g0_ident_seq_U.abilita = v->abilita;
            g0_ident_seq_U.prova_dbg = v->prova_dbg;
            g0_ident_seq_U.ferma = v->ferma;
            g0_ident_seq_U.pulsante_ctrl = v->pulsante_ctrl;
            g0_ident_seq_step();

            ok = (fabsf(g0_ident_seq_Y.duty_r - v->duty_r) <= SIL_ABS_TOL_F) &&
                 (fabsf(g0_ident_seq_Y.duty_l - v->duty_l) <= SIL_ABS_TOL_F) &&
                 (fabsf(g0_ident_seq_Y.v_rif - v->v_rif) <= SIL_ABS_TOL_F) &&
                 (fabsf(g0_ident_seq_Y.omega_rif - v->omega_rif) <= SIL_ABS_TOL_F) &&
                 (g0_ident_seq_Y.freno_rif == v->freno_rif) &&
                 (g0_ident_seq_Y.registra == v->registra) &&
                 (g0_ident_seq_Y.livello == v->livello) &&
                 (g0_ident_seq_Y.fine == v->fine) &&
                 (g0_ident_seq_Y.prova == v->prova) &&
                 (g0_ident_seq_Y.livelli == v->livelli) &&
                 (g0_ident_seq_Y.periodi == v->periodi) &&
                 (g0_ident_seq_Y.pressioni == v->pressioni);
            if (!ok) {
                failures++;
                (void)printf("[FAIL] periodo %u (riga %u): uscite diverse da Simulink\n",
                             (unsigned int)periodi, (unsigned int)i);
            }
            periodi++;
        }
    }
    if (periodi != SIL_SEQ_PERIODI) {
        failures++;
    }

    (void)printf("[SIL] g0_ident_seq : %u/%u PASS\n",
                 (unsigned int)(periodi - failures), (unsigned int)periodi);

    return ((failures == 0U) && (errori_seq == 0U)) ? 0 : 1;
}
