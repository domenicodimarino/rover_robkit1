/**
 * @file test_g0_deadline_sil.c
 * @brief Verifica SIL del codice C generato da Embedded Coder per g0_deadline_check
 *        contro i vettori di riferimento Simulink. Le due sequenze girano alternate
 *        su due istanze, per verificare che il codice sia rientrante.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "g0_deadline_check.h"
#include "sil_vectors.h"

/** @brief Stato di un'istanza del controllo (una per task). */
typedef struct {
    RT_MODEL_g0_deadline_check_T model;
    DW_g0_deadline_check_T dwork;
    bool late;
    uint8_t max_miss;
    bool fail;
    uint8_t n_miss;
} deadline_instance_t;

/**
 * @brief Esegue le sequenze di riferimento e confronta fail e n_miss.
 * @return 0 se tutti i campioni coincidono, 1 altrimenti.
 */
int main(void)
{
    static deadline_instance_t inst[SIL_DEADLINE_CASES];
    uint32_t failures = 0U;
    uint32_t total = 0U;

    for (uint32_t c = 0U; c < SIL_DEADLINE_CASES; c++) {
        inst[c].model.dwork = &inst[c].dwork;
        g0_deadline_check_initialize(&inst[c].model, &inst[c].late, &inst[c].max_miss,
                                     &inst[c].fail, &inst[c].n_miss);
    }

    for (uint32_t k = 0U; k < SIL_DEADLINE_LEN; k++) {
        for (uint32_t c = 0U; c < SIL_DEADLINE_CASES; c++) {
            const sil_deadline_sample_t *v = &SIL_DEADLINE_VECTORS[c][k];

            g0_deadline_check_step(&inst[c].model, v->late, v->max_miss,
                                   &inst[c].fail, &inst[c].n_miss);
            total++;
            if ((inst[c].fail != v->exp_fail) || (inst[c].n_miss != v->exp_n_miss)) {
                failures++;
                (void)printf("[FAIL] caso %u, job %u: C = (%u, %u), Simulink = (%u, %u)\n",
                             (unsigned int)c, (unsigned int)k,
                             (unsigned int)inst[c].fail, (unsigned int)inst[c].n_miss,
                             (unsigned int)v->exp_fail, (unsigned int)v->exp_n_miss);
            }
        }
    }

    (void)printf("[SIL] g0_deadline_check : %u/%u PASS\n",
                 (unsigned int)(total - failures), (unsigned int)total);

    return (failures == 0U) ? 0 : 1;
}
