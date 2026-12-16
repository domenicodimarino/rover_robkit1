/**
 * @file test_g0_filtro_sil.c
 * @brief Verifica SIL del codice C generato da Embedded Coder per g0_filtro_test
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

#include "g0_filtro_test.h"
#include "sil_vectors.h"

/** @brief Tolleranza ammessa fra Simulink e codice C generato (float32). */
#define SIL_ABS_TOL_F       (1.0e-6F)

/**
 * @brief Esegue il modello generato su tutti i campioni e confronta l'uscita.
 * @return 0 se tutti i campioni coincidono entro SIL_ABS_TOL_F, 1 altrimenti.
 */
int main(void)
{
    uint32_t failures = 0U;
    float max_err = 0.0F;

    g0_filtro_test_initialize();

    for (uint32_t i = 0U; i < SIL_FILTRO_LEN; i++) {
        float diff;

        g0_filtro_test_U.u = SIL_FILTRO_VECTORS[i].u;
        g0_filtro_test_step();

        diff = fabsf(g0_filtro_test_Y.y - SIL_FILTRO_VECTORS[i].exp_y);
        if (diff > max_err) {
            max_err = diff;
        }
        if (diff > SIL_ABS_TOL_F) {
            failures++;
            (void)printf("[FAIL] campione %u: C = %.9f, Simulink = %.9f\n",
                         (unsigned int)i, (double)g0_filtro_test_Y.y,
                         (double)SIL_FILTRO_VECTORS[i].exp_y);
        }
    }

    (void)printf("[SIL] g0_filtro_test : %u/%u PASS | max_abs_err = %.3e (tol = %.1e)\n",
                 (unsigned int)(SIL_FILTRO_LEN - failures), (unsigned int)SIL_FILTRO_LEN,
                 (double)max_err, (double)SIL_ABS_TOL_F);

    return (failures == 0U) ? 0 : 1;
}
