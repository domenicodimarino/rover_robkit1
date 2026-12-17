/**
 * @file    test_braking_sil.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Verifica Software-in-the-Loop (SIL) per rover_braking_ramps (T26).
 *
 * Confronta le uscite del codice C auto-generato da Embedded Coder con i vettori
 * di riferimento esportati da Simulink su 300 campioni a Ts = 10 ms (accelerazione,
 * frenata dolce 0.35 m/s^2, emergenza 1.00 m/s^2, retromarcia, saturazione e reset).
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

#include "rover_braking_ramps.h"
#include "sil_vectors.h"

/** @brief Tolleranza massima assoluta ammessa tra simulazione Simulink e codice C SIL. */
#define SIL_ABS_TOL_F   (1.0e-5F)

/**
 * @brief Calcola il massimo tra due valori float senza macro non sicure.
 * @param a Primo operando.
 * @param b Secondo operando.
 * @return Valore maggiore tra a e b.
 */
static float sil_maxf(float a, float b)
{
    float res = b;

    if (a > b) {
        res = a;
    }

    return res;
}

/**
 * @brief Esegue la verifica SIL completa sui 300 campioni di k_sil_braking.
 * @return 0 se tutti i campioni passano entro SIL_ABS_TOL_F, 1 altrimenti.
 */
int main(void)
{
    uint32_t idx = 0U;
    uint32_t passed = 0U;
    float max_err = 0.0F;
    int exit_code = 1;

    rover_braking_ramps_initialize();

    for (idx = 0U; idx < SIL_BRAKING_LEN; idx++) {
        const sil_braking_vec_t *vec = &k_sil_braking[idx];
        float err_v;
        float err_w;
        float step_err;
        bool stop_match;

        rover_braking_ramps_U.v_target_ms       = vec->v_target_ms;
        rover_braking_ramps_U.omega_target_rads = vec->omega_target_rads;
        rover_braking_ramps_U.brake_mode        = vec->brake_mode;
        rover_braking_ramps_U.reset_ramp        = vec->reset_ramp;

        rover_braking_ramps_step();

        err_v = fabsf(rover_braking_ramps_Y.v_ramp_ms - vec->exp_v_ramp_ms);
        err_w = fabsf(rover_braking_ramps_Y.omega_ramp_rads - vec->exp_omega_ramp_rads);
        step_err = sil_maxf(err_v, err_w);
        max_err = sil_maxf(max_err, step_err);
        stop_match = (rover_braking_ramps_Y.is_stopped == vec->exp_is_stopped);

        if ((step_err <= SIL_ABS_TOL_F) && stop_match) {
            passed += 1U;
        } else {
            (void)fprintf(stderr,
                          "[FAIL] step=%u: v=%.6f (exp %.6f), w=%.6f (exp %.6f), stop=%u (exp %u)\n",
                          (unsigned int)idx,
                          (double)rover_braking_ramps_Y.v_ramp_ms,
                          (double)vec->exp_v_ramp_ms,
                          (double)rover_braking_ramps_Y.omega_ramp_rads,
                          (double)vec->exp_omega_ramp_rads,
                          rover_braking_ramps_Y.is_stopped ? 1U : 0U,
                          vec->exp_is_stopped ? 1U : 0U);
        }
    }

    rover_braking_ramps_terminate();

    (void)printf("[SIL] rover_braking_ramps : %u/%u PASS | max_abs_err = %.3e (tol = %.1e)\n",
                 (unsigned int)passed,
                 (unsigned int)SIL_BRAKING_LEN,
                 (double)max_err,
                 (double)SIL_ABS_TOL_F);

    if (passed == SIL_BRAKING_LEN) {
        (void)printf("[SIL] ESITO GLOBALE: PASS (codice C generato equivalente a Simulink)\n");
        exit_code = 0;
    }

    return exit_code;
}
