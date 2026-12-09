/**
 * @file test_kinematics_sil.c
 * @brief Verifica Software-in-the-Loop (SIL) del codice C generato da Embedded Coder
 *        per rover_unicycle e rover_odometry contro i vettori di riferimento Simulink.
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

#include "rover_odometry.h"
#include "rover_unicycle.h"
#include "sil_vectors.h"

/** @brief Tolleranza massima ammessa fra Simulink e codice C generato (float32). */
#define SIL_ABS_TOL_F       (1.0e-5F)

/**
 * @brief Aggiorna il massimo errore assoluto osservato e controlla la tolleranza.
 * @param actual   Valore prodotto dal codice C generato.
 * @param expected Valore di riferimento prodotto da Simulink.
 * @param max_err  Puntatore all'accumulatore del massimo errore assoluto.
 * @return true se |actual - expected| <= SIL_ABS_TOL_F, false altrimenti.
 */
static bool check_close(float actual, float expected, float *max_err)
{
    float diff = fabsf(actual - expected);
    if (diff > *max_err) {
        *max_err = diff;
    }

    return (diff <= SIL_ABS_TOL_F);
}

/**
 * @brief Esegue la verifica SIL su rover_unicycle.c (10 campioni: 4 casi limite + saturazioni).
 * @return true se tutti i campioni coincidono entro SIL_ABS_TOL_F.
 */
static bool run_unicycle_sil(void)
{
    uint32_t i = 0U;
    uint32_t failures = 0U;
    float max_err = 0.0F;

    rover_unicycle_initialize();

    for (i = 0U; i < SIL_UNICYCLE_LEN; i++) {
        const sil_unicycle_vec_t *v = &k_sil_unicycle[i];
        bool ok = true;

        rover_unicycle_U.v_cmd        = v->v_cmd;
        rover_unicycle_U.omega_cmd    = v->omega_cmd;
        rover_unicycle_U.omega_R_meas = v->omega_R_meas;
        rover_unicycle_U.omega_L_meas = v->omega_L_meas;

        rover_unicycle_step();

        ok = check_close(rover_unicycle_Y.omega_R_ref, v->exp_omega_R_ref, &max_err) && ok;
        ok = check_close(rover_unicycle_Y.omega_L_ref, v->exp_omega_L_ref, &max_err) && ok;
        ok = check_close(rover_unicycle_Y.v_R_ref,     v->exp_v_R_ref,     &max_err) && ok;
        ok = check_close(rover_unicycle_Y.v_L_ref,     v->exp_v_L_ref,     &max_err) && ok;
        ok = check_close(rover_unicycle_Y.v_meas,      v->exp_v_meas,      &max_err) && ok;
        ok = check_close(rover_unicycle_Y.omega_meas,  v->exp_omega_meas,  &max_err) && ok;

        if (!ok) {
            failures += 1U;
            (void)printf("[FAIL] rover_unicycle sample %u\n", i);
        }
    }

    rover_unicycle_terminate();

    (void)printf("[SIL] rover_unicycle : %u/%u PASS | max_abs_err = %.3e (tol = %.1e)\n",
                 SIL_UNICYCLE_LEN - failures, SIL_UNICYCLE_LEN,
                 (double)max_err, (double)SIL_ABS_TOL_F);

    return (failures == 0U);
}

/**
 * @brief Esegue la verifica SIL su rover_odometry.c (250 campioni: arco, wrap +/-pi, reset, ruota bloccata).
 * @return true se tutti i campioni coincidono entro SIL_ABS_TOL_F.
 */
static bool run_odometry_sil(void)
{
    uint32_t i = 0U;
    uint32_t failures = 0U;
    float max_err = 0.0F;

    rover_odometry_initialize();

    for (i = 0U; i < SIL_ODOMETRY_LEN; i++) {
        const sil_odometry_vec_t *v = &k_sil_odometry[i];
        bool ok = true;

        rover_odometry_U.delta_ticks_R = v->dN_R;
        rover_odometry_U.delta_ticks_L = v->dN_L;
        rover_odometry_U.reset_pose    = v->reset_pose;

        rover_odometry_step();

        ok = check_close(rover_odometry_Y.x_m,       v->exp_x_m,       &max_err) && ok;
        ok = check_close(rover_odometry_Y.y_m,       v->exp_y_m,       &max_err) && ok;
        ok = check_close(rover_odometry_Y.theta_rad, v->exp_theta_rad, &max_err) && ok;

        if (!ok) {
            failures += 1U;
            (void)printf("[FAIL] rover_odometry sample %u: C=(%.6f, %.6f, %.6f) vs SL=(%.6f, %.6f, %.6f)\n",
                         i,
                         (double)rover_odometry_Y.x_m,
                         (double)rover_odometry_Y.y_m,
                         (double)rover_odometry_Y.theta_rad,
                         (double)v->exp_x_m,
                         (double)v->exp_y_m,
                         (double)v->exp_theta_rad);
        }
    }

    rover_odometry_terminate();

    (void)printf("[SIL] rover_odometry : %u/%u PASS | max_abs_err = %.3e (tol = %.1e)\n",
                 SIL_ODOMETRY_LEN - failures, SIL_ODOMETRY_LEN,
                 (double)max_err, (double)SIL_ABS_TOL_F);

    return (failures == 0U);
}

/**
 * @brief Entry point del test runner SIL su host.
 * @return 0 se tutti i test SIL passano, 1 altrimenti.
 */
int main(void)
{
    bool ok_u = run_unicycle_sil();
    bool ok_o = run_odometry_sil();
    int ret = 1;

    if (ok_u && ok_o) {
        (void)printf("[SIL] ESITO GLOBALE: PASS (codice C generato equivalente a Simulink)\n");
        ret = 0;
    } else {
        (void)printf("[SIL] ESITO GLOBALE: FAIL\n");
    }

    return ret;
}
