/**
 * @file test_g0_imu_sil.c
 * @brief Verifica SIL del codice C generato da Embedded Coder per g0_imu contro
 *        i vettori di riferimento Simulink: conversione delle misure, letture
 *        fallite e dati bloccati.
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

#include "g0_imu.h"
#include "sil_vectors.h"

/** @brief Tolleranza relativa sulle misure convertite (stesse operazioni in single). */
#define SIL_TOL (1.0e-6F)

/**
 * @brief Confronta due terne con tolleranza relativa.
 * @param a Valori del codice C.
 * @param b Valori di Simulink.
 * @return true se coincidono entro SIL_TOL.
 */
static bool terna_uguale(const float a[3], const float b[3])
{
    bool ok = true;
    for (uint32_t i = 0U; i < 3U; i++) {
        const float scala = (fabsf(b[i]) > 1.0F) ? fabsf(b[i]) : 1.0F;
        if (fabsf(a[i] - b[i]) > (SIL_TOL * scala)) {
            ok = false;
        }
    }
    return ok;
}

/**
 * @brief Esegue la sequenza di riferimento e confronta tutte le uscite.
 * @return 0 se tutti i campioni coincidono, 1 altrimenti.
 */
int main(void)
{
    uint32_t failures = 0U;

    g0_imu_initialize();

    for (uint32_t k = 0U; k < SIL_IMU_LEN; k++) {
        const sil_imu_sample_t *v = &SIL_IMU_VECTORS[k];

        for (uint32_t i = 0U; i < 3U; i++) {
            g0_imu_U.acc_raw[i] = v->acc_raw[i];
            g0_imu_U.gyr_raw[i] = v->gyr_raw[i];
        }
        g0_imu_U.nuovo = v->nuovo;
        g0_imu_step();

        if (!terna_uguale(g0_imu_Y.acc, v->acc) || !terna_uguale(g0_imu_Y.gyr, v->gyr) ||
            (g0_imu_Y.guasto != v->guasto)) {
            failures++;
            (void)printf("[FAIL] lettura %u: guasto C = %u, Simulink = %u\n", (unsigned int)k,
                         (unsigned int)g0_imu_Y.guasto, (unsigned int)v->guasto);
        }
    }

    (void)printf("[SIL] g0_imu : %u/%u PASS\n",
                 (unsigned int)(SIL_IMU_LEN - failures), (unsigned int)SIL_IMU_LEN);

    return (failures == 0U) ? 0 : 1;
}
