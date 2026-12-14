/**
 * @file test_g0_motor_driver_sil.c
 * @brief Verifica SIL del codice C generato da Embedded Coder per g0_motor_driver
 *        contro i vettori di riferimento Simulink: stati del driver, registri dei
 *        due canali, scadenza dei comandi, conteggi e velocità degli encoder.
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

#include "g0_motor_driver.h"
#include "sil_vectors.h"

/** @brief Tolleranza relativa sulle velocità (stesse operazioni in single). */
#define SIL_VEL_TOL (1.0e-6F)

/**
 * @brief Confronta due velocità con tolleranza relativa.
 * @param a Valore del codice C.
 * @param b Valore di Simulink.
 * @return true se coincidono entro SIL_VEL_TOL.
 */
static bool vel_uguale(float a, float b)
{
    const float scala = (fabsf(b) > 1.0F) ? fabsf(b) : 1.0F;
    return fabsf(a - b) <= (SIL_VEL_TOL * scala);
}

/**
 * @brief Duty NaN su una ruota per volta, driver attivo e comandi validi:
 *        il canale con il NaN deve restare fermo, l'altro applicare il duty.
 * @return Numero di casi falliti.
 */
static uint32_t prova_nan(void)
{
    static const float duty[2][2] = { { NAN, 0.5F }, { 0.5F, NAN } };
    uint32_t failures = 0U;

    for (uint32_t c = 0U; c < 2U; c++) {
        g0_motor_driver_initialize();
        g0_motor_driver_U.enable = true;
        g0_motor_driver_U.duty_r = duty[c][0];
        g0_motor_driver_U.duty_l = duty[c][1];
        /* Spento -> Avvio -> Attivo, con il contatore dei comandi che cambia */
        for (uint16_t k = 1U; k <= 3U; k++) {
            g0_motor_driver_U.cmd_seq = k;
            g0_motor_driver_step();
        }
        const ExtY_g0_motor_driver_T *y = &g0_motor_driver_Y;
        const bool ok = (c == 0U)
            ? ((y->ccr_a == 0U) && (!y->mod_a) && (y->ccr_b == 24980U))
            : ((y->ccr_b == 0U) && (y->mod_a) && (y->ccr_ph_a == 4800U));
        if (!ok) {
            failures++;
            (void)printf("[FAIL] duty NaN sulla ruota %s\n", (c == 0U) ? "destra" : "sinistra");
        }
    }
    (void)printf("[SIL] g0_motor_driver duty NaN : %u/2 PASS\n", (unsigned int)(2U - failures));
    return failures;
}

/**
 * @brief Esegue la sequenza di riferimento e confronta tutte le uscite,
 *        poi la prova con duty NaN.
 * @return 0 se tutti i campioni coincidono, 1 altrimenti.
 */
int main(void)
{
    uint32_t failures = 0U;

    g0_motor_driver_initialize();

    for (uint32_t k = 0U; k < SIL_MOTOR_LEN; k++) {
        const sil_motor_sample_t *v = &SIL_MOTOR_VECTORS[k];
        const ExtY_g0_motor_driver_T *y = &g0_motor_driver_Y;

        g0_motor_driver_U.enable = v->enable;
        g0_motor_driver_U.duty_r = v->duty_r;
        g0_motor_driver_U.duty_l = v->duty_l;
        g0_motor_driver_U.enc_r = v->enc_r;
        g0_motor_driver_U.enc_l = v->enc_l;
        g0_motor_driver_U.cmd_seq = v->cmd_seq;
        g0_motor_driver_step();

        const bool ok = (y->stby == v->stby) && (y->ref == v->ref) &&
                        (y->ccr_a == v->ccr_a) && (y->ccr_ph_a == v->ccr_ph_a) &&
                        (y->mod_a == v->mod_a) && (y->ccr_b == v->ccr_b) &&
                        (y->ph_b == v->ph_b) && (y->ticks_r == v->ticks_r) &&
                        (y->ticks_l == v->ticks_l) && vel_uguale(y->vel_r, v->vel_r) &&
                        vel_uguale(y->vel_l, v->vel_l);
        if (!ok) {
            failures++;
            (void)printf("[FAIL] passo %u: C = (%u %u %u %u %u %u %u %d %d %g %g), "
                         "Simulink = (%u %u %u %u %u %u %u %d %d %g %g)\n",
                         (unsigned int)k,
                         (unsigned int)y->stby, (unsigned int)y->ref, (unsigned int)y->ccr_a,
                         (unsigned int)y->ccr_ph_a, (unsigned int)y->mod_a,
                         (unsigned int)y->ccr_b, (unsigned int)y->ph_b,
                         (int)y->ticks_r, (int)y->ticks_l, (double)y->vel_r, (double)y->vel_l,
                         (unsigned int)v->stby, (unsigned int)v->ref, (unsigned int)v->ccr_a,
                         (unsigned int)v->ccr_ph_a, (unsigned int)v->mod_a,
                         (unsigned int)v->ccr_b, (unsigned int)v->ph_b,
                         (int)v->ticks_r, (int)v->ticks_l, (double)v->vel_r, (double)v->vel_l);
        }
    }

    (void)printf("[SIL] g0_motor_driver : %u/%u PASS\n",
                 (unsigned int)(SIL_MOTOR_LEN - failures), (unsigned int)SIL_MOTOR_LEN);

    failures += prova_nan();

    return (failures == 0U) ? 0 : 1;
}
