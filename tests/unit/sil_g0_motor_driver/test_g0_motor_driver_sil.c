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
 * @brief Duty NaN o infinito su una ruota per volta, driver attivo e comandi
 *        validi: il canale con il valore non valido deve restare fermo, l'altro
 *        applicare il duty.
 * @return Numero di casi falliti.
 */
static uint32_t prova_non_validi(void)
{
    static const float duty[6][2] = {
        { NAN, 0.3F }, { 0.3F, NAN },
        { INFINITY, 0.3F }, { 0.3F, INFINITY },
        { -INFINITY, 0.3F }, { 0.3F, -INFINITY }
    };
    uint32_t failures = 0U;

    for (uint32_t c = 0U; c < 6U; c++) {
        g0_motor_driver_initialize();
        g0_motor_driver_U.enable = true;
        g0_motor_driver_U.a_modulato = true;
        g0_motor_driver_U.duty_r = duty[c][0];
        g0_motor_driver_U.duty_l = duty[c][1];
        /* Spento -> Avvio -> Attivo, con il contatore dei comandi che cambia */
        for (uint16_t k = 1U; k <= 3U; k++) {
            g0_motor_driver_U.cmd_seq = k;
            g0_motor_driver_step();
        }
        const ExtY_g0_motor_driver_T *y = &g0_motor_driver_Y;
        const bool destra = ((c % 2U) == 0U);
        const bool ok = destra
            ? ((y->ccr_a == 0U) && (!y->mod_a) && (y->ccr_b == 14988U))
            : ((y->ccr_b == 0U) && (y->mod_a) && (y->ccr_ph_a == 4160U));
        if (!ok) {
            failures++;
            (void)printf("[FAIL] duty non valido (caso %u) sulla ruota %s\n",
                         (unsigned int)c, destra ? "destra" : "sinistra");
        }
    }
    (void)printf("[SIL] g0_motor_driver duty NaN/inf : %u/6 PASS\n", (unsigned int)(6U - failures));
    return failures;
}

/**
 * @brief Limite del canale A modulato: da ferma un duty di 0,9 diventa 0,4
 *        (CCR di PHASE_A 4480); con la ruota a 1100 conteggi/s (duty 0,70
 *        equivalente) lo stesso 0,9 passa intero (6080); con il canale A
 *        non modulato il limite non c'è (PWM 0,9 di 49960). Con salto_a a 0,45
 *        e 0,5 il limite sale (4640 e 4800); fuori da 0,4..0,5 o NaN resta 0,4.
 * @return Numero di casi falliti.
 */
static uint32_t prova_limite_a(void)
{
    static const struct {
        bool modulato;
        float salto_a;
        uint16_t passo_enc;
        uint16_t ccr_a;
        uint16_t ccr_ph_a;
    } casi[10] = {
        { true, 0.4F, 0U, 49957U, 4480U },
        { true, 0.4F, 11U, 49957U, 6080U },
        { false, 0.4F, 0U, 44964U, 0U },
        { true, 0.45F, 0U, 49957U, 4640U },
        { true, 0.5F, 0U, 49957U, 4800U },
        { true, 0.51F, 0U, 49957U, 4480U },
        { true, 0.0F, 0U, 49957U, 4480U },
        { true, -0.5F, 0U, 49957U, 4480U },
        { true, NAN, 0U, 49957U, 4480U },
        { true, INFINITY, 0U, 49957U, 4480U },
    };
    uint32_t failures = 0U;

    for (uint32_t c = 0U; c < 10U; c++) {
        uint16_t enc = 1000U;
        g0_motor_driver_initialize();
        g0_motor_driver_U.enable = true;
        g0_motor_driver_U.a_modulato = casi[c].modulato;
        g0_motor_driver_U.salto_a = casi[c].salto_a;
        g0_motor_driver_U.duty_r = 0.9F;
        g0_motor_driver_U.duty_l = 0.0F;
        /* In avanti i contatori scendono; 12 periodi riempiono la finestra della velocità */
        for (uint16_t k = 1U; k <= 12U; k++) {
            enc = (uint16_t)(enc - casi[c].passo_enc);
            g0_motor_driver_U.enc_r = enc;
            g0_motor_driver_U.cmd_seq = k;
            g0_motor_driver_step();
        }
        const ExtY_g0_motor_driver_T *y = &g0_motor_driver_Y;
        if ((y->ccr_a != casi[c].ccr_a) || (y->ccr_ph_a != casi[c].ccr_ph_a)) {
            failures++;
            (void)printf("[FAIL] limite canale A, caso %u: ccr_a %u ccr_ph_a %u\n",
                         (unsigned int)c, (unsigned int)y->ccr_a, (unsigned int)y->ccr_ph_a);
        }
    }
    (void)printf("[SIL] g0_motor_driver limite canale A : %u/10 PASS\n",
                 (unsigned int)(10U - failures));
    return failures;
}

/**
 * @brief Esegue la sequenza di riferimento e confronta tutte le uscite,
 *        poi le prove con duty NaN o infinito e del limite del canale A.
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
        g0_motor_driver_U.a_modulato = v->a_modulato;
        g0_motor_driver_U.salto_a = v->salto_a;
        g0_motor_driver_step();

        const bool ok = (y->stby == v->stby) && (y->ref == v->ref) &&
                        (y->ccr_a == v->ccr_a) && (y->ccr_ph_a == v->ccr_ph_a) &&
                        (y->mod_a == v->mod_a) && (y->ph_a == v->ph_a) &&
                        (y->ccr_b == v->ccr_b) &&
                        (y->ph_b == v->ph_b) && (y->ticks_r == v->ticks_r) &&
                        (y->ticks_l == v->ticks_l) && vel_uguale(y->vel_r, v->vel_r) &&
                        vel_uguale(y->vel_l, v->vel_l);
        if (!ok) {
            failures++;
            (void)printf("[FAIL] passo %u: C = (%u %u %u %u %u %u %u %u %d %d %g %g), "
                         "Simulink = (%u %u %u %u %u %u %u %u %d %d %g %g)\n",
                         (unsigned int)k,
                         (unsigned int)y->stby, (unsigned int)y->ref, (unsigned int)y->ccr_a,
                         (unsigned int)y->ccr_ph_a, (unsigned int)y->mod_a, (unsigned int)y->ph_a,
                         (unsigned int)y->ccr_b, (unsigned int)y->ph_b,
                         (int)y->ticks_r, (int)y->ticks_l, (double)y->vel_r, (double)y->vel_l,
                         (unsigned int)v->stby, (unsigned int)v->ref, (unsigned int)v->ccr_a,
                         (unsigned int)v->ccr_ph_a, (unsigned int)v->mod_a, (unsigned int)v->ph_a,
                         (unsigned int)v->ccr_b, (unsigned int)v->ph_b,
                         (int)v->ticks_r, (int)v->ticks_l, (double)v->vel_r, (double)v->vel_l);
        }
    }

    (void)printf("[SIL] g0_motor_driver : %u/%u PASS\n",
                 (unsigned int)(SIL_MOTOR_LEN - failures), (unsigned int)SIL_MOTOR_LEN);

    failures += prova_non_validi();
    failures += prova_limite_a();

    return (failures == 0U) ? 0 : 1;
}
