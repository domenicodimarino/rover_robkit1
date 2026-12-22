/**
 * @file test_g0_motor_ctrl_sil.c
 * @brief Verifica SIL del codice C generato da Embedded Coder per g0_motor_ctrl
 *        contro i vettori di riferimento Simulink, più le proprietà del controllo:
 *        ruota ferma con ingressi non validi, stacco, ruota bloccata, limiti del duty.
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

#include "g0_motor_ctrl.h"
#include "sil_vectors.h"

/** @brief Tolleranza sui duty (stesse operazioni in single). */
#define SIL_DUTY_TOL (1.0e-6F)

/** @brief Riporta il controllo allo stato iniziale con un passo da spento. */
static void azzera(void)
{
    g0_motor_ctrl_U.attivo = false;
    g0_motor_ctrl_U.w_rif_r = 0.0F;
    g0_motor_ctrl_U.w_rif_l = 0.0F;
    g0_motor_ctrl_U.vel_r = 0.0F;
    g0_motor_ctrl_U.vel_l = 0.0F;
    g0_motor_ctrl_U.esame_r = false;
    g0_motor_ctrl_U.esame_l = false;
    g0_motor_ctrl_step();
    g0_motor_ctrl_U.attivo = true;
}

/**
 * @brief Stampa l'esito di una prova.
 * @param nome Nome della prova.
 * @param ok Esito.
 * @return 0 se riuscita, 1 altrimenti.
 */
static uint32_t esito(const char *nome, bool ok)
{
    (void)printf("[%s] %s\n", ok ? "PASS" : "FAIL", nome);
    return ok ? 0U : 1U;
}

/**
 * @brief Ruote ferme con riferimento di 3 rad/s: duty di stacco di almeno 0,35,
 *        mai oltre 0,40; dopo 30 periodi duty zero e ruote segnalate; con il
 *        riferimento a zero la segnalazione sparisce e si può ripartire.
 */
static uint32_t prova_stacco(void)
{
    const ExtY_g0_motor_ctrl_T *y = &g0_motor_ctrl_Y;
    bool ok = true;

    azzera();
    g0_motor_ctrl_U.w_rif_r = 3.0F;
    g0_motor_ctrl_U.w_rif_l = -3.0F;
    for (uint32_t k = 1U; k < 30U; k++) {
        g0_motor_ctrl_step();
        ok = ok && (y->duty_r >= 0.35F) && (y->duty_r <= 0.40F) && (!y->bloccata_r);
        ok = ok && (y->duty_l <= -0.35F) && (y->duty_l >= -0.40F) && (!y->bloccata_l);
    }
    for (uint32_t k = 0U; k < 5U; k++) {
        g0_motor_ctrl_step();
        ok = ok && (fabsf(y->duty_r) <= 0.0F) && y->bloccata_r;
        ok = ok && (fabsf(y->duty_l) <= 0.0F) && y->bloccata_l;
    }
    g0_motor_ctrl_U.w_rif_r = 0.0F;
    g0_motor_ctrl_step();
    ok = ok && (!y->bloccata_r) && y->bloccata_l;
    g0_motor_ctrl_U.w_rif_l = 0.0F;
    g0_motor_ctrl_step();
    ok = ok && (!y->bloccata_l);
    g0_motor_ctrl_U.w_rif_r = 3.0F;
    g0_motor_ctrl_step();
    ok = ok && (y->duty_r >= 0.35F);
    return esito("stacco, ruota bloccata e ripartenza", ok);
}

/**
 * @brief Destra bloccata che dà un conteggio ogni 20 periodi, sinistra in moto: la
 *        destra viene riconosciuta entro 30 periodi e si fermano tutte e due, ma
 *        solo la destra risulta bloccata. Con la destra a zero la sinistra riparte.
 */
static uint32_t prova_bloccata(void)
{
    const ExtY_g0_motor_ctrl_T *y = &g0_motor_ctrl_Y;
    bool ok = true;

    azzera();
    g0_motor_ctrl_U.w_rif_r = 3.0F;
    g0_motor_ctrl_U.w_rif_l = 3.0F;
    g0_motor_ctrl_U.vel_l = 520.0F;
    for (uint32_t k = 1U; k <= 60U; k++) {
        /* La finestra della velocità tiene un conteggio per 10 periodi */
        g0_motor_ctrl_U.vel_r = ((k % 20U) < 10U) ? 10.0F : 0.0F;
        g0_motor_ctrl_step();
        if (k < 30U) {
            ok = ok && (!y->bloccata_r) && (y->duty_l > 0.0F);
        } else {
            ok = ok && y->bloccata_r && (fabsf(y->duty_r) <= 0.0F) && (fabsf(y->duty_l) <= 0.0F);
        }
    }
    g0_motor_ctrl_U.vel_r = 0.0F;
    g0_motor_ctrl_U.vel_l = 0.0F;
    for (uint32_t k = 0U; k < 100U; k++) {
        g0_motor_ctrl_step();
        ok = ok && y->bloccata_r && (!y->bloccata_l) && (fabsf(y->duty_l) <= 0.0F);
    }
    g0_motor_ctrl_U.w_rif_r = 0.0F;
    g0_motor_ctrl_step();
    g0_motor_ctrl_step();
    ok = ok && (!y->bloccata_r) && (!y->bloccata_l) && (y->duty_l > 0.3F);
    return esito("ruota bloccata: ferme tutte e due, segnalata solo quella", ok);
}

/** @brief Encoder in esame per 15 periodi: la ruota ferma si segnala 15 periodi dopo. */
static uint32_t prova_esame(void)
{
    bool ok = true;

    azzera();
    g0_motor_ctrl_U.w_rif_r = 3.0F;
    for (uint32_t k = 1U; k <= 45U; k++) {
        g0_motor_ctrl_U.esame_r = (k > 10U) && (k <= 25U);
        g0_motor_ctrl_step();
        ok = ok && ((k == 45U) ? g0_motor_ctrl_Y.bloccata_r : (!g0_motor_ctrl_Y.bloccata_r));
        ok = ok && ((k == 45U) || (g0_motor_ctrl_Y.duty_r >= 0.35F));
    }
    return esito("encoder in esame: conteggio sospeso", ok);
}

/** @brief Riferimento NaN su una ruota: quella ruota resta con duty zero. */
static uint32_t prova_nan(void)
{
    bool ok;

    azzera();
    g0_motor_ctrl_U.w_rif_r = NAN;
    g0_motor_ctrl_U.w_rif_l = 3.0F;
    g0_motor_ctrl_step();
    ok = (fabsf(g0_motor_ctrl_Y.duty_r) <= 0.0F);
    azzera();
    g0_motor_ctrl_step();
    ok = ok && (fabsf(g0_motor_ctrl_Y.duty_r) <= 0.0F) && (fabsf(g0_motor_ctrl_Y.duty_l) <= 0.0F);
    return esito("riferimento non valido", ok);
}

/**
 * @brief Velocità sempre sotto il riferimento per 5 s, poi riferimento dimezzato e
 *        velocità corrispondente: il duty resta nei limiti e torna libero subito.
 */
static uint32_t prova_accumulo(void)
{
    bool ok = true;

    azzera();
    g0_motor_ctrl_U.w_rif_r = 6.0F;
    g0_motor_ctrl_U.vel_r = 900.0F;
    for (uint32_t k = 0U; k < 500U; k++) {
        g0_motor_ctrl_step();
        ok = ok && (g0_motor_ctrl_Y.duty_r <= 0.9F) && (g0_motor_ctrl_Y.duty_r >= 0.0F);
    }
    ok = ok && g0_motor_ctrl_Y.saturo_r;
    g0_motor_ctrl_U.w_rif_r = 3.0F;
    for (uint32_t k = 0U; k < 10U; k++) {
        g0_motor_ctrl_step();
    }
    ok = ok && (!g0_motor_ctrl_Y.saturo_r) && (g0_motor_ctrl_Y.duty_r < 0.8F);
    return esito("anti-windup", ok);
}

/**
 * @brief Esegue la sequenza di riferimento e confronta tutte le uscite, poi le
 *        prove sulle proprietà del controllo.
 * @return 0 se tutto coincide, 1 altrimenti.
 */
int main(void)
{
    uint32_t falliti = 0U;
    float err_max = 0.0F;

    g0_motor_ctrl_initialize();
    for (uint32_t k = 0U; k < SIL_CTRL_LEN; k++) {
        const sil_ctrl_sample_t *v = &SIL_CTRL_VECTORS[k];
        const ExtY_g0_motor_ctrl_T *y = &g0_motor_ctrl_Y;

        g0_motor_ctrl_U.attivo = v->attivo;
        g0_motor_ctrl_U.w_rif_r = v->w_rif_r;
        g0_motor_ctrl_U.w_rif_l = v->w_rif_l;
        g0_motor_ctrl_U.vel_r = v->vel_r;
        g0_motor_ctrl_U.vel_l = v->vel_l;
        g0_motor_ctrl_U.esame_r = v->esame_r;
        g0_motor_ctrl_U.esame_l = v->esame_l;
        g0_motor_ctrl_step();

        const float err_r = fabsf(y->duty_r - v->duty_r);
        const float err_l = fabsf(y->duty_l - v->duty_l);
        const bool ok = (err_r <= SIL_DUTY_TOL) && (err_l <= SIL_DUTY_TOL) &&
                        (y->saturo_r == v->saturo_r) && (y->saturo_l == v->saturo_l) &&
                        (y->bloccata_r == v->bloccata_r) && (y->bloccata_l == v->bloccata_l);
        err_max = fmaxf(err_max, fmaxf(err_r, err_l));
        if (!ok) {
            falliti++;
            (void)printf("[FAIL] k=%u duty %.7f/%.7f attesi %.7f/%.7f\n", (unsigned int)k,
                         (double)y->duty_r, (double)y->duty_l, (double)v->duty_r, (double)v->duty_l);
        }
    }
    (void)printf("[SIL] g0_motor_ctrl : %u/%u PASS | errore massimo %.1e\n",
                 (unsigned int)(SIL_CTRL_LEN - falliti), (unsigned int)SIL_CTRL_LEN, (double)err_max);

    falliti += prova_stacco();
    falliti += prova_bloccata();
    falliti += prova_esame();
    falliti += prova_nan();
    falliti += prova_accumulo();
    return (falliti == 0U) ? 0 : 1;
}
