/**
 * @file test_pid_g0.c
 * @brief Prove di pid_controller e g0_ruote: termini P, I e D, clamping, azzeramento e
 *        confronto con i vettori Simulink di g0_motor_ctrl.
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

#include "g0_ruote.h"
#include "pid_controller.h"
#include "sil_vectors.h"

/** @brief Tolleranza sui duty rispetto al modello. */
#define TOL_DUTY (1.0e-6F)
/** @brief Tolleranza nelle prove sui singoli termini. */
#define TOL (1.0e-6F)

static uint32_t falliti;

static void esito(const char *nome, bool ok)
{
    (void)printf("[%s] %s\n", ok ? "PASS" : "FAIL", nome);
    if (!ok) {
        falliti++;
    }
}

static bool vicino(float a, float b)
{
    return fabsf(a - b) <= TOL;
}

/** @brief Ogni termine da solo, con valori calcolati a mano. */
static void prova_termini(void)
{
    const pid_param_t p = {.kp = 2.0F, .ki_ts = 0.5F, .kd_ts = 10.0F, .i_max = 100.0F};
    pid_stato_t s;
    bool ok;

    pid_azzera(&s);
    /* Primo passo: solo P, la derivata non ha ancora una misura precedente */
    ok = vicino(pid_uscita(&p, &s, 3.0F, 1.0F), 6.0F);
    pid_integra(&p, &s, 3.0F, 6.0F, 6.0F);
    ok = ok && vicino(s.integ, 1.5F);
    /* P = 4, I = 1,5, D = 10 * (1,2 - 1,0) = 2 */
    ok = ok && vicino(pid_uscita(&p, &s, 2.0F, 1.2F), 3.5F);
    esito("termini P, I e D", ok);

    /* Un salto del riferimento a misura ferma non passa dalla derivata */
    ok = vicino(pid_uscita(&p, &s, 5.0F, 1.2F), 11.5F);
    esito("derivata sulla misura", ok);

    pid_azzera(&s);
    ok = vicino(pid_uscita(&p, &s, 0.0F, 7.0F), 0.0F);
    esito("azzeramento", ok);
}

/** @brief Clamping: integrale fermo solo se il comando è limitato nel verso dell'errore. */
static void prova_clamping(void)
{
    const pid_param_t p = {.kp = 0.0F, .ki_ts = 0.1F, .kd_ts = 0.0F, .i_max = 0.35F};
    pid_stato_t s;
    bool ok;

    pid_azzera(&s);
    pid_integra(&p, &s, 1.0F, 1.2F, 0.9F);
    ok = vicino(s.integ, 0.0F);
    pid_integra(&p, &s, -1.0F, -1.2F, -0.9F);
    ok = ok && vicino(s.integ, 0.0F);
    pid_integra(&p, &s, -1.0F, 1.2F, 0.9F);
    ok = ok && vicino(s.integ, -0.1F);
    for (uint32_t k = 0U; k < 100U; k++) {
        pid_integra(&p, &s, 1.0F, 0.5F, 0.5F);
    }
    ok = ok && vicino(s.integ, 0.35F);
    esito("anti-windup a clamping", ok);
}

/** @brief Riferimenti non validi, stato spento e azzeramento dopo un blocco. */
static void prova_ruote(void)
{
    g0_ruote_t s;
    g0_ruote_out_t y;
    g0_ruote_in_t u = {.attivo = true, .w_rif_r = NAN, .w_rif_l = INFINITY};
    bool ok = true;

    g0_ruote_init(&s);
    for (uint32_t k = 0U; k < 50U; k++) {
        g0_ruote_passo(&s, &u, &y);
        ok = ok && (fabsf(y.duty_r) <= 0.0F) && (fabsf(y.duty_l) <= 0.0F);
        ok = ok && (!y.bloccata_r) && (!y.bloccata_l);
    }
    esito("riferimenti NaN e infinito", ok);

    u.w_rif_r = 3.0F;
    u.w_rif_l = 3.0F;
    for (uint32_t k = 0U; k < 30U; k++) {
        g0_ruote_passo(&s, &u, &y);
    }
    ok = y.bloccata_r && y.bloccata_l && (fabsf(y.duty_r) <= 0.0F);
    u.attivo = false;
    g0_ruote_passo(&s, &u, &y);
    ok = ok && (!y.bloccata_r) && (!y.bloccata_l);
    u.attivo = true;
    g0_ruote_passo(&s, &u, &y);
    ok = ok && vicino(y.duty_r, fmaxf(y.duty_r, 0.35F));
    esito("blocco azzerato da spento", ok);
}

/** @brief Da ferme: duty da 0,35 a 0,40, blocco esattamente dopo 30 periodi, ripartenza. */
static void prova_stacco(void)
{
    g0_ruote_t s;
    g0_ruote_out_t y;
    g0_ruote_in_t u = {.attivo = true, .w_rif_r = 3.0F, .w_rif_l = -3.0F};
    bool ok = true;

    g0_ruote_init(&s);
    for (uint32_t k = 1U; k < 30U; k++) {
        g0_ruote_passo(&s, &u, &y);
        ok = ok && (y.duty_r >= 0.35F) && (y.duty_r <= 0.40F) && (!y.bloccata_r);
        ok = ok && (y.duty_l <= -0.35F) && (y.duty_l >= -0.40F) && (!y.bloccata_l);
    }
    g0_ruote_passo(&s, &u, &y);
    ok = ok && y.bloccata_r && y.bloccata_l && (fabsf(y.duty_r) <= 0.0F) && (fabsf(y.duty_l) <= 0.0F);
    u.w_rif_r = 0.0F;
    g0_ruote_passo(&s, &u, &y);
    ok = ok && (!y.bloccata_r) && y.bloccata_l;
    u.w_rif_l = 0.0F;
    g0_ruote_passo(&s, &u, &y);
    u.w_rif_r = 3.0F;
    g0_ruote_passo(&s, &u, &y);
    ok = ok && (!y.bloccata_l) && (y.duty_r >= 0.35F);
    esito("stacco, blocco dopo 30 periodi e ripartenza", ok);
}

/** @brief Destra ferma e sinistra in moto: si fermano tutte e due, segnalata solo la destra. */
static void prova_bloccata(void)
{
    g0_ruote_t s;
    g0_ruote_out_t y;
    g0_ruote_in_t u = {.attivo = true, .w_rif_r = 3.0F, .w_rif_l = 3.0F, .vel_l = 520.0F};
    bool ok = true;

    g0_ruote_init(&s);
    for (uint32_t k = 1U; k <= 60U; k++) {
        g0_ruote_passo(&s, &u, &y);
        if (k < 30U) {
            ok = ok && (!y.bloccata_r) && (y.duty_l > 0.0F);
        } else {
            ok = ok && y.bloccata_r && (fabsf(y.duty_r) <= 0.0F) && (fabsf(y.duty_l) <= 0.0F);
        }
    }
    /* La sinistra, ferma per l'arresto comune, non deve risultare bloccata */
    u.vel_l = 0.0F;
    for (uint32_t k = 0U; k < 100U; k++) {
        g0_ruote_passo(&s, &u, &y);
        ok = ok && y.bloccata_r && (!y.bloccata_l) && (fabsf(y.duty_l) <= 0.0F);
    }
    u.w_rif_r = 0.0F;
    g0_ruote_passo(&s, &u, &y);
    g0_ruote_passo(&s, &u, &y);
    ok = ok && (!y.bloccata_r) && (!y.bloccata_l) && (y.duty_l > 0.3F);
    esito("una ruota bloccata: ferme tutte e due, segnalata solo quella", ok);
}

/** @brief Encoder in esame per 15 periodi: il blocco arriva 15 periodi dopo. */
static void prova_esame(void)
{
    g0_ruote_t s;
    g0_ruote_out_t y;
    g0_ruote_in_t u = {.attivo = true, .w_rif_r = 3.0F, .w_rif_l = -3.0F};
    bool ok = true;

    g0_ruote_init(&s);
    for (uint32_t k = 1U; k <= 45U; k++) {
        u.esame_r = (k > 10U) && (k <= 25U);
        u.esame_l = u.esame_r;
        g0_ruote_passo(&s, &u, &y);
        ok = ok && (y.bloccata_r == (k == 45U)) && (y.bloccata_l == (k == 45U));
        ok = ok && ((k == 45U) || (y.duty_r >= 0.35F));
    }
    esito("encoder in esame: conteggio sospeso", ok);
}

/** @brief Duty massimo, inversione diretta e riferimento NaN su una sola ruota. */
static void prova_limiti(void)
{
    g0_ruote_t s;
    g0_ruote_out_t y;
    g0_ruote_in_t u = {.attivo = true, .w_rif_r = 6.0F, .w_rif_l = 6.0F, .vel_r = 900.0F, .vel_l = 900.0F};
    bool ok = true;

    g0_ruote_init(&s);
    for (uint32_t k = 0U; k < 500U; k++) {
        g0_ruote_passo(&s, &u, &y);
        ok = ok && (y.duty_r <= 0.9F) && (y.duty_r >= 0.0F);
    }
    ok = ok && vicino(y.duty_r, 0.9F) && y.saturo_r;
    esito("duty massimo 0,9", ok);

    u.w_rif_r = 3.0F;
    for (uint32_t k = 0U; k < 10U; k++) {
        g0_ruote_passo(&s, &u, &y);
    }
    esito("uscita dalla saturazione", (!y.saturo_r) && (y.duty_r < 0.8F));

    /* Dall'integrale positivo a un riferimento negativo senza passare da zero */
    ok = (s.r.pid.integ > 0.05F);
    u.w_rif_r = -3.0F;
    u.vel_r = 0.0F;
    g0_ruote_passo(&s, &u, &y);
    ok = ok && vicino(s.r.pid.integ, 0.0F) && (y.duty_r <= 0.0F);
    esito("inversione: integrale azzerato", ok);

    u.w_rif_r = NAN;
    g0_ruote_passo(&s, &u, &y);
    esito("NaN su una ruota sola", (fabsf(y.duty_r) <= 0.0F) && (y.duty_l > 0.0F));
}

/** @brief Stessi ingressi e stesse uscite del modello Simulink. */
static void prova_vettori(void)
{
    g0_ruote_t s;
    uint32_t diversi = 0U;
    float err_max = 0.0F;

    g0_ruote_init(&s);
    for (uint32_t k = 0U; k < SIL_CTRL_LEN; k++) {
        const sil_ctrl_sample_t *v = &SIL_CTRL_VECTORS[k];
        const g0_ruote_in_t u = {v->attivo, v->w_rif_r, v->w_rif_l, v->vel_r, v->vel_l,
                                  v->esame_r, v->esame_l};
        g0_ruote_out_t y;
        float err;

        g0_ruote_passo(&s, &u, &y);
        err = fmaxf(fabsf(y.duty_r - v->duty_r), fabsf(y.duty_l - v->duty_l));
        err_max = fmaxf(err_max, err);
        if (!((err <= TOL_DUTY) && (y.saturo_r == v->saturo_r) && (y.saturo_l == v->saturo_l) &&
              (y.bloccata_r == v->bloccata_r) && (y.bloccata_l == v->bloccata_l))) {
            diversi++;
            (void)printf("  k=%u duty %.7f/%.7f attesi %.7f/%.7f saturo %d/%d attesi %d/%d\n",
                         (unsigned int)k, (double)y.duty_r, (double)y.duty_l, (double)v->duty_r,
                         (double)v->duty_l, y.saturo_r, y.saturo_l, v->saturo_r, v->saturo_l);
        }
    }
    (void)printf("[PID G0] %u/%u PASS | errore massimo %.1e\n", (unsigned int)(SIL_CTRL_LEN - diversi),
                 (unsigned int)SIL_CTRL_LEN, (double)err_max);
    falliti += diversi;
}

int main(void)
{
    prova_termini();
    prova_clamping();
    prova_ruote();
    prova_stacco();
    prova_bloccata();
    prova_esame();
    prova_limiti();
    prova_vettori();
    return (falliti == 0U) ? 0 : 1;
}
