/**
 * @file g0_ruote.c
 * @brief Controllo di velocità delle due ruote: anticipo, PID, stacco e limiti del duty.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g0_ruote.h"

#include <math.h>

/* Valori del banco a ruote sollevate (6 V), gli stessi di g0_pid_params.m */
#define TS              (0.01F)                    /* passo [s] */
#define R_RUOTA         (0.0325F)                  /* raggio [m] */
#define RAD_PER_CONT    (0.00575383287F)           /* 2 pi / 1092 */

/* Riferimenti [rad/s] */
#define W_MAX           (0.20F / R_RUOTA)          /* 0,20 m/s per ruota */
#define W_VALIDA        (1.01F * W_MAX)            /* oltre, riferimento non valido */
#define W_MIN           (0.5F)                     /* sotto, la ruota resta ferma */
#define DW_MAX          ((1.0F * TS) / R_RUOTA)    /* variazione in un passo a 1 m/s^2 */
#define FILTRO_RIF      (0.117503099F)             /* 1 - exp(-Ts / 0,08 s) */

/* Anticipo: inverso di K/(tau s + 1) con attrito */
#define K_NOM           (9.0F)                     /* [rad/s per duty 1] */
#define ATTRITO         (0.095F)                   /* duty perso in moto */
#define TAU_ANT         (0.03F)                    /* [s] */

/* Partenza da ferma */
#define VEL_MOTO        (50.0F)                    /* sotto, ruota ferma [conteggi/s] */
#define STACCO          (0.35F)                    /* duty minimo iniziale */
#define STACCO_PASSO    (0.005F)                   /* aumento a ogni periodo senza moto */
#define N_STACCO        (30U)                      /* periodi prima di rinunciare: 0,3 s */

/* Limiti del duty, uguali a quelli di g0_motor_driver */
#define DUTY_MAX        (0.9F)
#define DUTY_SALTO      (0.4F)                     /* distanza dal duty della velocità */
#define DUTY_PER_VEL    (1.0F / 1570.0F)           /* [duty per conteggio/s] */

/**
 * @brief Limita un valore tra due estremi.
 * @param x   Valore.
 * @param min Estremo inferiore.
 * @param max Estremo superiore.
 * @return Valore limitato.
 */
static float limita(float x, float min, float max)
{
    return fminf(fmaxf(x, min), max);
}

/**
 * @brief Azzera PID e riferimenti di una ruota; la segnalazione di blocco non cambia.
 * @param s Stato della ruota.
 */
static void ruota_ferma(g0_ruota_t *s)
{
    pid_azzera(&s->pid);
    s->rif_prec = 0.0F;
    s->rif_fil = 0.0F;
    s->n_fermo = 0U;
}

/**
 * @brief Passo di una ruota in marcia.
 * @param s      Stato della ruota.
 * @param rif    Velocità richiesta, valida e non nulla [rad/s].
 * @param vel    Velocità misurata [conteggi/s].
 * @param esame  Encoder in esame: i periodi senza moto non si contano.
 * @param saturo Vero se il duty è stato limitato.
 * @return Duty da applicare.
 */
static float ruota_marcia(g0_ruota_t *s, float rif, float vel, bool esame, bool *saturo)
{
    /* Kp [duty/(rad/s)], Ki [duty/rad]; Kd nullo: la derivata amplifica la quantizzazione */
    static const pid_param_t PID_RUOTA = {
        .kp    = 0.04F,
        .ki_ts = 0.8F * TS,
        .kd_ts = 0.0F,
        .i_max = 0.35F
    };
    const float verso = (rif < 0.0F) ? -1.0F : 1.0F;
    const float w = vel * RAD_PER_CONT;
    const float d_vel = vel * DUTY_PER_VEL;
    const bool ferma = (fabsf(vel) < VEL_MOTO);
    float d_rif;
    float errore;
    float anticipo;
    float u;
    float duty;

    if ((s->rif_prec * verso) < 0.0F) {
        s->pid.integ = 0.0F;
    }

    /* Anticipo sul riferimento, PID sull'errore dal riferimento filtrato */
    d_rif = limita(rif - s->rif_prec, -DW_MAX, DW_MAX);
    s->rif_prec = rif;
    s->rif_fil += (rif - s->rif_fil) * FILTRO_RIF;
    errore = s->rif_fil - w;
    anticipo = (rif / K_NOM) + (ATTRITO * verso) + ((TAU_ANT / (K_NOM * TS)) * d_rif);
    u = anticipo + pid_uscita(&PID_RUOTA, &s->pid, errore, w);

    /* Stacco: da ferma il duty parte da un minimo che cresce a ogni periodo */
    if (ferma) {
        const float minimo = fminf(STACCO + (STACCO_PASSO * (float)s->n_fermo), DUTY_SALTO);

        if ((u * verso) < minimo) {
            u = minimo * verso;
        }
        if (!esame) {
            s->n_fermo++;
        }
        s->bloccata = (s->n_fermo >= N_STACCO);
    } else {
        s->n_fermo = 0U;
    }

    /* Mai contro il riferimento, poi salto rispetto alla velocità e duty massimo */
    duty = ((u * verso) < 0.0F) ? 0.0F : u;
    duty = limita(duty, d_vel - DUTY_SALTO, d_vel + DUTY_SALTO);
    duty = limita(duty, -DUTY_MAX, DUTY_MAX);
    *saturo = (fabsf(duty - u) > 0.0F);

    if (!ferma) {
        pid_integra(&PID_RUOTA, &s->pid, errore, u, duty);
    }
    return s->bloccata ? 0.0F : duty;
}

/**
 * @brief Passo di una ruota.
 * @param s      Stato della ruota.
 * @param attivo Falso: ruota ferma.
 * @param w_rif  Velocità richiesta [rad/s]; se non valida conta come zero.
 * @param vel    Velocità misurata [conteggi/s].
 * @param altra  L'altra ruota era bloccata al passo precedente.
 * @param esame  Encoder in esame: i periodi senza moto non si contano.
 * @param saturo Vero se il duty è stato limitato.
 * @return Duty da applicare.
 */
static float ruota_passo(g0_ruota_t *s, bool attivo, float w_rif, float vel, bool altra,
                         bool esame, bool *saturo)
{
    /* Falso anche per un riferimento NaN */
    const bool in_marcia = attivo && (fabsf(w_rif) <= W_VALIDA) && (fabsf(w_rif) >= W_MIN);
    float duty = 0.0F;

    *saturo = false;
    if (!in_marcia) {
        ruota_ferma(s);
        s->bloccata = false;
    } else if (s->bloccata) {
        /* Ferma finché il riferimento non torna a zero */
    } else if (altra) {
        ruota_ferma(s);
    } else {
        duty = ruota_marcia(s, w_rif, vel, esame, saturo);
    }
    return duty;
}

void g0_ruote_init(g0_ruote_t *s)
{
    ruota_ferma(&s->r);
    ruota_ferma(&s->l);
    s->r.bloccata = false;
    s->l.bloccata = false;
}

void g0_ruote_passo(g0_ruote_t *s, const g0_ruote_in_t *in, g0_ruote_out_t *out)
{
    const bool prima_r = s->r.bloccata;
    const bool prima_l = s->l.bloccata;
    const float massimo = fmaxf(fabsf(in->w_rif_r), fabsf(in->w_rif_l));
    float w_r = in->w_rif_r;
    float w_l = in->w_rif_l;

    /* Oltre il massimo si riducono tutte e due in proporzione: la curva resta la stessa */
    if (massimo > W_MAX) {
        const float scala = W_MAX / massimo;

        w_r *= scala;
        w_l *= scala;
    }

    out->duty_r = ruota_passo(&s->r, in->attivo, w_r, in->vel_r, prima_l, in->esame_r,
                              &out->saturo_r);
    out->duty_l = ruota_passo(&s->l, in->attivo, w_l, in->vel_l, prima_r, in->esame_l,
                              &out->saturo_l);
    out->bloccata_r = s->r.bloccata;
    out->bloccata_l = s->l.bloccata;
    if (out->bloccata_r || out->bloccata_l) {
        out->duty_r = 0.0F;
        out->duty_l = 0.0F;
    }
}
