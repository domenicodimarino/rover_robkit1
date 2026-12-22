/**
 * @file pid_controller.c
 * @brief PID discreto a passo fisso con anti-windup a clamping.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "pid_controller.h"

#include <math.h>

void pid_azzera(pid_stato_t *s)
{
    s->integ = 0.0F;
    s->misura_prec = 0.0F;
    s->avviato = false;
}

float pid_uscita(const pid_param_t *p, pid_stato_t *s, float errore, float misura)
{
    float derivata = 0.0F;

    if (s->avviato) {
        derivata = p->kd_ts * (misura - s->misura_prec);
    }
    s->misura_prec = misura;
    s->avviato = true;
    return ((p->kp * errore) + s->integ) - derivata;
}

void pid_integra(const pid_param_t *p, pid_stato_t *s, float errore, float richiesto,
                 float applicato)
{
    /* Positivo: il comando è stato ridotto nello stesso verso in cui spinge l'errore */
    const float eccesso = (richiesto - applicato) * errore;

    if (!(eccesso > 0.0F)) {
        s->integ = fminf(fmaxf(s->integ + (p->ki_ts * errore), -p->i_max), p->i_max);
    }
}
