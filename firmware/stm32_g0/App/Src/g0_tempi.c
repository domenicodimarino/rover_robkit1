/**
 * @file g0_tempi.c
 * @brief Conti e registro dei tempi del G0.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g0_tempi.h"

#define TICK_US   (1000U)
#define RX_1MS    (1000U)
#define RX_5MS    (5000U)

void g0_tempi_azzera(volatile g0_tempi_t *t)
{
    t->magic = G0_TEMPI_MAGIC;
    t->isr_n = 0U;
    t->isr_max = 0U;
    t->isr_ritardo = 0U;
    t->sez_n = 0U;
    t->sez_max = 0U;
    t->rx_n = 0U;
    t->rx_min = UINT32_MAX;
    t->rx_sotto_1ms = 0U;
    t->rx_sotto_5ms = 0U;
    t->senza_avviso = 0U;
    for (uint32_t i = 0U; i < G0_TEMPI_VOCI; i++) {
        t->voce[i].n = 0U;
        t->voce[i].exec_max = 0U;
        t->voce[i].resp_max = 0U;
    }
    t->azzera = 0U;
}

uint32_t g0_tempi_da_tick(uint32_t tick, uint32_t val, bool in_attesa)
{
    uint32_t us = tick * TICK_US;

    if (in_attesa) {
        us += TICK_US;
    }
    /* A zero il contatore ha appena chiuso il tick: la frazione è già quella nuova */
    if (val != 0U) {
        us += (G0_TEMPI_CICLI_TICK - 1U - val) / G0_TEMPI_CICLI_US;
    }
    return us;
}

uint32_t g0_tempi_cicli(uint32_t inizio, uint32_t fine)
{
    return (inizio >= fine) ? (inizio - fine) : ((inizio + G0_TEMPI_CICLI_TICK) - fine);
}

void g0_tempi_job(volatile g0_tempi_voce_t *v, uint32_t exec, uint32_t resp)
{
    v->n++;
    if (exec > v->exec_max) {
        v->exec_max = exec;
    }
    if (resp > v->resp_max) {
        v->resp_max = resp;
    }
}

void g0_tempi_sezione(volatile g0_tempi_t *t, uint32_t cicli)
{
    t->sez_n++;
    if (cicli > t->sez_max) {
        t->sez_max = cicli;
    }
}

void g0_tempi_isr(volatile g0_tempi_t *t, uint32_t cicli, uint32_t ritardo)
{
    t->isr_n++;
    if (cicli > t->isr_max) {
        t->isr_max = cicli;
    }
    if (ritardo > t->isr_ritardo) {
        t->isr_ritardo = ritardo;
    }
}

void g0_tempi_rx(volatile g0_tempi_t *t, uint32_t distanza)
{
    t->rx_n++;
    if (distanza < t->rx_min) {
        t->rx_min = distanza;
    }
    if (distanza < RX_1MS) {
        t->rx_sotto_1ms++;
    }
    if (distanza < RX_5MS) {
        t->rx_sotto_5ms++;
    }
}
