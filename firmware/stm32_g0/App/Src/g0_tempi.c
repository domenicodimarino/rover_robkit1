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

void g0_tempi_azzera(volatile g0_tempi_t *t, uint32_t ora)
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
    t->inizio = ora;
    t->adesso = ora;
    t->corse = 0U;
    t->tick_n = 0U;
    t->tick_min = UINT32_MAX;
    t->tick_max = 0U;
    t->tick_oltre = 0U;
    t->annullate = 0U;
    for (uint32_t i = 0U; i < (uint32_t)G0_TEMPI_PARI; i++) {
        t->pari_n[i] = 0U;
        t->pari_max[i] = 0U;
    }
    t->part_n = 0U;
    t->part_max = 0U;
    t->part_saf_max = 0U;
    for (uint32_t i = 0U; i < G0_TEMPI_VOCI; i++) {
        t->voce[i].n = 0U;
        t->voce[i].exec_max = 0U;
        t->voce[i].resp_max = 0U;
        t->voce[i].ultimo = ora;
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

void g0_tempi_job(volatile g0_tempi_voce_t *v, uint32_t exec, uint32_t resp, uint32_t ora)
{
    v->n++;
    if (exec > v->exec_max) {
        v->exec_max = exec;
        v->ultimo = ora;
    }
    if (resp > v->resp_max) {
        v->resp_max = resp;
        v->ultimo = ora;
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

void g0_tempi_tick(volatile g0_tempi_t *t, uint32_t val)
{
    uint32_t cicli = (val == 0U) ? 0U : ((G0_TEMPI_CICLI_TICK - 1U) - val);

    t->tick_n++;
    if (cicli < t->tick_min) {
        t->tick_min = cicli;
    }
    if (cicli > t->tick_max) {
        t->tick_max = cicli;
    }
    if (cicli > G0_TEMPI_TICK_CICLI) {
        t->tick_oltre++;
    }
}

void g0_tempi_pari(volatile g0_tempi_t *t, g0_tempi_pari_t chi, uint32_t cicli)
{
    t->pari_n[chi]++;
    if (cicli > t->pari_max[chi]) {
        t->pari_max[chi] = cicli;
    }
}

void g0_tempi_partenza(volatile g0_tempi_t *t, uint32_t ritardo, bool safety)
{
    if (safety) {
        if (ritardo > t->part_saf_max) {
            t->part_saf_max = ritardo;
        }
    } else {
        t->part_n++;
        if (ritardo > t->part_max) {
            t->part_max = ritardo;
        }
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
