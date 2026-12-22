/**
 * @file test_g0_comandi_sil.c
 * @brief Verifica SIL del codice C generato da Embedded Coder per g0_comandi contro i
 *        vettori di riferimento Simulink, e tempi degli stati contro ROVER_TIMEOUT_G0_CMD_MS.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "g0_comandi.h"
#include "rover_params.h"
#include "sil_vectors.h"

#define ATTIVO   (1U)
#define SCADUTO  (2U)
#define ESTOP    (3U)
#define PERIODI  (ROVER_TIMEOUT_G0_CMD_MS / ROVER_PERIOD_FAST_MS)

static uint32_t s_ko = 0U;

static void verifica(bool ok, const char *nome)
{
    if (!ok) {
        s_ko++;
    }
    (void)printf("[%s] %s\n", ok ? "PASS" : "FAIL", nome);
}

static void passo(bool cmd, bool estop)
{
    g0_comandi_U.cmd_nuovo = cmd;
    g0_comandi_U.v_cmd = 100;
    g0_comandi_U.omega_cmd = -200;
    g0_comandi_U.freno_cmd = 0U;
    g0_comandi_U.fermo = false;
    g0_comandi_U.estop_nuovo = estop;
    g0_comandi_step();
}

/* Periodi senza ingressi prima di lasciare lo stato indicato */
static uint32_t durata(uint8_t stato)
{
    uint32_t n = 0U;

    while ((g0_comandi_Y.stato == stato) && (n < 1000U)) {
        passo(false, false);
        n++;
    }
    return n;
}

int main(void)
{
    uint32_t errati = 0U;

    g0_comandi_initialize();
    for (uint32_t k = 0U; k < SIL_COMANDI_LEN; k++) {
        const sil_comandi_sample_t *v = &SIL_COMANDI_VECTORS[k];

        g0_comandi_U.cmd_nuovo = v->cmd_nuovo;
        g0_comandi_U.v_cmd = v->v_cmd;
        g0_comandi_U.omega_cmd = v->omega_cmd;
        g0_comandi_U.freno_cmd = v->freno_cmd;
        g0_comandi_U.estop_nuovo = v->estop_nuovo;
        g0_comandi_U.fermo = v->fermo;
        g0_comandi_step();
        if ((g0_comandi_Y.stato != v->stato) || (g0_comandi_Y.v_rif != v->v_rif) ||
            (g0_comandi_Y.omega_rif != v->omega_rif) || (g0_comandi_Y.freno_rif != v->freno_rif)) {
            errati++;
            (void)printf("[FAIL] periodo %u: stato C = %u, Simulink = %u\n", (unsigned int)k,
                         (unsigned int)g0_comandi_Y.stato, (unsigned int)v->stato);
        }
    }
    (void)printf("[SIL] g0_comandi : %u/%u PASS\n", (unsigned int)(SIL_COMANDI_LEN - errati),
                 (unsigned int)SIL_COMANDI_LEN);

    /* La sequenza finisce in stop: dopo la scadenza si riparte con un comando */
    for (uint32_t k = 0U; k < PERIODI; k++) {
        passo(false, false);
    }
    verifica(g0_comandi_Y.stato == ESTOP, "stop: senza comandi non si esce");
    passo(true, false);
    verifica((g0_comandi_Y.stato == ATTIVO) && (g0_comandi_Y.v_rif == 100) &&
             (g0_comandi_Y.omega_rif == -200), "stop: si esce con un comando");
    verifica(durata(ATTIVO) == PERIODI, "scadenza dei comandi dopo ROVER_TIMEOUT_G0_CMD_MS");
    verifica((g0_comandi_Y.stato == SCADUTO) && (g0_comandi_Y.v_rif == 0) &&
             (g0_comandi_Y.freno_rif == (uint8_t)ROVER_BRAKE_SMOOTH), "scaduto: fermo con frenata dolce");
    passo(true, true);
    verifica((g0_comandi_Y.stato == ESTOP) && (g0_comandi_Y.v_rif == 0) &&
             (g0_comandi_Y.freno_rif == (uint8_t)ROVER_BRAKE_EMERGENCY), "stop insieme a un comando: vince lo stop");
    for (uint32_t k = 1U; k < PERIODI; k++) {
        passo(true, false);
        errati += (g0_comandi_Y.stato == ESTOP) ? 0U : 1U;
    }
    passo(true, false);
    verifica((errati == 0U) && (g0_comandi_Y.stato == ATTIVO), "stop: uscita solo dopo ROVER_TIMEOUT_G0_CMD_MS");

    /* Un solo comando di emergenza, poi comandi normali: si riparte solo da fermi */
    g0_comandi_U.freno_cmd = (uint8_t)ROVER_BRAKE_EMERGENCY;
    g0_comandi_U.cmd_nuovo = true;
    g0_comandi_step();
    for (uint32_t k = 0U; k < 50U; k++) {
        passo(true, false);
        errati += ((g0_comandi_Y.v_rif == 0) &&
                   (g0_comandi_Y.freno_rif == (uint8_t)ROVER_BRAKE_EMERGENCY)) ? 0U : 1U;
    }
    g0_comandi_U.fermo = true;
    g0_comandi_step();
    verifica((errati == 0U) && (g0_comandi_Y.v_rif == 100) && (g0_comandi_Y.freno_rif == 0U),
             "emergenza: tenuta fino a rover fermo");

    return ((errati == 0U) && (s_ko == 0U)) ? 0 : 1;
}
