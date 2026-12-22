/**
 * @file test_g0_fdir_sil.c
 * @brief Verifica SIL del codice C generato da Embedded Coder per g0_fdir contro
 *        i vettori di riferimento Simulink, più i tempi di conferma dei guasti.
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
#include <string.h>

#include "g0_fdir/g0_fdir.h"
#include "sil_vectors.h"

/** @brief Tolleranza relativa sulle uscite in virgola mobile. */
#define SIL_TOL (1.0e-5F)

/** @brief Riporta il modello allo stato dell'accensione, con ingressi regolari. */
static void riparti(void)
{
    (void)memset(&g0_fdir_DW, 0, sizeof(g0_fdir_DW));
    (void)memset(&g0_fdir_B, 0, sizeof(g0_fdir_B));
    (void)memset(&g0_fdir_U, 0, sizeof(g0_fdir_U));
    g0_fdir_initialize();
    g0_fdir_U.stby = true;
    g0_fdir_U.linea_alta = true;
    g0_fdir_U.vbatt_mv = 6000U;
}

static bool vicini(float a, float b)
{
    return fabsf(a - b) <= (SIL_TOL * fmaxf(1.0F, fabsf(b)));
}

/** @brief Periodi fino alla comparsa dei bit indicati, al massimo 1000. */
static uint32_t periodi_fino_a(uint8_t bit)
{
    uint32_t n = 0U;

    do {
        g0_fdir_step();
        n++;
    } while (((g0_fdir_Y.guasti & bit) != bit) && (n < 1000U));
    return n;
}

static uint32_t esito(const char *nome, bool ok)
{
    (void)printf("[%s] %s\n", ok ? "PASS" : "FAIL", nome);
    return ok ? 0U : 1U;
}

/** @brief Linea sempre bassa: guasto alla quindicesima lettura, 14 non bastano; resta. */
static uint32_t prova_driver(void)
{
    bool ok = true;

    riparti();
    for (uint32_t k = 0U; k < 20U; k++) {
        g0_fdir_step();
    }
    g0_fdir_U.linea_alta = false;
    for (uint32_t k = 0U; k < 14U; k++) {
        g0_fdir_step();
        ok = ok && (g0_fdir_Y.guasti == 0U);
    }
    g0_fdir_U.linea_alta = true;
    for (uint32_t k = 0U; k < 50U; k++) {
        g0_fdir_step();
        ok = ok && (g0_fdir_Y.guasti == 0U);
    }
    g0_fdir_U.linea_alta = false;
    ok = ok && (periodi_fino_a(3U) == 15U) && g0_fdir_Y.ferma;
    g0_fdir_U.linea_alta = true;
    g0_fdir_U.stby = false;
    for (uint32_t k = 0U; k < 300U; k++) {
        g0_fdir_step();
        ok = ok && (g0_fdir_Y.guasti == 3U) && g0_fdir_Y.ferma;
    }
    return esito("driver: 15 letture basse, definitivo", ok);
}

/** @brief Tensione bassa per 0,5 s: guasto senza accusare il driver; rientro dopo 2 s. */
static uint32_t prova_tensione(void)
{
    bool ok;
    uint32_t n = 0U;

    riparti();
    g0_fdir_step();
    g0_fdir_U.vbatt_mv = 3900U;
    g0_fdir_U.linea_alta = false;
    ok = (periodi_fino_a(128U) == 50U) && (g0_fdir_Y.guasti == 128U) && g0_fdir_Y.ferma;
    g0_fdir_U.linea_alta = true;
    g0_fdir_U.vbatt_mv = 4600U;
    while (g0_fdir_Y.ferma && (n < 1000U)) {
        g0_fdir_step();
        n++;
    }
    ok = ok && (n == 200U) && (g0_fdir_Y.guasti == 0U);

    riparti();
    g0_fdir_U.vbatt_mv = 0U;
    n = periodi_fino_a(128U);
    ok = ok && (n >= 249U) && (n <= 251U);
    return esito("tensione: conferma, rientro e attesa all'accensione", ok);
}

/**
 * @brief Esegue i casi di riferimento e confronta tutte le uscite, poi le prove
 *        sui tempi di conferma.
 * @return 0 se tutto coincide, 1 altrimenti.
 */
int main(void)
{
    /* Bit che devono comparire in ogni caso (simula_fdir in run_g0_codegen.m) */
    static const uint8_t BIT_ATTESI[SIL_FDIR_CASI] = { 0x43U, 0x80U, 0x68U, 0x04U, 0x70U };
    uint32_t falliti = 0U;
    bool attesi = true;
    const ExtY_g0_fdir_T *y = &g0_fdir_Y;

    for (uint32_t c = 0U; c < SIL_FDIR_CASI; c++) {
        uint8_t visti = 0U;

        riparti();
        for (uint32_t k = 0U; k < SIL_FDIR_LEN; k++) {
            const sil_fdir_sample_t *v = &SIL_FDIR_VECTORS[c][k];

            g0_fdir_U.stby = v->stby;
            g0_fdir_U.linea_alta = v->linea_alta;
            g0_fdir_U.vbatt_mv = v->vbatt_mv;
            g0_fdir_U.imu_guasta = v->imu_guasta;
            g0_fdir_U.gyro_z = v->gyro_z;
            g0_fdir_U.vel_r = v->vel_r;
            g0_fdir_U.vel_l = v->vel_l;
            g0_fdir_U.ticks_r = v->ticks_r;
            g0_fdir_U.ticks_l = v->ticks_l;
            g0_fdir_U.w_rif_r = v->w_rif_r;
            g0_fdir_U.w_rif_l = v->w_rif_l;
            g0_fdir_U.bloccata_r = v->bloccata_r;
            g0_fdir_U.bloccata_l = v->bloccata_l;
            g0_fdir_U.v_cmd = v->v_cmd;
            g0_fdir_U.omega_cmd = v->omega_cmd;
            g0_fdir_step();
            visti |= y->guasti;

            const bool ok = (y->guasti == v->guasti) && (y->ferma == v->ferma) &&
                            vicini(y->v_rif, v->v_rif) && vicini(y->omega_rif, v->omega_rif) &&
                            vicini(y->vel_ruota_r, v->vel_ruota_r) &&
                            vicini(y->vel_ruota_l, v->vel_ruota_l) &&
                            (y->conteggi_r == v->conteggi_r) && (y->conteggi_l == v->conteggi_l) &&
                            (y->esame_r == v->esame_r) && (y->esame_l == v->esame_l);
            if (!ok) {
                falliti++;
                (void)printf("[FAIL] caso %u k=%u guasti 0x%02x attesi 0x%02x\n", (unsigned int)(c + 1U),
                             (unsigned int)k, (unsigned int)y->guasti, (unsigned int)v->guasti);
            }
        }
        attesi = attesi && (visti == BIT_ATTESI[c]);
        (void)printf("[SIL] caso %u: bit visti 0x%02x\n", (unsigned int)(c + 1U), (unsigned int)visti);
    }
    const uint32_t totale = SIL_FDIR_CASI * SIL_FDIR_LEN;
    const uint32_t riusciti = totale - falliti;
    (void)printf("[SIL] g0_fdir : %u/%u PASS\n", (unsigned int)riusciti, (unsigned int)totale);

    falliti += esito("bit attesi in ogni caso", attesi);
    falliti += prova_driver();
    falliti += prova_tensione();
    return (falliti == 0U) ? 0 : 1;
}
