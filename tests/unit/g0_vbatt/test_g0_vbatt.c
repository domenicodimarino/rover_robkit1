/**
 * @file test_g0_vbatt.c
 * @brief Prove su host della tensione dei motori corretta con VREFINT.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdio.h>
#include <stdlib.h>

#include "g0_vbatt.h"

#define CAL (1655U) /* VREFINT a 1,212 V letta con 3,0 V */

static unsigned n_ok;
static unsigned n_tot;

static void verifica(int ok, const char *nome)
{
    n_tot++;
    if (ok != 0) {
        n_ok++;
    } else {
        (void)printf("[FAIL] %s\n", nome);
    }
}

/* Letture ideali dell'ADC, arrotondate */
static uint16_t adc_pa1(unsigned vbat, unsigned vdda)
{
    unsigned n = (unsigned)((((double)vbat * 10.0 / 22.0) * 4095.0 / (double)vdda) + 0.5);

    return (uint16_t)((n > 4095U) ? 4095U : n);
}

static uint16_t adc_rif(unsigned vdda)
{
    return (uint16_t)(((double)CAL * 3000.0 / (double)vdda) + 0.5);
}

static void prova_precisione(void)
{
    static const unsigned vdda[] = {2900U, 3030U, 3080U, 3230U, 3300U, 3500U};
    int max = 0;

    for (size_t i = 0U; i < (sizeof(vdda) / sizeof(vdda[0])); i++) {
        for (unsigned v = 0U; adc_pa1(v, vdda[i]) < 4090U; v += 10U) {
            int e = abs((int)g0_vbatt_calcola(adc_pa1(v, vdda[i]), adc_rif(vdda[i]), CAL) - (int)v);

            max = (e > max) ? e : max;
            verifica(e <= 10, "errore entro 10 mV");
        }
    }
    (void)printf("errore massimo %d mV\n", max);
}

static void prova_fondo_scala(void)
{
    verifica(g0_vbatt_calcola(4095U, adc_rif(3080U), CAL) == G0_VBATT_FONDO_MV, "fondo scala a 3,08 V");
    verifica(g0_vbatt_calcola(4090U, adc_rif(3300U), CAL) == G0_VBATT_FONDO_MV, "inizio del fondo scala");
    verifica(g0_vbatt_calcola(4089U, adc_rif(3080U), CAL) < 6800U, "sotto il fondo scala a 3,08 V");
    verifica(g0_vbatt_calcola(adc_pa1(7000U, 3080U), adc_rif(3080U), CAL) > 7000U, "7,0 V veri a 3,08 V");
}

static void prova_anomalie(void)
{
    verifica(g0_vbatt_calcola(0U, adc_rif(3300U), CAL) == 0U, "batteria assente");
    verifica(g0_vbatt_calcola(3000U, 0U, CAL) == 0U, "VREFINT a zero");
    verifica(g0_vbatt_calcola(3000U, 4095U, CAL) == 0U, "VREFINT a fondo scala");
    verifica(g0_vbatt_calcola(3000U, adc_rif(2690U), CAL) == 0U, "alimentazione sotto 2,7 V");
    verifica(g0_vbatt_calcola(3000U, adc_rif(3610U), CAL) == 0U, "alimentazione sopra 3,6 V");
    verifica(g0_vbatt_calcola(3000U, adc_rif(3300U), 0U) == 0U, "calibrazione assente");
    verifica(g0_vbatt_calcola(3000U, adc_rif(3300U), 0xFFFFU) == 0U, "calibrazione cancellata");
    verifica(g0_vbatt_calcola(4095U, 0U, CAL) == 0U, "fondo scala senza VREFINT");
}

int main(void)
{
    prova_precisione();
    prova_fondo_scala();
    prova_anomalie();
    (void)printf("g0_vbatt: %u/%u\n", n_ok, n_tot);
    return (n_ok == n_tot) ? EXIT_SUCCESS : EXIT_FAILURE;
}
