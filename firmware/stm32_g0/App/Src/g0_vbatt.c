/**
 * @file g0_vbatt.c
 * @brief Tensione dei motori dalle letture dell'ADC, corretta con VREFINT.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g0_vbatt.h"

/* Alimentazione durante la calibrazione di VREFINT [mV] */
#define G0_CAL_MV    (3000U)
/* Limiti plausibili dell'alimentazione dell'ADC [mV] */
#define G0_VDDA_MIN  (2700U)
#define G0_VDDA_MAX  (3600U)
/* Da qui in su PA1 è a fondo scala */
#define G0_PA1_FONDO (4090U)
/* Partitore 12 k / 10 k: mV = lettura * VDDA * 22 / (4095 * 10) */
#define G0_PART_NUM  (22U)
#define G0_PART_DEN  (40950U)

uint16_t g0_vbatt_calcola(uint16_t pa1, uint16_t vrefint, uint16_t rif_fab)
{
    uint32_t mv = 0U;

    if (vrefint > 0U) {
        uint32_t rif = vrefint;
        uint32_t vdda = ((G0_CAL_MV * (uint32_t)rif_fab) + (rif / 2U)) / rif;

        if ((vdda >= G0_VDDA_MIN) && (vdda <= G0_VDDA_MAX)) {
            if (pa1 >= G0_PA1_FONDO) {
                mv = G0_VBATT_FONDO_MV;
            } else {
                mv = (((uint32_t)pa1 * vdda * G0_PART_NUM) + (G0_PART_DEN / 2U)) / G0_PART_DEN;
            }
        }
    }
    return (uint16_t)mv;
}
