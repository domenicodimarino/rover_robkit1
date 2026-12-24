/**
 * @file g0_vbatt.h
 * @brief Tensione dei motori dalle letture dell'ADC, corretta con VREFINT.
 *
 * Logica pura, senza HAL né FreeRTOS, solo interi.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G0_VBATT_H
#define G0_VBATT_H

#include <stdint.h>

/** @brief Valore fisso con PA1 a fondo scala [mV]: la tensione vera è almeno 2,2 volte l'alimentazione dell'ADC. */
#define G0_VBATT_FONDO_MV (7260U)

/**
 * @brief Calcola la tensione dei motori.
 * @param pa1     Lettura di PA1 a 12 bit (partitore 12 k / 10 k).
 * @param vrefint Lettura di VREFINT a 12 bit.
 * @param rif_fab Lettura di VREFINT in fabbrica, con alimentazione a 3,0 V.
 * @return Tensione [mV]; G0_VBATT_FONDO_MV a fondo scala, 0 se l'alimentazione calcolata non è plausibile.
 */
uint16_t g0_vbatt_calcola(uint16_t pa1, uint16_t vrefint, uint16_t rif_fab);

#endif /* G0_VBATT_H */
