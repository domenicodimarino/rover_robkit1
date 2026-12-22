/**
 * @file sil_vectors.h
 * @brief Vettori di riferimento Simulink per la verifica SIL di g0_ident_seq.
 *        Ogni riga vale per "volte" periodi consecutivi.
 *
 * Generato da: models/matlab_stateflow/g0/run_g0_codegen.m
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef SIL_VECTORS_H
#define SIL_VECTORS_H

#include <stdbool.h>
#include <stdint.h>

#define SIL_SEQ_RIGHE   (136U)
#define SIL_SEQ_PERIODI (12200U)

typedef struct {
    uint16_t volte;
    bool sw2;
    bool abilita;
    uint8_t prova_dbg;
    bool ferma;
    float duty_r;
    float duty_l;
    bool registra;
    uint8_t livello;
    bool fine;
    uint8_t prova;
    uint8_t livelli;
    uint16_t periodi;
    uint8_t pressioni;
    float v_rif;
    float omega_rif;
    uint8_t freno_rif;
} sil_seq_sample_t;

static const sil_seq_sample_t SIL_SEQ_VECTORS[SIL_SEQ_RIGHE] = {
    { 20U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 30U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 2U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 2U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 3U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 3U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 5U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 15U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 1U, 0.0F, 0.0F, 0U },
    { 206U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 1U, 0.0F, 0.0F, 0U },
    { 1U, false, true, 0U, false, 0.0F, 0.0F, true, 1U, false, 1U, 13U, 150U, 1U, 0.0F, 0.0F, 0U },
    { 149U, false, true, 0U, false, 0.0F, 0.0F, true, 1U, false, 1U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, 0.400000006F, 0.400000006F, true, 2U, false, 1U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, 0.600000024F, 0.600000024F, true, 3U, false, 1U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, 0.800000012F, 0.800000012F, true, 4U, false, 1U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, 0.600000024F, 0.600000024F, true, 5U, false, 1U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, 0.400000006F, 0.400000006F, true, 6U, false, 1U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, 0.0F, 0.0F, true, 7U, false, 1U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, -0.400000006F, -0.400000006F, true, 8U, false, 1U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, -0.600000024F, -0.600000024F, true, 9U, false, 1U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, -0.800000012F, -0.800000012F, true, 10U, false, 1U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, -0.600000024F, -0.600000024F, true, 11U, false, 1U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, -0.400000006F, -0.400000006F, true, 12U, false, 1U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, 0.0F, 0.0F, true, 13U, false, 1U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 1U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, true, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 163U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 5U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 15U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 1U, 0.0F, 0.0F, 0U },
    { 30U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 1U, 0.0F, 0.0F, 0U },
    { 5U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 1U, 0.0F, 0.0F, 0U },
    { 15U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 2U, 0.0F, 0.0F, 0U },
    { 206U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 2U, 0.0F, 0.0F, 0U },
    { 1U, false, true, 0U, false, 0.0F, 0.0F, true, 1U, false, 2U, 30U, 65U, 2U, 0.0F, 0.0F, 0U },
    { 23U, false, true, 0U, false, 0.0F, 0.0F, true, 1U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 41U, false, false, 0U, false, 0.0F, 0.0F, true, 1U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, 0.150000006F, 0.150000006F, true, 2U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, 0.200000003F, 0.200000003F, true, 3U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, 0.25F, 0.25F, true, 4U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 64U, false, false, 0U, false, 0.300000012F, 0.300000012F, true, 5U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 1U, true, false, 0U, false, 0.300000012F, 0.300000012F, true, 5U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 29U, true, false, 0U, false, 0.349999994F, 0.349999994F, true, 6U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 36U, false, false, 0U, false, 0.349999994F, 0.349999994F, true, 6U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, 0.400000006F, 0.400000006F, true, 7U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, 0.449999988F, 0.449999988F, true, 8U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, 0.5F, 0.5F, true, 9U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, 0.400000006F, 0.400000006F, true, 10U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, 0.300000012F, 0.300000012F, true, 11U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, 0.25F, 0.25F, true, 12U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, 0.200000003F, 0.200000003F, true, 13U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, 0.150000006F, 0.150000006F, true, 14U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, 0.100000001F, 0.100000001F, true, 15U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, 0.0F, 0.0F, true, 16U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, -0.150000006F, -0.150000006F, true, 17U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, -0.200000003F, -0.200000003F, true, 18U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, -0.25F, -0.25F, true, 19U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, -0.300000012F, -0.300000012F, true, 20U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, -0.349999994F, -0.349999994F, true, 21U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, -0.400000006F, -0.400000006F, true, 22U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, -0.449999988F, -0.449999988F, true, 23U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, -0.5F, -0.5F, true, 24U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, -0.400000006F, -0.400000006F, true, 25U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, -0.300000012F, -0.300000012F, true, 26U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, -0.25F, -0.25F, true, 27U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, -0.200000003F, -0.200000003F, true, 28U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, -0.150000006F, -0.150000006F, true, 29U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 65U, false, false, 0U, false, -0.100000001F, -0.100000001F, true, 30U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 1U, false, false, 0U, false, 0.0F, 0.0F, false, 0U, true, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 73U, false, false, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 100U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 10U, false, true, 3U, false, 0.0F, 0.0F, true, 1U, false, 3U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 140U, false, true, 0U, false, 0.0F, 0.0F, true, 1U, false, 3U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, 0.400000006F, 0.400000006F, true, 2U, false, 3U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, 0.699999988F, 0.699999988F, true, 3U, false, 3U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, 0.899999976F, 0.899999976F, true, 4U, false, 3U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, 0.899999976F, 0.899999976F, true, 5U, false, 3U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, 0.600000024F, 0.600000024F, true, 6U, false, 3U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, 0.0F, 0.0F, true, 7U, false, 3U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, -0.400000006F, -0.400000006F, true, 8U, false, 3U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, -0.699999988F, -0.699999988F, true, 9U, false, 3U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, -0.899999976F, -0.899999976F, true, 10U, false, 3U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, -0.899999976F, -0.899999976F, true, 11U, false, 3U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, -0.600000024F, -0.600000024F, true, 12U, false, 3U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, 0.0F, 0.0F, true, 13U, false, 3U, 13U, 150U, 0U, 0.0F, 0.0F, 0U },
    { 1U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, true, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 49U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 10U, false, true, 2U, false, 0.0F, 0.0F, true, 1U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 55U, false, true, 0U, false, 0.0F, 0.0F, true, 1U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 35U, false, true, 0U, false, 0.150000006F, 0.150000006F, true, 2U, false, 2U, 30U, 65U, 0U, 0.0F, 0.0F, 0U },
    { 50U, false, true, 0U, true, 0.0F, 0.0F, false, 0U, true, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 50U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 5U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 5U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 1U, 0.0F, 0.0F, 0U },
    { 20U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 1U, 0.0F, 0.0F, 0U },
    { 5U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 1U, 0.0F, 0.0F, 0U },
    { 5U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 2U, 0.0F, 0.0F, 0U },
    { 20U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 2U, 0.0F, 0.0F, 0U },
    { 5U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 2U, 0.0F, 0.0F, 0U },
    { 5U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 3U, 0.0F, 0.0F, 0U },
    { 20U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 3U, 0.0F, 0.0F, 0U },
    { 5U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 3U, 0.0F, 0.0F, 0U },
    { 5U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 4U, 0.0F, 0.0F, 0U },
    { 150U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 4U, 0.0F, 0.0F, 0U },
    { 10U, true, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 4U, 0.0F, 0.0F, 0U },
    { 135U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 4U, 0.0F, 0.0F, 0U },
    { 5U, false, true, 0U, true, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 4U, 0.0F, 0.0F, 0U },
    { 10U, false, true, 1U, true, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 4U, 0.0F, 0.0F, 0U },
    { 10U, false, true, 0U, true, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 4U, 0.0F, 0.0F, 0U },
    { 40U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 4U, 0.0F, 0.0F, 0U },
    { 40U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 10U, false, true, 9U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 490U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 10U, false, true, 4U, false, 0.0F, 0.0F, true, 1U, false, 4U, 10U, 195U, 0U, 0.0F, 0.0F, 0U },
    { 185U, false, true, 0U, false, 0.0F, 0.0F, true, 1U, false, 4U, 10U, 195U, 0U, 0.0F, 0.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 2U, false, 4U, 10U, 195U, 0U, 0.0500000007F, 0.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 3U, false, 4U, 10U, 195U, 0U, 0.100000001F, 0.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 4U, false, 4U, 10U, 195U, 0U, 0.150000006F, 0.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 5U, false, 4U, 10U, 195U, 0U, 0.200000003F, 0.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 6U, false, 4U, 10U, 195U, 0U, 0.100000001F, 0.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 7U, false, 4U, 10U, 195U, 0U, 0.0F, 0.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 8U, false, 4U, 10U, 195U, 0U, -0.100000001F, 0.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 9U, false, 4U, 10U, 195U, 0U, -0.200000003F, 0.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 10U, false, 4U, 10U, 195U, 0U, 0.0F, 0.0F, 0U },
    { 1U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, true, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 149U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 10U, false, true, 5U, false, 0.0F, 0.0F, true, 1U, false, 5U, 10U, 195U, 0U, 0.0F, 0.0F, 0U },
    { 185U, false, true, 0U, false, 0.0F, 0.0F, true, 1U, false, 5U, 10U, 195U, 0U, 0.0F, 0.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 2U, false, 5U, 10U, 195U, 0U, 0.100000001F, 0.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 3U, false, 5U, 10U, 195U, 0U, -0.100000001F, 0.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 4U, false, 5U, 10U, 195U, 0U, 0.0F, 2.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 5U, false, 5U, 10U, 195U, 0U, 0.0F, -2.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 6U, false, 5U, 10U, 195U, 0U, 0.200000003F, 2.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 7U, false, 5U, 10U, 195U, 0U, 0.200000003F, 0.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 8U, false, 5U, 10U, 195U, 0U, 0.0F, 0.0F, 1U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 9U, false, 5U, 10U, 195U, 0U, 0.200000003F, 0.0F, 0U },
    { 195U, false, true, 0U, false, 0.0F, 0.0F, true, 10U, false, 5U, 10U, 195U, 0U, 0.0F, 0.0F, 2U },
    { 1U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, true, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
    { 149U, false, true, 0U, false, 0.0F, 0.0F, false, 0U, false, 0U, 0U, 0U, 0U, 0.0F, 0.0F, 0U },
};

#endif /* SIL_VECTORS_H */
