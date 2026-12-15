/**
 * @file sil_vectors.h
 * @brief Vettori di riferimento Simulink per la verifica SIL di g0_deadline_check.
 *
 * Generato da: models/matlab_stateflow/g0/run_g0_codegen.m
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef SIL_VECTORS_H
#define SIL_VECTORS_H

#include <stdbool.h>
#include <stdint.h>

#define SIL_DEADLINE_CASES (2U)
#define SIL_DEADLINE_LEN   (20U)

typedef struct {
    bool late;
    uint8_t max_miss;
    bool exp_fail;
    uint8_t exp_n_miss;
} sil_deadline_sample_t;

static const sil_deadline_sample_t SIL_DEADLINE_VECTORS[SIL_DEADLINE_CASES][SIL_DEADLINE_LEN] = {
    {
        { false, 3U, false, 0U },
        { true, 3U, false, 1U },
        { true, 3U, false, 2U },
        { false, 3U, false, 0U },
        { true, 3U, false, 1U },
        { true, 3U, false, 2U },
        { false, 3U, false, 0U },
        { false, 3U, false, 0U },
        { true, 3U, false, 1U },
        { false, 3U, false, 0U },
        { true, 3U, false, 1U },
        { true, 3U, false, 2U },
        { true, 3U, true, 3U },
        { false, 3U, true, 3U },
        { false, 3U, true, 3U },
        { true, 3U, true, 3U },
        { true, 3U, true, 3U },
        { true, 3U, true, 3U },
        { false, 3U, true, 3U },
        { false, 3U, true, 3U },
    },
    {
        { true, 2U, false, 1U },
        { true, 2U, true, 2U },
        { false, 2U, true, 2U },
        { true, 2U, true, 2U },
        { false, 2U, true, 2U },
        { false, 2U, true, 2U },
        { true, 2U, true, 2U },
        { true, 2U, true, 2U },
        { false, 2U, true, 2U },
        { false, 2U, true, 2U },
        { true, 2U, true, 2U },
        { false, 2U, true, 2U },
        { true, 2U, true, 2U },
        { false, 2U, true, 2U },
        { false, 2U, true, 2U },
        { false, 2U, true, 2U },
        { false, 2U, true, 2U },
        { false, 2U, true, 2U },
        { false, 2U, true, 2U },
        { false, 2U, true, 2U },
    },
};

#endif /* SIL_VECTORS_H */
