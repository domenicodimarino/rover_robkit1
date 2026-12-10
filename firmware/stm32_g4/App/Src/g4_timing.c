/**
 * @file    g4_timing.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Implementazione monitoraggio WCET/WCRT, controllo deadline/precedenze e CSV rtsa.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g4_timing.h"

#define G4_DEC_RADIX        (10U) /**< Base decimale per formattazione interi ASCII. */
#define G4_U32_MAX_DIGITS   (10U) /**< Numero massimo di cifre decimali di un uint32_t. */
#define G4_CSV_FIELD_COUNT  (10U) /**< Numero di colonne della riga CSV rtsa. */

static const g4_task_spec_t s_task_specs[G4_TASK_COUNT] = {
    { "task_stop",        G4_PERIOD_STOP_MIN_MS,    G4_DEADLINE_STOP_US,        G4_BUDGET_STOP_US,        true  },
    { "task_joy_temp",    G4_PERIOD_JOY_TEMP_MS,    G4_DEADLINE_JOY_TEMP_US,    G4_BUDGET_JOY_TEMP_US,    true  },
    { "task_supervision", G4_PERIOD_SUPERVISION_MS, G4_DEADLINE_SUPERVISION_US, G4_BUDGET_SUPERVISION_US, true  },
    { "task_degraded",    G4_PERIOD_DEGRADED_MS,    G4_DEADLINE_DEGRADED_US,    G4_BUDGET_DEGRADED_US,    true  },
    { "task_tx",          G4_PERIOD_TX_MS,          G4_DEADLINE_TX_US,          G4_BUDGET_TX_US,          true  },
    { "task_sonar",       G4_PERIOD_SONAR_MS,       G4_DEADLINE_SONAR_US,       G4_BUDGET_SONAR_US,       true  },
    { "task_diag",        G4_PERIOD_DIAG_MS,        G4_DEADLINE_DIAG_US,        G4_BUDGET_DIAG_US,        false }
};

/**
 * @brief Azzera una singola voce statistica.
 * @param st Puntatore alla struttura statistica.
 */
static void g4_timing_clear_entry(g4_task_stats_t *st)
{
    if (st != NULL) {
        st->runs = 0U;
        st->exec_min_us = UINT32_MAX;
        st->exec_max_us = 0U;
        st->exec_sum_us = 0ULL;
        st->resp_max_us = 0U;
        st->deadline_misses = 0U;
        st->consecutive_misses = 0U;
        st->max_consecutive_misses = 0U;
    }
}

/**
 * @brief Appende un singolo carattere al buffer se c'e spazio per il terminatore NUL.
 * @param buf     Buffer di destinazione.
 * @param buf_len Capacita totale del buffer.
 * @param pos     Indice corrente aggiornato in uscita.
 * @param ch      Carattere da scrivere.
 * @return true se scritto correttamente, false se spazio insufficiente.
 */
static bool g4_csv_append_char(char *buf, size_t buf_len, size_t *pos, char ch)
{
    bool ok = false;

    if ((buf != NULL) && (pos != NULL)) {
        if ((*pos + 1U) < buf_len) {
            buf[*pos] = ch;
            *pos += 1U;
            buf[*pos] = '\0';
            ok = true;
        }
    }

    return ok;
}

/**
 * @brief Appende un intero uint32_t in decimale ASCII al buffer senza usare stdio.h.
 * @param buf     Buffer di destinazione.
 * @param buf_len Capacita totale del buffer.
 * @param pos     Indice corrente aggiornato in uscita.
 * @param value   Valore unsigned da formattare.
 * @return true se scritto correttamente, false se spazio insufficiente.
 */
static bool g4_csv_append_u32(char *buf, size_t buf_len, size_t *pos, uint32_t value)
{
    char digits[G4_U32_MAX_DIGITS];
    size_t count = 0U;
    uint32_t rem = value;
    bool ok = true;

    if (rem == 0U) {
        digits[0] = '0';
        count = 1U;
    } else {
        while ((rem > 0U) && (count < G4_U32_MAX_DIGITS)) {
            uint32_t digit = rem % G4_DEC_RADIX;
            uint32_t ascii = (uint32_t)'0' + digit;
            digits[count] = (char)ascii;
            count += 1U;
            rem /= G4_DEC_RADIX;
        }
    }

    while ((count > 0U) && ok) {
        count -= 1U;
        ok = g4_csv_append_char(buf, buf_len, pos, digits[count]);
    }

    return ok;
}

void g4_timing_ctx_init(g4_timing_ctx_t *ctx)
{
    if (ctx != NULL) {
        uint32_t idx = 0U;

        for (idx = 0U; idx < (uint32_t)G4_TASK_COUNT; idx++) {
            g4_timing_clear_entry(&ctx->stats[idx]);
            ctx->extra_load_us[idx] = 0U;
        }
        ctx->producer_seq = 0U;
        ctx->consumed_tx_seq = 0U;
        ctx->precedence_violations = 0U;
    }
}

void g4_timing_ctx_reset_stats(g4_timing_ctx_t *ctx)
{
    if (ctx != NULL) {
        uint32_t idx = 0U;

        for (idx = 0U; idx < (uint32_t)G4_TASK_COUNT; idx++) {
            g4_timing_clear_entry(&ctx->stats[idx]);
        }
        ctx->precedence_violations = 0U;
    }
}

const g4_task_spec_t *g4_timing_get_spec(g4_task_id_t id)
{
    const g4_task_spec_t *spec = NULL;
    uint32_t idx = (uint32_t)id;

    if (idx < (uint32_t)G4_TASK_COUNT) {
        spec = &s_task_specs[idx];
    }

    return spec;
}

bool g4_timing_record_job(g4_timing_ctx_t *ctx,
                          g4_task_id_t id,
                          uint32_t t_ms,
                          uint32_t release_us,
                          uint32_t start_us,
                          uint32_t finish_us,
                          g4_rtsa_sample_t *out_sample)
{
    bool fault_triggered = false;
    uint32_t idx = (uint32_t)id;

    if ((ctx != NULL) && (idx < (uint32_t)G4_TASK_COUNT)) {
        g4_task_stats_t *st = &ctx->stats[idx];
        const g4_task_spec_t *spec = &s_task_specs[idx];
        uint32_t exec_us = finish_us - start_us;
        uint32_t resp_us = finish_us - release_us;
        uint8_t missed = 0U;

        st->runs += 1U;
        if (exec_us < st->exec_min_us) {
            st->exec_min_us = exec_us;
        }
        if (exec_us > st->exec_max_us) {
            st->exec_max_us = exec_us;
        }
        st->exec_sum_us += (uint64_t)exec_us;

        if (resp_us > st->resp_max_us) {
            st->resp_max_us = resp_us;
        }

        if (resp_us > spec->deadline_us) {
            missed = 1U;
            st->deadline_misses += 1U;
            st->consecutive_misses += 1U;
            if (st->consecutive_misses > st->max_consecutive_misses) {
                st->max_consecutive_misses = st->consecutive_misses;
            }
            if ((spec->is_critical) && (st->consecutive_misses >= ROVER_MAX_DEADLINE_MISS)) {
                fault_triggered = true;
            }
        } else {
            st->consecutive_misses = 0U;
        }

        if (out_sample != NULL) {
            out_sample->t_ms = t_ms;
            out_sample->task_id = id;
            out_sample->release_us = release_us;
            out_sample->start_us = start_us;
            out_sample->finish_us = finish_us;
            out_sample->exec_us = exec_us;
            out_sample->resp_us = resp_us;
            out_sample->deadline_us = spec->deadline_us;
            out_sample->missed = missed;
        }
    }

    return fault_triggered;
}

uint32_t g4_timing_mark_producer_done(g4_timing_ctx_t *ctx)
{
    uint32_t seq = 0U;

    if (ctx != NULL) {
        ctx->producer_seq += 1U;
        seq = ctx->producer_seq;
    }

    return seq;
}

bool g4_timing_check_tx_precedence(g4_timing_ctx_t *ctx)
{
    bool valid = false;

    if (ctx != NULL) {
        if (ctx->producer_seq != ctx->consumed_tx_seq) {
            ctx->consumed_tx_seq = ctx->producer_seq;
            valid = true;
        } else {
            ctx->precedence_violations += 1U;
        }
    }

    return valid;
}

void g4_timing_set_extra_load(g4_timing_ctx_t *ctx, g4_task_id_t id, uint32_t extra_us)
{
    uint32_t idx = (uint32_t)id;

    if ((ctx != NULL) && (idx < (uint32_t)G4_TASK_COUNT)) {
        ctx->extra_load_us[idx] = extra_us;
    }
}

uint32_t g4_timing_get_extra_load(const g4_timing_ctx_t *ctx, g4_task_id_t id)
{
    uint32_t extra_us = 0U;
    uint32_t idx = (uint32_t)id;

    if ((ctx != NULL) && (idx < (uint32_t)G4_TASK_COUNT)) {
        extra_us = ctx->extra_load_us[idx];
    }

    return extra_us;
}

size_t g4_timing_format_csv_line(const g4_rtsa_sample_t *sample, char *buf, size_t buf_len)
{
    size_t pos = 0U;

    if ((sample != NULL) && (buf != NULL) && (buf_len > 1U)) {
        uint32_t fields[G4_CSV_FIELD_COUNT];
        uint32_t idx = 0U;
        bool ok = true;

        fields[0] = sample->t_ms;
        fields[1] = (uint32_t)ROVER_BOARD_G4;
        fields[2] = (uint32_t)sample->task_id;
        fields[3] = sample->release_us;
        fields[4] = sample->start_us;
        fields[5] = sample->finish_us;
        fields[6] = sample->exec_us;
        fields[7] = sample->resp_us;
        fields[8] = sample->deadline_us;
        fields[9] = (uint32_t)sample->missed;

        buf[0] = '\0';

        for (idx = 0U; (idx < G4_CSV_FIELD_COUNT) && ok; idx++) {
            if (idx > 0U) {
                ok = g4_csv_append_char(buf, buf_len, &pos, ',');
            }
            if (ok) {
                ok = g4_csv_append_u32(buf, buf_len, &pos, fields[idx]);
            }
        }

        if (ok) {
            ok = g4_csv_append_char(buf, buf_len, &pos, '\n');
        }

        if (!ok) {
            buf[0] = '\0';
            pos = 0U;
        }
    }

    return pos;
}
