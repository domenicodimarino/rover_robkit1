/**
 * @file bridge_timing.c
 * @brief Implementazione misure WCET/WCRT, stub temporizzati e report FreeRTOS del bridge ESP32.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "bridge_timing.h"

#include <inttypes.h>
#include <stddef.h>

#include "board_io.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/** @brief Dimensione buffer statico per vTaskGetRunTimeStats() [byte]. */
#define BRIDGE_RUNTIME_STATS_BUF_SIZE     (1024U)

/** @brief Specifiche statiche di ciascun task per report e controllo deadline. */
typedef struct {
    const char *name;      /**< Nome leggibile del task. */
    uint32_t period_ms;    /**< Periodo nominale o min inter-arrival [ms]. */
    uint32_t deadline_us;  /**< Deadline relativa [us]. */
    uint32_t budget_us;    /**< Budget WCET dello stub [us]. */
    bool is_critical;      /**< True se 3 miss consecutivi devono attivare STOP. */
} bridge_task_spec_t;

static const bridge_task_spec_t s_task_specs[BRIDGE_TASK_COUNT] = {
    { "task_estop",      BRIDGE_PERIOD_ESTOP_MIN_MS,  BRIDGE_DEADLINE_ESTOP_US,      BRIDGE_BUDGET_ESTOP_US,      true  },
    { "task_can_rx_fwd", BRIDGE_PERIOD_CAN_RX_FWD_MS, BRIDGE_DEADLINE_CAN_RX_FWD_US, BRIDGE_BUDGET_CAN_RX_FWD_US, true  },
    { "task_timeout",    BRIDGE_PERIOD_TIMEOUT_MS,    BRIDGE_DEADLINE_TIMEOUT_US,    BRIDGE_BUDGET_TIMEOUT_US,    true  },
    { "task_degraded",   BRIDGE_PERIOD_DEGRADED_MS,   BRIDGE_DEADLINE_DEGRADED_US,   BRIDGE_BUDGET_DEGRADED_US,   true  },
    { "task_status",     BRIDGE_PERIOD_STATUS_MS,     BRIDGE_DEADLINE_STATUS_US,     BRIDGE_BUDGET_STATUS_US,     false }
};

static portMUX_TYPE s_timing_mux = portMUX_INITIALIZER_UNLOCKED;
static bridge_task_stats_t s_stats[BRIDGE_TASK_COUNT];
static uint32_t s_extra_load_us[BRIDGE_TASK_COUNT];

/**
 * @brief Azzera una singola struttura statistica (chiamata dentro sezione critica).
 * @param st Puntatore alla struttura da azzerare.
 */
static void bridge_timing_clear_entry(bridge_task_stats_t *st)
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

void bridge_timing_init(void)
{
    uint32_t idx = 0U;

    portENTER_CRITICAL(&s_timing_mux);
    for (idx = 0U; idx < (uint32_t)BRIDGE_TASK_COUNT; idx++) {
        bridge_timing_clear_entry(&s_stats[idx]);
        s_extra_load_us[idx] = 0U;
    }
    portEXIT_CRITICAL(&s_timing_mux);
}

void bridge_timing_reset_all(void)
{
    uint32_t idx = 0U;

    portENTER_CRITICAL(&s_timing_mux);
    for (idx = 0U; idx < (uint32_t)BRIDGE_TASK_COUNT; idx++) {
        bridge_timing_clear_entry(&s_stats[idx]);
    }
    portEXIT_CRITICAL(&s_timing_mux);
}

uint64_t bridge_timing_now_us(void)
{
    int64_t raw_us = esp_timer_get_time();
    uint64_t now_us = 0ULL;

    if (raw_us > 0) {
        now_us = (uint64_t)raw_us;
    }

    return now_us;
}

uint32_t bridge_timing_now_ms(void)
{
    uint64_t now_ms = bridge_timing_now_us() / (uint64_t)BRIDGE_US_PER_MS;

    return (uint32_t)now_ms;
}

void bridge_stub_busy_wait_us(uint32_t duration_us)
{
    uint64_t start_us = bridge_timing_now_us();
    volatile uint32_t spin_acc = 0U;

    while ((bridge_timing_now_us() - start_us) < (uint64_t)duration_us) {
        spin_acc += 1U;
    }
    (void)spin_acc;
}

bool bridge_timing_record(bridge_task_id_t id, uint32_t exec_us, uint32_t resp_us)
{
    bool fault_triggered = false;
    uint32_t idx = (uint32_t)id;

    if (idx < (uint32_t)BRIDGE_TASK_COUNT) {
        portENTER_CRITICAL(&s_timing_mux);
        bridge_task_stats_t *st = &s_stats[idx];
        const bridge_task_spec_t *spec = &s_task_specs[idx];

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
            st->deadline_misses += 1U;
            st->consecutive_misses += 1U;
            if (st->consecutive_misses > st->max_consecutive_misses) {
                st->max_consecutive_misses = st->consecutive_misses;
            }
            if ((spec->is_critical) && (st->consecutive_misses >= BRIDGE_MAX_DEADLINE_MISS)) {
                fault_triggered = true;
            }
        } else {
            st->consecutive_misses = 0U;
        }
        portEXIT_CRITICAL(&s_timing_mux);
    }

    return fault_triggered;
}

void bridge_timing_set_extra_load(bridge_task_id_t id, uint32_t extra_us)
{
    uint32_t idx = (uint32_t)id;

    if (idx < (uint32_t)BRIDGE_TASK_COUNT) {
        portENTER_CRITICAL(&s_timing_mux);
        s_extra_load_us[idx] = extra_us;
        portEXIT_CRITICAL(&s_timing_mux);
    }
}

uint32_t bridge_timing_get_extra_load(bridge_task_id_t id)
{
    uint32_t extra_us = 0U;
    uint32_t idx = (uint32_t)id;

    if (idx < (uint32_t)BRIDGE_TASK_COUNT) {
        portENTER_CRITICAL(&s_timing_mux);
        extra_us = s_extra_load_us[idx];
        portEXIT_CRITICAL(&s_timing_mux);
    }

    return extra_us;
}

uint32_t bridge_timing_get_total_misses(void)
{
    uint32_t total = 0U;
    uint32_t idx = 0U;

    portENTER_CRITICAL(&s_timing_mux);
    for (idx = 0U; idx < (uint32_t)BRIDGE_TASK_COUNT; idx++) {
        total += s_stats[idx].deadline_misses;
    }
    portEXIT_CRITICAL(&s_timing_mux);

    return total;
}

void bridge_timing_probe_set(bool high)
{
    board_io_wcet_probe_set(high);
}

void bridge_timing_print_report(const char *title)
{
    static const char *const TAG = "BRIDGE_TIMING";
    static char s_runtime_buf[BRIDGE_RUNTIME_STATS_BUF_SIZE];
    bridge_task_stats_t snap[BRIDGE_TASK_COUNT];
    uint32_t idx = 0U;
    const char *label = (title != NULL) ? title : "REPORT";

    portENTER_CRITICAL(&s_timing_mux);
    for (idx = 0U; idx < (uint32_t)BRIDGE_TASK_COUNT; idx++) {
        snap[idx] = s_stats[idx];
    }
    portEXIT_CRITICAL(&s_timing_mux);

    ESP_LOGI(TAG, "==================== %s ====================", label);
    ESP_LOGI(TAG,
             "%-15s | %4s | %7s | %6s | %5s | %6s | %6s | %7s | %7s | %4s | %4s",
             "Task", "Tms", "D_us", "Bud_us", "Runs", "Min_us", "Avg_us",
             "WCET_us", "WCRT_us", "Miss", "Cons");

    for (idx = 0U; idx < (uint32_t)BRIDGE_TASK_COUNT; idx++) {
        uint32_t min_us = 0U;
        uint32_t avg_us = 0U;

        if (snap[idx].runs > 0U) {
            min_us = snap[idx].exec_min_us;
            avg_us = (uint32_t)(snap[idx].exec_sum_us / (uint64_t)snap[idx].runs);
        }

        ESP_LOGI(TAG,
                 "%-15s | %4" PRIu32 " | %7" PRIu32 " | %6" PRIu32 " | %5" PRIu32
                 " | %6" PRIu32 " | %6" PRIu32 " | %7" PRIu32 " | %7" PRIu32
                 " | %4" PRIu32 " | %4" PRIu32,
                 s_task_specs[idx].name,
                 s_task_specs[idx].period_ms,
                 s_task_specs[idx].deadline_us,
                 s_task_specs[idx].budget_us,
                 snap[idx].runs,
                 min_us,
                 avg_us,
                 snap[idx].exec_max_us,
                 snap[idx].resp_max_us,
                 snap[idx].deadline_misses,
                 snap[idx].max_consecutive_misses);
    }

    s_runtime_buf[0] = '\0';
    vTaskGetRunTimeStats(s_runtime_buf);
    ESP_LOGI(TAG, "--- FreeRTOS Run-Time Stats (%% CPU) ---\n%s", s_runtime_buf);
}
