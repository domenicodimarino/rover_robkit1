/**
 * @file bridge_mode.c
 * @brief Implementazione della gestione modi operativi e stato condiviso del bridge ESP32.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "bridge_mode.h"

#include <stddef.h>

#include "freertos/semphr.h"

/** @brief Maschera completa di tutti i bit dell'EventGroup di modo. */
#define BRIDGE_EVT_ALL_MASK (BRIDGE_EVT_NORMAL_BIT | BRIDGE_EVT_DEGRADED_BIT | \
                             BRIDGE_EVT_NON_STOP_BIT | BRIDGE_EVT_STOP_BIT)

static SemaphoreHandle_t s_mode_mutex = NULL; /**< Mutex a protezione dello stato condiviso. */
static EventGroupHandle_t s_mode_evt = NULL;  /**< EventGroup FreeRTOS per sincronizzazione modi. */

/** @brief Stato interno corrente della macchina a stati bridge_mode. */
static bridge_mode_snapshot_t s_state = {
    .mode = BRIDGE_MODE_INIT,
    .stop_reason = BRIDGE_STOP_NONE,
    .h7_last_hb_ms = 0U,
    .g4_last_hb_ms = 0U,
    .h7_isolated = false,
    .g4_isolated = false,
    .mode_transitions = 0U,
    .recovery_denied_count = 0U
};

/**
 * @brief Aggiorna i bit dell'EventGroup in modo coerente con la modalita target.
 * @param mode Modalita operativa target.
 */
static void bridge_mode_apply_event_bits(bridge_mode_t mode)
{
    if (s_mode_evt != NULL) {
        (void)xEventGroupClearBits(s_mode_evt, BRIDGE_EVT_ALL_MASK);
        switch (mode) {
            case BRIDGE_MODE_NORMAL:
                (void)xEventGroupSetBits(s_mode_evt, BRIDGE_EVT_NORMAL_BIT | BRIDGE_EVT_NON_STOP_BIT);
                break;
            case BRIDGE_MODE_DEGRADED:
                (void)xEventGroupSetBits(s_mode_evt, BRIDGE_EVT_DEGRADED_BIT | BRIDGE_EVT_NON_STOP_BIT);
                break;
            case BRIDGE_MODE_STOP:
                (void)xEventGroupSetBits(s_mode_evt, BRIDGE_EVT_STOP_BIT);
                break;
            case BRIDGE_MODE_INIT:
            default:
                break;
        }
    }
}

bool bridge_mode_init(void)
{
    static StaticSemaphore_t s_mode_mutex_buf;
    static StaticEventGroup_t s_mode_evt_buf;
    bool ok = false;

    s_mode_mutex = xSemaphoreCreateMutexStatic(&s_mode_mutex_buf);
    s_mode_evt = xEventGroupCreateStatic(&s_mode_evt_buf);

    if ((s_mode_mutex != NULL) && (s_mode_evt != NULL)) {
        s_state.mode = BRIDGE_MODE_INIT;
        s_state.stop_reason = BRIDGE_STOP_NONE;
        s_state.h7_last_hb_ms = 0U;
        s_state.g4_last_hb_ms = 0U;
        s_state.h7_isolated = false;
        s_state.g4_isolated = false;
        s_state.mode_transitions = 0U;
        s_state.recovery_denied_count = 0U;
        bridge_mode_apply_event_bits(BRIDGE_MODE_INIT);
        ok = true;
    }

    return ok;
}

bool bridge_mode_start_normal(uint32_t now_ms)
{
    bool ok = false;

    if (s_mode_mutex != NULL) {
        if (xSemaphoreTake(s_mode_mutex, pdMS_TO_TICKS(BRIDGE_MODE_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            if (s_state.mode == BRIDGE_MODE_INIT) {
                s_state.mode = BRIDGE_MODE_NORMAL;
                s_state.stop_reason = BRIDGE_STOP_NONE;
                s_state.h7_last_hb_ms = now_ms;
                s_state.g4_last_hb_ms = now_ms;
                s_state.h7_isolated = false;
                s_state.g4_isolated = false;
                s_state.mode_transitions += 1U;
                bridge_mode_apply_event_bits(BRIDGE_MODE_NORMAL);
                ok = true;
            }
            (void)xSemaphoreGive(s_mode_mutex);
        }
    }

    return ok;
}

bool bridge_mode_enter_degraded(bool isolate_h7)
{
    bool transitioned = false;

    if (s_mode_mutex != NULL) {
        if (xSemaphoreTake(s_mode_mutex, pdMS_TO_TICKS(BRIDGE_MODE_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            if (s_state.mode == BRIDGE_MODE_NORMAL) {
                s_state.mode = BRIDGE_MODE_DEGRADED;
                if (isolate_h7) {
                    s_state.h7_isolated = true;
                }
                s_state.mode_transitions += 1U;
                bridge_mode_apply_event_bits(BRIDGE_MODE_DEGRADED);
                transitioned = true;
            }
            (void)xSemaphoreGive(s_mode_mutex);
        }
    }

    return transitioned;
}

void bridge_mode_enter_stop(bridge_stop_reason_t reason)
{
    if (s_mode_mutex != NULL) {
        if (xSemaphoreTake(s_mode_mutex, pdMS_TO_TICKS(BRIDGE_MODE_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            if (s_state.mode != BRIDGE_MODE_STOP) {
                s_state.mode = BRIDGE_MODE_STOP;
                s_state.stop_reason = reason;
                s_state.mode_transitions += 1U;
                bridge_mode_apply_event_bits(BRIDGE_MODE_STOP);
            } else {
                if (s_state.stop_reason == BRIDGE_STOP_NONE) {
                    s_state.stop_reason = reason;
                }
            }
            (void)xSemaphoreGive(s_mode_mutex);
        }
    }
}

bool bridge_mode_request_normal(bool rover_stopped, bool operator_cmd, uint32_t now_ms)
{
    bool accepted = false;

    if (s_mode_mutex != NULL) {
        if (xSemaphoreTake(s_mode_mutex, pdMS_TO_TICKS(BRIDGE_MODE_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            bool can_recover = ((s_state.mode == BRIDGE_MODE_DEGRADED) ||
                                (s_state.mode == BRIDGE_MODE_STOP));
            if (can_recover && rover_stopped && operator_cmd) {
                s_state.mode = BRIDGE_MODE_NORMAL;
                s_state.stop_reason = BRIDGE_STOP_NONE;
                s_state.h7_isolated = false;
                s_state.g4_isolated = false;
                s_state.h7_last_hb_ms = now_ms;
                s_state.g4_last_hb_ms = now_ms;
                s_state.mode_transitions += 1U;
                bridge_mode_apply_event_bits(BRIDGE_MODE_NORMAL);
                accepted = true;
            } else {
                s_state.recovery_denied_count += 1U;
            }
            (void)xSemaphoreGive(s_mode_mutex);
        }
    }

    return accepted;
}

void bridge_mode_sync_arbiter(bridge_mode_t mode,
                              bridge_stop_reason_t stop_reason,
                              bool h7_isolated,
                              bool g4_isolated)
{
    if (s_mode_mutex != NULL) {
        if (xSemaphoreTake(s_mode_mutex, pdMS_TO_TICKS(BRIDGE_MODE_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            if (s_state.mode != mode) {
                s_state.mode_transitions += 1U;
            }
            s_state.mode = mode;
            s_state.stop_reason = stop_reason;
            s_state.h7_isolated = h7_isolated;
            s_state.g4_isolated = g4_isolated;
            bridge_mode_apply_event_bits(mode);
            (void)xSemaphoreGive(s_mode_mutex);
        }
    }
}

void bridge_mode_update_heartbeat(bool is_h7, uint32_t now_ms)
{
    if (s_mode_mutex != NULL) {
        if (xSemaphoreTake(s_mode_mutex, pdMS_TO_TICKS(BRIDGE_MODE_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            if (is_h7) {
                if (!s_state.h7_isolated) {
                    s_state.h7_last_hb_ms = now_ms;
                }
            } else {
                if (!s_state.g4_isolated) {
                    s_state.g4_last_hb_ms = now_ms;
                }
            }
            (void)xSemaphoreGive(s_mode_mutex);
        }
    }
}

bool bridge_mode_get_snapshot(bridge_mode_snapshot_t *out_snap)
{
    bool ok = false;

    if ((out_snap != NULL) && (s_mode_mutex != NULL)) {
        if (xSemaphoreTake(s_mode_mutex, pdMS_TO_TICKS(BRIDGE_MODE_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            *out_snap = s_state;
            (void)xSemaphoreGive(s_mode_mutex);
            ok = true;
        }
    }

    return ok;
}

EventBits_t bridge_mode_wait_bits(EventBits_t bits, TickType_t timeout_ticks)
{
    EventBits_t active = 0U;

    if (s_mode_evt != NULL) {
        active = xEventGroupWaitBits(s_mode_evt, bits, pdFALSE, pdFALSE, timeout_ticks);
    }

    return active;
}

const char *bridge_mode_to_str(bridge_mode_t mode)
{
    const char *str = "UNKNOWN";

    switch (mode) {
        case BRIDGE_MODE_INIT:
            str = "INIT";
            break;
        case BRIDGE_MODE_NORMAL:
            str = "NORMAL";
            break;
        case BRIDGE_MODE_DEGRADED:
            str = "DEGRADED";
            break;
        case BRIDGE_MODE_STOP:
            str = "STOP";
            break;
        default:
            str = "UNKNOWN";
            break;
    }

    return str;
}

const char *bridge_stop_reason_to_str(bridge_stop_reason_t reason)
{
    const char *str = "UNKNOWN";

    switch (reason) {
        case BRIDGE_STOP_NONE:
            str = "NONE";
            break;
        case BRIDGE_STOP_CAN_ESTOP:
            str = "CAN_ESTOP";
            break;
        case BRIDGE_STOP_DUAL_TIMEOUT:
            str = "DUAL_TIMEOUT";
            break;
        case BRIDGE_STOP_DEADLINE_MISS:
            str = "DEADLINE_MISS_3X";
            break;
        default:
            str = "UNKNOWN";
            break;
    }

    return str;
}
