/**
 * @file bridge_tasks.c
 * @brief Implementazione dei 5 task FreeRTOS real-time del bridge ESP32-S3 su Core 1.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "bridge_tasks.h"

#include <stddef.h>

#include "board_io.h"
#include "bridge_can.h"
#include "bridge_timing.h"
#include "bridge_uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static TaskHandle_t s_handle_estop = NULL;
static TaskHandle_t s_handle_degraded = NULL;

static portMUX_TYPE s_ctrl_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_sim_h7_alive = true;
static bool s_sim_g4_alive = true;
static bridge_stop_reason_t s_pending_stop_reason = BRIDGE_STOP_NONE;
static uint64_t s_estop_trigger_us = 0ULL;

/**
 * @brief Mappa la modalita operativa sul colore del LED RGB tramite board_io.
 * @param mode Modalita operativa corrente.
 */
static void bridge_led_set_for_mode(bridge_mode_t mode)
{
    switch (mode) {
        case BRIDGE_MODE_NORMAL:
            board_io_led_set_rgb(false, true, false);
            break;
        case BRIDGE_MODE_DEGRADED:
            board_io_led_set_rgb(true, true, false);
            break;
        case BRIDGE_MODE_STOP:
            board_io_led_set_rgb(true, false, false);
            break;
        case BRIDGE_MODE_INIT:
        default:
            board_io_led_set_rgb(false, false, true);
            break;
    }
}

/**
 * @brief Legge i flag di simulazione heartbeat H7 e G4 in modo atomico.
 * @param out_h7 Puntatore allo stato simulato di H7.
 * @param out_g4 Puntatore allo stato simulato di G4.
 */
static void bridge_sim_get_boards_alive(bool *out_h7, bool *out_g4)
{
    if ((out_h7 != NULL) && (out_g4 != NULL)) {
        portENTER_CRITICAL(&s_ctrl_mux);
        *out_h7 = s_sim_h7_alive;
        *out_g4 = s_sim_g4_alive;
        portEXIT_CRITICAL(&s_ctrl_mux);
    }
}

/**
 * @brief Calcola la differenza sicura fra due timestamp in microsecondi.
 * @param end_us   Timestamp finale [us].
 * @param start_us Timestamp iniziale [us].
 * @return Differenza saturata a 0 se end_us < start_us [us].
 */
static uint32_t bridge_diff_us(uint64_t end_us, uint64_t start_us)
{
    uint32_t diff = 0U;

    if (end_us >= start_us) {
        diff = (uint32_t)(end_us - start_us);
    }

    return diff;
}

/**
 * @brief Task 1 (Core 1, prio 20): gestione immediata Stop di Emergenza (sporadico).
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_estop_fn(void *arg)
{
    (void)arg;

    while (true) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        uint64_t start_us = bridge_timing_now_us();
        uint64_t trigger_us = start_us;
        bridge_stop_reason_t reason = BRIDGE_STOP_NONE;

        bridge_timing_probe_set(true);

        portENTER_CRITICAL(&s_ctrl_mux);
        reason = s_pending_stop_reason;
        if (s_estop_trigger_us > 0ULL) {
            trigger_us = s_estop_trigger_us;
        }
        portEXIT_CRITICAL(&s_ctrl_mux);

        bridge_mode_enter_stop(reason);
#ifndef CONFIG_BRIDGE_CAN_LOOPBACK_TEST
        (void)bridge_can_send_estop_esp32((uint8_t)reason, bridge_timing_now_ms());
#endif
#ifndef CONFIG_BRIDGE_UART_LOOPBACK_TEST
        (void)bridge_uart_send_estop_esp32((uint8_t)reason);
#endif
        bridge_led_set_for_mode(BRIDGE_MODE_STOP);
        bridge_stub_busy_wait_us(BRIDGE_BUDGET_ESTOP_US +
                                 bridge_timing_get_extra_load(BRIDGE_TASK_ESTOP));

        uint64_t end_us = bridge_timing_now_us();
        bridge_timing_probe_set(false);

        (void)bridge_timing_record(BRIDGE_TASK_ESTOP,
                                   bridge_diff_us(end_us, start_us),
                                   bridge_diff_us(end_us, trigger_us));
    }
}

/**
 * @brief Task 2 (Core 1, prio 18, T = 4 ms): stub RX CAN e inoltro UART verso G0.
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_can_rx_fwd_fn(void *arg)
{
    const uint64_t period_us = (uint64_t)BRIDGE_PERIOD_CAN_RX_FWD_MS * (uint64_t)BRIDGE_US_PER_MS;
    TickType_t last_wake = xTaskGetTickCount();
    uint64_t expected_release_us = bridge_timing_now_us();
    bool was_blocked = true;

    (void)arg;

    while (true) {
        EventBits_t bits = bridge_mode_wait_bits(BRIDGE_EVT_NON_STOP_BIT, 0U);
        if ((bits & BRIDGE_EVT_NON_STOP_BIT) == 0U) {
            was_blocked = true;
            bits = bridge_mode_wait_bits(BRIDGE_EVT_NON_STOP_BIT, portMAX_DELAY);
        }

        if ((bits & BRIDGE_EVT_NON_STOP_BIT) != 0U) {
            if (was_blocked) {
                last_wake = xTaskGetTickCount();
                expected_release_us = bridge_timing_now_us();
                was_blocked = false;
            }

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BRIDGE_PERIOD_CAN_RX_FWD_MS));
            expected_release_us += period_us;

            bridge_mode_snapshot_t snap = {0};
            if (bridge_mode_get_snapshot(&snap) && (snap.mode != BRIDGE_MODE_STOP)) {
                uint64_t start_us = bridge_timing_now_us();
                uint64_t release_us = (start_us >= expected_release_us) ? expected_release_us : start_us;
                bool h7_alive = false;
                bool g4_alive = false;
                uint32_t now_ms = 0U;

                bridge_sim_get_boards_alive(&h7_alive, &g4_alive);
                now_ms = bridge_timing_now_ms();
                if (h7_alive) {
                    bridge_mode_update_heartbeat(true, now_ms);
                }
                if (g4_alive) {
                    bridge_mode_update_heartbeat(false, now_ms);
                }
#ifndef CONFIG_BRIDGE_CAN_LOOPBACK_TEST
                (void)bridge_can_poll_rx(now_ms);
#endif
#ifndef CONFIG_BRIDGE_UART_LOOPBACK_TEST
                (void)bridge_uart_poll_rx(now_ms);
#endif

                bridge_stub_busy_wait_us(BRIDGE_BUDGET_CAN_RX_FWD_US +
                                         bridge_timing_get_extra_load(BRIDGE_TASK_CAN_RX_FWD));

                uint64_t end_us = bridge_timing_now_us();
                bool fault = bridge_timing_record(BRIDGE_TASK_CAN_RX_FWD,
                                                  bridge_diff_us(end_us, start_us),
                                                  bridge_diff_us(end_us, release_us));
                if (fault) {
                    bridge_tasks_trigger_estop(BRIDGE_STOP_DEADLINE_MISS);
                }
            } else {
                was_blocked = true;
            }
        }
    }
}

/**
 * @brief Task 3 (Core 1, prio 15, T = 10 ms): watchdog H7 (150 ms) e doppia board (200 ms).
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_timeout_fn(void *arg)
{
    const uint64_t period_us = (uint64_t)BRIDGE_PERIOD_TIMEOUT_MS * (uint64_t)BRIDGE_US_PER_MS;
    TickType_t last_wake = xTaskGetTickCount();
    uint64_t expected_release_us = bridge_timing_now_us();
    bool was_blocked = true;

    (void)arg;

    while (true) {
        EventBits_t bits = bridge_mode_wait_bits(BRIDGE_EVT_NON_STOP_BIT, 0U);
        if ((bits & BRIDGE_EVT_NON_STOP_BIT) == 0U) {
            was_blocked = true;
            bits = bridge_mode_wait_bits(BRIDGE_EVT_NON_STOP_BIT, portMAX_DELAY);
        }

        if ((bits & BRIDGE_EVT_NON_STOP_BIT) != 0U) {
            if (was_blocked) {
                last_wake = xTaskGetTickCount();
                expected_release_us = bridge_timing_now_us();
                was_blocked = false;
            }

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BRIDGE_PERIOD_TIMEOUT_MS));
            expected_release_us += period_us;

            bridge_mode_snapshot_t snap = {0};
            if (bridge_mode_get_snapshot(&snap) && (snap.mode != BRIDGE_MODE_STOP)) {
                uint64_t start_us = bridge_timing_now_us();
                uint64_t release_us = (start_us >= expected_release_us) ? expected_release_us : start_us;
                uint32_t now_ms = bridge_timing_now_ms();
                uint32_t h7_age_ms = (now_ms >= snap.h7_last_hb_ms) ? (now_ms - snap.h7_last_hb_ms) : 0U;
                uint32_t g4_age_ms = (now_ms >= snap.g4_last_hb_ms) ? (now_ms - snap.g4_last_hb_ms) : 0U;

                bridge_stub_busy_wait_us(BRIDGE_BUDGET_TIMEOUT_US +
                                         bridge_timing_get_extra_load(BRIDGE_TASK_TIMEOUT));

                if ((h7_age_ms >= BRIDGE_TIMEOUT_DUAL_STOP_MS) &&
                    (g4_age_ms >= BRIDGE_TIMEOUT_DUAL_STOP_MS)) {
                    bridge_tasks_trigger_estop(BRIDGE_STOP_DUAL_TIMEOUT);
                } else if ((snap.mode == BRIDGE_MODE_NORMAL) &&
                           (h7_age_ms >= BRIDGE_TIMEOUT_H7_FAILOVER_MS)) {
                    if (bridge_mode_enter_degraded(true)) {
                        if (s_handle_degraded != NULL) {
                            (void)xTaskNotifyGive(s_handle_degraded);
                        }
                    }
                } else {
                    /* Nessuna scadenza watchdog superata in questo ciclo. */
                }

                uint64_t end_us = bridge_timing_now_us();
                bool fault = bridge_timing_record(BRIDGE_TASK_TIMEOUT,
                                                  bridge_diff_us(end_us, start_us),
                                                  bridge_diff_us(end_us, release_us));
                if (fault) {
                    bridge_tasks_trigger_estop(BRIDGE_STOP_DEADLINE_MISS);
                }
            } else {
                was_blocked = true;
            }
        }
    }
}

/**
 * @brief Task 4 (Core 1, prio 12, T = 20 ms): attivo solo in DEGRADED (precedenza da task_timeout).
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_degraded_fn(void *arg)
{
    const uint64_t period_us = (uint64_t)BRIDGE_PERIOD_DEGRADED_MS * (uint64_t)BRIDGE_US_PER_MS;

    (void)arg;

    while (true) {
        /* Bloccato a 0% CPU finche task_timeout non lo risveglia in DEGRADED. */
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        TickType_t last_wake = xTaskGetTickCount();
        uint64_t expected_release_us = bridge_timing_now_us();
        bridge_mode_snapshot_t snap = {0};

        while (bridge_mode_get_snapshot(&snap) && (snap.mode == BRIDGE_MODE_DEGRADED)) {
            uint64_t start_us = bridge_timing_now_us();
            uint64_t release_us = (start_us >= expected_release_us) ? expected_release_us : start_us;

            bridge_led_set_for_mode(BRIDGE_MODE_DEGRADED);
            bridge_stub_busy_wait_us(BRIDGE_BUDGET_DEGRADED_US +
                                     bridge_timing_get_extra_load(BRIDGE_TASK_DEGRADED));

            uint64_t end_us = bridge_timing_now_us();
            bool fault = bridge_timing_record(BRIDGE_TASK_DEGRADED,
                                              bridge_diff_us(end_us, start_us),
                                              bridge_diff_us(end_us, release_us));
            if (fault) {
                bridge_tasks_trigger_estop(BRIDGE_STOP_DEADLINE_MISS);
            }

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BRIDGE_PERIOD_DEGRADED_MS));
            expected_release_us += period_us;
        }
    }
}

/**
 * @brief Task 5 (Core 1, prio 8, T = 100 ms): stub telemetria ESP32_STATUS (salta in STOP).
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_status_fn(void *arg)
{
    const uint64_t period_us = (uint64_t)BRIDGE_PERIOD_STATUS_MS * (uint64_t)BRIDGE_US_PER_MS;
    TickType_t last_wake = xTaskGetTickCount();
    uint64_t expected_release_us = bridge_timing_now_us();
    bool was_blocked = true;

    (void)arg;

    while (true) {
        EventBits_t bits = bridge_mode_wait_bits(BRIDGE_EVT_NON_STOP_BIT, 0U);
        if ((bits & BRIDGE_EVT_NON_STOP_BIT) == 0U) {
            was_blocked = true;
            bits = bridge_mode_wait_bits(BRIDGE_EVT_NON_STOP_BIT, portMAX_DELAY);
        }

        if ((bits & BRIDGE_EVT_NON_STOP_BIT) != 0U) {
            if (was_blocked) {
                last_wake = xTaskGetTickCount();
                expected_release_us = bridge_timing_now_us();
                was_blocked = false;
            }

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BRIDGE_PERIOD_STATUS_MS));
            expected_release_us += period_us;

            bridge_mode_snapshot_t snap = {0};
            if (bridge_mode_get_snapshot(&snap) && (snap.mode != BRIDGE_MODE_STOP)) {
                uint64_t start_us = bridge_timing_now_us();
                uint64_t release_us = (start_us >= expected_release_us) ? expected_release_us : start_us;

                bridge_led_set_for_mode(snap.mode);
                bridge_stub_busy_wait_us(BRIDGE_BUDGET_STATUS_US +
                                         bridge_timing_get_extra_load(BRIDGE_TASK_STATUS));

                uint64_t end_us = bridge_timing_now_us();
                (void)bridge_timing_record(BRIDGE_TASK_STATUS,
                                           bridge_diff_us(end_us, start_us),
                                           bridge_diff_us(end_us, release_us));
            } else {
                was_blocked = true;
            }
        }
    }
}

void bridge_tasks_set_sim_boards(bool h7_alive, bool g4_alive)
{
    portENTER_CRITICAL(&s_ctrl_mux);
    s_sim_h7_alive = h7_alive;
    s_sim_g4_alive = g4_alive;
    portEXIT_CRITICAL(&s_ctrl_mux);
}

void bridge_tasks_trigger_estop(bridge_stop_reason_t reason)
{
    portENTER_CRITICAL(&s_ctrl_mux);
    s_pending_stop_reason = reason;
    s_estop_trigger_us = bridge_timing_now_us();
    portEXIT_CRITICAL(&s_ctrl_mux);

    if (s_handle_estop != NULL) {
        (void)xTaskNotifyGive(s_handle_estop);
    }
}

bool bridge_tasks_start(void)
{
    bool ok = false;

    bridge_timing_init();
    if (bridge_mode_init()) {
        static StackType_t s_stack_estop[BRIDGE_STACK_RT_BYTES];
        static StaticTask_t s_tcb_estop;
        static StackType_t s_stack_can[BRIDGE_STACK_RT_BYTES];
        static StaticTask_t s_tcb_can;
        static StackType_t s_stack_timeout[BRIDGE_STACK_RT_BYTES];
        static StaticTask_t s_tcb_timeout;
        static StackType_t s_stack_degraded[BRIDGE_STACK_RT_BYTES];
        static StaticTask_t s_tcb_degraded;
        static StackType_t s_stack_status[BRIDGE_STACK_RT_BYTES];
        static StaticTask_t s_tcb_status;
        TaskHandle_t handle_can;
        TaskHandle_t handle_timeout;
        TaskHandle_t handle_status;

        s_handle_estop = xTaskCreateStaticPinnedToCore(
            task_estop_fn, "task_estop", BRIDGE_STACK_RT_BYTES, NULL,
            BRIDGE_PRIO_ESTOP, s_stack_estop, &s_tcb_estop, BRIDGE_CORE_RT);

        handle_can = xTaskCreateStaticPinnedToCore(
            task_can_rx_fwd_fn, "task_can_rx_fwd", BRIDGE_STACK_RT_BYTES, NULL,
            BRIDGE_PRIO_CAN_RX_FWD, s_stack_can, &s_tcb_can, BRIDGE_CORE_RT);

        handle_timeout = xTaskCreateStaticPinnedToCore(
            task_timeout_fn, "task_timeout", BRIDGE_STACK_RT_BYTES, NULL,
            BRIDGE_PRIO_TIMEOUT, s_stack_timeout, &s_tcb_timeout, BRIDGE_CORE_RT);

        s_handle_degraded = xTaskCreateStaticPinnedToCore(
            task_degraded_fn, "task_degraded", BRIDGE_STACK_RT_BYTES, NULL,
            BRIDGE_PRIO_DEGRADED, s_stack_degraded, &s_tcb_degraded, BRIDGE_CORE_RT);

        handle_status = xTaskCreateStaticPinnedToCore(
            task_status_fn, "task_status", BRIDGE_STACK_RT_BYTES, NULL,
            BRIDGE_PRIO_STATUS, s_stack_status, &s_tcb_status, BRIDGE_CORE_RT);

        if ((s_handle_estop != NULL) && (handle_can != NULL) &&
            (handle_timeout != NULL) && (s_handle_degraded != NULL) &&
            (handle_status != NULL)) {
            ok = true;
        }
    }

    return ok;
}
