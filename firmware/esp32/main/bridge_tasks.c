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
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

/** @brief Maschera EventGroup per i task che operano in NORMAL, DEGRADED e STOP. */
#define BRIDGE_EVT_ACTIVE_MASK (BRIDGE_EVT_NORMAL_BIT | BRIDGE_EVT_DEGRADED_BIT | \
                                BRIDGE_EVT_STOP_BIT)

static TaskHandle_t s_handle_estop = NULL;           /**< Handle del task sporadico di E-Stop. */
static TaskHandle_t s_handle_degraded = NULL;        /**< Handle del task periodico in DEGRADED. */
static SemaphoreHandle_t s_arb_mutex = NULL;         /**< Mutex a protezione del contesto arbitro. */

static portMUX_TYPE s_ctrl_mux = portMUX_INITIALIZER_UNLOCKED; /**< Spinlock controllo E-Stop e status pendente. */
static bridge_arbiter_t s_arbiter;                   /**< Contesto puro dell'arbitro ESP32. */
#ifdef CONFIG_BRIDGE_RTSA_SCENARIOS_TEST
static bool s_sim_h7_alive = true;                   /**< Heartbeat simulato H7 per suite RTSA. */
static bool s_sim_g4_alive = true;                   /**< Heartbeat simulato G4 per suite RTSA. */
#endif
static bridge_stop_reason_t s_pending_stop_reason = BRIDGE_STOP_NONE; /**< Causa E-Stop pendente. */
static uint64_t s_estop_trigger_us = 0ULL;           /**< Timestamp attivazione notifica E-Stop [us]. */
static rover_can_frame_t s_pending_status_frame = {0}; /**< Slot 1-frame per ESP32_STATUS differito. */
static bool s_pending_status_valid = false;          /**< Flag validita dello slot status pendente. */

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
 * @brief Converte la modalita dell'arbitro nel tipo bridge_mode_t di FreeRTOS.
 * @param mode Modalita arbitro.
 * @return Valore bridge_mode_t equivalente.
 */
static bridge_mode_t bridge_tasks_map_mode(bridge_arbiter_mode_t mode)
{
    bridge_mode_t mapped = BRIDGE_MODE_INIT;

    switch (mode) {
        case BRIDGE_ARB_MODE_NORMAL:
            mapped = BRIDGE_MODE_NORMAL;
            break;
        case BRIDGE_ARB_MODE_DEGRADED:
            mapped = BRIDGE_MODE_DEGRADED;
            break;
        case BRIDGE_ARB_MODE_STOP:
            mapped = BRIDGE_MODE_STOP;
            break;
        case BRIDGE_ARB_MODE_INIT:
        default:
            mapped = BRIDGE_MODE_INIT;
            break;
    }

    return mapped;
}

/**
 * @brief Converte una causa di arresto dell'arbitro in bridge_stop_reason_t.
 * @param reason Causa arbitro.
 * @return Valore bridge_stop_reason_t corrispondente.
 */
static bridge_stop_reason_t bridge_tasks_map_stop_reason(bridge_arbiter_stop_reason_t reason)
{
    bridge_stop_reason_t mapped = BRIDGE_STOP_NONE;

    switch (reason) {
        case BRIDGE_ARB_STOP_CAN_ESTOP_H7:
        case BRIDGE_ARB_STOP_CAN_ESTOP_G4:
        case BRIDGE_ARB_STOP_EXTERNAL:
            mapped = BRIDGE_STOP_CAN_ESTOP;
            break;
        case BRIDGE_ARB_STOP_DUAL_TIMEOUT:
        case BRIDGE_ARB_STOP_BOTH_ISOLATED:
            mapped = BRIDGE_STOP_DUAL_TIMEOUT;
            break;
        case BRIDGE_ARB_STOP_DEADLINE_MISS:
            mapped = BRIDGE_STOP_DEADLINE_MISS;
            break;
        case BRIDGE_ARB_STOP_NONE:
        default:
            mapped = BRIDGE_STOP_NONE;
            break;
    }

    return mapped;
}

/**
 * @brief Converte una causa bridge_stop_reason_t nel tipo dell'arbitro.
 * @param reason Causa di arresto FreeRTOS.
 * @return Causa corrispondente per bridge_arbiter.
 */
static bridge_arbiter_stop_reason_t bridge_tasks_map_to_arb_stop(bridge_stop_reason_t reason)
{
    bridge_arbiter_stop_reason_t mapped = BRIDGE_ARB_STOP_EXTERNAL;

    switch (reason) {
        case BRIDGE_STOP_CAN_ESTOP:
            mapped = BRIDGE_ARB_STOP_EXTERNAL;
            break;
        case BRIDGE_STOP_DUAL_TIMEOUT:
            mapped = BRIDGE_ARB_STOP_DUAL_TIMEOUT;
            break;
        case BRIDGE_STOP_DEADLINE_MISS:
            mapped = BRIDGE_ARB_STOP_DEADLINE_MISS;
            break;
        case BRIDGE_STOP_NONE:
        default:
            mapped = BRIDGE_ARB_STOP_NONE;
            break;
    }

    return mapped;
}

/**
 * @brief Sincronizza bridge_mode da uno snapshot gia estratto dell'arbitro.
 * @param snap Snapshot dell'arbitro.
 */
static void bridge_tasks_sync_mode_from_snap(const bridge_arbiter_snapshot_t *snap)
{
    if (snap != NULL) {
        bridge_mode_sync_arbiter(bridge_tasks_map_mode(snap->mode),
                                 bridge_tasks_map_stop_reason(snap->stop_reason),
                                 ((snap->isolated_mask & ROVER_ISOLATED_H7_BIT) != 0U),
                                 ((snap->isolated_mask & ROVER_ISOLATED_G4_BIT) != 0U));
    }
}

/**
 * @brief Salva un frame ESP32_STATUS in attesa di slot pacing CAN da 4 ms.
 * @param frame Frame ESP32_STATUS (0x58) da accodare.
 */
static void bridge_tasks_set_pending_status(const rover_can_frame_t *frame)
{
    if (frame != NULL) {
        portENTER_CRITICAL(&s_ctrl_mux);
        s_pending_status_frame = *frame;
        s_pending_status_valid = true;
        portEXIT_CRITICAL(&s_ctrl_mux);
    }
}

/**
 * @brief Preleva in modo atomico l'eventuale frame ESP32_STATUS in attesa di pacing.
 * @param out_frame Puntatore al frame di destinazione.
 * @return true se un frame in attesa e stato prelevato, false altrimenti.
 */
static bool bridge_tasks_take_pending_status(rover_can_frame_t *out_frame)
{
    bool has_frame = false;

    if (out_frame != NULL) {
        portENTER_CRITICAL(&s_ctrl_mux);
        if (s_pending_status_valid) {
            *out_frame = s_pending_status_frame;
            s_pending_status_valid = false;
            has_frame = true;
        }
        portEXIT_CRITICAL(&s_ctrl_mux);
    }

    return has_frame;
}

/**
 * @brief Ripristina uno status frame in attesa solo se non ne e arrivato uno piu recente.
 * @param frame Frame da rimettere in coda di attesa.
 */
static void bridge_tasks_requeue_pending_status(const rover_can_frame_t *frame)
{
    if (frame != NULL) {
        portENTER_CRITICAL(&s_ctrl_mux);
        if (!s_pending_status_valid) {
            s_pending_status_frame = *frame;
            s_pending_status_valid = true;
        }
        portEXIT_CRITICAL(&s_ctrl_mux);
    }
}

#ifdef CONFIG_BRIDGE_RTSA_SCENARIOS_TEST
/**
 * @brief Legge i flag di simulazione heartbeat H7 e G4 in modo atomico (solo suite RTSA).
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
#endif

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
 * @brief Task 1 (Core 1, prio 20): gestione immediata Stop di Emergenza e ripetizione in STOP.
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_estop_fn(void *arg)
{
    (void)arg;

    while (true) {
#ifdef CONFIG_BRIDGE_RTSA_SCENARIOS_TEST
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
#else
        TickType_t wait_ticks = portMAX_DELAY;
        bridge_arbiter_snapshot_t pre_snap = {0};

        if (bridge_tasks_get_arbiter_snapshot(&pre_snap) &&
            (pre_snap.mode == BRIDGE_ARB_MODE_STOP)) {
            wait_ticks = pdMS_TO_TICKS(BRIDGE_ESTOP_REPEAT_PERIOD_MS);
        }

        uint32_t notif = ulTaskNotifyTake(pdTRUE, wait_ticks);
        uint64_t start_us = bridge_timing_now_us();
        uint64_t trigger_us = start_us;
        bridge_stop_reason_t reason = BRIDGE_STOP_NONE;
        bool should_send_estop = false;

        bridge_timing_probe_set(true);

        if (notif > 0U) {
            bridge_arbiter_snapshot_t post_snap = {0};
            bool have_snap = false;

            portENTER_CRITICAL(&s_ctrl_mux);
            reason = s_pending_stop_reason;
            if (s_estop_trigger_us > 0ULL) {
                trigger_us = s_estop_trigger_us;
            }
            portEXIT_CRITICAL(&s_ctrl_mux);

            if ((s_arb_mutex != NULL) &&
                (xSemaphoreTake(s_arb_mutex, pdMS_TO_TICKS(BRIDGE_ARBITER_LOCK_TIMEOUT_MS)) == pdTRUE)) {
                bridge_arbiter_force_stop(&s_arbiter, bridge_tasks_map_to_arb_stop(reason));
                have_snap = bridge_arbiter_get_snapshot(&s_arbiter, &post_snap);
                (void)xSemaphoreGive(s_arb_mutex);
            }

            if (have_snap) {
                bridge_tasks_sync_mode_from_snap(&post_snap);
                reason = bridge_tasks_map_stop_reason(post_snap.stop_reason);
            } else {
                bridge_mode_enter_stop(reason);
            }
            should_send_estop = true;
        } else {
            bridge_arbiter_snapshot_t cur_snap = {0};
            if (bridge_tasks_get_arbiter_snapshot(&cur_snap) &&
                (cur_snap.mode == BRIDGE_ARB_MODE_STOP)) {
                reason = bridge_tasks_map_stop_reason(cur_snap.stop_reason);
                should_send_estop = true;
            }
        }

        if (should_send_estop) {
            uint32_t now_ms = bridge_timing_now_ms();
#ifndef CONFIG_BRIDGE_CAN_LOOPBACK_TEST
            (void)bridge_can_send_estop_esp32((uint8_t)reason, now_ms);
#endif
#ifndef CONFIG_BRIDGE_UART_LOOPBACK_TEST
            (void)bridge_uart_send_estop_esp32((uint8_t)reason);
#endif
            bridge_led_set_for_mode(BRIDGE_MODE_STOP);
        }

        uint64_t end_us = bridge_timing_now_us();
        bridge_timing_probe_set(false);

        if (should_send_estop) {
            (void)bridge_timing_record(BRIDGE_TASK_ESTOP,
                                       bridge_diff_us(end_us, start_us),
                                       bridge_diff_us(end_us, trigger_us));
        }
#endif
    }
}

#ifndef CONFIG_BRIDGE_RTSA_SCENARIOS_TEST
/**
 * @brief Inoltra fino a un frame verso CAN (status pendente o telemetria G0) per slot 4 ms.
 * @param now_ms           Timestamp corrente [ms].
 * @param pending_g0_frame Buffer locale per eventuale frame G0 differito per pacing.
 * @param pending_g0_valid Flag di validita del buffer locale G0.
 */
static void bridge_tasks_pump_can_tx(uint32_t now_ms,
                                     rover_can_frame_t *pending_g0_frame,
                                     bool *pending_g0_valid)
{
#ifndef CONFIG_BRIDGE_CAN_LOOPBACK_TEST
    rover_can_frame_t tx_frame = {0};

    if (bridge_tasks_take_pending_status(&tx_frame)) {
        if (bridge_can_send_frame(&tx_frame, now_ms) == BRIDGE_CAN_TX_PACING_WAIT) {
            bridge_tasks_requeue_pending_status(&tx_frame);
        }
    } else if ((pending_g0_frame != NULL) && (pending_g0_valid != NULL)) {
        if (*pending_g0_valid) {
            if (bridge_can_send_frame(pending_g0_frame, now_ms) != BRIDGE_CAN_TX_PACING_WAIT) {
                *pending_g0_valid = false;
            }
        } else if (bridge_uart_pop_rx_frame(&tx_frame, 0U)) {
            if (bridge_can_send_frame(&tx_frame, now_ms) == BRIDGE_CAN_TX_PACING_WAIT) {
                *pending_g0_frame = tx_frame;
                *pending_g0_valid = true;
            }
        } else {
            /* Nessun frame G0 pendente in coda RX UART. */
        }
    } else {
        /* Puntatori non validi. */
    }
#else
    (void)now_ms;
    (void)pending_g0_frame;
    (void)pending_g0_valid;
#endif
}
#endif

/**
 * @brief Task 2 (Core 1, prio 18, T = 4 ms): RX CAN, arbitraggio e inoltro bidirezionale CAN <-> UART.
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_can_rx_fwd_fn(void *arg)
{
    const uint64_t period_us = (uint64_t)BRIDGE_PERIOD_CAN_RX_FWD_MS * (uint64_t)BRIDGE_US_PER_MS;
    TickType_t last_wake = xTaskGetTickCount();
    uint64_t expected_release_us = bridge_timing_now_us();
    bool was_blocked = true;
#ifndef CONFIG_BRIDGE_RTSA_SCENARIOS_TEST
    rover_can_frame_t pending_g0_frame = {0};
    bool pending_g0_valid = false;
#endif

    (void)arg;

    while (true) {
#ifdef CONFIG_BRIDGE_RTSA_SCENARIOS_TEST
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
#else
        EventBits_t bits = bridge_mode_wait_bits(BRIDGE_EVT_ACTIVE_MASK, 0U);
        if ((bits & BRIDGE_EVT_ACTIVE_MASK) == 0U) {
            was_blocked = true;
            bits = bridge_mode_wait_bits(BRIDGE_EVT_ACTIVE_MASK, portMAX_DELAY);
        }

        if ((bits & BRIDGE_EVT_ACTIVE_MASK) != 0U) {
            if (was_blocked) {
                last_wake = xTaskGetTickCount();
                expected_release_us = bridge_timing_now_us();
                was_blocked = false;
            }

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BRIDGE_PERIOD_CAN_RX_FWD_MS));
            expected_release_us += period_us;

            uint64_t start_us = bridge_timing_now_us();
            uint64_t release_us = (start_us >= expected_release_us) ? expected_release_us : start_us;
            uint32_t now_ms = bridge_timing_now_ms();

#ifndef CONFIG_BRIDGE_CAN_LOOPBACK_TEST
            (void)bridge_can_poll_rx(now_ms);
            rover_can_frame_t rx_frame = {0};
            while (bridge_can_pop_rx_frame(&rx_frame, 0U)) {
                bridge_arbiter_action_t action = {0};
                bridge_arbiter_snapshot_t arb_snap = {0};
                bool have_snap = false;

                if ((s_arb_mutex != NULL) &&
                    (xSemaphoreTake(s_arb_mutex, pdMS_TO_TICKS(BRIDGE_ARBITER_LOCK_TIMEOUT_MS)) == pdTRUE)) {
                    bridge_arbiter_on_can_rx(&s_arbiter, &rx_frame, now_ms, &action);
                    have_snap = bridge_arbiter_get_snapshot(&s_arbiter, &arb_snap);
                    (void)xSemaphoreGive(s_arb_mutex);
                }

                if (action.entered_degraded && have_snap) {
                    bridge_tasks_sync_mode_from_snap(&arb_snap);
                    if (s_handle_degraded != NULL) {
                        (void)xTaskNotifyGive(s_handle_degraded);
                    }
                }
                if (action.trigger_estop) {
                    if (have_snap) {
                        bridge_tasks_sync_mode_from_snap(&arb_snap);
                    }
                    bridge_tasks_trigger_estop(bridge_tasks_map_stop_reason(action.estop_reason));
                }
                if (action.forward_to_uart) {
#ifndef CONFIG_BRIDGE_UART_LOOPBACK_TEST
                    (void)bridge_uart_send_frame(&rx_frame);
#endif
                }
            }
#endif

#ifndef CONFIG_BRIDGE_UART_LOOPBACK_TEST
            (void)bridge_uart_poll_rx(now_ms);
            {
                bool g0_alive = bridge_uart_is_g0_alive(now_ms, ROVER_TIMEOUT_G0_WATCHDOG_MS);
                bridge_arbiter_action_t g0_action = {0};

                if ((s_arb_mutex != NULL) &&
                    (xSemaphoreTake(s_arb_mutex, pdMS_TO_TICKS(BRIDGE_ARBITER_LOCK_TIMEOUT_MS)) == pdTRUE)) {
                    bridge_arbiter_update_g0_liveness(&s_arbiter, g0_alive, &g0_action);
                    (void)xSemaphoreGive(s_arb_mutex);
                }
                if (g0_action.reset_uart_rx_seq) {
                    bridge_uart_reset_rx_seq();
                }
            }
#endif
            bridge_tasks_pump_can_tx(now_ms, &pending_g0_frame, &pending_g0_valid);

            uint64_t end_us = bridge_timing_now_us();
            bool fault = bridge_timing_record(BRIDGE_TASK_CAN_RX_FWD,
                                              bridge_diff_us(end_us, start_us),
                                              bridge_diff_us(end_us, release_us));
            if (fault) {
                bridge_tasks_trigger_estop(BRIDGE_STOP_DEADLINE_MISS);
            }
        }
#endif
    }
}

/**
 * @brief Task 3 (Core 1, prio 15, T = 10 ms): watchdog H7 (150 ms), doppia board (200 ms) e G0.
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

#ifdef CONFIG_BRIDGE_RTSA_SCENARIOS_TEST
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
#else
            bridge_mode_snapshot_t mode_snap = {0};
            if (bridge_mode_get_snapshot(&mode_snap) && (mode_snap.mode != BRIDGE_MODE_STOP)) {
                uint64_t start_us = bridge_timing_now_us();
                uint64_t release_us = (start_us >= expected_release_us) ? expected_release_us : start_us;
                uint32_t now_ms = bridge_timing_now_ms();
                bool g0_alive = false;
                bridge_arbiter_action_t action = {0};
                bridge_arbiter_snapshot_t arb_snap = {0};
                bool have_snap = false;

#ifndef CONFIG_BRIDGE_UART_LOOPBACK_TEST
                g0_alive = bridge_uart_is_g0_alive(now_ms, ROVER_TIMEOUT_G0_WATCHDOG_MS);
#endif
                if ((s_arb_mutex != NULL) &&
                    (xSemaphoreTake(s_arb_mutex, pdMS_TO_TICKS(BRIDGE_ARBITER_LOCK_TIMEOUT_MS)) == pdTRUE)) {
                    bridge_arbiter_tick(&s_arbiter, now_ms, g0_alive, &action);
                    have_snap = bridge_arbiter_get_snapshot(&s_arbiter, &arb_snap);
                    (void)xSemaphoreGive(s_arb_mutex);
                }

                if (action.reset_uart_rx_seq) {
#ifndef CONFIG_BRIDGE_UART_LOOPBACK_TEST
                    bridge_uart_reset_rx_seq();
#endif
                }
                if (action.entered_degraded && have_snap) {
                    bridge_tasks_sync_mode_from_snap(&arb_snap);
                    if (s_handle_degraded != NULL) {
                        (void)xTaskNotifyGive(s_handle_degraded);
                    }
                }
                if (action.trigger_estop) {
                    if (have_snap) {
                        bridge_tasks_sync_mode_from_snap(&arb_snap);
                    }
                    bridge_tasks_trigger_estop(bridge_tasks_map_stop_reason(action.estop_reason));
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
#endif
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
        /* Bloccato a 0% CPU finche task_timeout/task_can_rx_fwd non lo risveglia in DEGRADED. */
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        TickType_t last_wake = xTaskGetTickCount();
        uint64_t expected_release_us = bridge_timing_now_us();
        bridge_mode_snapshot_t snap = {0};

        while (bridge_mode_get_snapshot(&snap) && (snap.mode == BRIDGE_MODE_DEGRADED)) {
            uint64_t start_us = bridge_timing_now_us();
            uint64_t release_us = (start_us >= expected_release_us) ? expected_release_us : start_us;

            bridge_led_set_for_mode(BRIDGE_MODE_DEGRADED);
#ifdef CONFIG_BRIDGE_RTSA_SCENARIOS_TEST
            bridge_stub_busy_wait_us(BRIDGE_BUDGET_DEGRADED_US +
                                     bridge_timing_get_extra_load(BRIDGE_TASK_DEGRADED));
#endif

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
 * @brief Task 5 (Core 1, prio 8, T = 100 ms): telemetria reale ESP32_STATUS (0x58).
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
#ifdef CONFIG_BRIDGE_RTSA_SCENARIOS_TEST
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
#else
        EventBits_t bits = bridge_mode_wait_bits(BRIDGE_EVT_ACTIVE_MASK, 0U);
        if ((bits & BRIDGE_EVT_ACTIVE_MASK) == 0U) {
            was_blocked = true;
            bits = bridge_mode_wait_bits(BRIDGE_EVT_ACTIVE_MASK, portMAX_DELAY);
        }

        if ((bits & BRIDGE_EVT_ACTIVE_MASK) != 0U) {
            if (was_blocked) {
                last_wake = xTaskGetTickCount();
                expected_release_us = bridge_timing_now_us();
                was_blocked = false;
            }

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BRIDGE_PERIOD_STATUS_MS));
            expected_release_us += period_us;

            uint64_t start_us = bridge_timing_now_us();
            uint64_t release_us = (start_us >= expected_release_us) ? expected_release_us : start_us;
            uint32_t now_ms = bridge_timing_now_ms();
            bridge_can_stats_t can_stats = {0};
            bridge_uart_stats_t uart_stats = {0};
            uint32_t can_err_total = 0U;
            uint32_t uart_err_total = 0U;
            bool can_bus_off = false;
            rover_can_frame_t status_frame = {0};
            bool frame_built = false;
            bridge_arbiter_mode_t arb_mode = BRIDGE_ARB_MODE_INIT;

            if (bridge_can_get_stats(&can_stats)) {
                can_err_total = can_stats.rx_err_len +
                                can_stats.rx_err_id +
                                can_stats.rx_err_crc +
                                can_stats.rx_err_seq_dup +
                                can_stats.rx_err_seq_old +
                                can_stats.rx_queue_dropped +
                                can_stats.tx_err_invalid;
                can_bus_off = (can_stats.bus_off_count > 0U);
            }
            if (bridge_uart_get_stats(&uart_stats)) {
                uart_err_total = uart_stats.rx_err_uart_crc +
                                 uart_stats.rx_err_id +
                                 uart_stats.rx_err_msg_crc +
                                 uart_stats.rx_err_seq_dup +
                                 uart_stats.rx_err_seq_old +
                                 uart_stats.rx_queue_dropped +
                                 uart_stats.tx_err_invalid;
            }

            if ((s_arb_mutex != NULL) &&
                (xSemaphoreTake(s_arb_mutex, pdMS_TO_TICKS(BRIDGE_ARBITER_LOCK_TIMEOUT_MS)) == pdTRUE)) {
                frame_built = bridge_arbiter_build_status_frame(&s_arbiter,
                                                                can_err_total,
                                                                uart_err_total,
                                                                can_bus_off,
                                                                &status_frame);
                arb_mode = s_arbiter.mode;
                (void)xSemaphoreGive(s_arb_mutex);
            }

            bridge_led_set_for_mode(bridge_tasks_map_mode(arb_mode));

#ifndef CONFIG_BRIDGE_CAN_LOOPBACK_TEST
            if (frame_built) {
                if (bridge_can_send_frame(&status_frame, now_ms) == BRIDGE_CAN_TX_PACING_WAIT) {
                    bridge_tasks_set_pending_status(&status_frame);
                }
            }
#else
            (void)now_ms;
            (void)frame_built;
#endif

            uint64_t end_us = bridge_timing_now_us();
            (void)bridge_timing_record(BRIDGE_TASK_STATUS,
                                       bridge_diff_us(end_us, start_us),
                                       bridge_diff_us(end_us, release_us));
        }
#endif
    }
}

void bridge_tasks_set_sim_boards(bool h7_alive, bool g4_alive)
{
#ifdef CONFIG_BRIDGE_RTSA_SCENARIOS_TEST
    portENTER_CRITICAL(&s_ctrl_mux);
    s_sim_h7_alive = h7_alive;
    s_sim_g4_alive = g4_alive;
    portEXIT_CRITICAL(&s_ctrl_mux);
#else
    (void)h7_alive;
    (void)g4_alive;
#endif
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

bool bridge_tasks_arbiter_start_normal(uint32_t now_ms)
{
    bool started = false;

    if (s_arb_mutex != NULL) {
        if (xSemaphoreTake(s_arb_mutex, pdMS_TO_TICKS(BRIDGE_ARBITER_LOCK_TIMEOUT_MS)) == pdTRUE) {
            started = bridge_arbiter_start(&s_arbiter, now_ms);
            (void)xSemaphoreGive(s_arb_mutex);
        }
    }

    if (started) {
        (void)bridge_mode_start_normal(now_ms);
        bridge_led_set_for_mode(BRIDGE_MODE_NORMAL);
    }

    return started;
}

bool bridge_tasks_get_arbiter_snapshot(bridge_arbiter_snapshot_t *out_snap)
{
    bool ok = false;

    if ((out_snap != NULL) && (s_arb_mutex != NULL)) {
        if (xSemaphoreTake(s_arb_mutex, pdMS_TO_TICKS(BRIDGE_ARBITER_LOCK_TIMEOUT_MS)) == pdTRUE) {
            ok = bridge_arbiter_get_snapshot(&s_arbiter, out_snap);
            (void)xSemaphoreGive(s_arb_mutex);
        }
    }

    return ok;
}

bool bridge_tasks_arbiter_request_recovery(bool rover_stopped,
                                           bool operator_cmd,
                                           uint32_t now_ms)
{
    bool accepted = false;
    bridge_arbiter_snapshot_t snap = {0};
    bool have_snap = false;

    if (s_arb_mutex != NULL) {
        if (xSemaphoreTake(s_arb_mutex, pdMS_TO_TICKS(BRIDGE_ARBITER_LOCK_TIMEOUT_MS)) == pdTRUE) {
            accepted = bridge_arbiter_request_recovery(&s_arbiter, rover_stopped, operator_cmd, now_ms);
            have_snap = bridge_arbiter_get_snapshot(&s_arbiter, &snap);
            (void)xSemaphoreGive(s_arb_mutex);
        }
    }

    if (accepted && have_snap) {
        bridge_tasks_sync_mode_from_snap(&snap);
        bridge_led_set_for_mode(bridge_tasks_map_mode(snap.mode));
        if ((snap.mode == BRIDGE_ARB_MODE_DEGRADED) && (s_handle_degraded != NULL)) {
            (void)xTaskNotifyGive(s_handle_degraded);
        }
    }

    return accepted;
}

bool bridge_tasks_start(void)
{
    bool ok = false;
    static StaticSemaphore_t s_arb_mutex_buf;

    bridge_timing_init();
    bridge_arbiter_init(&s_arbiter);
    s_arb_mutex = xSemaphoreCreateMutexStatic(&s_arb_mutex_buf);

    portENTER_CRITICAL(&s_ctrl_mux);
    s_pending_status_valid = false;
    portEXIT_CRITICAL(&s_ctrl_mux);

    if ((s_arb_mutex != NULL) && bridge_mode_init()) {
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
