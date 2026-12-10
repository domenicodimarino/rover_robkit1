/**
 * @file bridge_scenarios.c
 * @brief Implementazione harness scenari di validazione (Normal, Failover, E-Stop, Deadline Miss).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "bridge_scenarios.h"

#include <inttypes.h>
#include <stddef.h>
#include <stdint.h>

#include "bridge_mode.h"
#include "bridge_tasks.h"
#include "bridge_timing.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/** @brief Durata scenario 1 (funzionamento nominale) [ms]. */
#define BRIDGE_SCENARIO_NORMAL_MS         (3000U)
/** @brief Durata scenario 2 (failover H7 -> G4) [ms]. */
#define BRIDGE_SCENARIO_FAILOVER_MS       (3000U)
/** @brief Durata scenario 3 (doppia avaria -> STOP) [ms]. */
#define BRIDGE_SCENARIO_DUAL_STOP_MS      (1500U)
/** @brief Pausa dopo tentativo di ripristino [ms]. */
#define BRIDGE_SCENARIO_RECOVERY_WAIT_MS  (500U)
/** @brief Durata scenario 4 (CAN E-Stop diretto) [ms]. */
#define BRIDGE_SCENARIO_ESTOP_MS          (1500U)
/** @brief Finestra osservazione scenario 5 (deadline miss 3x) [ms]. */
#define BRIDGE_SCENARIO_DMISS_MS          (1000U)
/** @brief Carico extra iniettato su task_timeout (D = 10 ms) per forzare 3 miss [us]. */
#define BRIDGE_DMISS_INJECT_EXTRA_US      (12000U)
/** @brief Passo di polling monitor durante attesa transizioni [ms]. */
#define BRIDGE_MONITOR_POLL_MS            (10U)
/** @brief Timeout attesa transizione negli scenari di test [ms]. */
#define BRIDGE_MONITOR_TRANS_TIMEOUT_MS   (1000U)
/** @brief Intervallo di attesa post-scenari sul monitor [ms]. */
#define BRIDGE_MONITOR_IDLE_MS            (10000U)

/**
 * @brief Attende che il sistema raggiunga una modalita target e misura il tempo impiegato.
 * @param target     Modalita attesa.
 * @param timeout_ms Timeout massimo [ms].
 * @return Tempo impiegato per la transizione [ms] (oppure timeout_ms se scaduto).
 */
static uint32_t bridge_wait_for_mode_ms(bridge_mode_t target, uint32_t timeout_ms)
{
    uint32_t start_ms = bridge_timing_now_ms();
    uint32_t elapsed_ms = 0U;
    bridge_mode_snapshot_t snap = {0};
    bool reached = false;

    while ((!reached) && (elapsed_ms < timeout_ms)) {
        if (bridge_mode_get_snapshot(&snap) && (snap.mode == target)) {
            reached = true;
        } else {
            vTaskDelay(pdMS_TO_TICKS(BRIDGE_MONITOR_POLL_MS));
            uint32_t now_ms = bridge_timing_now_ms();
            elapsed_ms = (now_ms >= start_ms) ? (now_ms - start_ms) : timeout_ms;
        }
    }

    return elapsed_ms;
}

/**
 * @brief Task monitor su Core 0: esegue i 5 scenari di validazione empirica e stampa i report.
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_bridge_monitor_fn(void *arg)
{
    static const char *const TAG = "BRIDGE_SCENARIO";
    bridge_mode_snapshot_t snap = {0};
    uint32_t latency_ms = 0U;
    bool recovered = false;

    (void)arg;

    ESP_LOGI(TAG, "Avvio suite validazione temporale ESP32-S3 (Core 1 = RT, Core 0 = Monitor)");
    (void)bridge_mode_start_normal(bridge_timing_now_ms());

    /* ---------- Scenario 1: Nominale ---------- */
    ESP_LOGI(TAG, "[1/5] SCENARIO NORMAL (3000 ms): H7 + G4 attivi, task_degraded inattivo");
    bridge_tasks_set_sim_boards(true, true);
    vTaskDelay(pdMS_TO_TICKS(BRIDGE_SCENARIO_NORMAL_MS));
    bridge_timing_print_report("SCENARIO 1 - NORMAL (3s)");

    /* ---------- Scenario 2: Failover H7 -> G4 (150 ms) ---------- */
    ESP_LOGI(TAG, "[2/5] SCENARIO FAILOVER H7 -> G4: blocco heartbeat H7 (atteso ~150 ms)");
    bridge_tasks_set_sim_boards(false, true);
    latency_ms = bridge_wait_for_mode_ms(BRIDGE_MODE_DEGRADED, BRIDGE_MONITOR_TRANS_TIMEOUT_MS);
    ESP_LOGI(TAG, "Transizione NORMAL -> DEGRADED rilevata in %" PRIu32 " ms (target: 150 +/- 10 ms)", latency_ms);
    vTaskDelay(pdMS_TO_TICKS(BRIDGE_SCENARIO_FAILOVER_MS));
    bridge_timing_print_report("SCENARIO 2 - DEGRADED (failover H7 -> G4)");

    /* ---------- Scenario 3: Doppia avaria (200 ms) + test recovery ---------- */
    ESP_LOGI(TAG, "[3/5] SCENARIO DUAL TIMEOUT -> STOP: blocco anche G4 (atteso ~200 ms)");
    bridge_tasks_set_sim_boards(false, false);
    latency_ms = bridge_wait_for_mode_ms(BRIDGE_MODE_STOP, BRIDGE_MONITOR_TRANS_TIMEOUT_MS);
    if (bridge_mode_get_snapshot(&snap)) {
        ESP_LOGI(TAG,
                 "Transizione DEGRADED -> STOP in %" PRIu32 " ms | motivo=%s",
                 latency_ms,
                 bridge_stop_reason_to_str(snap.stop_reason));
    }
    vTaskDelay(pdMS_TO_TICKS(BRIDGE_SCENARIO_DUAL_STOP_MS));

    /* Tentativo di ripristino NON valido (rover in movimento) -> deve essere rifiutato */
    recovered = bridge_mode_request_normal(false, true, bridge_timing_now_ms());
    ESP_LOGI(TAG, "Test recovery con rover NON fermo: %s (atteso: RIFIUTATO)",
             recovered ? "ACCETTATO" : "RIFIUTATO");
    vTaskDelay(pdMS_TO_TICKS(BRIDGE_SCENARIO_RECOVERY_WAIT_MS));

    /* Tentativo di ripristino valido (rover fermo + comando operatore) */
    bridge_tasks_set_sim_boards(true, true);
    recovered = bridge_mode_request_normal(true, true, bridge_timing_now_ms());
    ESP_LOGI(TAG, "Test recovery da fermo + comando operatore: %s (atteso: ACCETTATO)",
             recovered ? "ACCETTATO" : "RIFIUTATO");

    /* ---------- Scenario 4: CAN E-Stop diretto (preemption pura) ---------- */
    ESP_LOGI(TAG, "[4/5] SCENARIO CAN E-STOP diretto: misura latenza preemption task_estop");
    vTaskDelay(pdMS_TO_TICKS(BRIDGE_SCENARIO_RECOVERY_WAIT_MS));
    bridge_tasks_trigger_estop(BRIDGE_STOP_CAN_ESTOP);
    latency_ms = bridge_wait_for_mode_ms(BRIDGE_MODE_STOP, BRIDGE_MONITOR_TRANS_TIMEOUT_MS);
    ESP_LOGI(TAG, "CAN E-Stop completato (osservato su Core 0 in %" PRIu32 " ms)", latency_ms);
    vTaskDelay(pdMS_TO_TICKS(BRIDGE_SCENARIO_ESTOP_MS));
    (void)bridge_mode_request_normal(true, true, bridge_timing_now_ms());
    vTaskDelay(pdMS_TO_TICKS(BRIDGE_SCENARIO_RECOVERY_WAIT_MS));
    bridge_timing_print_report("SCENARI 1..4 - NOMINALE + FAILOVER + ESTOP (0 MISS)");

    /* ---------- Scenario 5: Deadline miss controllato (3 consecutivi -> STOP) ---------- */
    ESP_LOGI(TAG, "[5/5] SCENARIO DEADLINE MISS 3X: iniezione +%" PRIu32 " us su task_timeout (D=10 ms)",
             (uint32_t)BRIDGE_DMISS_INJECT_EXTRA_US);
    bridge_timing_set_extra_load(BRIDGE_TASK_TIMEOUT, BRIDGE_DMISS_INJECT_EXTRA_US);
    latency_ms = bridge_wait_for_mode_ms(BRIDGE_MODE_STOP, BRIDGE_MONITOR_TRANS_TIMEOUT_MS);
    bridge_timing_set_extra_load(BRIDGE_TASK_TIMEOUT, 0U);

    if (bridge_mode_get_snapshot(&snap)) {
        ESP_LOGI(TAG,
                 "Deadline miss 3x -> STOP in %" PRIu32 " ms | motivo=%s | transizioni=%" PRIu32 " | recovery_negati=%" PRIu32,
                 latency_ms,
                 bridge_stop_reason_to_str(snap.stop_reason),
                 snap.mode_transitions,
                 snap.recovery_denied_count);
    }

    vTaskDelay(pdMS_TO_TICKS(BRIDGE_SCENARIO_DMISS_MS));
    bridge_timing_print_report("REPORT FINALE CUMULATIVO (Scenari 1..5)");
    ESP_LOGI(TAG, "Suite validazione completata. Sistema in stato sicuro STOP.");

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(BRIDGE_MONITOR_IDLE_MS));
    }
}

bool bridge_scenarios_start(void)
{
    static StackType_t s_stack_monitor[BRIDGE_STACK_MONITOR_BYTES];
    static StaticTask_t s_tcb_monitor;
    TaskHandle_t handle_monitor = xTaskCreateStaticPinnedToCore(
        task_bridge_monitor_fn, "bridge_monitor", BRIDGE_STACK_MONITOR_BYTES, NULL,
        BRIDGE_PRIO_MONITOR, s_stack_monitor, &s_tcb_monitor, BRIDGE_CORE_MONITOR);

    return (handle_monitor != NULL);
}
