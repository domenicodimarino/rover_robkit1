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

#if defined(CONFIG_BRIDGE_ARBITER_BENCH_TEST) || defined(CONFIG_BRIDGE_FAULT_INJ_BENCH_TEST) || \
    defined(CONFIG_BRIDGE_FAULT_INJ_G0_LIVE_TEST)
#include "bridge_arbiter.h"
#include "bridge_can.h"
#include "bridge_uart.h"
#include "rover.h"
#include "rover_msg.h"
#include "rover_params.h"
#endif

#if defined(CONFIG_BRIDGE_FAULT_INJ_BENCH_TEST) || defined(CONFIG_BRIDGE_FAULT_INJ_G0_LIVE_TEST)
#include "bridge_fault_runtime.h"
#endif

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

#if defined(CONFIG_BRIDGE_ARBITER_BENCH_TEST) || defined(CONFIG_BRIDGE_FAULT_INJ_BENCH_TEST) || \
    defined(CONFIG_BRIDGE_FAULT_INJ_G0_LIVE_TEST)
/**
 * @brief Invia un frame su TWAI loopback ritentando se in finestra pacing 4 ms.
 * @param frame Frame CAN sorgente gia finalizzato.
 * @return true se accettato dal driver CAN entro 20 ms, false altrimenti.
 */
static bool bench_send_can_wait(const rover_can_frame_t *frame)
{
    bool sent = false;
    uint32_t retries = 0U;

    while ((!sent) && (retries < 20U)) {
        if (bridge_can_send_frame(frame, bridge_timing_now_ms()) == BRIDGE_CAN_TX_OK) {
            sent = true;
        } else {
            vTaskDelay(pdMS_TO_TICKS(1U));
            retries++;
        }
    }

    return sent;
}

/**
 * @brief Prepara un frame CMD_H7 (0x20) o CMD_G4 (0x21) finalizzato con seq e CRC-8.
 * @param is_h7 true per 0x20 CMD_H7, false per 0x21 CMD_G4.
 * @param v_mms Velocita lineare [mm/s].
 * @param seq   Contatore sequenza sorgente.
 * @param out   Frame CAN di destinazione.
 */
static void bench_pack_cmd(bool is_h7, int16_t v_mms, uint8_t *seq, rover_can_frame_t *out)
{
    if ((seq != NULL) && (out != NULL)) {
        out->dlc = ROVER_CAN_DLC;
        if (is_h7) {
            struct rover_cmd_h7_t m = {0};
            m.v_cmd_mms = v_mms;
            m.omega_cmd_mrads = (int16_t)0;
            m.brake_mode = (uint8_t)ROVER_BRAKE_NONE;
            m.op_mode = (uint8_t)ROVER_MODE_NORMAL;
            m.fsm_state = 1U;
            out->id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
            (void)rover_cmd_h7_pack(out->data, &m, ROVER_CAN_DLC);
        } else {
            struct rover_cmd_g4_t m = {0};
            m.v_cmd_mms = v_mms;
            m.omega_cmd_mrads = (int16_t)0;
            m.brake_mode = (uint8_t)ROVER_BRAKE_NONE;
            m.op_mode = (uint8_t)ROVER_MODE_DEGRADED_L1;
            m.fsm_state = 2U;
            out->id = (uint16_t)ROVER_CMD_G4_FRAME_ID;
            (void)rover_cmd_g4_pack(out->data, &m, ROVER_CAN_DLC);
        }
        (void)rover_msg_tx_finalize(out->data, seq);
    }
}

#ifdef CONFIG_BRIDGE_ARBITER_BENCH_TEST
/**
 * @brief Task bench su Core 0 per validare l'arbitro reale su ESP32-S3 in TWAI loopback.
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_arbiter_bench_fn(void *arg)
{
    static const char *const TAG = "ARB_BENCH";
    uint8_t seq_h7 = 0U;
    uint8_t seq_g4 = 0U;
    bridge_arbiter_snapshot_t snap = {0};
    bridge_can_stats_t can_st = {0};
    bridge_uart_stats_t uart_st = {0};
    bool all_ok = true;

    (void)arg;

    ESP_LOGI(TAG, "Avvio bench arbitro T32-esp (TWAI loopback reale + UART TX)");

    /* Fase 1: 1000 ms in NORMAL con CMD_H7 (0x20) e CMD_G4 (0x21) */
    for (uint32_t i = 0U; i < 50U; i++) {
        rover_can_frame_t fh7 = {0};
        rover_can_frame_t fg4 = {0};
        bench_pack_cmd(true, (int16_t)150, &seq_h7, &fh7);
        bench_pack_cmd(false, (int16_t)100, &seq_g4, &fg4);
        (void)bench_send_can_wait(&fh7);
        vTaskDelay(pdMS_TO_TICKS(5U));
        (void)bench_send_can_wait(&fg4);
        vTaskDelay(pdMS_TO_TICKS(15U));
    }

    (void)bridge_tasks_get_arbiter_snapshot(&snap);
    (void)bridge_uart_get_stats(&uart_st);
    (void)bridge_can_get_stats(&can_st);
    if ((snap.mode != BRIDGE_ARB_MODE_NORMAL) ||
        (snap.active_master != ROVER_MASTER_H7) ||
        (snap.stats.fwd_h7_cmds < 40U) ||
        (snap.stats.fwd_g4_cmds != 0U) ||
        (snap.stats.rx_standby_g4_cmds < 40U) ||
        (uart_st.tx_frames != snap.stats.fwd_h7_cmds)) {
        all_ok = false;
    }
    ESP_LOGI(TAG, "[1/4] NORMAL: mode=%d master=%d fwd_h7=%" PRIu32 " fwd_g4=%" PRIu32 " g4_stby=%" PRIu32 " uart_tx=%" PRIu32,
             (int)snap.mode, (int)snap.active_master,
             snap.stats.fwd_h7_cmds, snap.stats.fwd_g4_cmds,
             snap.stats.rx_standby_g4_cmds, uart_st.tx_frames);

    /* Fase 2: Stop H7 -> failover G4 (target 150 +/- 10 ms), poi reclaim H7 ignorato */
    uint32_t t_h7_stop = snap.h7_last_hb_ms;
    uint32_t failover_ms = 0U;
    bool failover_seen = false;
    for (uint32_t i = 0U; i < 300U; i++) {
        if ((i % 10U) == 0U) {
            rover_can_frame_t fg4 = {0};
            bench_pack_cmd(false, (int16_t)110, &seq_g4, &fg4);
            (void)bench_send_can_wait(&fg4);
        }
        vTaskDelay(pdMS_TO_TICKS(2U));
        if (!failover_seen) {
            (void)bridge_tasks_get_arbiter_snapshot(&snap);
            if (snap.mode == BRIDGE_ARB_MODE_DEGRADED) {
                failover_ms = bridge_timing_now_ms() - t_h7_stop;
                failover_seen = true;
            }
        }
    }

    /* Invia CMD_H7 con seq valida successiva -> deve restare isolata nell'arbitro */
    rover_can_frame_t fh7_reclaim = {0};
    bench_pack_cmd(true, (int16_t)200, &seq_h7, &fh7_reclaim);
    (void)bench_send_can_wait(&fh7_reclaim);
    vTaskDelay(pdMS_TO_TICKS(40U));

    (void)bridge_tasks_get_arbiter_snapshot(&snap);
    if ((!failover_seen) ||
        (failover_ms < 140U) ||
        (failover_ms > 165U) ||
        (snap.active_master != ROVER_MASTER_G4) ||
        ((snap.isolated_mask & ROVER_ISOLATED_H7_BIT) == 0U) ||
        (snap.stats.fwd_g4_cmds == 0U) ||
        (snap.stats.rx_ignored_isolated == 0U)) {
        all_ok = false;
    }
    ESP_LOGI(TAG, "[2/4] FAILOVER: lat=%" PRIu32 " ms master=%d iso=0x%02X fwd_g4=%" PRIu32 " ign_iso=%" PRIu32,
             failover_ms, (int)snap.active_master, (unsigned int)snap.isolated_mask,
             snap.stats.fwd_g4_cmds, snap.stats.rx_ignored_isolated);

    /* Fase 3: Stop anche G4 -> STOP a 200 ms + ripetizione ESTOP_ESP32 ogni 50 ms */
    rover_can_frame_t fg4_last = {0};
    bench_pack_cmd(false, (int16_t)110, &seq_g4, &fg4_last);
    (void)bench_send_can_wait(&fg4_last);
    vTaskDelay(pdMS_TO_TICKS(15U));
    (void)bridge_tasks_get_arbiter_snapshot(&snap);

    uint32_t t_g4_stop = snap.g4_last_hb_ms;
    uint32_t dual_ms = 0U;
    bool stop_seen = false;
    for (uint32_t i = 0U; i < 175U; i++) {
        vTaskDelay(pdMS_TO_TICKS(2U));
        (void)bridge_tasks_get_arbiter_snapshot(&snap);
        if ((!stop_seen) && (snap.mode == BRIDGE_ARB_MODE_STOP)) {
            dual_ms = bridge_timing_now_ms() - t_g4_stop;
            stop_seen = true;
            break;
        }
    }

    (void)bridge_uart_get_stats(&uart_st);
    uint32_t uart_tx_before_repeat = uart_st.tx_frames;
    vTaskDelay(pdMS_TO_TICKS(300U));
    (void)bridge_uart_get_stats(&uart_st);
    uint32_t uart_repeat_delta = uart_st.tx_frames - uart_tx_before_repeat;

    (void)bridge_tasks_get_arbiter_snapshot(&snap);
    if ((!stop_seen) ||
        (dual_ms < 190U) ||
        (dual_ms > 220U) ||
        (snap.stop_reason != BRIDGE_ARB_STOP_DUAL_TIMEOUT) ||
        (uart_repeat_delta < 4U)) {
        all_ok = false;
    }
    ESP_LOGI(TAG, "[3/4] DUAL STOP: lat=%" PRIu32 " ms reason=%s repeat_uart_300ms=%" PRIu32,
             dual_ms, bridge_arbiter_stop_reason_to_str(snap.stop_reason), uart_repeat_delta);

    /* Fase 4: Report temporale finale (WCET/WCRT e 0 deadline miss) */
    (void)bridge_can_get_stats(&can_st);
    ESP_LOGI(TAG, "[4/4] STATS CAN: tx=%" PRIu32 " rx_ok=%" PRIu32 " drops=%" PRIu32 " | BENCH=%s",
             can_st.tx_frames, can_st.rx_frames_ok, can_st.rx_queue_dropped,
             all_ok ? "PASS" : "FAIL");
    bridge_timing_print_report("BENCH ARBITRO REALE T32-ESP");

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(BRIDGE_MONITOR_IDLE_MS));
    }
}

bool bridge_arbiter_bench_start(void)
{
    static StackType_t s_stack_bench[BRIDGE_STACK_MONITOR_BYTES];
    static StaticTask_t s_tcb_bench;
    TaskHandle_t handle_bench = xTaskCreateStaticPinnedToCore(
        task_arbiter_bench_fn, "arbiter_bench", BRIDGE_STACK_MONITOR_BYTES, NULL,
        BRIDGE_PRIO_MONITOR, s_stack_bench, &s_tcb_bench, BRIDGE_CORE_MONITOR);

    return (handle_bench != NULL);
}
#endif
#endif

#ifdef CONFIG_BRIDGE_FAULT_INJ_BENCH_TEST
/**
 * @brief Task bench su Core 0 per validare gli hook di fault injection T36 su ESP32-S3.
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_fault_inj_bench_fn(void *arg)
{
    static const char *const TAG = "FI_BENCH";
    uint8_t seq_h7 = 0U;
    uint8_t seq_g4 = 0U;
    bridge_arbiter_snapshot_t snap = {0};
    bridge_can_stats_t can_st = {0};
    bridge_uart_stats_t uart_st = {0};
    bridge_fi_stats_t fi_st = {0};
    bool all_ok = true;

    (void)arg;

    ESP_LOGI(TAG, "Avvio bench fault injection T36 (TWAI loopback reale + UART TX)");

    /* Fase 1: traffico normale + corruzioni CAN RX (CRC, SEQ_DUP, SEQ_OLD) */
    for (uint32_t i = 0U; i < 10U; i++) {
        rover_can_frame_t fh7 = {0};
        rover_can_frame_t fg4 = {0};
        bench_pack_cmd(true, (int16_t)150, &seq_h7, &fh7);
        bench_pack_cmd(false, (int16_t)100, &seq_g4, &fg4);
        (void)bench_send_can_wait(&fh7);
        vTaskDelay(pdMS_TO_TICKS(5U));
        (void)bench_send_can_wait(&fg4);
        vTaskDelay(pdMS_TO_TICKS(15U));
    }

    bridge_fi_rule_t rule = {0};
    rule.point = BRIDGE_FI_POINT_CAN_RX;
    rule.target = BRIDGE_FI_TARGET_SINGLE_ID;
    rule.match_id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
    rule.remaining_count = 1U;

    const bridge_fi_action_t actions[3] = {
        BRIDGE_FI_ACT_CORRUPT_CAN_CRC,
        BRIDGE_FI_ACT_CORRUPT_SEQ_DUP,
        BRIDGE_FI_ACT_CORRUPT_SEQ_OLD
    };
    for (uint32_t k = 0U; k < 3U; k++) {
        rule.action = actions[k];
        (void)bridge_fault_runtime_add_rule(&rule, NULL);
        for (uint32_t c = 0U; c < 3U; c++) {
            rover_can_frame_t fh7 = {0};
            rover_can_frame_t fg4 = {0};
            bench_pack_cmd(true, (int16_t)150, &seq_h7, &fh7);
            bench_pack_cmd(false, (int16_t)100, &seq_g4, &fg4);
            (void)bench_send_can_wait(&fh7);
            vTaskDelay(pdMS_TO_TICKS(5U));
            (void)bench_send_can_wait(&fg4);
            vTaskDelay(pdMS_TO_TICKS(15U));
        }
    }

    (void)bridge_can_get_stats(&can_st);
    (void)bridge_fault_runtime_get_stats(&fi_st);
    (void)bridge_tasks_get_arbiter_snapshot(&snap);
    if ((can_st.rx_err_crc < 1U) ||
        (can_st.rx_err_seq_dup < 1U) ||
        (can_st.rx_err_seq_old < 1U) ||
        (fi_st.can_rx_corrupted != 3U) ||
        (snap.mode != BRIDGE_ARB_MODE_NORMAL) ||
        (snap.active_master != ROVER_MASTER_H7)) {
        all_ok = false;
    }
    ESP_LOGI(TAG, "[1/4] CAN_RX CORRUPT: crc=%" PRIu32 " dup=%" PRIu32 " old=%" PRIu32 " fi_corr=%" PRIu32,
             can_st.rx_err_crc, can_st.rx_err_seq_dup, can_st.rx_err_seq_old, fi_st.can_rx_corrupted);

    /* Fase 2: Timeout H7 via hook (duration 220 ms) -> failover G4 + isolamento permanente */
    uint32_t t_h7_stop = snap.h7_last_hb_ms;
    uint32_t failover_ms = 0U;
    bool failover_seen = false;
    (void)bridge_fault_runtime_inject_h7_timeout(bridge_timing_now_ms(), 220U, NULL);

    for (uint32_t i = 0U; i < 20U; i++) {
        rover_can_frame_t fh7 = {0};
        rover_can_frame_t fg4 = {0};
        bench_pack_cmd(true, (int16_t)150, &seq_h7, &fh7);
        bench_pack_cmd(false, (int16_t)110, &seq_g4, &fg4);
        (void)bench_send_can_wait(&fh7);
        vTaskDelay(pdMS_TO_TICKS(5U));
        (void)bench_send_can_wait(&fg4);
        for (uint32_t s = 0U; s < 7U; s++) {
            vTaskDelay(pdMS_TO_TICKS(2U));
            if (!failover_seen) {
                (void)bridge_tasks_get_arbiter_snapshot(&snap);
                if (snap.mode == BRIDGE_ARB_MODE_DEGRADED) {
                    failover_ms = bridge_timing_now_ms() - t_h7_stop;
                    failover_seen = true;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1U));
    }

    (void)bridge_tasks_get_arbiter_snapshot(&snap);
    if ((!failover_seen) ||
        (failover_ms < 140U) ||
        (failover_ms > 165U) ||
        (snap.active_master != ROVER_MASTER_G4) ||
        ((snap.isolated_mask & ROVER_ISOLATED_H7_BIT) == 0U) ||
        (snap.stats.rx_ignored_isolated == 0U)) {
        all_ok = false;
    }
    ESP_LOGI(TAG, "[2/4] H7 TIMEOUT HOOK: lat=%" PRIu32 " ms master=%d ign_iso=%" PRIu32,
             failover_ms, (int)snap.active_master, snap.stats.rx_ignored_isolated);

    /* Fase 3: Drop 3 cornici UART TX verso G0 */
    (void)bridge_uart_get_stats(&uart_st);
    uint32_t uart_tx_before = uart_st.tx_frames;
    uint32_t fwd_g4_before = snap.stats.fwd_g4_cmds;

    bridge_fi_rule_t uart_rule = {0};
    uart_rule.point = BRIDGE_FI_POINT_UART_TX;
    uart_rule.target = BRIDGE_FI_TARGET_ANY;
    uart_rule.action = BRIDGE_FI_ACT_DROP;
    uart_rule.remaining_count = 3U;
    (void)bridge_fault_runtime_add_rule(&uart_rule, NULL);

    for (uint32_t i = 0U; i < 5U; i++) {
        rover_can_frame_t fg4 = {0};
        bench_pack_cmd(false, (int16_t)110, &seq_g4, &fg4);
        (void)bench_send_can_wait(&fg4);
        vTaskDelay(pdMS_TO_TICKS(20U));
    }

    (void)bridge_uart_get_stats(&uart_st);
    (void)bridge_tasks_get_arbiter_snapshot(&snap);
    (void)bridge_fault_runtime_get_stats(&fi_st);
    uint32_t delta_uart_tx = uart_st.tx_frames - uart_tx_before;
    uint32_t delta_fwd_g4 = snap.stats.fwd_g4_cmds - fwd_g4_before;
    if ((fi_st.uart_tx_dropped != 3U) || (delta_uart_tx != (delta_fwd_g4 - 3U))) {
        all_ok = false;
    }
    ESP_LOGI(TAG, "[3/4] UART_TX DROP: fi_drop=%" PRIu32 " uart_delta=%" PRIu32 " fwd_delta=%" PRIu32,
             fi_st.uart_tx_dropped, delta_uart_tx, delta_fwd_g4);

    /* Fase 4: Dual timeout via hook -> STOP entro 200 ms + ripetizione ESTOP_ESP32 */
    uint32_t t_dual_stop = snap.g4_last_hb_ms;
    uint32_t dual_ms = 0U;
    bool stop_seen = false;
    (void)bridge_fault_runtime_inject_dual_timeout(bridge_timing_now_ms(), 0U, NULL);

    for (uint32_t i = 0U; (i < 15U) && (!stop_seen); i++) {
        rover_can_frame_t fg4 = {0};
        bench_pack_cmd(false, (int16_t)110, &seq_g4, &fg4);
        (void)bench_send_can_wait(&fg4);
        for (uint32_t s = 0U; s < 10U; s++) {
            vTaskDelay(pdMS_TO_TICKS(2U));
            (void)bridge_tasks_get_arbiter_snapshot(&snap);
            if (snap.mode == BRIDGE_ARB_MODE_STOP) {
                dual_ms = bridge_timing_now_ms() - t_dual_stop;
                stop_seen = true;
                break;
            }
        }
    }

    (void)bridge_uart_get_stats(&uart_st);
    uint32_t uart_before_repeat = uart_st.tx_frames;
    vTaskDelay(pdMS_TO_TICKS(300U));
    (void)bridge_uart_get_stats(&uart_st);
    uint32_t uart_repeat_delta = uart_st.tx_frames - uart_before_repeat;

    (void)bridge_tasks_get_arbiter_snapshot(&snap);
    if ((!stop_seen) ||
        (dual_ms < 190U) ||
        (dual_ms > 220U) ||
        (snap.stop_reason != BRIDGE_ARB_STOP_DUAL_TIMEOUT) ||
        (uart_repeat_delta < 4U)) {
        all_ok = false;
    }
    ESP_LOGI(TAG, "[4/4] DUAL TIMEOUT HOOK: lat=%" PRIu32 " ms repeat_uart=%" PRIu32 " | FI_BENCH=%s",
             dual_ms, uart_repeat_delta, all_ok ? "PASS" : "FAIL");
    bridge_timing_print_report("BENCH FAULT INJECTION T36");

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(BRIDGE_MONITOR_IDLE_MS));
    }
}

bool bridge_fault_inj_bench_start(void)
{
    static StackType_t s_stack_fi_bench[BRIDGE_STACK_MONITOR_BYTES];
    static StaticTask_t s_tcb_fi_bench;
    TaskHandle_t handle_fi = xTaskCreateStaticPinnedToCore(
        task_fault_inj_bench_fn, "fi_bench", BRIDGE_STACK_MONITOR_BYTES, NULL,
        BRIDGE_PRIO_MONITOR, s_stack_fi_bench, &s_tcb_fi_bench, BRIDGE_CORE_MONITOR);

    return (handle_fi != NULL);
}
#endif

#ifdef CONFIG_BRIDGE_FAULT_INJ_G0_LIVE_TEST
/**
 * @brief Invia una coppia CMD_H7 (0x20) + CMD_G4 (0x21) su TWAI loopback (passo 20 ms).
 * @param v_h7   Velocita lineare H7 [mm/s].
 * @param v_g4   Velocita lineare G4 [mm/s].
 * @param seq_h7 Contatore sequenza H7.
 * @param seq_g4 Contatore sequenza G4.
 */
static void bench_send_cmd_pair_20ms(int16_t v_h7, int16_t v_g4, uint8_t *seq_h7, uint8_t *seq_g4)
{
    rover_can_frame_t fh7 = {0};
    rover_can_frame_t fg4 = {0};

    bench_pack_cmd(true, v_h7, seq_h7, &fh7);
    bench_pack_cmd(false, v_g4, seq_g4, &fg4);
    (void)bench_send_can_wait(&fh7);
    vTaskDelay(pdMS_TO_TICKS(5U));
    (void)bench_send_can_wait(&fg4);
    vTaskDelay(pdMS_TO_TICKS(15U));
}

/**
 * @brief Task bench su Core 0 per validazione fault injection live ESP32-S3 <-> STM32G0.
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_fault_inj_g0_live_fn(void *arg)
{
    static const char *const TAG = "FI_G0_LIVE";
    uint8_t seq_h7 = 0U;
    uint8_t seq_g4 = 0U;
    bridge_arbiter_snapshot_t snap = {0};
    bridge_uart_stats_t uart_st = {0};
    bridge_fi_stats_t fi_st = {0};
    bool all_ok = true;

    (void)arg;

    ESP_LOGI(TAG, "Avvio bench fault injection LIVE ESP32-S3 <-> STM32G0 (TWAI loopback + UART1 reale)");

    /* Fase 1: Warm-up bidirezionale nominale (1200 ms) -> verifica G0 vivo e telemetria reale */
    for (uint32_t i = 0U; i < 60U; i++) {
        bench_send_cmd_pair_20ms((int16_t)150, (int16_t)100, &seq_h7, &seq_g4);
    }

    (void)bridge_tasks_get_arbiter_snapshot(&snap);
    (void)bridge_uart_get_stats(&uart_st);
    if ((snap.mode != BRIDGE_ARB_MODE_NORMAL) ||
        (snap.active_master != ROVER_MASTER_H7) ||
        (!snap.g0_alive) ||
        (uart_st.rx_frames_ok < 30U) ||
        (uart_st.rx_g0_wheel_ok == 0U) ||
        (uart_st.rx_g0_imu_ok == 0U) ||
        (uart_st.rx_g0_odo_ok == 0U)) {
        all_ok = false;
    }
    ESP_LOGI(TAG,
             "[1/5] WARMUP LIVE: g0_alive=%u rx_ok=%" PRIu32 " (w=%" PRIu32 " i=%" PRIu32 " o=%" PRIu32 ") uart_tx=%" PRIu32,
             snap.g0_alive ? 1U : 0U,
             uart_st.rx_frames_ok,
             uart_st.rx_g0_wheel_ok,
             uart_st.rx_g0_imu_ok,
             uart_st.rx_g0_odo_ok,
             uart_st.tx_frames);

    /* Fase 2: Corruzioni UART_TX verso G0 (UART_CRC, CAN_CRC, SEQ_DUP, SEQ_OLD) */
    bridge_fi_rule_t corr_rule = {0};
    corr_rule.point = BRIDGE_FI_POINT_UART_TX;
    corr_rule.target = BRIDGE_FI_TARGET_SINGLE_ID;
    corr_rule.match_id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
    corr_rule.remaining_count = 1U;

    const bridge_fi_action_t uart_actions[4] = {
        BRIDGE_FI_ACT_CORRUPT_UART_CRC,
        BRIDGE_FI_ACT_CORRUPT_CAN_CRC,
        BRIDGE_FI_ACT_CORRUPT_SEQ_DUP,
        BRIDGE_FI_ACT_CORRUPT_SEQ_OLD
    };
    for (uint32_t k = 0U; k < 4U; k++) {
        corr_rule.action = uart_actions[k];
        (void)bridge_fault_runtime_add_rule(&corr_rule, NULL);
        for (uint32_t c = 0U; c < 10U; c++) {
            bench_send_cmd_pair_20ms((int16_t)150, (int16_t)100, &seq_h7, &seq_g4);
        }
    }
    for (uint32_t c = 0U; c < 25U; c++) {
        bench_send_cmd_pair_20ms((int16_t)150, (int16_t)100, &seq_h7, &seq_g4);
    }

    (void)bridge_fault_runtime_get_stats(&fi_st);
    (void)bridge_tasks_get_arbiter_snapshot(&snap);
    (void)bridge_uart_get_stats(&uart_st);
    if ((fi_st.uart_tx_corrupted != 4U) ||
        (snap.mode != BRIDGE_ARB_MODE_NORMAL) ||
        (!snap.g0_alive)) {
        all_ok = false;
    }
    ESP_LOGI(TAG,
             "[2/5] UART_TX CORRUPT -> G0: fi_corr=%" PRIu32 " uart_tx=%" PRIu32 " g0_alive=%u (atteso su G0: crc+2 seq+2)",
             fi_st.uart_tx_corrupted,
             uart_st.tx_frames,
             snap.g0_alive ? 1U : 0U);

    /* Fase 3: Blackout UART_TX verso G0 (1200 ms > 250 ms) -> G0 scaduto (st=2) + recovery (st=1) */
    uint32_t uart_tx_before_blk = uart_st.tx_frames;
    bridge_fi_rule_t blk_rule = {0};
    blk_rule.point = BRIDGE_FI_POINT_UART_TX;
    blk_rule.target = BRIDGE_FI_TARGET_ANY;
    blk_rule.action = BRIDGE_FI_ACT_DROP;
    blk_rule.remaining_count = 0U;
    blk_rule.start_ms = bridge_timing_now_ms();
    blk_rule.duration_ms = 1200U;
    (void)bridge_fault_runtime_add_rule(&blk_rule, NULL);

    for (uint32_t i = 0U; i < 60U; i++) {
        bench_send_cmd_pair_20ms((int16_t)150, (int16_t)100, &seq_h7, &seq_g4);
    }
    (void)bridge_uart_get_stats(&uart_st);
    uint32_t uart_tx_after_blk = uart_st.tx_frames;

    for (uint32_t i = 0U; i < 60U; i++) {
        bench_send_cmd_pair_20ms((int16_t)150, (int16_t)100, &seq_h7, &seq_g4);
    }
    (void)bridge_uart_get_stats(&uart_st);
    (void)bridge_fault_runtime_get_stats(&fi_st);
    (void)bridge_tasks_get_arbiter_snapshot(&snap);
    uint32_t uart_tx_during_blk = uart_tx_after_blk - uart_tx_before_blk;
    uint32_t uart_tx_after_rec = uart_st.tx_frames - uart_tx_after_blk;
    if ((fi_st.uart_tx_dropped < 45U) ||
        (uart_tx_after_rec < 45U) ||
        (snap.mode != BRIDGE_ARB_MODE_NORMAL) ||
        (!snap.g0_alive)) {
        all_ok = false;
    }
    ESP_LOGI(TAG,
             "[3/5] UART_TX BLACKOUT (1200 ms): fi_drop=%" PRIu32 " tx_blk=%" PRIu32 " tx_rec=%" PRIu32 " g0_alive=%u",
             fi_st.uart_tx_dropped,
             uart_tx_during_blk,
             uart_tx_after_rec,
             snap.g0_alive ? 1U : 0U);

    /* Fase 4: Perdita UART_RX da G0 (500 ms > 250 ms) -> g0_alive=0 + reset_seq + recovery */
    uint32_t g0_to_before = snap.stats.g0_timeout_events;
    uint32_t t_rx_last_ok = uart_st.last_rx_ok_ms;
    uint32_t t_rx_loss = bridge_timing_now_ms();
    uint32_t g0_loss_lat_ms = 0U;
    bool g0_loss_seen = false;
    bool g0_fault_flag_seen = false;
    (void)bridge_fault_runtime_inject_g0_uart_loss(t_rx_loss, 500U, NULL);

    for (uint32_t i = 0U; i < 25U; i++) {
        rover_can_frame_t fh7 = {0};
        rover_can_frame_t fg4 = {0};
        bench_pack_cmd(true, (int16_t)150, &seq_h7, &fh7);
        bench_pack_cmd(false, (int16_t)100, &seq_g4, &fg4);
        (void)bench_send_can_wait(&fh7);
        vTaskDelay(pdMS_TO_TICKS(5U));
        (void)bench_send_can_wait(&fg4);
        for (uint32_t s = 0U; s < 7U; s++) {
            vTaskDelay(pdMS_TO_TICKS(2U));
            if (!g0_loss_seen) {
                (void)bridge_tasks_get_arbiter_snapshot(&snap);
                if (!snap.g0_alive) {
                    g0_loss_lat_ms = bridge_timing_now_ms() - t_rx_last_ok;
                    g0_fault_flag_seen = ((snap.fault_flags & BRIDGE_ARB_FAULT_G0_TIMEOUT) != 0U);
                    g0_loss_seen = true;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1U));
    }

    (void)bridge_uart_get_stats(&uart_st);
    uint32_t rx_end_loss = uart_st.rx_frames_ok;
    uint32_t t_rx_rec_start = bridge_timing_now_ms();
    uint32_t g0_rec_ms = 0U;
    bool g0_rec_seen = false;
    for (uint32_t i = 0U; i < 30U; i++) {
        bench_send_cmd_pair_20ms((int16_t)150, (int16_t)100, &seq_h7, &seq_g4);
        if (!g0_rec_seen) {
            (void)bridge_tasks_get_arbiter_snapshot(&snap);
            if (snap.g0_alive) {
                g0_rec_ms = bridge_timing_now_ms() - t_rx_rec_start;
                g0_rec_seen = true;
            }
        }
    }

    (void)bridge_uart_get_stats(&uart_st);
    (void)bridge_fault_runtime_get_stats(&fi_st);
    (void)bridge_tasks_get_arbiter_snapshot(&snap);
    uint32_t rx_rec_delta = uart_st.rx_frames_ok - rx_end_loss;
    if ((!g0_loss_seen) ||
        (!g0_fault_flag_seen) ||
        (g0_loss_lat_ms < 240U) ||
        (g0_loss_lat_ms > 280U) ||
        (!g0_rec_seen) ||
        (snap.stats.g0_timeout_events <= g0_to_before) ||
        ((snap.fault_flags & BRIDGE_ARB_FAULT_G0_TIMEOUT) != 0U) ||
        (fi_st.uart_rx_dropped == 0U) ||
        (rx_rec_delta < 20U)) {
        all_ok = false;
    }
    ESP_LOGI(TAG,
             "[4/5] UART_RX G0 LOSS (500 ms): lat=%" PRIu32 " ms rec=%" PRIu32 " ms flag=%u to_ev=%" PRIu32 " fi_rx_drop=%" PRIu32 " rx_rec=%" PRIu32 " err_ucrc=%" PRIu32,
             g0_loss_lat_ms,
             g0_rec_ms,
             g0_fault_flag_seen ? 1U : 0U,
             snap.stats.g0_timeout_events,
             fi_st.uart_rx_dropped,
             rx_rec_delta,
             uart_st.rx_err_uart_crc);

    /* Fase 5: Failover H7->G4 (150 ms) + Dual Timeout (200 ms) -> ESTOP_ESP32 (0x12) su G0 */
    uint32_t t_h7_stop = snap.h7_last_hb_ms;
    uint32_t failover_ms = 0U;
    bool failover_seen = false;
    (void)bridge_fault_runtime_inject_h7_timeout(bridge_timing_now_ms(), 220U, NULL);

    for (uint32_t i = 0U; i < 60U; i++) {
        rover_can_frame_t fh7 = {0};
        rover_can_frame_t fg4 = {0};
        bench_pack_cmd(true, (int16_t)150, &seq_h7, &fh7);
        bench_pack_cmd(false, (int16_t)110, &seq_g4, &fg4);
        (void)bench_send_can_wait(&fh7);
        vTaskDelay(pdMS_TO_TICKS(5U));
        (void)bench_send_can_wait(&fg4);
        for (uint32_t s = 0U; s < 7U; s++) {
            vTaskDelay(pdMS_TO_TICKS(2U));
            if (!failover_seen) {
                (void)bridge_tasks_get_arbiter_snapshot(&snap);
                if (snap.mode == BRIDGE_ARB_MODE_DEGRADED) {
                    failover_ms = bridge_timing_now_ms() - t_h7_stop;
                    failover_seen = true;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1U));
    }

    (void)bridge_tasks_get_arbiter_snapshot(&snap);
    uint32_t t_dual_stop = snap.g4_last_hb_ms;
    uint32_t dual_ms = 0U;
    bool stop_seen = false;
    (void)bridge_fault_runtime_inject_dual_timeout(bridge_timing_now_ms(), 0U, NULL);

    for (uint32_t i = 0U; (i < 15U) && (!stop_seen); i++) {
        rover_can_frame_t fg4 = {0};
        bench_pack_cmd(false, (int16_t)110, &seq_g4, &fg4);
        (void)bench_send_can_wait(&fg4);
        for (uint32_t s = 0U; s < 10U; s++) {
            vTaskDelay(pdMS_TO_TICKS(2U));
            (void)bridge_tasks_get_arbiter_snapshot(&snap);
            if (snap.mode == BRIDGE_ARB_MODE_STOP) {
                dual_ms = bridge_timing_now_ms() - t_dual_stop;
                stop_seen = true;
                break;
            }
        }
    }

    (void)bridge_uart_get_stats(&uart_st);
    uint32_t uart_before_repeat = uart_st.tx_frames;
    vTaskDelay(pdMS_TO_TICKS(1200U));
    (void)bridge_uart_get_stats(&uart_st);
    uint32_t uart_repeat_delta = uart_st.tx_frames - uart_before_repeat;

    (void)bridge_tasks_get_arbiter_snapshot(&snap);
    uint32_t total_rt_misses = bridge_timing_get_total_misses();
    if ((!failover_seen) ||
        (failover_ms < 140U) ||
        (failover_ms > 175U) ||
        (snap.stats.rx_ignored_isolated == 0U) ||
        (!stop_seen) ||
        (dual_ms < 190U) ||
        (dual_ms > 225U) ||
        (snap.stop_reason != BRIDGE_ARB_STOP_DUAL_TIMEOUT) ||
        (uart_repeat_delta < 18U) ||
        (uart_st.rx_err_uart_crc != 0U) ||
        (uart_st.rx_err_msg_crc != 0U) ||
        (uart_st.rx_queue_dropped != 0U) ||
        (total_rt_misses != 0U)) {
        all_ok = false;
    }
    ESP_LOGI(TAG,
             "[5/5] FAILOVER+ESTOP LIVE: h7_lat=%" PRIu32 " ms ign_iso=%" PRIu32 " dual_lat=%" PRIu32 " ms estop_tx_1200ms=%" PRIu32 " rt_miss=%" PRIu32 " | FI_G0_LIVE=%s",
             failover_ms,
             snap.stats.rx_ignored_isolated,
             dual_ms,
             uart_repeat_delta,
             total_rt_misses,
             all_ok ? "PASS" : "FAIL");
    ESP_LOGI(TAG,
             "UART SUMMARY: tx=%" PRIu32 " rx_ok=%" PRIu32 " (w=%" PRIu32 " i=%" PRIu32 " o=%" PRIu32 ") err_ucrc=%" PRIu32 " err_mcrc=%" PRIu32 " dup=%" PRIu32 " old=%" PRIu32 " resync=%" PRIu32 " qdrop=%" PRIu32,
             uart_st.tx_frames,
             uart_st.rx_frames_ok,
             uart_st.rx_g0_wheel_ok,
             uart_st.rx_g0_imu_ok,
             uart_st.rx_g0_odo_ok,
             uart_st.rx_err_uart_crc,
             uart_st.rx_err_msg_crc,
             uart_st.rx_err_seq_dup,
             uart_st.rx_err_seq_old,
             uart_st.rx_seq_resyncs,
             uart_st.rx_queue_dropped);
    bridge_timing_print_report("BENCH FAULT INJECTION LIVE ESP32 <-> G0");

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(BRIDGE_MONITOR_IDLE_MS));
    }
}

bool bridge_fault_inj_g0_live_start(void)
{
    static StackType_t s_stack_fi_live[BRIDGE_STACK_MONITOR_BYTES];
    static StaticTask_t s_tcb_fi_live;
    TaskHandle_t handle_live = xTaskCreateStaticPinnedToCore(
        task_fault_inj_g0_live_fn, "fi_g0_live", BRIDGE_STACK_MONITOR_BYTES, NULL,
        BRIDGE_PRIO_MONITOR, s_stack_fi_live, &s_tcb_fi_live, BRIDGE_CORE_MONITOR);

    return (handle_live != NULL);
}
#endif
