/**
 * @file bridge_uart.c
 * @brief Implementazione driver UART ESP-IDF (UART_NUM_1 @ 460800 baud) per link ESP32-G0.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "bridge_uart.h"

#include <inttypes.h>
#include <stddef.h>
#include <string.h>

#include "board_pins.h"
#include "bridge_fault_runtime.h"
#include "bridge_timing.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#ifdef CONFIG_BRIDGE_UART_LOOPBACK_TEST
#include "bridge_scenarios.h"
#endif

static SemaphoreHandle_t s_tx_mutex = NULL;
static SemaphoreHandle_t s_link_mutex = NULL;
static QueueHandle_t s_rx_queue = NULL;
static bridge_uart_link_t s_link;
static uint8_t s_estop_tx_seq = 0U;
static bool s_initialized = false;

bool bridge_uart_init(bridge_uart_mode_t mode)
{
    static const char *const TAG_UART = "BRIDGE_UART";
    static StaticSemaphore_t s_tx_mutex_buf;
    static StaticSemaphore_t s_link_mutex_buf;
    static StaticQueue_t s_rx_queue_buf;
    bool ok = false;

    if (s_initialized) {
        ok = true;
    } else {
        static uint8_t s_rx_queue_storage[BRIDGE_UART_RX_QUEUE_LEN * sizeof(rover_can_frame_t)];

        s_tx_mutex = xSemaphoreCreateMutexStatic(&s_tx_mutex_buf);
        s_link_mutex = xSemaphoreCreateMutexStatic(&s_link_mutex_buf);
        s_rx_queue = xQueueCreateStatic(BRIDGE_UART_RX_QUEUE_LEN,
                                        (UBaseType_t)sizeof(rover_can_frame_t),
                                        s_rx_queue_storage,
                                        &s_rx_queue_buf);

        if ((s_tx_mutex != NULL) && (s_link_mutex != NULL) && (s_rx_queue != NULL)) {
            uart_config_t uart_cfg = {
                .baud_rate = BOARD_UART_G0_BAUDRATE,
                .data_bits = UART_DATA_8_BITS,
                .parity = UART_PARITY_DISABLE,
                .stop_bits = UART_STOP_BITS_1,
                .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
                .rx_flow_ctrl_thresh = 0U,
                .source_clk = UART_SCLK_DEFAULT
            };
            esp_err_t err = uart_driver_install(BOARD_UART_G0_PORT,
                                                BOARD_UART_G0_RX_BUF_SIZE,
                                                BOARD_UART_G0_TX_BUF_SIZE,
                                                0,
                                                NULL,
                                                0);

            if (err == ESP_OK) {
                err = uart_param_config(BOARD_UART_G0_PORT, &uart_cfg);
            }
            if (err == ESP_OK) {
                err = uart_set_pin(BOARD_UART_G0_PORT,
                                   (int)BOARD_PIN_UART_G0_TX,
                                   (int)BOARD_PIN_UART_G0_RX,
                                   UART_PIN_NO_CHANGE,
                                   UART_PIN_NO_CHANGE);
            }
            if (err == ESP_OK) {
                (void)uart_flush_input(BOARD_UART_G0_PORT);
                bridge_uart_link_init(&s_link, mode);
                s_estop_tx_seq = 0U;
                s_initialized = true;
                ok = true;
                ESP_LOGI(TAG_UART,
                         "UART%d inizializzata @ %d baud (TX=%d RX=%d, mode=%s)",
                         (int)BOARD_UART_G0_PORT,
                         BOARD_UART_G0_BAUDRATE,
                         (int)BOARD_PIN_UART_G0_TX,
                         (int)BOARD_PIN_UART_G0_RX,
                         (mode == BRIDGE_UART_MODE_LOOPBACK) ? "LOOPBACK" : "NORMAL");
            } else {
                ESP_LOGE(TAG_UART, "Errore init UART%d: %d", (int)BOARD_UART_G0_PORT, (int)err);
            }
        }
    }

    return ok;
}

bool bridge_uart_send_frame(const rover_can_frame_t *frame)
{
    bool sent = false;

    if (s_initialized && (frame != NULL) && (s_link_mutex != NULL) && (s_tx_mutex != NULL)) {
        uint8_t tx_buf[ROVER_UART_FRAME_LEN] = {0};
        rover_msg_status_t enc_status = ROVER_MSG_ERR_NULL;

        if (xSemaphoreTake(s_link_mutex, pdMS_TO_TICKS(BRIDGE_UART_LOCK_TIMEOUT_MS)) == pdTRUE) {
            enc_status = bridge_uart_link_encode_tx(&s_link, frame, tx_buf);
            (void)xSemaphoreGive(s_link_mutex);
        }

        if (enc_status == ROVER_MSG_OK) {
            bridge_fi_outcome_t fi_out =
                bridge_fault_runtime_apply_uart_tx(frame->id,
                                                   tx_buf,
                                                   bridge_timing_now_ms());

            if ((fi_out != BRIDGE_FI_OUTCOME_DROPPED) &&
                (xSemaphoreTake(s_tx_mutex, pdMS_TO_TICKS(BRIDGE_UART_TX_MUTEX_TIMEOUT_MS)) == pdTRUE)) {
                int written = uart_write_bytes(BOARD_UART_G0_PORT, tx_buf, ROVER_UART_FRAME_LEN);
                (void)xSemaphoreGive(s_tx_mutex);
                if (written == (int)ROVER_UART_FRAME_LEN) {
                    if (xSemaphoreTake(s_link_mutex, pdMS_TO_TICKS(BRIDGE_UART_LOCK_TIMEOUT_MS)) == pdTRUE) {
                        bridge_uart_link_record_tx(&s_link);
                        (void)xSemaphoreGive(s_link_mutex);
                    }
                    sent = true;
                }
            }
        }
    }

    return sent;
}

bool bridge_uart_send_estop_esp32(uint8_t reason_code)
{
    bool sent = false;

    if (s_initialized && (s_link_mutex != NULL)) {
        struct rover_estop_esp32_t msg = {0};
        rover_can_frame_t frame = {0};
        int packed_len = -1;

        msg.reason = reason_code;
        msg.source_board = (uint8_t)ROVER_BOARD_ESP32;
        msg.fault_mask = 0U;
        msg.reserved = 0U;
        msg.seq = 0U;
        msg.crc = 0U;

        frame.id = (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID;
        frame.dlc = ROVER_CAN_DLC;
        packed_len = rover_estop_esp32_pack(frame.data, &msg, ROVER_CAN_DLC);

        if (packed_len == (int)ROVER_CAN_DLC) {
            rover_msg_status_t fin_status = ROVER_MSG_ERR_NULL;

            if (xSemaphoreTake(s_link_mutex, pdMS_TO_TICKS(BRIDGE_UART_LOCK_TIMEOUT_MS)) == pdTRUE) {
                fin_status = rover_msg_tx_finalize(frame.data, &s_estop_tx_seq);
                (void)xSemaphoreGive(s_link_mutex);
            }

            if (fin_status == ROVER_MSG_OK) {
                sent = bridge_uart_send_frame(&frame);
            }
        }
    }

    return sent;
}

uint32_t bridge_uart_poll_rx(uint32_t now_ms)
{
    uint32_t accepted = 0U;

    if (s_initialized && (s_link_mutex != NULL) && (s_rx_queue != NULL)) {
        uint8_t rx_buf[BRIDGE_UART_POLL_CHUNK_BYTES] = {0};
        uint32_t chunk = 0U;
        bool done = false;

        while ((chunk < BRIDGE_UART_POLL_MAX_CHUNKS) && (!done)) {
            int read_len = uart_read_bytes(BOARD_UART_G0_PORT,
                                           rx_buf,
                                           BRIDGE_UART_POLL_CHUNK_BYTES,
                                           0U);
            if (read_len <= 0) {
                done = true;
            } else {
                if (xSemaphoreTake(s_link_mutex, pdMS_TO_TICKS(BRIDGE_UART_LOCK_TIMEOUT_MS)) == pdTRUE) {
                    for (uint32_t idx = 0U; idx < (uint32_t)read_len; idx++) {
                        uint8_t rx_byte = rx_buf[idx];
                        bridge_fi_outcome_t fi_out =
                            bridge_fault_runtime_apply_uart_rx_byte(&rx_byte, now_ms);

                        if (fi_out != BRIDGE_FI_OUTCOME_DROPPED) {
                            rover_can_frame_t rx_frame = {0};
                            bridge_uart_rx_status_t status =
                                bridge_uart_link_feed_byte(&s_link, rx_byte, now_ms, &rx_frame);

                            if (status == BRIDGE_UART_RX_FRAME_OK) {
                                if (xQueueSend(s_rx_queue, &rx_frame, 0U) == pdTRUE) {
                                    accepted++;
                                } else {
                                    s_link.stats.rx_queue_dropped++;
                                }
                            }
                        }
                    }
                    (void)xSemaphoreGive(s_link_mutex);
                }

                if ((uint32_t)read_len < BRIDGE_UART_POLL_CHUNK_BYTES) {
                    done = true;
                }
            }
            chunk++;
        }
    }

    return accepted;
}

bool bridge_uart_pop_rx_frame(rover_can_frame_t *out_frame, uint32_t timeout_ms)
{
    bool popped = false;

    if (s_initialized && (out_frame != NULL) && (s_rx_queue != NULL)) {
        TickType_t ticks = (timeout_ms > 0U) ? pdMS_TO_TICKS(timeout_ms) : (TickType_t)0U;
        if (xQueueReceive(s_rx_queue, out_frame, ticks) == pdTRUE) {
            popped = true;
        }
    }

    return popped;
}

bool bridge_uart_get_stats(bridge_uart_stats_t *out_stats)
{
    bool ok = false;

    if (s_initialized && (out_stats != NULL) && (s_link_mutex != NULL)) {
        if (xSemaphoreTake(s_link_mutex, pdMS_TO_TICKS(BRIDGE_UART_LOCK_TIMEOUT_MS)) == pdTRUE) {
            bridge_uart_link_get_stats(&s_link, out_stats);
            (void)xSemaphoreGive(s_link_mutex);
            ok = true;
        }
    }

    return ok;
}

bool bridge_uart_is_g0_alive(uint32_t now_ms, uint32_t timeout_ms)
{
    bool alive = false;

    if (s_initialized && (s_link_mutex != NULL)) {
        if (xSemaphoreTake(s_link_mutex, pdMS_TO_TICKS(BRIDGE_UART_LOCK_TIMEOUT_MS)) == pdTRUE) {
            alive = bridge_uart_link_is_g0_alive(&s_link, now_ms, timeout_ms);
            (void)xSemaphoreGive(s_link_mutex);
        }
    }

    return alive;
}

void bridge_uart_reset_rx_seq(void)
{
    if (s_initialized && (s_link_mutex != NULL)) {
        if (xSemaphoreTake(s_link_mutex, pdMS_TO_TICKS(BRIDGE_UART_LOCK_TIMEOUT_MS)) == pdTRUE) {
            bridge_uart_link_reset_rx_seq(&s_link);
            (void)xSemaphoreGive(s_link_mutex);
        }
    }
}

#ifdef CONFIG_BRIDGE_UART_LOOPBACK_TEST

/** @brief Durata test di stress loopback [ms]. */
#define BRIDGE_UART_LB_STRESS_MS          (10000U)
/** @brief Tick base per il generatore di traffico stress [ms]. */
#define BRIDGE_UART_LB_TICK_MS            (10U)
/** @brief Numero totale di tick da 10 ms nei 10 s di stress. */
#define BRIDGE_UART_LB_STRESS_TICKS       (BRIDGE_UART_LB_STRESS_MS / BRIDGE_UART_LB_TICK_MS)
/** @brief Timeout attesa ricezione di un frame loopback [us]. */
#define BRIDGE_UART_LB_FRAME_TIMEOUT_US   (20000U)
/** @brief Pausa drenaggio UART prima di una fase [ms]. */
#define BRIDGE_UART_LB_DRAIN_MS           (20U)
/** @brief Intervallo idle finale del task loopback [ms]. */
#define BRIDGE_UART_LB_IDLE_MS            (10000U)
/** @brief Numero di ID coperti nella Fase 1 round-trip. */
#define BRIDGE_UART_LB_NUM_IDS            (8U)

/**
 * @brief Resetta in modo sicuro stato parser/seq/stats del link e drena i residui RX.
 */
static void bridge_uart_lb_reset_link(void)
{
    rover_can_frame_t dump = {0};

    (void)uart_wait_tx_done(BOARD_UART_G0_PORT, pdMS_TO_TICKS(BRIDGE_UART_LB_DRAIN_MS));
    vTaskDelay(pdMS_TO_TICKS(BRIDGE_UART_LB_DRAIN_MS));
    (void)uart_flush_input(BOARD_UART_G0_PORT);

    while (bridge_uart_pop_rx_frame(&dump, 0U)) {
        /* Svuota la coda RX prima di iniziare la fase successiva. */
    }

    if (xSemaphoreTake(s_link_mutex, pdMS_TO_TICKS(BRIDGE_UART_LOCK_TIMEOUT_MS)) == pdTRUE) {
        bridge_uart_link_init(&s_link, BRIDGE_UART_MODE_LOOPBACK);
        (void)xSemaphoreGive(s_link_mutex);
    }
}

/**
 * @brief Scrive byte grezzi direttamente su UART1 (usato solo per fault injection loopback).
 * @param data Puntatore al buffer da scrivere.
 * @param len  Numero di byte.
 * @return true se tutti i byte sono stati scritti, false altrimenti.
 */
static bool bridge_uart_lb_write_raw(const uint8_t *data, size_t len)
{
    bool ok = false;

    if ((data != NULL) && (len > 0U) && (s_tx_mutex != NULL)) {
        if (xSemaphoreTake(s_tx_mutex, pdMS_TO_TICKS(BRIDGE_UART_TX_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            int written = uart_write_bytes(BOARD_UART_G0_PORT, data, len);
            (void)xSemaphoreGive(s_tx_mutex);
            if (written == (int)len) {
                ok = true;
            }
        }
    }

    return ok;
}

/**
 * @brief Prepara un frame CAN valido (cantools + seq + CRC-8) per uno degli 8 ID supportati.
 * @param frame_id Identificativo CAN target.
 * @param seq_ptr  Puntatore al contatore sequenza del canale.
 * @param step_idx Indice progressivo per variare il payload di test.
 * @param out_frame Frame pronto per l'invio.
 * @return true se il frame e stato impacchettato e finalizzato, false altrimenti.
 */
static bool bridge_uart_lb_build_frame(uint16_t frame_id,
                                       uint8_t *seq_ptr,
                                       uint16_t step_idx,
                                       rover_can_frame_t *out_frame)
{
    bool ok = false;

    if ((seq_ptr != NULL) && (out_frame != NULL)) {
        int packed = -1;

        (void)memset(out_frame, 0, sizeof(*out_frame));
        out_frame->id = frame_id;
        out_frame->dlc = ROVER_CAN_DLC;

        switch (frame_id) {
            case (uint16_t)ROVER_ESTOP_H7_FRAME_ID: {
                struct rover_estop_h7_t m = {0};
                m.reason = 1U;
                m.source_board = (uint8_t)ROVER_BOARD_H7;
                m.fault_mask = step_idx;
                packed = rover_estop_h7_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_ESTOP_G4_FRAME_ID: {
                struct rover_estop_g4_t m = {0};
                m.reason = 2U;
                m.source_board = (uint8_t)ROVER_BOARD_G4;
                m.fault_mask = step_idx;
                packed = rover_estop_g4_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID: {
                struct rover_estop_esp32_t m = {0};
                m.reason = 3U;
                m.source_board = (uint8_t)ROVER_BOARD_ESP32;
                m.fault_mask = step_idx;
                packed = rover_estop_esp32_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_CMD_H7_FRAME_ID: {
                struct rover_cmd_h7_t m = {0};
                uint16_t v_val = (uint16_t)120U + (uint16_t)(step_idx % 50U);
                m.v_cmd_mms = (int16_t)v_val;
                m.omega_cmd_mrads = (int16_t)(-150);
                m.brake_mode = (uint8_t)ROVER_BRAKE_NONE;
                m.op_mode = (uint8_t)ROVER_MODE_NORMAL;
                m.fsm_state = (uint8_t)(step_idx & 0xFFU);
                packed = rover_cmd_h7_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_CMD_G4_FRAME_ID: {
                struct rover_cmd_g4_t m = {0};
                m.v_cmd_mms = (int16_t)100;
                m.omega_cmd_mrads = (int16_t)200;
                m.brake_mode = (uint8_t)ROVER_BRAKE_SMOOTH;
                m.op_mode = (uint8_t)ROVER_MODE_DEGRADED_L1;
                m.fsm_state = (uint8_t)(step_idx & 0xFFU);
                packed = rover_cmd_g4_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID: {
                struct rover_g0_wheel_state_t m = {0};
                uint16_t vr_val = (uint16_t)110U + (uint16_t)(step_idx % 40U);
                uint16_t vl_val = (uint16_t)115U + (uint16_t)(step_idx % 40U);
                m.v_right_mms = (int16_t)vr_val;
                m.v_left_mms = (int16_t)vl_val;
                m.g0_status_flags = 1U;
                m.g0_fault_flags = 0U;
                packed = rover_g0_wheel_state_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID: {
                struct rover_g0_imu_diag_t m = {0};
                m.g0_accel_x_mg = (int16_t)45;
                m.g0_yaw_rate_mrads = (int16_t)-20;
                m.g0_rail_mv = (uint16_t)(6000U + (step_idx % 100U));
                packed = rover_g0_imu_diag_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID: {
                struct rover_g0_odometry_t m = {0};
                m.odom_x_mm = (int16_t)step_idx;
                m.odom_y_mm = (int16_t)(-((int32_t)step_idx));
                m.odom_theta_mrad = (int16_t)500;
                packed = rover_g0_odometry_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            default:
                packed = -1;
                break;
        }

        if (packed == (int)ROVER_CAN_DLC) {
            if (rover_msg_tx_finalize(out_frame->data, seq_ptr) == ROVER_MSG_OK) {
                ok = true;
            }
        }
    }

    return ok;
}

/**
 * @brief Attende la ricezione di un singolo frame in loopback e misura RTT in us.
 * @param expected   Frame atteso in ingresso.
 * @param tx_us      Timestamp di inizio trasmissione [us].
 * @param out_rtt_us Puntatore a RTT misurato [us].
 * @return true se ricevuto e identico a expected entro BRIDGE_UART_LB_FRAME_TIMEOUT_US.
 */
static bool bridge_uart_lb_wait_match(const rover_can_frame_t *expected,
                                      uint64_t tx_us,
                                      uint32_t *out_rtt_us)
{
    bool matched = false;
    rover_can_frame_t rx = {0};

    if ((expected != NULL) && (out_rtt_us != NULL)) {
        while ((bridge_timing_now_us() - tx_us) < BRIDGE_UART_LB_FRAME_TIMEOUT_US) {
            (void)bridge_uart_poll_rx(bridge_timing_now_ms());
            if (bridge_uart_pop_rx_frame(&rx, 0U)) {
                uint64_t rx_us = bridge_timing_now_us();
                *out_rtt_us = (uint32_t)(rx_us - tx_us);
                if ((rx.id == expected->id) &&
                    (rx.dlc == expected->dlc) &&
                    (memcmp(rx.data, expected->data, ROVER_CAN_DLC) == 0)) {
                    matched = true;
                }
                break;
            }
        }
    }

    return matched;
}

/**
 * @brief Fase 1 loopback: round-trip singolo per tutti gli 8 ID CAN ammessi.
 * @return true se tutti gli 8 ID sono passati senza errori.
 */
static bool bridge_uart_lb_phase1_roundtrip(void)
{
    static const char *const TAG_LB = "BRIDGE_UART_LB";
    static const uint16_t k_ids[BRIDGE_UART_LB_NUM_IDS] = {
        (uint16_t)ROVER_ESTOP_H7_FRAME_ID,
        (uint16_t)ROVER_ESTOP_G4_FRAME_ID,
        (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID,
        (uint16_t)ROVER_CMD_H7_FRAME_ID,
        (uint16_t)ROVER_CMD_G4_FRAME_ID,
        (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID,
        (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID,
        (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID
    };
    uint8_t seqs[BRIDGE_UART_LB_NUM_IDS] = {0};
    bool all_ok = true;

    bridge_uart_lb_reset_link();
    ESP_LOGI(TAG_LB, "[FASE 1/3] Round-trip fisico 8 ID (GPIO 6 <-> GPIO 7)");

    for (uint8_t idx = 0U; idx < BRIDGE_UART_LB_NUM_IDS; idx++) {
        rover_can_frame_t tx_frame = {0};
        uint32_t rtt_us = 0U;
        uint16_t step_num = (uint16_t)idx;
        bool step_ok = false;

        step_num = (uint16_t)(step_num + 1U);
        if (bridge_uart_lb_build_frame(k_ids[idx], &seqs[idx], step_num, &tx_frame)) {
            uint64_t tx_us = bridge_timing_now_us();
            if (bridge_uart_send_frame(&tx_frame)) {
                step_ok = bridge_uart_lb_wait_match(&tx_frame, tx_us, &rtt_us);
            }
        }

        ESP_LOGI(TAG_LB,
                 "  ID 0x%02X -> %s (RTT = %" PRIu32 " us, seq=%u)",
                 (unsigned int)k_ids[idx],
                 step_ok ? "OK" : "FAIL",
                 rtt_us,
                 (unsigned int)tx_frame.data[ROVER_MSG_SEQ_INDEX]);

        if (!step_ok) {
            all_ok = false;
        }
    }

    return all_ok;
}

/**
 * @brief Fase 2 loopback: stress 10 s ai rate reali (0x20/0x40 20 ms, 0x41 50 ms, 0x50 100 ms).
 * @return true se 1300/1300 frame ricevuti con 0 errori e 0 drop.
 */
static bool bridge_uart_lb_phase2_stress(void)
{
    static const char *const TAG_LB = "BRIDGE_UART_LB";
    bool ok = false;
    uint8_t seq_cmd = 0U;
    uint8_t seq_wheel = 0U;
    uint8_t seq_imu = 0U;
    uint8_t seq_odo = 0U;
    uint32_t tx_total = 0U;
    uint32_t rx_matched = 0U;
    uint32_t rtt_min_us = UINT32_MAX;
    uint32_t rtt_max_us = 0U;
    uint64_t rtt_sum_us = 0ULL;
    TickType_t last_wake = 0U;
    bridge_uart_stats_t stats = {0};

    bridge_uart_lb_reset_link();
    ESP_LOGI(TAG_LB,
             "[FASE 2/3] Stress 10 s @ 460800 baud (0x20+0x40 @20ms, 0x41 @50ms, 0x50 @100ms)");

    last_wake = xTaskGetTickCount();

    for (uint32_t tick = 0U; tick < BRIDGE_UART_LB_STRESS_TICKS; tick++) {
        uint16_t batch_ids[4] = {0};
        uint8_t *batch_seqs[4] = {NULL};
        uint8_t batch_count = 0U;

        if ((tick % 2U) == 0U) {
            batch_ids[batch_count] = (uint16_t)ROVER_CMD_H7_FRAME_ID;
            batch_seqs[batch_count] = &seq_cmd;
            batch_count++;

            batch_ids[batch_count] = (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID;
            batch_seqs[batch_count] = &seq_wheel;
            batch_count++;
        }
        if ((tick % 5U) == 0U) {
            batch_ids[batch_count] = (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID;
            batch_seqs[batch_count] = &seq_imu;
            batch_count++;
        }
        if ((tick % 10U) == 0U) {
            batch_ids[batch_count] = (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID;
            batch_seqs[batch_count] = &seq_odo;
            batch_count++;
        }

        for (uint8_t j = 0U; j < batch_count; j++) {
            rover_can_frame_t tx_frame = {0};
            uint32_t rtt_us = 0U;

            if (bridge_uart_lb_build_frame(batch_ids[j], batch_seqs[j], (uint16_t)tick, &tx_frame)) {
                uint64_t tx_us = bridge_timing_now_us();
                if (bridge_uart_send_frame(&tx_frame)) {
                    tx_total++;
                    if (bridge_uart_lb_wait_match(&tx_frame, tx_us, &rtt_us)) {
                        rx_matched++;
                        if (rtt_us < rtt_min_us) {
                            rtt_min_us = rtt_us;
                        }
                        if (rtt_us > rtt_max_us) {
                            rtt_max_us = rtt_us;
                        }
                        rtt_sum_us += (uint64_t)rtt_us;
                    }
                }
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BRIDGE_UART_LB_TICK_MS));
    }

    if (bridge_uart_get_stats(&stats)) {
        uint32_t rtt_avg_us = (rx_matched > 0U) ? (uint32_t)(rtt_sum_us / (uint64_t)rx_matched) : 0U;
        uint32_t min_print = (rx_matched > 0U) ? rtt_min_us : 0U;

        ESP_LOGI(TAG_LB,
                 "  Stress TX=%" PRIu32 " RX_ok=%" PRIu32 " matched=%" PRIu32 " | RTT min/avg/max = %" PRIu32 "/%" PRIu32 "/%" PRIu32 " us",
                 stats.tx_frames,
                 stats.rx_frames_ok,
                 rx_matched,
                 min_print,
                 rtt_avg_us,
                 rtt_max_us);
        ESP_LOGI(TAG_LB,
                 "  Contatori G0: wheel=%" PRIu32 " imu=%" PRIu32 " odo=%" PRIu32 " | err(uart=%" PRIu32 " id=%" PRIu32 " crc=%" PRIu32 " dup=%" PRIu32 " old=%" PRIu32 " drop=%" PRIu32 ")",
                 stats.rx_g0_wheel_ok,
                 stats.rx_g0_imu_ok,
                 stats.rx_g0_odo_ok,
                 stats.rx_err_uart_crc,
                 stats.rx_err_id,
                 stats.rx_err_msg_crc,
                 stats.rx_err_seq_dup,
                 stats.rx_err_seq_old,
                 stats.rx_queue_dropped);

        if ((tx_total == 1300U) &&
            (stats.tx_frames == 1300U) &&
            (stats.rx_frames_ok == 1300U) &&
            (rx_matched == 1300U) &&
            (stats.rx_g0_wheel_ok == 500U) &&
            (stats.rx_g0_imu_ok == 200U) &&
            (stats.rx_g0_odo_ok == 100U) &&
            (stats.rx_err_uart_crc == 0U) &&
            (stats.rx_err_id == 0U) &&
            (stats.rx_err_msg_crc == 0U) &&
            (stats.rx_err_seq_dup == 0U) &&
            (stats.rx_err_seq_old == 0U) &&
            (stats.rx_queue_dropped == 0U)) {
            ok = true;
        }
    }

    bridge_timing_print_report("UART LOOPBACK STRESS 10s (Core 1 RT intact)");
    return ok;
}

/**
 * @brief Fase 3 loopback: fault injection fisica (rumore, CRC UART errato, seq dup/old, recovery).
 * @return true se tutti gli errori attesi e il ripristino finale coincidono esattamente.
 */
static bool bridge_uart_lb_phase3_fault_injection(void)
{
    static const char *const TAG_LB = "BRIDGE_UART_LB";
    bool ok = false;
    uint8_t seq_tx = 10U;
    uint8_t seq_dup = 10U;
    uint8_t seq_old = 9U;
    uint8_t seq_next = 11U;
    uint8_t seq_bad_crc = 11U;
    rover_can_frame_t frame = {0};
    uint8_t wire_buf[ROVER_UART_FRAME_LEN] = {0};
    uint8_t noise_bytes[3] = {0x55U, 0xAAU, 0xAAU};
    uint32_t dummy_rtt = 0U;
    bridge_uart_stats_t stats = {0};
    bool baseline_ok = false;
    bool recovery_ok = false;

    bridge_uart_lb_reset_link();
    ESP_LOGI(TAG_LB, "[FASE 3/3] Fault injection fisica su filo (rumore, CRC UART, seq dup/old)");

    /* 1. Frame valido iniziale (seq = 10) */
    if (bridge_uart_lb_build_frame((uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID, &seq_tx, 1U, &frame)) {
        uint64_t tx_us = bridge_timing_now_us();
        if (bridge_uart_send_frame(&frame)) {
            baseline_ok = bridge_uart_lb_wait_match(&frame, tx_us, &dummy_rtt);
        }
    }

    /* 2. Rumore spurio + risincronizzazione */
    (void)bridge_uart_lb_write_raw(noise_bytes, sizeof(noise_bytes));
    vTaskDelay(pdMS_TO_TICKS(5U));
    (void)bridge_uart_poll_rx(bridge_timing_now_ms());

    /* 3. Frame con CRC-8 UART corrotto */
    if (bridge_uart_lb_build_frame((uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID, &seq_bad_crc, 2U, &frame) &&
        (rover_uart_encode(&frame, wire_buf) == ROVER_MSG_OK)) {
        wire_buf[ROVER_UART_FRAME_LEN - 1U] =
            (uint8_t)(wire_buf[ROVER_UART_FRAME_LEN - 1U] ^ 0xFFU);
        (void)bridge_uart_lb_write_raw(wire_buf, ROVER_UART_FRAME_LEN);
        vTaskDelay(pdMS_TO_TICKS(5U));
        (void)bridge_uart_poll_rx(bridge_timing_now_ms());
    }

    /* 4. Frame con seq duplicato (seq = 10) */
    if (bridge_uart_lb_build_frame((uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID, &seq_dup, 3U, &frame)) {
        (void)bridge_uart_send_frame(&frame);
        vTaskDelay(pdMS_TO_TICKS(5U));
        (void)bridge_uart_poll_rx(bridge_timing_now_ms());
    }

    /* 5. Frame con seq vecchio (seq = 9) */
    if (bridge_uart_lb_build_frame((uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID, &seq_old, 4U, &frame)) {
        (void)bridge_uart_send_frame(&frame);
        vTaskDelay(pdMS_TO_TICKS(5U));
        (void)bridge_uart_poll_rx(bridge_timing_now_ms());
    }

    /* 6. Recovery con frame valido successivo (seq = 11) */
    if (bridge_uart_lb_build_frame((uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID, &seq_next, 5U, &frame)) {
        uint64_t tx_us = bridge_timing_now_us();
        if (bridge_uart_send_frame(&frame)) {
            recovery_ok = bridge_uart_lb_wait_match(&frame, tx_us, &dummy_rtt);
        }
    }

    if (bridge_uart_get_stats(&stats)) {
        ESP_LOGI(TAG_LB,
                 "  Fault injection: baseline=%s recovery=%s | rx_ok=%" PRIu32 " uart_crc=%" PRIu32 " seq_dup=%" PRIu32 " seq_old=%" PRIu32,
                 baseline_ok ? "OK" : "FAIL",
                 recovery_ok ? "OK" : "FAIL",
                 stats.rx_frames_ok,
                 stats.rx_err_uart_crc,
                 stats.rx_err_seq_dup,
                 stats.rx_err_seq_old);

        if (baseline_ok &&
            recovery_ok &&
            (stats.rx_frames_ok == 2U) &&
            (stats.rx_err_uart_crc == 1U) &&
            (stats.rx_err_seq_dup == 1U) &&
            (stats.rx_err_seq_old == 1U) &&
            (stats.rx_err_id == 0U) &&
            (stats.rx_err_msg_crc == 0U)) {
            ok = true;
        }
    }

    return ok;
}

/**
 * @brief Task monitor su Core 0 che esegue le 3 fasi di validazione loopback UART.
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_uart_loopback_fn(void *arg)
{
    static const char *const TAG_LB = "BRIDGE_UART_LB";
    bool p1_ok = false;
    bool p2_ok = false;
    bool p3_ok = false;

    (void)arg;

    ESP_LOGI(TAG_LB, "=== AVVIO SUITE LOOPBACK HARDWARE UART ESP32-S3 (GPIO 6 <-> GPIO 7) ===");
    p1_ok = bridge_uart_lb_phase1_roundtrip();
    p2_ok = bridge_uart_lb_phase2_stress();
    p3_ok = bridge_uart_lb_phase3_fault_injection();

    ESP_LOGI(TAG_LB,
             "=== RIEPILOGO LOOPBACK UART: F1=%s | F2=%s | F3=%s | ESITO=%s ===",
             p1_ok ? "PASS" : "FAIL",
             p2_ok ? "PASS" : "FAIL",
             p3_ok ? "PASS" : "FAIL",
             (p1_ok && p2_ok && p3_ok) ? "PASS" : "FAIL");

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(BRIDGE_UART_LB_IDLE_MS));
    }
}

bool bridge_uart_loopback_test_start(void)
{
    static StackType_t s_stack_lb[BRIDGE_STACK_MONITOR_BYTES];
    static StaticTask_t s_tcb_lb;
    TaskHandle_t handle = xTaskCreateStaticPinnedToCore(
        task_uart_loopback_fn,
        "uart_loopback",
        BRIDGE_STACK_MONITOR_BYTES,
        NULL,
        BRIDGE_PRIO_MONITOR,
        s_stack_lb,
        &s_tcb_lb,
        BRIDGE_CORE_MONITOR);

    return (handle != NULL);
}

#endif /* CONFIG_BRIDGE_UART_LOOPBACK_TEST */
