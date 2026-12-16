/**
 * @file test_bridge_uart_link.c
 * @brief Unit test host per bridge_uart_link (framing, filtri ID, seq/CRC, liveness G0).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bridge_uart_link.h"
#include "rover.h"
#include "rover_msg.h"
#include "rover_params.h"

static uint32_t g_tests_run = 0U;
static uint32_t g_tests_failed = 0U;

static void check_cond(bool cond, const char *test_name, const char *detail)
{
    g_tests_run++;
    if (!cond) {
        g_tests_failed++;
        printf("[FAIL] %s: %s\n", test_name, detail);
    } else {
        printf("[PASS] %s: %s\n", test_name, detail);
    }
}

static bridge_uart_rx_status_t feed_uart_buf(bridge_uart_link_t *ctx,
                                             const uint8_t *buf,
                                             size_t len,
                                             uint32_t now_ms,
                                             rover_can_frame_t *out_frame)
{
    bridge_uart_rx_status_t last_st = BRIDGE_UART_RX_PENDING;

    for (size_t i = 0U; i < len; i++) {
        last_st = bridge_uart_link_feed_byte(ctx, buf[i], now_ms, out_frame);
    }

    return last_st;
}

/* 1. Init e null-safety */
static void test_init_and_null_safety(void)
{
    bridge_uart_link_t ctx;
    bridge_uart_stats_t stats = {0};
    rover_can_frame_t frame = {0};
    uint8_t buf[ROVER_UART_FRAME_LEN] = {0U};

    bridge_uart_link_init(NULL, BRIDGE_UART_MODE_NORMAL);
    bridge_uart_link_reset_stats(NULL);
    bridge_uart_link_get_stats(NULL, &stats);

    bridge_uart_link_init(&ctx, BRIDGE_UART_MODE_NORMAL);
    bridge_uart_link_get_stats(&ctx, NULL);
    bridge_uart_link_get_stats(&ctx, &stats);

    check_cond((ctx.mode == BRIDGE_UART_MODE_NORMAL) &&
               (stats.tx_frames == 0U) &&
               (stats.rx_frames_ok == 0U) &&
               (!stats.has_rx_ok),
               "test_init_and_null_safety", "stato iniziale azzerato");

    check_cond(bridge_uart_link_encode_tx(NULL, &frame, buf) == ROVER_MSG_ERR_NULL,
               "test_init_and_null_safety", "encode_tx con ctx NULL");
    check_cond(bridge_uart_link_encode_tx(&ctx, NULL, buf) == ROVER_MSG_ERR_NULL,
               "test_init_and_null_safety", "encode_tx con frame NULL");
    check_cond(bridge_uart_link_encode_tx(&ctx, &frame, NULL) == ROVER_MSG_ERR_NULL,
               "test_init_and_null_safety", "encode_tx con out_buf NULL");
    check_cond(bridge_uart_link_feed_byte(NULL, 0xAAU, 10U, &frame) == BRIDGE_UART_RX_PENDING,
               "test_init_and_null_safety", "feed_byte con ctx NULL");
    check_cond(bridge_uart_link_feed_byte(&ctx, 0xAAU, 10U, NULL) == BRIDGE_UART_RX_PENDING,
               "test_init_and_null_safety", "feed_byte con out_frame NULL");
    check_cond(!bridge_uart_link_is_g0_alive(NULL, 10U, 250U),
               "test_init_and_null_safety", "is_g0_alive con ctx NULL");
    bridge_uart_link_record_tx(NULL);
    bridge_uart_link_get_stats(&ctx, &stats);
    check_cond(stats.tx_frames == 0U,
               "test_init_and_null_safety", "record_tx con ctx NULL sicuro");
}

/* 2. Matrice ID ammessi/rifiutati in TX e RX (NORMAL vs LOOPBACK) e controllo DLC */
static void test_id_matrix_and_dlc(void)
{
    bridge_uart_link_t ctx;
    rover_can_frame_t frame;
    uint8_t buf[ROVER_UART_FRAME_LEN];
    bridge_uart_stats_t stats;

    /* NORMAL TX */
    check_cond(bridge_uart_link_is_tx_allowed(BRIDGE_UART_MODE_NORMAL, (uint16_t)ROVER_ESTOP_H7_FRAME_ID) &&
               bridge_uart_link_is_tx_allowed(BRIDGE_UART_MODE_NORMAL, (uint16_t)ROVER_ESTOP_G4_FRAME_ID) &&
               bridge_uart_link_is_tx_allowed(BRIDGE_UART_MODE_NORMAL, (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID) &&
               bridge_uart_link_is_tx_allowed(BRIDGE_UART_MODE_NORMAL, (uint16_t)ROVER_CMD_H7_FRAME_ID) &&
               bridge_uart_link_is_tx_allowed(BRIDGE_UART_MODE_NORMAL, (uint16_t)ROVER_CMD_G4_FRAME_ID),
               "test_id_matrix_and_dlc", "NORMAL TX ammette 0x10..0x12, 0x20..0x21");

    check_cond((!bridge_uart_link_is_tx_allowed(BRIDGE_UART_MODE_NORMAL, (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID)) &&
               (!bridge_uart_link_is_tx_allowed(BRIDGE_UART_MODE_NORMAL, (uint16_t)ROVER_ESP32_STATUS_FRAME_ID)) &&
               (!bridge_uart_link_is_tx_allowed(BRIDGE_UART_MODE_NORMAL, 0x99U)),
               "test_id_matrix_and_dlc", "NORMAL TX rifiuta telemetria G0 e ID estranei");

    /* NORMAL RX */
    check_cond(bridge_uart_link_is_rx_allowed(BRIDGE_UART_MODE_NORMAL, (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID) &&
               bridge_uart_link_is_rx_allowed(BRIDGE_UART_MODE_NORMAL, (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID) &&
               bridge_uart_link_is_rx_allowed(BRIDGE_UART_MODE_NORMAL, (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID),
               "test_id_matrix_and_dlc", "NORMAL RX ammette 0x40, 0x41, 0x50");

    check_cond((!bridge_uart_link_is_rx_allowed(BRIDGE_UART_MODE_NORMAL, (uint16_t)ROVER_CMD_H7_FRAME_ID)) &&
               (!bridge_uart_link_is_rx_allowed(BRIDGE_UART_MODE_NORMAL, (uint16_t)ROVER_ESTOP_H7_FRAME_ID)) &&
               (!bridge_uart_link_is_rx_allowed(BRIDGE_UART_MODE_NORMAL, 0x3AU)),
               "test_id_matrix_and_dlc", "NORMAL RX rifiuta comandi H7/G4 e 0x3A");

    /* LOOPBACK */
    check_cond(bridge_uart_link_is_tx_allowed(BRIDGE_UART_MODE_LOOPBACK, (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID) &&
               bridge_uart_link_is_rx_allowed(BRIDGE_UART_MODE_LOOPBACK, (uint16_t)ROVER_CMD_H7_FRAME_ID) &&
               (!bridge_uart_link_is_rx_allowed(BRIDGE_UART_MODE_LOOPBACK, (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID)),
               "test_id_matrix_and_dlc", "LOOPBACK ammette gli 8 ID link e rifiuta estranei");

    /* Controllo DLC != 8 */
    bridge_uart_link_init(&ctx, BRIDGE_UART_MODE_NORMAL);
    (void)memset(&frame, 0, sizeof(frame));
    frame.id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
    frame.dlc = 7U;
    check_cond(bridge_uart_link_encode_tx(&ctx, &frame, buf) == ROVER_MSG_ERR_LEN,
               "test_id_matrix_and_dlc", "encode_tx rifiuta DLC != 8");

    frame.id = (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID;
    frame.dlc = ROVER_CAN_DLC;
    check_cond(bridge_uart_link_encode_tx(&ctx, &frame, buf) == ROVER_MSG_ERR_LEN,
               "test_id_matrix_and_dlc", "encode_tx rifiuta ID non ammesso in NORMAL");

    bridge_uart_link_get_stats(&ctx, &stats);
    check_cond((stats.tx_err_invalid == 2U) && (stats.tx_frames == 0U),
               "test_id_matrix_and_dlc", "contatore tx_err_invalid incrementato");
}

/* 3. Passthrough trasparente (Byte 6 seq e Byte 7 CRC-8 inalterati) */
static void test_transparent_passthrough(void)
{
    bridge_uart_link_t ctx;
    struct rover_cmd_h7_t cmd;
    rover_can_frame_t frame;
    uint8_t seq = 42U;
    uint8_t expected_payload[ROVER_CAN_DLC];
    uint8_t uart_buf[ROVER_UART_FRAME_LEN];
    rover_msg_status_t st;

    bridge_uart_link_init(&ctx, BRIDGE_UART_MODE_NORMAL);
    (void)rover_cmd_h7_init(&cmd);
    cmd.v_cmd_mms = -120;
    cmd.omega_cmd_mrads = 850;
    cmd.brake_mode = (uint8_t)ROVER_BRAKE_SMOOTH;
    cmd.op_mode = (uint8_t)ROVER_MODE_NORMAL;
    cmd.fsm_state = 3U;

    frame.id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
    frame.dlc = ROVER_CAN_DLC;
    (void)rover_cmd_h7_pack(frame.data, &cmd, ROVER_CAN_DLC);
    (void)rover_msg_tx_finalize(frame.data, &seq);
    (void)memcpy(expected_payload, frame.data, ROVER_CAN_DLC);

    st = bridge_uart_link_encode_tx(&ctx, &frame, uart_buf);
    check_cond((st == ROVER_MSG_OK) &&
               (uart_buf[0] == ROVER_UART_SOF0) &&
               (uart_buf[1] == ROVER_UART_SOF1) &&
               (memcmp(&uart_buf[5], expected_payload, ROVER_CAN_DLC) == 0) &&
               (uart_buf[11] == 42U) &&
               (uart_buf[12] == expected_payload[ROVER_MSG_CRC_INDEX]),
               "test_transparent_passthrough", "payload 8 byte con seq/CRC inalterato in cornice");

    {
        bridge_uart_stats_t stats;
        bridge_uart_link_get_stats(&ctx, &stats);
        check_cond(stats.tx_frames == 0U,
                   "test_transparent_passthrough", "encode_tx non incrementa tx_frames prima dell'invio");
        bridge_uart_link_record_tx(&ctx);
        bridge_uart_link_get_stats(&ctx, &stats);
        check_cond(stats.tx_frames == 1U,
                   "test_transparent_passthrough", "record_tx incrementa tx_frames a invio riuscito");
    }
}

/* 4. Round-trip completo G0 (0x40, 0x41, 0x50), canali indipendenti e wrap seq */
static void test_g0_roundtrip_and_seq_wrap(void)
{
    bridge_uart_link_t tx_ctx;
    bridge_uart_link_t rx_ctx;
    uint8_t seq_wheel = 254U;
    uint8_t seq_imu = 10U;
    uint8_t seq_odo = 77U;
    rover_can_frame_t tx_f;
    rover_can_frame_t rx_f;
    uint8_t wire[ROVER_UART_FRAME_LEN];
    bridge_uart_stats_t stats;

    bridge_uart_link_init(&tx_ctx, BRIDGE_UART_MODE_LOOPBACK);
    bridge_uart_link_init(&rx_ctx, BRIDGE_UART_MODE_NORMAL);

    /* Wrap-around 254 -> 255 -> 0 -> 1 su 0x40 */
    for (uint8_t k = 0U; k < 4U; k++) {
        struct rover_g0_wheel_state_t msg = {0};
        struct rover_g0_wheel_state_t out_msg = {0};

        msg.v_right_mms = (int16_t)(100 + (int16_t)k);
        msg.v_left_mms = (int16_t)(-50 - (int16_t)k);
        msg.g0_status_flags = 0x05U;
        msg.g0_fault_flags = ROVER_G0_FAULT_RAIL_6V;

        tx_f.id = (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID;
        tx_f.dlc = ROVER_CAN_DLC;
        (void)rover_g0_wheel_state_pack(tx_f.data, &msg, ROVER_CAN_DLC);
        (void)rover_msg_tx_finalize(tx_f.data, &seq_wheel);
        (void)bridge_uart_link_encode_tx(&tx_ctx, &tx_f, wire);

        bridge_uart_rx_status_t st = feed_uart_buf(&rx_ctx, wire, ROVER_UART_FRAME_LEN, 100U + k, &rx_f);
        (void)rover_g0_wheel_state_unpack(&out_msg, rx_f.data, ROVER_CAN_DLC);

        check_cond((st == BRIDGE_UART_RX_FRAME_OK) &&
                   (rx_f.id == (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID) &&
                   (out_msg.v_right_mms == msg.v_right_mms) &&
                   (out_msg.v_left_mms == msg.v_left_mms) &&
                   (out_msg.g0_fault_flags == ROVER_G0_FAULT_RAIL_6V),
                   "test_g0_roundtrip_and_seq_wrap", "0x40 roundtrip + wrap 254..1");
    }

    /* 0x41 G0_IMU_DIAG */
    {
        struct rover_g0_imu_diag_t msg = {0};
        struct rover_g0_imu_diag_t out_msg = {0};

        msg.g0_accel_x_mg = -320;
        msg.g0_yaw_rate_mrads = 410;
        msg.g0_rail_mv = 6025U;

        tx_f.id = (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID;
        tx_f.dlc = ROVER_CAN_DLC;
        (void)rover_g0_imu_diag_pack(tx_f.data, &msg, ROVER_CAN_DLC);
        (void)rover_msg_tx_finalize(tx_f.data, &seq_imu);
        (void)bridge_uart_link_encode_tx(&tx_ctx, &tx_f, wire);

        bridge_uart_rx_status_t st = feed_uart_buf(&rx_ctx, wire, ROVER_UART_FRAME_LEN, 110U, &rx_f);
        (void)rover_g0_imu_diag_unpack(&out_msg, rx_f.data, ROVER_CAN_DLC);

        check_cond((st == BRIDGE_UART_RX_FRAME_OK) &&
                   (out_msg.g0_accel_x_mg == -320) &&
                   (out_msg.g0_yaw_rate_mrads == 410) &&
                   (out_msg.g0_rail_mv == 6025U),
                   "test_g0_roundtrip_and_seq_wrap", "0x41 G0_IMU_DIAG roundtrip");
    }

    /* 0x50 G0_ODOMETRY */
    {
        struct rover_g0_odometry_t msg = {0};
        struct rover_g0_odometry_t out_msg = {0};

        msg.odom_x_mm = 1234;
        msg.odom_y_mm = -567;
        msg.odom_theta_mrad = -1570;

        tx_f.id = (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID;
        tx_f.dlc = ROVER_CAN_DLC;
        (void)rover_g0_odometry_pack(tx_f.data, &msg, ROVER_CAN_DLC);
        (void)rover_msg_tx_finalize(tx_f.data, &seq_odo);
        (void)bridge_uart_link_encode_tx(&tx_ctx, &tx_f, wire);

        bridge_uart_rx_status_t st = feed_uart_buf(&rx_ctx, wire, ROVER_UART_FRAME_LEN, 120U, &rx_f);
        (void)rover_g0_odometry_unpack(&out_msg, rx_f.data, ROVER_CAN_DLC);

        check_cond((st == BRIDGE_UART_RX_FRAME_OK) &&
                   (out_msg.odom_x_mm == 1234) &&
                   (out_msg.odom_y_mm == -567) &&
                   (out_msg.odom_theta_mrad == -1570),
                   "test_g0_roundtrip_and_seq_wrap", "0x50 G0_ODOMETRY roundtrip");
    }

    bridge_uart_link_get_stats(&rx_ctx, &stats);
    check_cond((stats.rx_frames_ok == 6U) &&
               (stats.rx_g0_wheel_ok == 4U) &&
               (stats.rx_g0_imu_ok == 1U) &&
               (stats.rx_g0_odo_ok == 1U) &&
               (stats.last_rx_ok_ms == 120U),
               "test_g0_roundtrip_and_seq_wrap", "contatori G0 per ID aggiornati");
}

/* 5. Rumore/prefisso spuri e risincronizzazione */
static void test_noise_resync(void)
{
    bridge_uart_link_t ctx;
    rover_can_frame_t tx_f = {0};
    rover_can_frame_t rx_f = {0};
    uint8_t seq = 5U;
    uint8_t wire[ROVER_UART_FRAME_LEN];
    const uint8_t noise[4] = {0x00U, 0xAAU, 0xAAU, 0x55U};
    bridge_uart_rx_status_t st;

    bridge_uart_link_init(&ctx, BRIDGE_UART_MODE_NORMAL);
    tx_f.id = (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID;
    tx_f.dlc = ROVER_CAN_DLC;
    (void)rover_msg_tx_finalize(tx_f.data, &seq);
    (void)rover_uart_encode(&tx_f, wire);

    /* Rumore terminato con 0x55: l'ultimo 0xAA 0x55 del noise consuma lo stato!
       Testiamo anche il caso 0x00 0xAA 0xAA seguito subito dalla cornice reale. */
    (void)feed_uart_buf(&ctx, noise, 3U, 10U, &rx_f);
    st = feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 12U, &rx_f);
    check_cond((st == BRIDGE_UART_RX_FRAME_OK) && (rx_f.data[ROVER_MSG_SEQ_INDEX] == 5U),
               "test_noise_resync", "risincronizzazione dopo 0x00 0xAA 0xAA");
}

/* 6. Errori RX: CRC UART, ID non ammesso, CRC msg, seq dup, seq old + recovery */
static void test_rx_error_counters_and_recovery(void)
{
    bridge_uart_link_t ctx;
    rover_can_frame_t tx_f = {0};
    rover_can_frame_t rx_f = {0};
    uint8_t wire[ROVER_UART_FRAME_LEN];
    uint8_t seq = 10U;
    bridge_uart_stats_t stats;
    bridge_uart_rx_status_t st;

    bridge_uart_link_init(&ctx, BRIDGE_UART_MODE_NORMAL);

    /* Baseline valida seq = 10 */
    tx_f.id = (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID;
    tx_f.dlc = ROVER_CAN_DLC;
    (void)rover_msg_tx_finalize(tx_f.data, &seq);
    (void)rover_uart_encode(&tx_f, wire);
    st = feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 100U, &rx_f);
    check_cond(st == BRIDGE_UART_RX_FRAME_OK, "test_rx_errors", "baseline seq=10 ok");

    /* Errore CRC UART */
    seq = 11U;
    (void)rover_msg_tx_finalize(tx_f.data, &seq);
    (void)rover_uart_encode(&tx_f, wire);
    wire[ROVER_UART_FRAME_LEN - 1U] = (uint8_t)(wire[ROVER_UART_FRAME_LEN - 1U] ^ 0x55U);
    st = feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 101U, &rx_f);
    check_cond(st == BRIDGE_UART_RX_ERR_UART_CRC, "test_rx_errors", "rilevato CRC UART errato");

    /* Errore ID non ammesso in NORMAL (0x20 CMD_H7) */
    tx_f.id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
    seq = 1U;
    (void)rover_msg_tx_finalize(tx_f.data, &seq);
    (void)rover_uart_encode(&tx_f, wire);
    st = feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 102U, &rx_f);
    check_cond(st == BRIDGE_UART_RX_ERR_ID, "test_rx_errors", "rilevato ID non ammesso in NORMAL");

    /* Errore CRC payload interno (CRC UART ricalcolato valido) */
    tx_f.id = (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID;
    seq = 11U;
    (void)rover_msg_tx_finalize(tx_f.data, &seq);
    tx_f.data[ROVER_MSG_CRC_INDEX] = (uint8_t)(tx_f.data[ROVER_MSG_CRC_INDEX] ^ 0xFFU);
    (void)rover_uart_encode(&tx_f, wire);
    st = feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 103U, &rx_f);
    check_cond(st == BRIDGE_UART_RX_ERR_MSG_CRC, "test_rx_errors", "rilevato CRC-8 payload errato");

    /* Errore seq duplicato (seq = 10) */
    seq = 10U;
    (void)rover_msg_tx_finalize(tx_f.data, &seq);
    (void)rover_uart_encode(&tx_f, wire);
    st = feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 104U, &rx_f);
    check_cond(st == BRIDGE_UART_RX_ERR_SEQ_DUP, "test_rx_errors", "rilevato seq duplicato");

    /* Errore seq vecchio (seq = 9) */
    seq = 9U;
    (void)rover_msg_tx_finalize(tx_f.data, &seq);
    (void)rover_uart_encode(&tx_f, wire);
    st = feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 105U, &rx_f);
    check_cond(st == BRIDGE_UART_RX_ERR_SEQ_OLD, "test_rx_errors", "rilevato seq vecchio");

    /* Recovery sul frame valido seq = 11 */
    seq = 11U;
    (void)rover_msg_tx_finalize(tx_f.data, &seq);
    (void)rover_uart_encode(&tx_f, wire);
    st = feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 106U, &rx_f);
    check_cond(st == BRIDGE_UART_RX_FRAME_OK, "test_rx_errors", "recovery valido con seq=11");

    bridge_uart_link_get_stats(&ctx, &stats);
    check_cond((stats.rx_frames_ok == 2U) &&
               (stats.rx_err_uart_crc == 1U) &&
               (stats.rx_err_id == 1U) &&
               (stats.rx_err_msg_crc == 1U) &&
               (stats.rx_err_seq_dup == 1U) &&
               (stats.rx_err_seq_old == 1U) &&
               (stats.last_rx_ok_ms == 106U),
               "test_rx_errors", "tutti i contatori errore esatti");
}

/* 7. Watchdog liveness G0 */
static void test_g0_liveness(void)
{
    bridge_uart_link_t ctx;
    rover_can_frame_t tx_f = {0};
    rover_can_frame_t rx_f = {0};
    uint8_t wire[ROVER_UART_FRAME_LEN];
    uint8_t seq = 0U;

    bridge_uart_link_init(&ctx, BRIDGE_UART_MODE_NORMAL);
    check_cond(!bridge_uart_link_is_g0_alive(&ctx, 100U, ROVER_TIMEOUT_G0_WATCHDOG_MS),
               "test_g0_liveness", "non vivo prima del primo frame");

    tx_f.id = (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID;
    tx_f.dlc = ROVER_CAN_DLC;
    (void)rover_msg_tx_finalize(tx_f.data, &seq);
    (void)rover_uart_encode(&tx_f, wire);
    (void)feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 1000U, &rx_f);

    check_cond(bridge_uart_link_is_g0_alive(&ctx, 1249U, ROVER_TIMEOUT_G0_WATCHDOG_MS),
               "test_g0_liveness", "vivo a 249 ms (< 250 ms)");
    check_cond(!bridge_uart_link_is_g0_alive(&ctx, 1250U, ROVER_TIMEOUT_G0_WATCHDOG_MS),
               "test_g0_liveness", "scaduto esattamente al bordo (250 ms)");
    check_cond(!bridge_uart_link_is_g0_alive(&ctx, 1300U, ROVER_TIMEOUT_G0_WATCHDOG_MS),
               "test_g0_liveness", "scaduto oltre timeout (300 ms)");
    check_cond(!bridge_uart_link_is_g0_alive(&ctx, 900U, ROVER_TIMEOUT_G0_WATCHDOG_MS),
               "test_g0_liveness", "differenza unsigned sicura con now_ms < last_rx_ok_ms");

    /* Wraparound clock uint32_t: RX a 0xFFFFFF9C (-100 ms da 0), controllo a +50 ms e +150 ms */
    (void)rover_msg_tx_finalize(tx_f.data, &seq);
    (void)rover_uart_encode(&tx_f, wire);
    (void)feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 0xFFFFFF9CU, &rx_f);
    check_cond(bridge_uart_link_is_g0_alive(&ctx, 50U, ROVER_TIMEOUT_G0_WATCHDOG_MS),
               "test_g0_liveness", "vivo su wraparound uint32_t (age=150 ms < 250 ms)");
    check_cond(!bridge_uart_link_is_g0_alive(&ctx, 150U, ROVER_TIMEOUT_G0_WATCHDOG_MS),
               "test_g0_liveness", "scaduto su wraparound uint32_t (age=250 ms)");
}

/* 8. Reset statistiche preservando la modalita */
static void test_reset_stats_preserves_mode(void)
{
    bridge_uart_link_t ctx;
    rover_can_frame_t frame = {0};
    uint8_t wire[ROVER_UART_FRAME_LEN];
    uint8_t seq = 1U;
    bridge_uart_stats_t stats;

    bridge_uart_link_init(&ctx, BRIDGE_UART_MODE_LOOPBACK);
    frame.id = (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID;
    frame.dlc = ROVER_CAN_DLC;
    (void)rover_msg_tx_finalize(frame.data, &seq);
    (void)bridge_uart_link_encode_tx(&ctx, &frame, wire);
    bridge_uart_link_record_tx(&ctx);
    (void)feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 500U, &frame);

    bridge_uart_link_reset_stats(&ctx);
    bridge_uart_link_get_stats(&ctx, &stats);

    check_cond((ctx.mode == BRIDGE_UART_MODE_LOOPBACK) &&
               (stats.tx_frames == 0U) &&
               (stats.rx_frames_ok == 0U) &&
               (stats.rx_g0_wheel_ok == 0U) &&
               (stats.last_rx_ok_ms == 0U) &&
               (!stats.has_rx_ok) &&
               (!bridge_uart_link_is_g0_alive(&ctx, 510U, ROVER_TIMEOUT_G0_WATCHDOG_MS)),
               "test_reset_stats_preserves_mode", "contatori azzerati e mode LOOPBACK preservato");
}

/* 9. Reset contesti seq RX dopo riavvio/timeout G0 senza azzerare stats/mode */
static void test_reset_rx_seq_after_reboot(void)
{
    bridge_uart_link_t ctx;
    rover_can_frame_t frame = {0};
    uint8_t wire[ROVER_UART_FRAME_LEN];
    uint8_t seq_high = 50U;
    uint8_t seq_zero = 0U;
    bridge_uart_stats_t stats;

    bridge_uart_link_init(&ctx, BRIDGE_UART_MODE_LOOPBACK);
    frame.id = (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID;
    frame.dlc = ROVER_CAN_DLC;

    (void)rover_msg_tx_finalize(frame.data, &seq_high);
    (void)rover_uart_encode(&frame, wire);
    check_cond(feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 100U, &frame) == BRIDGE_UART_RX_FRAME_OK,
               "test_reset_rx_seq_after_reboot", "frame pre-riavvio con seq=50 accettato");

    (void)rover_msg_tx_finalize(frame.data, &seq_zero);
    (void)rover_uart_encode(&frame, wire);
    check_cond(feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 400U, &frame) == BRIDGE_UART_RX_ERR_SEQ_OLD,
               "test_reset_rx_seq_after_reboot", "senza reset seq=0 dopo 50 viene scartato");

    bridge_uart_link_reset_rx_seq(NULL);
    bridge_uart_link_reset_rx_seq(&ctx);

    seq_zero = 0U;
    (void)rover_msg_tx_finalize(frame.data, &seq_zero);
    (void)rover_uart_encode(&frame, wire);
    check_cond(feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 410U, &frame) == BRIDGE_UART_RX_FRAME_OK,
               "test_reset_rx_seq_after_reboot", "dopo reset_rx_seq frame con seq=0 accettato");

    bridge_uart_link_get_stats(&ctx, &stats);
    check_cond((ctx.mode == BRIDGE_UART_MODE_LOOPBACK) &&
               (stats.rx_frames_ok == 2U) &&
               (stats.rx_err_seq_old == 1U),
               "test_reset_rx_seq_after_reboot", "stats e mode preservati dopo reset_rx_seq");
}

/* 10. Resync automatico seq_rx per singolo ID dopo 3 SEQ_OLD consecutivi (riavvio veloce G0 < 250 ms) */
static void test_fast_reboot_seq_old_resync(void)
{
    bridge_uart_link_t ctx;
    bridge_uart_stats_t stats = {0};
    rover_can_frame_t frame = {0};
    rover_can_frame_t rx_f = {0};
    uint8_t wire[ROVER_UART_FRAME_LEN];
    uint8_t seq = 20U;

    bridge_uart_link_init(&ctx, BRIDGE_UART_MODE_NORMAL);
    frame.id = (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID;
    frame.dlc = ROVER_CAN_DLC;

    /* Baseline pre-riavvio: seq = 20 */
    (void)rover_msg_tx_finalize(frame.data, &seq);
    (void)rover_uart_encode(&frame, wire);
    check_cond(feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 100U, &rx_f) == BRIDGE_UART_RX_FRAME_OK,
               "test_fast_reboot_resync", "baseline pre-riavvio seq=20 accettato");

    /* 2 frame vecchi isolati devono restare scartati, poi frame valido azzera contatore */
    seq = 18U;
    (void)rover_msg_tx_finalize(frame.data, &seq);
    (void)rover_uart_encode(&frame, wire);
    check_cond(feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 120U, &rx_f) == BRIDGE_UART_RX_ERR_SEQ_OLD,
               "test_fast_reboot_resync", "1o SEQ_OLD isolato scartato");

    seq = 19U;
    (void)rover_msg_tx_finalize(frame.data, &seq);
    (void)rover_uart_encode(&frame, wire);
    check_cond(feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 140U, &rx_f) == BRIDGE_UART_RX_ERR_SEQ_OLD,
               "test_fast_reboot_resync", "2o SEQ_OLD isolato scartato");

    seq = 21U;
    (void)rover_msg_tx_finalize(frame.data, &seq);
    (void)rover_uart_encode(&frame, wire);
    check_cond(feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 160U, &rx_f) == BRIDGE_UART_RX_FRAME_OK,
               "test_fast_reboot_resync", "frame valido seq=21 azzera contatore SEQ_OLD");

    /* Riavvio veloce G0 (<250 ms): seq riparte da 0 -> 1o e 2o scartati, 3o (seq=2) resincronizza */
    seq = 0U;
    (void)rover_msg_tx_finalize(frame.data, &seq);
    (void)rover_uart_encode(&frame, wire);
    check_cond(feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 220U, &rx_f) == BRIDGE_UART_RX_ERR_SEQ_OLD,
               "test_fast_reboot_resync", "post-reboot seq=0 scartato (1/3)");

    (void)rover_msg_tx_finalize(frame.data, &seq);
    (void)rover_uart_encode(&frame, wire);
    check_cond(feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 240U, &rx_f) == BRIDGE_UART_RX_ERR_SEQ_OLD,
               "test_fast_reboot_resync", "post-reboot seq=1 scartato (2/3)");

    (void)rover_msg_tx_finalize(frame.data, &seq);
    (void)rover_uart_encode(&frame, wire);
    check_cond(feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 260U, &rx_f) == BRIDGE_UART_RX_FRAME_OK,
               "test_fast_reboot_resync", "post-reboot seq=2 attiva resync (3/3) e viene accettato");

    (void)rover_msg_tx_finalize(frame.data, &seq);
    (void)rover_uart_encode(&frame, wire);
    check_cond(feed_uart_buf(&ctx, wire, ROVER_UART_FRAME_LEN, 280U, &rx_f) == BRIDGE_UART_RX_FRAME_OK,
               "test_fast_reboot_resync", "frame successivo seq=3 accettato normalmente");

    bridge_uart_link_get_stats(&ctx, &stats);
    check_cond((stats.rx_seq_resyncs == 1U) && (stats.rx_err_seq_old == 4U) &&
               (stats.rx_frames_ok == 4U),
               "test_fast_reboot_resync", "contatori rx_seq_resyncs=1 e rx_err_seq_old=4 esatti");
}

int main(void)
{
    test_init_and_null_safety();
    test_id_matrix_and_dlc();
    test_transparent_passthrough();
    test_g0_roundtrip_and_seq_wrap();
    test_noise_resync();
    test_rx_error_counters_and_recovery();
    test_g0_liveness();
    test_reset_stats_preserves_mode();
    test_reset_rx_seq_after_reboot();
    test_fast_reboot_seq_old_resync();

    printf("\nRisultato unit test esp32_uart: %u/%u PASS, %u FAIL\n",
           (unsigned int)(g_tests_run - g_tests_failed),
           (unsigned int)g_tests_run,
           (unsigned int)g_tests_failed);

    return (g_tests_failed == 0U) ? 0 : 1;
}
