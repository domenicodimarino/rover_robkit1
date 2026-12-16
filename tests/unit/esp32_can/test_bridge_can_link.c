/**
 * @file test_bridge_can_link.c
 * @brief Unit test host per bridge_can_link (filtri ID, pacing 4 ms, seq/CRC, heartbeat H7/G4).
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

#include "bridge_can_link.h"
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

/* 1. Init e null-safety */
static void test_init_and_null_safety(void)
{
    bridge_can_link_t ctx;
    bridge_can_stats_t stats = {0};
    rover_can_frame_t frame = {0};

    bridge_can_link_init(NULL, BRIDGE_CAN_MODE_NORMAL);
    bridge_can_link_record_tx(NULL, 10U);
    bridge_can_link_reset_stats(NULL);
    bridge_can_link_get_stats(NULL, &stats);

    bridge_can_link_init(&ctx, BRIDGE_CAN_MODE_NORMAL);
    bridge_can_link_get_stats(&ctx, NULL);
    bridge_can_link_get_stats(&ctx, &stats);

    check_cond((ctx.mode == BRIDGE_CAN_MODE_NORMAL) &&
               (!ctx.has_tx) &&
               (stats.tx_frames == 0U) &&
               (stats.rx_frames_ok == 0U) &&
               (!stats.has_h7_rx) &&
               (!stats.has_g4_rx),
               "test_init_and_null_safety", "stato iniziale azzerato");

    check_cond(bridge_can_link_prepare_tx(NULL, &frame, 10U) == BRIDGE_CAN_TX_ERR_NULL,
               "test_init_and_null_safety", "prepare_tx ctx NULL");
    check_cond(bridge_can_link_prepare_tx(&ctx, NULL, 10U) == BRIDGE_CAN_TX_ERR_NULL,
               "test_init_and_null_safety", "prepare_tx frame NULL");
    check_cond(bridge_can_link_process_rx(NULL, &frame, 10U) == BRIDGE_CAN_RX_ERR_NULL,
               "test_init_and_null_safety", "process_rx ctx NULL");
    check_cond(bridge_can_link_process_rx(&ctx, NULL, 10U) == BRIDGE_CAN_RX_ERR_NULL,
               "test_init_and_null_safety", "process_rx frame NULL");
    check_cond(!bridge_can_link_is_board_alive(NULL, ROVER_BOARD_H7, 10U, 150U),
               "test_init_and_null_safety", "is_board_alive ctx NULL");
}

/* 2. Matrice ID TX/RX, traffico H7 <-> G4 ignorato, ID sconosciuti e DLC != 8 */
static void test_id_matrix_other_nodes_and_dlc(void)
{
    bridge_can_link_t ctx;
    rover_can_frame_t frame = {0};
    bridge_can_stats_t stats = {0};
    static const uint16_t k_other_ids[8] = {
        (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID,
        (uint16_t)ROVER_H7_ATTITUDE_TOF_FRAME_ID,
        (uint16_t)ROVER_H7_HEADING_IMU_FRAME_ID,
        (uint16_t)ROVER_H7_HEALTH_FRAME_ID,
        (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID,
        (uint16_t)ROVER_G4_SONAR_TEMP_FRAME_ID,
        BRIDGE_CAN_JOYSTICK_FRAME_ID,
        (uint16_t)ROVER_G4_HEALTH_FRAME_ID
    };

    /* NORMAL TX */
    check_cond(bridge_can_link_is_tx_allowed(BRIDGE_CAN_MODE_NORMAL, (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID) &&
               bridge_can_link_is_tx_allowed(BRIDGE_CAN_MODE_NORMAL, BRIDGE_CAN_JOYSTICK_FRAME_ID) &&
               bridge_can_link_is_tx_allowed(BRIDGE_CAN_MODE_NORMAL, (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID) &&
               bridge_can_link_is_tx_allowed(BRIDGE_CAN_MODE_NORMAL, (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID) &&
               bridge_can_link_is_tx_allowed(BRIDGE_CAN_MODE_NORMAL, (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID) &&
               bridge_can_link_is_tx_allowed(BRIDGE_CAN_MODE_NORMAL, (uint16_t)ROVER_ESP32_STATUS_FRAME_ID),
               "test_id_matrix", "NORMAL TX ammette 0x12, 0x3A, 0x40, 0x41, 0x50, 0x58");

    check_cond((!bridge_can_link_is_tx_allowed(BRIDGE_CAN_MODE_NORMAL, (uint16_t)ROVER_CMD_H7_FRAME_ID)) &&
               (!bridge_can_link_is_tx_allowed(BRIDGE_CAN_MODE_NORMAL, (uint16_t)ROVER_CMD_G4_FRAME_ID)) &&
               (!bridge_can_link_is_tx_allowed(BRIDGE_CAN_MODE_NORMAL, (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID)),
               "test_id_matrix", "NORMAL TX rifiuta CMD_H7/G4 e sensori H7");

    /* NORMAL RX */
    check_cond(bridge_can_link_is_rx_allowed(BRIDGE_CAN_MODE_NORMAL, (uint16_t)ROVER_ESTOP_H7_FRAME_ID) &&
               bridge_can_link_is_rx_allowed(BRIDGE_CAN_MODE_NORMAL, (uint16_t)ROVER_ESTOP_G4_FRAME_ID) &&
               bridge_can_link_is_rx_allowed(BRIDGE_CAN_MODE_NORMAL, (uint16_t)ROVER_ISOLATE_H7_FRAME_ID) &&
               bridge_can_link_is_rx_allowed(BRIDGE_CAN_MODE_NORMAL, (uint16_t)ROVER_ISOLATE_G4_FRAME_ID) &&
               bridge_can_link_is_rx_allowed(BRIDGE_CAN_MODE_NORMAL, (uint16_t)ROVER_CMD_H7_FRAME_ID) &&
               bridge_can_link_is_rx_allowed(BRIDGE_CAN_MODE_NORMAL, (uint16_t)ROVER_CMD_G4_FRAME_ID),
               "test_id_matrix", "NORMAL RX ammette 0x10, 0x11, 0x18, 0x19, 0x20, 0x21");

    check_cond((!bridge_can_link_is_rx_allowed(BRIDGE_CAN_MODE_NORMAL, (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID)) &&
               (!bridge_can_link_is_rx_allowed(BRIDGE_CAN_MODE_NORMAL, (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID)),
               "test_id_matrix", "NORMAL RX rifiuta 0x40 e traffico H7/G4");

    /* LOOPBACK: tutti i 12 ID ammessi */
    check_cond(bridge_can_link_is_tx_allowed(BRIDGE_CAN_MODE_LOOPBACK, (uint16_t)ROVER_CMD_H7_FRAME_ID) &&
               bridge_can_link_is_rx_allowed(BRIDGE_CAN_MODE_LOOPBACK, (uint16_t)ROVER_ESP32_STATUS_FRAME_ID) &&
               bridge_can_link_is_rx_allowed(BRIDGE_CAN_MODE_LOOPBACK, BRIDGE_CAN_JOYSTICK_FRAME_ID) &&
               (!bridge_can_link_is_rx_allowed(BRIDGE_CAN_MODE_LOOPBACK, (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID)),
               "test_id_matrix", "LOOPBACK ammette 12 ID ESP32 e rifiuta sensori H7");

    bridge_can_link_init(&ctx, BRIDGE_CAN_MODE_NORMAL);

    /* Traffico H7 <-> G4 ignorato senza incrementare rx_err_id */
    for (uint8_t i = 0U; i < 8U; i++) {
        frame.id = k_other_ids[i];
        frame.dlc = ROVER_CAN_DLC;
        check_cond(bridge_can_link_process_rx(&ctx, &frame, 100U) == BRIDGE_CAN_RX_IGNORED,
                   "test_id_matrix", "traffico H7<->G4 ignorato senza errore");
    }

    /* ID sconosciuto -> rx_err_id */
    frame.id = 0x7FFU;
    frame.dlc = ROVER_CAN_DLC;
    check_cond(bridge_can_link_process_rx(&ctx, &frame, 101U) == BRIDGE_CAN_RX_ERR_ID,
               "test_id_matrix", "ID sconosciuto rilevato come rx_err_id");

    /* DLC != 8 in TX e RX */
    frame.id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
    frame.dlc = 6U;
    check_cond(bridge_can_link_process_rx(&ctx, &frame, 102U) == BRIDGE_CAN_RX_ERR_LEN,
               "test_id_matrix", "process_rx rifiuta DLC != 8");

    frame.id = (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID;
    frame.dlc = 7U;
    check_cond(bridge_can_link_prepare_tx(&ctx, &frame, 103U) == BRIDGE_CAN_TX_ERR_LEN,
               "test_id_matrix", "prepare_tx rifiuta DLC != 8");

    frame.id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
    frame.dlc = ROVER_CAN_DLC;
    check_cond(bridge_can_link_prepare_tx(&ctx, &frame, 104U) == BRIDGE_CAN_TX_ERR_ID,
               "test_id_matrix", "prepare_tx rifiuta ID non ammesso in NORMAL");

    bridge_can_link_get_stats(&ctx, &stats);
    check_cond((stats.rx_ignored_other_node == 8U) &&
               (stats.rx_err_id == 1U) &&
               (stats.rx_err_len == 1U) &&
               (stats.tx_err_invalid == 2U),
               "test_id_matrix", "contatori errori e ignored esatti");
}

/* 3. Pacing TX 4 ms e bypass E-Stop */
static void test_tx_pacing_and_estop_bypass(void)
{
    bridge_can_link_t ctx;
    rover_can_frame_t frame = {0};
    bridge_can_stats_t stats = {0};

    bridge_can_link_init(&ctx, BRIDGE_CAN_MODE_NORMAL);
    frame.id = (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID;
    frame.dlc = ROVER_CAN_DLC;

    /* Primo invio a t = 100 ms -> OK */
    check_cond(bridge_can_link_prepare_tx(&ctx, &frame, 100U) == BRIDGE_CAN_TX_OK,
               "test_tx_pacing", "primo invio OK a t=100 ms");
    bridge_can_link_record_tx(&ctx, 100U);

    /* +1, +2, +3 ms -> PACING_WAIT */
    check_cond(bridge_can_link_prepare_tx(&ctx, &frame, 101U) == BRIDGE_CAN_TX_PACING_WAIT,
               "test_tx_pacing", "t=101 ms rinviato");
    check_cond(bridge_can_link_prepare_tx(&ctx, &frame, 102U) == BRIDGE_CAN_TX_PACING_WAIT,
               "test_tx_pacing", "t=102 ms rinviato");
    check_cond(bridge_can_link_prepare_tx(&ctx, &frame, 103U) == BRIDGE_CAN_TX_PACING_WAIT,
               "test_tx_pacing", "t=103 ms rinviato");

    /* Bypass E-Stop 0x12 anche a t=103 ms */
    frame.id = (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID;
    check_cond(bridge_can_link_prepare_tx(&ctx, &frame, 103U) == BRIDGE_CAN_TX_OK,
               "test_tx_pacing", "ESTOP_ESP32 0x12 bypassa pacing 4 ms");

    /* +4 ms (t = 104 ms) su frame normale -> OK */
    frame.id = (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID;
    check_cond(bridge_can_link_prepare_tx(&ctx, &frame, 104U) == BRIDGE_CAN_TX_OK,
               "test_tx_pacing", "t=104 ms (+4 ms) sbloccato");
    bridge_can_link_record_tx(&ctx, 104U);

    bridge_can_link_get_stats(&ctx, &stats);
    check_cond((stats.tx_frames == 2U) && (stats.tx_pacing_deferred == 3U),
               "test_tx_pacing", "contatori tx_frames e tx_pacing_deferred esatti");
}

/* 4. Validazione RX cantools + wrap seq su canali indipendenti */
static void test_rx_channels_and_seq_wrap(void)
{
    bridge_can_link_t ctx;
    uint8_t seq_h7 = 254U;
    uint8_t seq_g4 = 10U;
    uint8_t seq_estop = 0U;
    uint8_t seq_iso = 5U;
    rover_can_frame_t frame = {0};
    bridge_can_stats_t stats = {0};

    bridge_can_link_init(&ctx, BRIDGE_CAN_MODE_NORMAL);

    /* Wrap-around 254 -> 255 -> 0 -> 1 su 0x20 CMD_H7 */
    for (uint8_t k = 0U; k < 4U; k++) {
        struct rover_cmd_h7_t cmd = {0};
        cmd.v_cmd_mms = (int16_t)(150 + (int16_t)k);
        cmd.omega_cmd_mrads = -200;
        cmd.brake_mode = (uint8_t)ROVER_BRAKE_NONE;
        cmd.op_mode = (uint8_t)ROVER_MODE_NORMAL;
        cmd.fsm_state = k;

        frame.id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
        frame.dlc = ROVER_CAN_DLC;
        (void)rover_cmd_h7_pack(frame.data, &cmd, ROVER_CAN_DLC);
        (void)rover_msg_tx_finalize(frame.data, &seq_h7);

        check_cond(bridge_can_link_process_rx(&ctx, &frame, 200U + k) == BRIDGE_CAN_RX_OK,
                   "test_rx_channels", "CMD_H7 wrap 254..1 OK");
    }

    /* 0x21 CMD_G4 */
    {
        struct rover_cmd_g4_t cmd_g4 = {0};
        cmd_g4.v_cmd_mms = 120;
        cmd_g4.op_mode = (uint8_t)ROVER_MODE_DEGRADED_L1;
        frame.id = (uint16_t)ROVER_CMD_G4_FRAME_ID;
        frame.dlc = ROVER_CAN_DLC;
        (void)rover_cmd_g4_pack(frame.data, &cmd_g4, ROVER_CAN_DLC);
        (void)rover_msg_tx_finalize(frame.data, &seq_g4);
        check_cond(bridge_can_link_process_rx(&ctx, &frame, 210U) == BRIDGE_CAN_RX_OK,
                   "test_rx_channels", "CMD_G4 seq indipendente OK");
    }

    /* 0x10 ESTOP_H7 */
    {
        struct rover_estop_h7_t estop = {0};
        estop.reason = 1U;
        estop.source_board = (uint8_t)ROVER_BOARD_H7;
        frame.id = (uint16_t)ROVER_ESTOP_H7_FRAME_ID;
        frame.dlc = ROVER_CAN_DLC;
        (void)rover_estop_h7_pack(frame.data, &estop, ROVER_CAN_DLC);
        (void)rover_msg_tx_finalize(frame.data, &seq_estop);
        check_cond(bridge_can_link_process_rx(&ctx, &frame, 220U) == BRIDGE_CAN_RX_OK,
                   "test_rx_channels", "ESTOP_H7 OK");
    }

    /* 0x19 ISOLATE_G4 */
    {
        struct rover_isolate_g4_t iso = {0};
        iso.target_board = (uint8_t)ROVER_BOARD_H7;
        iso.reason = 2U;
        frame.id = (uint16_t)ROVER_ISOLATE_G4_FRAME_ID;
        frame.dlc = ROVER_CAN_DLC;
        (void)rover_isolate_g4_pack(frame.data, &iso, ROVER_CAN_DLC);
        (void)rover_msg_tx_finalize(frame.data, &seq_iso);
        check_cond(bridge_can_link_process_rx(&ctx, &frame, 230U) == BRIDGE_CAN_RX_OK,
                   "test_rx_channels", "ISOLATE_G4 OK");
    }

    bridge_can_link_get_stats(&ctx, &stats);
    check_cond((stats.rx_frames_ok == 7U) &&
               (stats.last_h7_rx_ms == 220U) &&
               (stats.last_g4_rx_ms == 230U) &&
               stats.has_h7_rx &&
               stats.has_g4_rx,
               "test_rx_channels", "timestamp heartbeat H7/G4 aggiornati");
}

/* 5. Errori RX CRC / SEQ_DUP / SEQ_OLD + recovery */
static void test_rx_crc_seq_errors_and_recovery(void)
{
    bridge_can_link_t ctx;
    rover_can_frame_t frame = {0};
    bridge_can_stats_t stats = {0};
    uint8_t seq = 20U;

    bridge_can_link_init(&ctx, BRIDGE_CAN_MODE_NORMAL);
    frame.id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
    frame.dlc = ROVER_CAN_DLC;

    /* Baseline valida seq = 20 */
    (void)rover_msg_tx_finalize(frame.data, &seq);
    check_cond(bridge_can_link_process_rx(&ctx, &frame, 300U) == BRIDGE_CAN_RX_OK,
               "test_rx_errors", "baseline seq=20 OK");

    /* Bit flip CRC-8 */
    seq = 21U;
    (void)rover_msg_tx_finalize(frame.data, &seq);
    frame.data[ROVER_MSG_CRC_INDEX] = (uint8_t)(frame.data[ROVER_MSG_CRC_INDEX] ^ 0x01U);
    check_cond(bridge_can_link_process_rx(&ctx, &frame, 305U) == BRIDGE_CAN_RX_ERR_CRC,
               "test_rx_errors", "rilevato errore CRC-8");

    /* seq duplicato (20) */
    seq = 20U;
    (void)rover_msg_tx_finalize(frame.data, &seq);
    check_cond(bridge_can_link_process_rx(&ctx, &frame, 310U) == BRIDGE_CAN_RX_ERR_SEQ_DUP,
               "test_rx_errors", "rilevato seq duplicato");

    /* seq vecchio (19) */
    seq = 19U;
    (void)rover_msg_tx_finalize(frame.data, &seq);
    check_cond(bridge_can_link_process_rx(&ctx, &frame, 315U) == BRIDGE_CAN_RX_ERR_SEQ_OLD,
               "test_rx_errors", "rilevato seq vecchio");

    /* Recovery con seq = 21 */
    seq = 21U;
    (void)rover_msg_tx_finalize(frame.data, &seq);
    check_cond(bridge_can_link_process_rx(&ctx, &frame, 320U) == BRIDGE_CAN_RX_OK,
               "test_rx_errors", "recovery valido con seq=21");

    bridge_can_link_get_stats(&ctx, &stats);
    check_cond((stats.rx_frames_ok == 2U) &&
               (stats.rx_err_crc == 1U) &&
               (stats.rx_err_seq_dup == 1U) &&
               (stats.rx_err_seq_old == 1U) &&
               (stats.last_h7_rx_ms == 320U),
               "test_rx_errors", "heartbeat invariato sugli errori e aggiornato al recovery");
}

/* 6. Liveness H7 (150 ms) e G4 (200 ms) */
static void test_board_liveness(void)
{
    bridge_can_link_t ctx;
    rover_can_frame_t frame = {0};
    uint8_t seq_h7 = 0U;
    uint8_t seq_g4 = 0U;

    bridge_can_link_init(&ctx, BRIDGE_CAN_MODE_NORMAL);

    check_cond((!bridge_can_link_is_board_alive(&ctx, ROVER_BOARD_H7, 100U, ROVER_TIMEOUT_ESP32_FAILOVER_MS)) &&
               (!bridge_can_link_is_board_alive(&ctx, ROVER_BOARD_G4, 100U, ROVER_TIMEOUT_ESP32_STOP_MS)) &&
               (!bridge_can_link_is_board_alive(&ctx, ROVER_BOARD_G0, 100U, 250U)),
               "test_board_liveness", "non vive prima del primo frame e board non gestita false");

    frame.id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
    frame.dlc = ROVER_CAN_DLC;
    (void)rover_msg_tx_finalize(frame.data, &seq_h7);
    (void)bridge_can_link_process_rx(&ctx, &frame, 1000U);

    frame.id = (uint16_t)ROVER_CMD_G4_FRAME_ID;
    (void)rover_msg_tx_finalize(frame.data, &seq_g4);
    (void)bridge_can_link_process_rx(&ctx, &frame, 1000U);

    check_cond(bridge_can_link_is_board_alive(&ctx, ROVER_BOARD_H7, 1149U, ROVER_TIMEOUT_ESP32_FAILOVER_MS) &&
               (!bridge_can_link_is_board_alive(&ctx, ROVER_BOARD_H7, 1150U, ROVER_TIMEOUT_ESP32_FAILOVER_MS)) &&
               (!bridge_can_link_is_board_alive(&ctx, ROVER_BOARD_H7, 1200U, ROVER_TIMEOUT_ESP32_FAILOVER_MS)) &&
               (!bridge_can_link_is_board_alive(&ctx, ROVER_BOARD_H7, 900U, ROVER_TIMEOUT_ESP32_FAILOVER_MS)),
               "test_board_liveness", "H7 failover boundary 149/150/200 ms e wrap clock");

    check_cond(bridge_can_link_is_board_alive(&ctx, ROVER_BOARD_G4, 1199U, ROVER_TIMEOUT_ESP32_STOP_MS) &&
               (!bridge_can_link_is_board_alive(&ctx, ROVER_BOARD_G4, 1200U, ROVER_TIMEOUT_ESP32_STOP_MS)) &&
               (!bridge_can_link_is_board_alive(&ctx, ROVER_BOARD_G4, 1250U, ROVER_TIMEOUT_ESP32_STOP_MS)),
               "test_board_liveness", "G4 dual-stop boundary 199/200/250 ms");
}

/* 7. Reset statistiche preservando la modalita */
static void test_reset_stats_preserves_mode(void)
{
    bridge_can_link_t ctx;
    rover_can_frame_t frame = {0};
    bridge_can_stats_t stats = {0};
    uint8_t seq = 1U;

    bridge_can_link_init(&ctx, BRIDGE_CAN_MODE_LOOPBACK);
    frame.id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
    frame.dlc = ROVER_CAN_DLC;
    (void)rover_msg_tx_finalize(frame.data, &seq);
    (void)bridge_can_link_prepare_tx(&ctx, &frame, 500U);
    bridge_can_link_record_tx(&ctx, 500U);
    (void)bridge_can_link_process_rx(&ctx, &frame, 501U);

    bridge_can_link_reset_stats(&ctx);
    bridge_can_link_get_stats(&ctx, &stats);

    check_cond((ctx.mode == BRIDGE_CAN_MODE_LOOPBACK) &&
               (!ctx.has_tx) &&
               (ctx.last_tx_ms == 0U) &&
               (stats.tx_frames == 0U) &&
               (stats.rx_frames_ok == 0U) &&
               (!stats.has_h7_rx) &&
               (!bridge_can_link_is_board_alive(&ctx, ROVER_BOARD_H7, 510U, ROVER_TIMEOUT_ESP32_FAILOVER_MS)),
               "test_reset_stats_preserves_mode", "contatori e pacing azzerati, mode LOOPBACK preservato");
}

/* 8. Wraparound uint32_t su pacing TX e liveness H7/G4 */
static void test_tick_wraparound_rollover_safe(void)
{
    bridge_can_link_t ctx;
    rover_can_frame_t frame = {0};
    uint8_t seq_tx = 0U;
    uint8_t seq_rx = 0U;

    bridge_can_link_init(&ctx, BRIDGE_CAN_MODE_NORMAL);

    frame.id = (uint16_t)ROVER_ESP32_STATUS_FRAME_ID;
    frame.dlc = ROVER_CAN_DLC;
    (void)rover_msg_tx_finalize(frame.data, &seq_tx);
    check_cond(bridge_can_link_prepare_tx(&ctx, &frame, 0xFFFFFFFEU) == BRIDGE_CAN_TX_OK,
               "test_wraparound", "TX pre-wrap OK");
    bridge_can_link_record_tx(&ctx, 0xFFFFFFFEU);

    check_cond(bridge_can_link_prepare_tx(&ctx, &frame, 0x00000001U) == BRIDGE_CAN_TX_PACING_WAIT,
               "test_wraparound", "pacing attivo a +3 ms attraverso wraparound");
    check_cond(bridge_can_link_prepare_tx(&ctx, &frame, 0x00000002U) == BRIDGE_CAN_TX_OK,
               "test_wraparound", "pacing sbloccato a +4 ms attraverso wraparound");

    frame.id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
    (void)rover_msg_tx_finalize(frame.data, &seq_rx);
    (void)bridge_can_link_process_rx(&ctx, &frame, 0xFFFFFF9CU);
    check_cond(bridge_can_link_is_board_alive(&ctx, ROVER_BOARD_H7, 0x00000031U, ROVER_TIMEOUT_ESP32_FAILOVER_MS) &&
               (!bridge_can_link_is_board_alive(&ctx, ROVER_BOARD_H7, 0x00000032U, ROVER_TIMEOUT_ESP32_FAILOVER_MS)),
               "test_wraparound", "liveness H7 rollover-safe al bordo 149/150 ms");
}

int main(void)
{
    test_init_and_null_safety();
    test_id_matrix_other_nodes_and_dlc();
    test_tx_pacing_and_estop_bypass();
    test_rx_channels_and_seq_wrap();
    test_rx_crc_seq_errors_and_recovery();
    test_board_liveness();
    test_reset_stats_preserves_mode();
    test_tick_wraparound_rollover_safe();

    printf("\nRisultato unit test esp32_can: %u/%u PASS, %u FAIL\n",
           (unsigned int)(g_tests_run - g_tests_failed),
           (unsigned int)g_tests_run,
           (unsigned int)g_tests_failed);

    return (g_tests_failed == 0U) ? 0 : 1;
}
