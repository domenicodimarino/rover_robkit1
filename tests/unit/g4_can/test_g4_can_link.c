/**
 * @file    test_g4_can_link.c
 * @author  Domenico Di Marino (P4 - ESP32 e Bus CAN)
 * @brief   Unit test host per il layer CAN puro g4_can_link (filtri, pacing 4 ms, seq/CRC, heartbeat).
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

#include "g4_can_link.h"

static uint32_t s_tests_run = 0U;
static uint32_t s_tests_failed = 0U;

#define TEST_ASSERT(cond)                                                       \
    do {                                                                        \
        s_tests_run++;                                                          \
        if (!(cond)) {                                                          \
            s_tests_failed++;                                                   \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);              \
        }                                                                       \
    } while (0)

static rover_can_frame_t make_signed_frame(uint16_t id, uint8_t b0, uint8_t *tx_seq)
{
    rover_can_frame_t frame;

    memset(&frame, 0, sizeof(frame));
    frame.id = id;
    frame.dlc = (uint8_t)ROVER_CAN_DLC;
    frame.data[0] = b0;
    frame.data[1] = 0x11U;
    frame.data[2] = 0x22U;
    frame.data[3] = 0x33U;
    frame.data[4] = 0x44U;
    frame.data[5] = 0x55U;
    (void)rover_msg_tx_finalize(frame.data, tx_seq);
    return frame;
}

static void test_tx_rx_id_filters_normal_and_loopback(void)
{
    const uint16_t normal_tx_ids[] = {
        (uint16_t)ROVER_ESTOP_G4_FRAME_ID,
        (uint16_t)ROVER_ISOLATE_G4_FRAME_ID,
        (uint16_t)ROVER_CMD_G4_FRAME_ID,
        (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID,
        (uint16_t)ROVER_G4_SONAR_TEMP_FRAME_ID,
        (uint16_t)ROVER_G4_HEALTH_FRAME_ID
    };
    const uint16_t normal_rx_ids[] = {
        (uint16_t)ROVER_ESTOP_H7_FRAME_ID,
        (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID,
        (uint16_t)ROVER_ISOLATE_H7_FRAME_ID,
        (uint16_t)ROVER_CMD_H7_FRAME_ID,
        (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID,
        (uint16_t)ROVER_H7_ATTITUDE_TOF_FRAME_ID,
        (uint16_t)ROVER_H7_HEADING_IMU_FRAME_ID,
        (uint16_t)ROVER_H7_HEALTH_FRAME_ID,
        (uint16_t)ROVER_ESP32_JOYSTICK_FRAME_ID,
        (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID,
        (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID,
        (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID,
        (uint16_t)ROVER_ESP32_STATUS_FRAME_ID
    };
    const uint16_t all_ids[] = {
        (uint16_t)ROVER_ESTOP_H7_FRAME_ID,
        (uint16_t)ROVER_ESTOP_G4_FRAME_ID,
        (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID,
        (uint16_t)ROVER_ISOLATE_H7_FRAME_ID,
        (uint16_t)ROVER_ISOLATE_G4_FRAME_ID,
        (uint16_t)ROVER_CMD_H7_FRAME_ID,
        (uint16_t)ROVER_CMD_G4_FRAME_ID,
        (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID,
        (uint16_t)ROVER_H7_ATTITUDE_TOF_FRAME_ID,
        (uint16_t)ROVER_H7_HEADING_IMU_FRAME_ID,
        (uint16_t)ROVER_H7_HEALTH_FRAME_ID,
        (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID,
        (uint16_t)ROVER_G4_SONAR_TEMP_FRAME_ID,
        (uint16_t)ROVER_ESP32_JOYSTICK_FRAME_ID,
        (uint16_t)ROVER_G4_HEALTH_FRAME_ID,
        (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID,
        (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID,
        (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID,
        (uint16_t)ROVER_ESP32_STATUS_FRAME_ID
    };
    size_t i = 0U;

    for (i = 0U; i < (sizeof(normal_tx_ids) / sizeof(normal_tx_ids[0])); i++) {
        TEST_ASSERT(g4_can_link_is_tx_allowed(G4_CAN_MODE_NORMAL, normal_tx_ids[i]));
    }
    /* Post-PR #13: 0x3A e ESP32_JOYSTICK (trasmesso solo da ESP32, ricevuto da G4) */
    TEST_ASSERT(!g4_can_link_is_tx_allowed(G4_CAN_MODE_NORMAL, (uint16_t)ROVER_ESP32_JOYSTICK_FRAME_ID));
    TEST_ASSERT(!g4_can_link_is_tx_allowed(G4_CAN_MODE_NORMAL, (uint16_t)ROVER_CMD_H7_FRAME_ID));
    TEST_ASSERT(!g4_can_link_is_tx_allowed(G4_CAN_MODE_NORMAL, (uint16_t)ROVER_ESP32_STATUS_FRAME_ID));
    TEST_ASSERT(!g4_can_link_is_tx_allowed(G4_CAN_MODE_NORMAL, 0x123U));

    for (i = 0U; i < (sizeof(normal_rx_ids) / sizeof(normal_rx_ids[0])); i++) {
        TEST_ASSERT(g4_can_link_is_rx_allowed(G4_CAN_MODE_NORMAL, normal_rx_ids[i]));
    }
    TEST_ASSERT(!g4_can_link_is_rx_allowed(G4_CAN_MODE_NORMAL, (uint16_t)ROVER_CMD_G4_FRAME_ID));
    TEST_ASSERT(!g4_can_link_is_rx_allowed(G4_CAN_MODE_NORMAL, (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID));
    TEST_ASSERT(!g4_can_link_is_rx_allowed(G4_CAN_MODE_NORMAL, 0x7FFU));

    for (i = 0U; i < (sizeof(all_ids) / sizeof(all_ids[0])); i++) {
        TEST_ASSERT(g4_can_link_is_tx_allowed(G4_CAN_MODE_LOOPBACK, all_ids[i]));
        TEST_ASSERT(g4_can_link_is_rx_allowed(G4_CAN_MODE_LOOPBACK, all_ids[i]));
    }
    TEST_ASSERT(!g4_can_link_is_tx_allowed(G4_CAN_MODE_LOOPBACK, 0x700U));
    TEST_ASSERT(!g4_can_link_is_rx_allowed(G4_CAN_MODE_LOOPBACK, 0x700U));
}

static void test_pacing_estop_bypass_and_stamp(void)
{
    g4_can_link_t link;
    g4_can_stats_t stats;
    rover_can_frame_t frame;
    rover_seq_rx_t rx_ctx;

    g4_can_link_init(&link, G4_CAN_MODE_NORMAL);
    memset(&frame, 0, sizeof(frame));
    frame.id = (uint16_t)ROVER_CMD_G4_FRAME_ID;
    frame.dlc = 7U;

    TEST_ASSERT(g4_can_link_prepare_tx(&link, NULL, 0U) == G4_CAN_TX_ERR_NULL);
    TEST_ASSERT(g4_can_link_prepare_tx(&link, &frame, 0U) == G4_CAN_TX_ERR_LEN);

    frame.dlc = (uint8_t)ROVER_CAN_DLC;
    frame.id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
    TEST_ASSERT(g4_can_link_prepare_tx(&link, &frame, 0U) == G4_CAN_TX_ERR_ID);

    frame.id = (uint16_t)ROVER_ESP32_JOYSTICK_FRAME_ID;
    TEST_ASSERT(g4_can_link_prepare_tx(&link, &frame, 0U) == G4_CAN_TX_ERR_ID);

    frame.id = (uint16_t)ROVER_CMD_G4_FRAME_ID;
    TEST_ASSERT(g4_can_link_prepare_tx(&link, &frame, 100U) == G4_CAN_TX_OK);
    TEST_ASSERT(g4_can_link_stamp_tx(&link, &frame));
    g4_can_link_record_tx(&link, 100U);

    rover_seq_rx_init(&rx_ctx);
    TEST_ASSERT(rover_msg_rx_validate(frame.data, &rx_ctx) == ROVER_MSG_OK);

    /* Entro 4 ms va differito e NON deve incrementare tx_seq */
    TEST_ASSERT(g4_can_link_prepare_tx(&link, &frame, 101U) == G4_CAN_TX_PACING_WAIT);
    TEST_ASSERT(g4_can_link_prepare_tx(&link, &frame, 103U) == G4_CAN_TX_PACING_WAIT);
    TEST_ASSERT(g4_can_link_prepare_tx(&link, &frame, 104U) == G4_CAN_TX_OK);
    TEST_ASSERT(g4_can_link_stamp_tx(&link, &frame));
    TEST_ASSERT(frame.data[ROVER_MSG_SEQ_INDEX] == 1U);
    TEST_ASSERT(rover_msg_rx_validate(frame.data, &rx_ctx) == ROVER_MSG_OK);
    g4_can_link_record_tx(&link, 104U);

    /* Wrap-around uint32_t */
    g4_can_link_record_tx(&link, 0xFFFFFFFEU);
    TEST_ASSERT(g4_can_link_prepare_tx(&link, &frame, 1U) == G4_CAN_TX_PACING_WAIT);
    TEST_ASSERT(g4_can_link_prepare_tx(&link, &frame, 2U) == G4_CAN_TX_OK);

    /* E-Stop G4 (0x11) salta il pacing anche a delta 0 ms */
    frame.id = (uint16_t)ROVER_ESTOP_G4_FRAME_ID;
    TEST_ASSERT(g4_can_link_is_estop_id((uint16_t)ROVER_ESTOP_H7_FRAME_ID));
    TEST_ASSERT(g4_can_link_is_estop_id((uint16_t)ROVER_ESTOP_G4_FRAME_ID));
    TEST_ASSERT(g4_can_link_is_estop_id((uint16_t)ROVER_ESTOP_ESP32_FRAME_ID));
    TEST_ASSERT(!g4_can_link_is_estop_id((uint16_t)ROVER_CMD_G4_FRAME_ID));
    TEST_ASSERT(g4_can_link_prepare_tx(&link, &frame, 2U) == G4_CAN_TX_OK);

    g4_can_link_get_stats(&link, &stats);
    TEST_ASSERT(stats.tx_frames == 3U);
    TEST_ASSERT(stats.tx_pacing_deferred == 3U);
    TEST_ASSERT(stats.tx_err_invalid == 3U);
}

static void test_rx_validation_and_per_id_sequence(void)
{
    g4_can_link_t link;
    g4_can_stats_t stats;
    uint8_t seq_h7_cmd = 0U;
    uint8_t seq_g0_wheel = 0U;
    rover_can_frame_t f_cmd;
    rover_can_frame_t f_wheel;
    rover_can_frame_t f_bad;

    g4_can_link_init(&link, G4_CAN_MODE_NORMAL);

    TEST_ASSERT(g4_can_link_process_rx(&link, NULL, 10U) == G4_CAN_RX_ERR_NULL);

    f_cmd = make_signed_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, 1U, &seq_h7_cmd);
    TEST_ASSERT(g4_can_link_process_rx(&link, &f_cmd, 10U) == G4_CAN_RX_OK);

    /* Canale diverso (0x40 G0_WHEEL_STATE) riparte da seq=0 senza collisioni */
    f_wheel = make_signed_frame((uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID, 2U, &seq_g0_wheel);
    TEST_ASSERT(g4_can_link_process_rx(&link, &f_wheel, 12U) == G4_CAN_RX_OK);

    /* Duplicato */
    TEST_ASSERT(g4_can_link_process_rx(&link, &f_cmd, 14U) == G4_CAN_RX_ERR_SEQ_DUP);

    /* DLC errato */
    f_bad = f_cmd;
    f_bad.dlc = 4U;
    TEST_ASSERT(g4_can_link_process_rx(&link, &f_bad, 15U) == G4_CAN_RX_ERR_LEN);

    /* ID non ammesso in RX */
    f_bad = f_cmd;
    f_bad.id = (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID;
    TEST_ASSERT(g4_can_link_process_rx(&link, &f_bad, 16U) == G4_CAN_RX_ERR_ID);

    /* CRC corrotto */
    f_bad = make_signed_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, 3U, &seq_h7_cmd);
    f_bad.data[ROVER_MSG_CRC_INDEX] ^= 0xFFU;
    TEST_ASSERT(g4_can_link_process_rx(&link, &f_bad, 18U) == G4_CAN_RX_ERR_CRC);

    /* Avanziamo seq su CMD_H7 fino a 255 -> 0 (wrap uint8_t) */
    while (seq_h7_cmd != 255U) {
        f_cmd = make_signed_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, 4U, &seq_h7_cmd);
        TEST_ASSERT(g4_can_link_process_rx(&link, &f_cmd, 20U) == G4_CAN_RX_OK);
    }
    f_cmd = make_signed_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, 5U, &seq_h7_cmd); /* seq = 255 */
    TEST_ASSERT(g4_can_link_process_rx(&link, &f_cmd, 21U) == G4_CAN_RX_OK);
    f_cmd = make_signed_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, 6U, &seq_h7_cmd); /* seq = 0 */
    TEST_ASSERT(g4_can_link_process_rx(&link, &f_cmd, 22U) == G4_CAN_RX_OK);

    /* Vecchio frame rispetto a seq=0 */
    {
        uint8_t old_seq = 250U;
        f_bad = make_signed_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, 7U, &old_seq);
        TEST_ASSERT(g4_can_link_process_rx(&link, &f_bad, 23U) == G4_CAN_RX_ERR_SEQ_OLD);
    }

    g4_can_link_get_stats(&link, &stats);
    TEST_ASSERT(stats.rx_err_seq_dup == 1U);
    TEST_ASSERT(stats.rx_err_len == 1U);
    TEST_ASSERT(stats.rx_err_id == 1U);
    TEST_ASSERT(stats.rx_err_crc == 1U);
    TEST_ASSERT(stats.rx_err_seq_old == 1U);
}

static void test_heartbeat_liveness_and_reset(void)
{
    g4_can_link_t link;
    g4_can_stats_t stats;
    uint8_t seq_h7 = 0U;
    uint8_t seq_esp = 0U;
    rover_can_frame_t f_h7;
    rover_can_frame_t f_esp;

    g4_can_link_init(&link, G4_CAN_MODE_NORMAL);

    TEST_ASSERT(!g4_can_link_is_board_alive(&link, ROVER_BOARD_H7, 100U, 100U));
    TEST_ASSERT(!g4_can_link_is_board_alive(&link, ROVER_BOARD_ESP32, 100U, 100U));

    f_h7 = make_signed_frame((uint16_t)ROVER_H7_TOF_DIST_FRAME_ID, 10U, &seq_h7);
    f_esp = make_signed_frame((uint16_t)ROVER_ESP32_JOYSTICK_FRAME_ID, 20U, &seq_esp);

    TEST_ASSERT(g4_can_link_process_rx(&link, &f_h7, 1000U) == G4_CAN_RX_OK);
    TEST_ASSERT(g4_can_link_process_rx(&link, &f_esp, 1020U) == G4_CAN_RX_OK);

    TEST_ASSERT(g4_can_link_is_board_alive(&link, ROVER_BOARD_H7, 1100U, ROVER_TIMEOUT_BOARD_MS));
    TEST_ASSERT(!g4_can_link_is_board_alive(&link, ROVER_BOARD_H7, 1101U, ROVER_TIMEOUT_BOARD_MS));
    TEST_ASSERT(g4_can_link_is_board_alive(&link, ROVER_BOARD_ESP32, 1120U, ROVER_TIMEOUT_BOARD_MS));
    TEST_ASSERT(!g4_can_link_is_board_alive(&link, ROVER_BOARD_ESP32, 1121U, ROVER_TIMEOUT_BOARD_MS));
    TEST_ASSERT(!g4_can_link_is_board_alive(&link, ROVER_BOARD_G4, 1050U, 100U));
    TEST_ASSERT(!g4_can_link_is_board_alive(&link, ROVER_BOARD_H7, 1000U, 0U));

    /* Wrap-around tick uint32_t */
    f_h7 = make_signed_frame((uint16_t)ROVER_H7_TOF_DIST_FRAME_ID, 11U, &seq_h7);
    TEST_ASSERT(g4_can_link_process_rx(&link, &f_h7, 0xFFFFFFF0U) == G4_CAN_RX_OK);
    TEST_ASSERT(g4_can_link_is_board_alive(&link, ROVER_BOARD_H7, 0x00000010U, ROVER_TIMEOUT_BOARD_MS));

    g4_can_link_reset_stats(&link);
    g4_can_link_get_stats(&link, &stats);
    TEST_ASSERT(stats.tx_frames == 0U);
    TEST_ASSERT(stats.rx_frames_ok == 0U);
    TEST_ASSERT(!stats.has_h7_rx);
    TEST_ASSERT(!stats.has_esp32_rx);
    TEST_ASSERT(!g4_can_link_is_board_alive(&link, ROVER_BOARD_H7, 0x00000010U, ROVER_TIMEOUT_BOARD_MS));
}

int main(void)
{
    test_tx_rx_id_filters_normal_and_loopback();
    test_pacing_estop_bypass_and_stamp();
    test_rx_validation_and_per_id_sequence();
    test_heartbeat_liveness_and_reset();

    printf("G4 CAN link unit tests: %u/%u passed, %u failed\n",
           (unsigned int)(s_tests_run - s_tests_failed),
           (unsigned int)s_tests_run,
           (unsigned int)s_tests_failed);

    return (s_tests_failed == 0U) ? 0 : 1;
}
