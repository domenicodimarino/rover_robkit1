/**
 * @file test_rover_common.c
 * @brief Unit test host per rover.dbc (cantools), CRC-8, sequence counter e cornice UART.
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

/* Test 1: round-trip cantools + wrapper TX/RX su CMD_H7 (con numeri negativi) */
static void test_cmd_h7_roundtrip(void)
{
    struct rover_cmd_h7_t tx_msg;
    struct rover_cmd_h7_t rx_msg;
    uint8_t raw[ROVER_CAN_DLC];
    uint8_t tx_seq = 0U;
    rover_seq_rx_t rx_ctx;
    int pack_len;
    int unpack_rc;
    rover_msg_status_t st;

    (void)rover_cmd_h7_init(&tx_msg);
    (void)rover_cmd_h7_init(&rx_msg);
    rover_seq_rx_init(&rx_ctx);

    tx_msg.v_cmd_mms = -100;
    tx_msg.omega_cmd_mrads = 1500;
    tx_msg.brake_mode = (uint8_t)ROVER_BRAKE_SMOOTH;
    tx_msg.op_mode = (uint8_t)ROVER_MODE_DEGRADED_L2;
    tx_msg.fsm_state = 7U;

    pack_len = rover_cmd_h7_pack(raw, &tx_msg, sizeof(raw));
    check_cond(pack_len == (int)ROVER_CAN_DLC, "test_cmd_h7_roundtrip", "pack == 8 byte");

    st = rover_msg_tx_finalize(raw, &tx_seq);
    check_cond((st == ROVER_MSG_OK) && (tx_seq == 1U), "test_cmd_h7_roundtrip", "tx_finalize ok e seq++");

    st = rover_msg_rx_validate(raw, &rx_ctx);
    check_cond(st == ROVER_MSG_OK, "test_cmd_h7_roundtrip", "rx_validate ok");

    unpack_rc = rover_cmd_h7_unpack(&rx_msg, raw, sizeof(raw));
    check_cond((unpack_rc == 0) &&
               (rx_msg.v_cmd_mms == -100) &&
               (rx_msg.omega_cmd_mrads == 1500) &&
               (rx_msg.brake_mode == (uint8_t)ROVER_BRAKE_SMOOTH) &&
               (rx_msg.op_mode == (uint8_t)ROVER_MODE_DEGRADED_L2) &&
               (rx_msg.fsm_state == 7U) &&
               (rx_msg.seq == 0U),
               "test_cmd_h7_roundtrip", "tutti i campi decodificati identici");
}

/* Test 2: round-trip su telemetria G0 (wheel state, IMU diag, odometry) ed ESP32 status */
static void test_g0_and_esp32_messages(void)
{
    uint8_t raw[ROVER_CAN_DLC];
    uint8_t tx_seq = 10U;
    rover_seq_rx_t rx_ctx;
    struct rover_g0_imu_diag_t imu_tx;
    struct rover_g0_imu_diag_t imu_rx;
    struct rover_g0_odometry_t odom_tx;
    struct rover_g0_odometry_t odom_rx;
    struct rover_esp32_status_t esp_tx;
    struct rover_esp32_status_t esp_rx;

    rover_seq_rx_init(&rx_ctx);

    (void)rover_g0_imu_diag_init(&imu_tx);
    imu_tx.g0_accel_x_mg = -980;
    imu_tx.g0_yaw_rate_mrads = 1234;
    imu_tx.g0_rail_mv = 5980U;
    (void)rover_g0_imu_diag_pack(raw, &imu_tx, sizeof(raw));
    (void)rover_msg_tx_finalize(raw, &tx_seq);
    check_cond(rover_msg_rx_validate(raw, &rx_ctx) == ROVER_MSG_OK, "test_g0_imu_diag", "validazione OK");
    (void)rover_g0_imu_diag_unpack(&imu_rx, raw, sizeof(raw));
    check_cond((imu_rx.g0_accel_x_mg == -980) &&
               (imu_rx.g0_yaw_rate_mrads == 1234) &&
               (imu_rx.g0_rail_mv == 5980U),
               "test_g0_imu_diag", "campi IMU + rail 6V corretti");

    (void)rover_g0_odometry_init(&odom_tx);
    odom_tx.odom_x_mm = 2000;
    odom_tx.odom_y_mm = -45;
    odom_tx.odom_theta_mrad = -3141;
    (void)rover_g0_odometry_pack(raw, &odom_tx, sizeof(raw));
    (void)rover_msg_tx_finalize(raw, &tx_seq);
    check_cond(rover_msg_rx_validate(raw, &rx_ctx) == ROVER_MSG_OK, "test_g0_odometry", "validazione OK");
    (void)rover_g0_odometry_unpack(&odom_rx, raw, sizeof(raw));
    check_cond((odom_rx.odom_x_mm == 2000) &&
               (odom_rx.odom_y_mm == -45) &&
               (odom_rx.odom_theta_mrad == -3141),
               "test_g0_odometry", "campi odometria corretti");

    (void)rover_esp32_status_init(&esp_tx);
    esp_tx.active_master = (uint8_t)ROVER_MASTER_G4;
    esp_tx.isolated_mask = ROVER_ISOLATED_H7_BIT;
    esp_tx.can_err_cnt = 2U;
    esp_tx.uart_err_cnt = 1U;
    esp_tx.esp32_fault_flags = 0x0004U;
    (void)rover_esp32_status_pack(raw, &esp_tx, sizeof(raw));
    (void)rover_msg_tx_finalize(raw, &tx_seq);
    check_cond(rover_msg_rx_validate(raw, &rx_ctx) == ROVER_MSG_OK, "test_esp32_status", "validazione OK");
    (void)rover_esp32_status_unpack(&esp_rx, raw, sizeof(raw));
    check_cond((esp_rx.active_master == (uint8_t)ROVER_MASTER_G4) &&
               (esp_rx.isolated_mask == ROVER_ISOLATED_H7_BIT) &&
               (esp_rx.esp32_fault_flags == 0x0004U),
               "test_esp32_status", "stato arbitro ESP32 corretto");
}

/* Test 3: rilevazione corruzione CRC-8 su singolo bit */
static void test_crc_corruption_detected(void)
{
    uint8_t raw[ROVER_CAN_DLC] = {0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U, 0U, 0U};
    uint8_t tx_seq = 5U;
    rover_seq_rx_t rx_ctx;
    rover_msg_status_t st;

    rover_seq_rx_init(&rx_ctx);
    (void)rover_msg_tx_finalize(raw, &tx_seq);

    /* Flip di un singolo bit nel payload */
    raw[2] ^= 0x04U;
    st = rover_msg_rx_validate(raw, &rx_ctx);
    check_cond((st == ROVER_MSG_ERR_CRC) && (!rx_ctx.initialized),
               "test_crc_corruption", "bit flip scartato e rx_ctx non contaminato");
}

/* Test 4: duplicati, frame vecchi e wrap-around 254 -> 255 -> 0 -> 1 */
static void test_sequence_counter_rules(void)
{
    uint8_t raw[ROVER_CAN_DLC] = {1U, 2U, 3U, 4U, 5U, 6U, 0U, 0U};
    uint8_t old_frame[ROVER_CAN_DLC];
    uint8_t tx_seq = 254U;
    rover_seq_rx_t rx_ctx;

    rover_seq_rx_init(&rx_ctx);

    /* seq = 254 (primo pacchetto) */
    (void)rover_msg_tx_finalize(raw, &tx_seq);
    (void)memcpy(old_frame, raw, sizeof(old_frame));
    check_cond(rover_msg_rx_validate(raw, &rx_ctx) == ROVER_MSG_OK,
               "test_seq_rules", "primo frame seq=254 accettato");

    /* Duplicato seq = 254 */
    check_cond(rover_msg_rx_validate(raw, &rx_ctx) == ROVER_MSG_ERR_SEQ_DUP,
               "test_seq_rules", "duplicato seq=254 scartato");

    /* seq = 255 -> 0 -> 1 (wrap-around) */
    (void)rover_msg_tx_finalize(raw, &tx_seq); /* 255 */
    check_cond(rover_msg_rx_validate(raw, &rx_ctx) == ROVER_MSG_OK,
               "test_seq_rules", "seq=255 accettato");

    (void)rover_msg_tx_finalize(raw, &tx_seq); /* 0 */
    check_cond(rover_msg_rx_validate(raw, &rx_ctx) == ROVER_MSG_OK,
               "test_seq_rules", "wrap seq=0 accettato");

    (void)rover_msg_tx_finalize(raw, &tx_seq); /* 1 */
    check_cond(rover_msg_rx_validate(raw, &rx_ctx) == ROVER_MSG_OK,
               "test_seq_rules", "post-wrap seq=1 accettato");

    /* Frame vecchio (seq=254 quando last_seq=1) */
    check_cond(rover_msg_rx_validate(old_frame, &rx_ctx) == ROVER_MSG_ERR_SEQ_OLD,
               "test_seq_rules", "frame vecchio seq=254 scartato");
}

/* Test 5: cornice UART (encode/decode, rumore prima di SOF, 0xAA 0xAA 0x55, CRC errato) */
static void test_uart_framing_and_resync(void)
{
    rover_can_frame_t tx_frame;
    rover_can_frame_t rx_frame;
    uint8_t wire[ROVER_UART_FRAME_LEN];
    uint8_t bad_wire[ROVER_UART_FRAME_LEN];
    uint8_t tx_seq = 42U;
    rover_uart_parser_t parser;
    bool ready = false;
    uint8_t i;

    tx_frame.id = ROVER_G0_WHEEL_STATE_FRAME_ID;
    tx_frame.dlc = ROVER_CAN_DLC;
    tx_frame.data[0] = 0xFAU;
    tx_frame.data[1] = 0x00U;
    tx_frame.data[2] = 0xFAU;
    tx_frame.data[3] = 0x00U;
    tx_frame.data[4] = 0x01U;
    tx_frame.data[5] = 0x00U;
    (void)rover_msg_tx_finalize(tx_frame.data, &tx_seq);

    check_cond(rover_uart_encode(&tx_frame, wire) == ROVER_MSG_OK,
               "test_uart_framing", "uart_encode OK");

    rover_uart_parser_init(&parser);

    /* Inietta rumore + doppio SOF0 (0xAA 0xAA 0x55...) */
    (void)rover_uart_parser_feed(&parser, 0x12U, &rx_frame);
    (void)rover_uart_parser_feed(&parser, 0xFFU, &rx_frame);
    (void)rover_uart_parser_feed(&parser, ROVER_UART_SOF0, &rx_frame);

    for (i = 0U; i < ROVER_UART_FRAME_LEN; i++) {
        ready = rover_uart_parser_feed(&parser, wire[i], &rx_frame);
    }

    check_cond(ready &&
               (rx_frame.id == tx_frame.id) &&
               (rx_frame.dlc == ROVER_CAN_DLC) &&
               (memcmp(rx_frame.data, tx_frame.data, ROVER_CAN_DLC) == 0),
               "test_uart_framing", "resync dopo rumore + doppio 0xAA riuscito");

    /* Frame UART con CRC corrotto deve essere scartato */
    (void)memcpy(bad_wire, wire, sizeof(bad_wire));
    bad_wire[ROVER_UART_FRAME_LEN - 1U] ^= 0x01U;
    ready = false;
    for (i = 0U; i < ROVER_UART_FRAME_LEN; i++) {
        if (rover_uart_parser_feed(&parser, bad_wire[i], &rx_frame)) {
            ready = true;
        }
    }
    check_cond(!ready, "test_uart_framing", "frame UART con CRC corrotto scartato");

    /* Frame valido successivo deve ancora essere agganciato */
    ready = false;
    for (i = 0U; i < ROVER_UART_FRAME_LEN; i++) {
        ready = rover_uart_parser_feed(&parser, wire[i], &rx_frame);
    }
    check_cond(ready && (rx_frame.id == tx_frame.id),
               "test_uart_framing", "riallineamento sul frame valido successivo OK");
}

/* Test 6: difensiva NULL e DLC errato */
static void test_defensive_errors(void)
{
    rover_can_frame_t bad_frame;
    uint8_t wire[ROVER_UART_FRAME_LEN];
    uint8_t seq = 0U;

    bad_frame.id = ROVER_CMD_H7_FRAME_ID;
    bad_frame.dlc = 4U;

    check_cond(rover_msg_tx_finalize(NULL, &seq) == ROVER_MSG_ERR_NULL,
               "test_defensive", "tx_finalize NULL protetto");
    check_cond(rover_msg_rx_validate(NULL, NULL) == ROVER_MSG_ERR_NULL,
               "test_defensive", "rx_validate NULL protetto");
    check_cond(rover_uart_encode(&bad_frame, wire) == ROVER_MSG_ERR_LEN,
               "test_defensive", "uart_encode DLC != 8 rifiutato");
}

/* Test 7: round-trip ESP32_JOYSTICK (0x3A) */
static void test_esp32_joystick_roundtrip(void)
{
    uint8_t raw[ROVER_CAN_DLC];
    uint8_t tx_seq = 5U;
    rover_seq_rx_t rx_ctx;
    struct rover_esp32_joystick_t joy_tx;
    struct rover_esp32_joystick_t joy_rx;
    int pack_len;

    rover_seq_rx_init(&rx_ctx);
    (void)rover_esp32_joystick_init(&joy_tx);
    (void)rover_esp32_joystick_init(&joy_rx);

    joy_tx.joy_v_permille = -450;
    joy_tx.joy_w_permille = 820;
    joy_tx.buttons_state = ROVER_JOY_BTN_ACTION_BIT | ROVER_JOY_BTN_REV_COMBO_BIT;
    joy_tx.joy_health = (uint8_t)ROVER_JOY_HEALTH_OK;

    pack_len = rover_esp32_joystick_pack(raw, &joy_tx, sizeof(raw));
    check_cond(pack_len == (int)ROVER_ESP32_JOYSTICK_LENGTH,
               "test_esp32_joystick", "pack == 8 byte");
    check_cond(rover_msg_tx_finalize(raw, &tx_seq) == ROVER_MSG_OK,
               "test_esp32_joystick", "tx_finalize ok");
    check_cond(rover_msg_rx_validate(raw, &rx_ctx) == ROVER_MSG_OK,
               "test_esp32_joystick", "rx_validate ok");
    check_cond(rover_esp32_joystick_unpack(&joy_rx, raw, sizeof(raw)) == 0,
               "test_esp32_joystick", "unpack ok");
    check_cond((joy_rx.joy_v_permille == -450) &&
               (joy_rx.joy_w_permille == 820) &&
               (joy_rx.buttons_state == (uint8_t)(ROVER_JOY_BTN_ACTION_BIT | ROVER_JOY_BTN_REV_COMBO_BIT)) &&
               (joy_rx.joy_health == (uint8_t)ROVER_JOY_HEALTH_OK) &&
               (joy_rx.seq == 5U),
               "test_esp32_joystick", "campi ESP32_JOYSTICK identici");
}

/* Test 8: coerenza costanti timeout G0 (CMD, ALIVE e alias temporaneo WATCHDOG) */
static void test_g0_timeout_constants(void)
{
    check_cond((ROVER_TIMEOUT_G0_CMD_MS == 250U) &&
               (ROVER_TIMEOUT_G0_ALIVE_MS == 250U) &&
               (ROVER_TIMEOUT_G0_WATCHDOG_MS == ROVER_TIMEOUT_G0_CMD_MS) &&
               (ROVER_TIMEOUT_ESP32_STOP_MS < ROVER_TIMEOUT_G0_CMD_MS),
               "test_g0_timeouts", "ROVER_TIMEOUT_G0_CMD_MS/ALIVE_MS/WATCHDOG_MS coerenti");
}

int main(void)
{
    test_cmd_h7_roundtrip();
    test_g0_and_esp32_messages();
    test_crc_corruption_detected();
    test_sequence_counter_rules();
    test_uart_framing_and_resync();
    test_defensive_errors();
    test_esp32_joystick_roundtrip();
    test_g0_timeout_constants();

    printf("\nRisultato: %u/%u test superati.\n",
           g_tests_run - g_tests_failed, g_tests_run);

    return (g_tests_failed == 0U) ? 0 : 1;
}
