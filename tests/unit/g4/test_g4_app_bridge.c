/**
 * @file    test_g4_app_bridge.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Unit test host e integrazione chiusa per g4_app_bridge + g4_supervisor.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "g4_app_bridge.h"

static uint32_t g_tests_run = 0U;
static uint32_t g_tests_failed = 0U;

#define EXPECT_TRUE(cond, msg)                                                      \
    do {                                                                            \
        g_tests_run++;                                                              \
        if (!(cond)) {                                                              \
            (void)fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (msg)); \
            g_tests_failed++;                                                       \
        }                                                                           \
    } while (0)

#define EXPECT_EQ_INT(got, exp, msg)                                                \
    do {                                                                            \
        long g_val_ = (long)(got);                                                  \
        long e_val_ = (long)(exp);                                                  \
        g_tests_run++;                                                              \
        if (g_val_ != e_val_) {                                                     \
            (void)fprintf(stderr, "[FAIL] %s:%d: %s (got=%ld exp=%ld)\n",           \
                          __FILE__, __LINE__, (msg), g_val_, e_val_);               \
            g_tests_failed++;                                                       \
        }                                                                           \
    } while (0)

static void reset_supervisor(void)
{
    (void)memset(&g4_supervisor_DW, 0, sizeof(g4_supervisor_DW));
    (void)memset(&g4_supervisor_U, 0, sizeof(g4_supervisor_U));
    (void)memset(&g4_supervisor_Y, 0, sizeof(g4_supervisor_Y));
    g4_supervisor_initialize();
}

static void make_cmd_h7(rover_can_frame_t *f, int16_t v, int16_t w, uint8_t fsm, uint8_t *seq)
{
    struct rover_cmd_h7_t m;
    (void)memset(&m, 0, sizeof(m));
    (void)memset(f, 0, sizeof(*f));
    m.v_cmd_mms = v;
    m.omega_cmd_mrads = w;
    m.brake_mode = 0U;
    m.op_mode = 1U;
    m.fsm_state = fsm;
    f->id = ROVER_CMD_H7_FRAME_ID;
    f->dlc = ROVER_CAN_DLC;
    (void)rover_cmd_h7_pack(f->data, &m, ROVER_CAN_DLC);
    (void)rover_msg_tx_finalize(f->data, seq);
}

static void make_tof_dist(rover_can_frame_t *f, uint16_t front_mm, uint8_t *seq)
{
    struct rover_h7_tof_dist_t m;
    (void)memset(&m, 0, sizeof(m));
    (void)memset(f, 0, sizeof(*f));
    m.tof_front_mm = front_mm;
    m.tof_left_mm = front_mm;
    m.tof_right_mm = front_mm;
    f->id = ROVER_H7_TOF_DIST_FRAME_ID;
    f->dlc = ROVER_CAN_DLC;
    (void)rover_h7_tof_dist_pack(f->data, &m, ROVER_CAN_DLC);
    (void)rover_msg_tx_finalize(f->data, seq);
}

static void make_att_tof(rover_can_frame_t *f, int16_t pitch_cdeg, uint8_t tof_flags, uint8_t imu_st, uint8_t *seq)
{
    struct rover_h7_attitude_tof_t m;
    (void)memset(&m, 0, sizeof(m));
    (void)memset(f, 0, sizeof(*f));
    m.pitch_cdeg = pitch_cdeg;
    m.roll_cdeg = 0;
    m.tof_flags = tof_flags;
    m.imu_status = imu_st;
    f->id = ROVER_H7_ATTITUDE_TOF_FRAME_ID;
    f->dlc = ROVER_CAN_DLC;
    (void)rover_h7_attitude_tof_pack(f->data, &m, ROVER_CAN_DLC);
    (void)rover_msg_tx_finalize(f->data, seq);
}

static void make_joy(rover_can_frame_t *f, int16_t v_pm, int16_t w_pm, uint8_t btns, uint8_t health, uint8_t *seq)
{
    struct rover_esp32_joystick_t m;
    (void)memset(&m, 0, sizeof(m));
    (void)memset(f, 0, sizeof(*f));
    m.joy_v_permille = v_pm;
    m.joy_w_permille = w_pm;
    m.buttons_state = btns;
    m.joy_health = health;
    f->id = ROVER_ESP32_JOYSTICK_FRAME_ID;
    f->dlc = ROVER_CAN_DLC;
    (void)rover_esp32_joystick_pack(f->data, &m, ROVER_CAN_DLC);
    (void)rover_msg_tx_finalize(f->data, seq);
}

static void make_g0_wheel(rover_can_frame_t *f, int16_t vl, int16_t vr, uint8_t faults, uint8_t *seq)
{
    struct rover_g0_wheel_state_t m;
    (void)memset(&m, 0, sizeof(m));
    (void)memset(f, 0, sizeof(*f));
    m.v_left_mms = vl;
    m.v_right_mms = vr;
    m.g0_status_flags = 1U;
    m.g0_fault_flags = faults;
    f->id = ROVER_G0_WHEEL_STATE_FRAME_ID;
    f->dlc = ROVER_CAN_DLC;
    (void)rover_g0_wheel_state_pack(f->data, &m, ROVER_CAN_DLC);
    (void)rover_msg_tx_finalize(f->data, seq);
}

static void feed_nominal_can(g4_app_bridge_t *b,
                             uint32_t t_ms,
                             int16_t joy_v,
                             int16_t joy_w,
                             uint8_t g0_faults,
                             uint8_t *s_cmd,
                             uint8_t *s_tof,
                             uint8_t *s_att,
                             uint8_t *s_joy,
                             uint8_t *s_g0)
{
    rover_can_frame_t f;
    make_cmd_h7(&f, 0, 0, 1U, s_cmd);
    EXPECT_EQ_INT(g4_app_bridge_on_can_rx(b, &f, t_ms), G4_CAN_RX_OK, "CAN RX CMD_H7");
    make_tof_dist(&f, 1500U, s_tof);
    EXPECT_EQ_INT(g4_app_bridge_on_can_rx(b, &f, t_ms), G4_CAN_RX_OK, "CAN RX H7_TOF_DIST");
    make_att_tof(&f, 0, 1U, 0U, s_att);
    EXPECT_EQ_INT(g4_app_bridge_on_can_rx(b, &f, t_ms), G4_CAN_RX_OK, "CAN RX H7_ATTITUDE_TOF");
    make_joy(&f, joy_v, joy_w, 0U, (uint8_t)ROVER_JOY_HEALTH_OK, s_joy);
    EXPECT_EQ_INT(g4_app_bridge_on_can_rx(b, &f, t_ms), G4_CAN_RX_OK, "CAN RX ESP32_JOYSTICK");
    make_g0_wheel(&f, 0, 0, g0_faults, s_g0);
    EXPECT_EQ_INT(g4_app_bridge_on_can_rx(b, &f, t_ms), G4_CAN_RX_OK, "CAN RX G0_WHEEL_STATE");
}

static void test_defensive_nulls(void)
{
    rover_can_frame_t f;
    ExtU_g4_supervisor_T u;
    ExtY_g4_supervisor_T y;
    g4_app_bridge_t b;

    (void)memset(&f, 0, sizeof(f));
    (void)memset(&u, 0, sizeof(u));
    (void)memset(&y, 0, sizeof(y));

    g4_app_bridge_init(&b, G4_CAN_MODE_NORMAL, G4_UART_MODE_NORMAL);
    g4_app_bridge_init(NULL, G4_CAN_MODE_NORMAL, G4_UART_MODE_NORMAL);
    g4_app_bridge_set_selftest_ok(NULL, true);
    g4_app_bridge_set_local_estop(NULL, true);
    g4_app_bridge_notify_deadline_fault(NULL);
    g4_app_bridge_record_sonar(NULL, G4_SONAR_ID_FRONT, G4_SONAR_READ_VALID, 1000U, false, 0U);
    g4_app_bridge_update_env(NULL, 2048U, 2048U, 930U, 3000U, 10U);

    EXPECT_EQ_INT(g4_app_bridge_on_can_rx(NULL, &f, 0U), G4_CAN_RX_ERR_NULL, "on_can_rx NULL ctx");
    EXPECT_EQ_INT(g4_app_bridge_on_can_rx(&b, NULL, 0U), G4_CAN_RX_ERR_NULL, "on_can_rx NULL frame");
    EXPECT_EQ_INT(g4_app_bridge_on_uart_byte(NULL, 0xAAU, 0U), G4_UART_RX_PENDING, "on_uart_byte NULL");
    EXPECT_TRUE(!g4_app_bridge_on_uart_frame(NULL, &f, 0U), "on_uart_frame NULL ctx");
    EXPECT_TRUE(!g4_app_bridge_on_uart_frame(&b, NULL, 0U), "on_uart_frame NULL frame");
    EXPECT_TRUE(!g4_app_bridge_build_supervisor_in(NULL, 0U, &u), "build_in NULL ctx");
    EXPECT_TRUE(!g4_app_bridge_build_supervisor_in(&b, 0U, NULL), "build_in NULL out");
    EXPECT_TRUE(!g4_app_bridge_apply_supervisor_out(NULL, &y), "apply_out NULL ctx");
    EXPECT_TRUE(!g4_app_bridge_apply_supervisor_out(&b, NULL), "apply_out NULL out");
    EXPECT_TRUE(!g4_app_bridge_next_tx(NULL, 0U, &f, NULL), "next_tx NULL ctx");
    EXPECT_TRUE(!g4_app_bridge_next_tx(&b, 0U, NULL, NULL), "next_tx NULL frame");
    EXPECT_TRUE(!g4_app_bridge_is_h7_alive(NULL, 0U), "is_h7_alive NULL");
    EXPECT_TRUE(!g4_app_bridge_is_esp32_alive(NULL, 0U), "is_esp32_alive NULL");
    EXPECT_TRUE(!g4_app_bridge_is_isolated_by_h7(NULL), "is_isolated_by_h7 NULL");
}

static void test_nominal_loop_sign_and_pacing(void)
{
    g4_app_bridge_t b;
    uint8_t s_cmd = 1U;
    uint8_t s_tof = 1U;
    uint8_t s_att = 1U;
    uint8_t s_joy = 1U;
    uint8_t s_g0 = 1U;
    rover_can_frame_t tx_can;
    uint8_t tx_uart[ROVER_UART_FRAME_LEN];
    rover_uart_parser_t parser;
    rover_can_frame_t decoded_uart;
    struct rover_cmd_g4_t cmd_dec;
    struct rover_g4_sonar_temp_t st_dec;
    struct rover_g4_sonar_dist_t sd_dec;
    bool parsed_ok = false;
    uint32_t i;

    reset_supervisor();
    g4_app_bridge_init(&b, G4_CAN_MODE_NORMAL, G4_UART_MODE_NORMAL);
    g4_app_bridge_set_selftest_ok(&b, true);
    g4_app_bridge_record_sonar(&b, G4_SONAR_ID_FRONT, G4_SONAR_READ_VALID, 2500U, false, 10U);
    g4_app_bridge_record_sonar(&b, G4_SONAR_ID_LEFT, G4_SONAR_READ_VALID, 2200U, false, 10U);
    g4_app_bridge_record_sonar(&b, G4_SONAR_ID_RIGHT, G4_SONAR_READ_VALID, 2100U, false, 10U);
    /* Sensore temp MCU ~25 C (raw ~928), VBAT 4x AA ~6.0 V (100% -> raw ~1733) */
    g4_app_bridge_update_env(&b, 2048U, 2048U, 928U, 1733U, 10U);

    /* Passo 1 (t=20 ms): joy_v=+800 (avanti), joy_w=+500 (SX/antiorario -> +1000 mrad/s!) */
    feed_nominal_can(&b, 20U, 800, 500, 0U, &s_cmd, &s_tof, &s_att, &s_joy, &s_g0);
    EXPECT_TRUE(g4_app_bridge_build_supervisor_in(&b, 20U, &g4_supervisor_U), "build_in t=20");
    EXPECT_EQ_INT(g4_supervisor_U.joy_y, 800, "joy_y == joy_v_permille");
    EXPECT_EQ_INT(g4_supervisor_U.joy_x, -500, "joy_x == -joy_w_permille (SX positivo)");
    g4_supervisor_step();
    EXPECT_TRUE(g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y), "apply_out t=20");

    /* Passo 2 (t=40 ms): in OPERATIONAL verifica comando sterzata SX (+1000 mrad/s) */
    feed_nominal_can(&b, 40U, 800, 500, 0U, &s_cmd, &s_tof, &s_att, &s_joy, &s_g0);
    EXPECT_TRUE(g4_app_bridge_build_supervisor_in(&b, 40U, &g4_supervisor_U), "build_in t=40");
    g4_supervisor_step();
    EXPECT_TRUE(g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y), "apply_out t=40");
    EXPECT_EQ_INT(g4_supervisor_Y.fsm_state, 1, "OPERATIONAL");
    EXPECT_EQ_INT(g4_supervisor_Y.v_cmd_mms, 200, "v_cmd = 200 mm/s");
    EXPECT_TRUE(g4_supervisor_Y.w_cmd_mrads >= 1000, "joy_w=+500 produce w_cmd > 0 (SX)");
    EXPECT_EQ_INT((int)b.mode.mode, (int)ROVER_MODE_NORMAL, "mode sync NORMAL");

    /* Verifica ordine slot TX e pacing 4 ms: 0x39 -> 0x21 -> 0x38 -> 0x3B */
    EXPECT_TRUE(g4_app_bridge_next_tx(&b, 40U, &tx_can, tx_uart), "TX slot 0 at t=40");
    EXPECT_EQ_INT((int)tx_can.id, (int)ROVER_G4_SONAR_TEMP_FRAME_ID, "slot 0 e 0x39 G4_SONAR_TEMP");
    EXPECT_EQ_INT(rover_g4_sonar_temp_unpack(&st_dec, tx_can.data, ROVER_CAN_DLC), 0, "unpack 0x39");
    EXPECT_EQ_INT((int)st_dec.sonar_health, 7, "sonar_health == 0x07");

    /* Verifica cornice UART 14 byte speculare al frame CAN */
    rover_uart_parser_init(&parser);
    for (i = 0U; i < ROVER_UART_FRAME_LEN; i++) {
        if (rover_uart_parser_feed(&parser, tx_uart[i], &decoded_uart)) {
            parsed_ok = true;
        }
    }
    EXPECT_TRUE(parsed_ok, "cornice UART 14B valida");
    EXPECT_EQ_INT((int)decoded_uart.id, (int)tx_can.id, "UART id == CAN id");
    EXPECT_EQ_INT(memcmp(decoded_uart.data, tx_can.data, ROVER_CAN_DLC), 0, "UART payload == CAN payload");

    /* Pacing 4 ms: a t=42 ms DEVE essere rinviato */
    EXPECT_TRUE(!g4_app_bridge_next_tx(&b, 42U, &tx_can, NULL), "pacing 4 ms blocca TX a +2 ms");

    /* Slot 1 (t=44 ms): 0x21 CMD_G4 */
    EXPECT_TRUE(g4_app_bridge_next_tx(&b, 44U, &tx_can, NULL), "TX slot 1 at t=44");
    EXPECT_EQ_INT((int)tx_can.id, (int)ROVER_CMD_G4_FRAME_ID, "slot 1 e 0x21 CMD_G4");
    EXPECT_EQ_INT(rover_cmd_g4_unpack(&cmd_dec, tx_can.data, ROVER_CAN_DLC), 0, "unpack 0x21");
    EXPECT_EQ_INT(cmd_dec.v_cmd_mms, 200, "CMD_G4 v_cmd == 200");
    EXPECT_EQ_INT((int)cmd_dec.fsm_state, 1, "CMD_G4 fsm_state == 1");

    /* Slot 2 (t=48 ms): 0x38 G4_SONAR_DIST */
    EXPECT_TRUE(g4_app_bridge_next_tx(&b, 48U, &tx_can, NULL), "TX slot 2 at t=48");
    EXPECT_EQ_INT((int)tx_can.id, (int)ROVER_G4_SONAR_DIST_FRAME_ID, "slot 2 e 0x38 G4_SONAR_DIST");
    EXPECT_EQ_INT(rover_g4_sonar_dist_unpack(&sd_dec, tx_can.data, ROVER_CAN_DLC), 0, "unpack 0x38");
    EXPECT_EQ_INT((int)sd_dec.sonar_front_mm, 2500, "sonar_front_mm == 2500");
    EXPECT_EQ_INT((int)sd_dec.sonar_left_mm, 2200, "sonar_left_mm == 2200");
    EXPECT_EQ_INT((int)sd_dec.sonar_right_mm, 2100, "sonar_right_mm == 2100");

    /* Slot 3 (t=52 ms): 0x3B G4_HEALTH */
    EXPECT_TRUE(g4_app_bridge_next_tx(&b, 52U, &tx_can, NULL), "TX slot 3 at t=52");
    EXPECT_EQ_INT((int)tx_can.id, (int)ROVER_G4_HEALTH_FRAME_ID, "slot 3 e 0x3B G4_HEALTH");

    /* Ciclo completo fino a t=60 ms */
    EXPECT_TRUE(!g4_app_bridge_next_tx(&b, 56U, &tx_can, NULL), "nessun altro frame prima di +20 ms");
    EXPECT_TRUE(g4_app_bridge_next_tx(&b, 60U, &tx_can, NULL), "nuovo ciclo 20 ms riparte a t=60");
    EXPECT_EQ_INT((int)tx_can.id, (int)ROVER_G4_SONAR_TEMP_FRAME_ID, "ciclo 2 riparte da 0x39");
}

static void test_uart_backup_fallback(void)
{
    g4_app_bridge_t b;
    rover_can_frame_t f;
    uint8_t wire[ROVER_UART_FRAME_LEN];
    uint8_t s_tof = 1U;
    uint8_t s_att = 1U;
    uint8_t s_cmd = 1U;
    ExtU_g4_supervisor_T u;
    uint32_t i;

    g4_app_bridge_init(&b, G4_CAN_MODE_NORMAL, G4_UART_MODE_NORMAL);

    /* Nessun frame CAN da H7: invia 0x30, 0x31, 0x20 solo sulla UART di riserva */
    make_tof_dist(&f, 640U, &s_tof);
    EXPECT_EQ_INT((int)rover_uart_encode(&f, wire), (int)ROVER_MSG_OK, "encode UART 0x30");
    for (i = 0U; i < ROVER_UART_FRAME_LEN; i++) {
        (void)g4_app_bridge_on_uart_byte(&b, wire[i], 200U);
    }

    make_att_tof(&f, -1500, 1U, 0U, &s_att);
    EXPECT_EQ_INT((int)rover_uart_encode(&f, wire), (int)ROVER_MSG_OK, "encode UART 0x31");
    for (i = 0U; i < ROVER_UART_FRAME_LEN; i++) {
        (void)g4_app_bridge_on_uart_byte(&b, wire[i], 200U);
    }

    make_cmd_h7(&f, 150, -300, 1U, &s_cmd);
    EXPECT_EQ_INT((int)rover_uart_encode(&f, wire), (int)ROVER_MSG_OK, "encode UART 0x20");
    for (i = 0U; i < ROVER_UART_FRAME_LEN; i++) {
        (void)g4_app_bridge_on_uart_byte(&b, wire[i], 200U);
    }

    EXPECT_TRUE(g4_app_bridge_is_h7_alive(&b, 220U), "H7 viva via UART backup");
    EXPECT_TRUE(g4_app_bridge_build_supervisor_in(&b, 220U, &u), "build_in con fallback UART");
    EXPECT_EQ_INT((int)u.h7_alive, 1, "u.h7_alive == 1 da UART");
    EXPECT_EQ_INT((int)u.tof_min_mm, 640, "tof_min_mm letto da UART backup");
    EXPECT_EQ_INT(u.pitch_cdeg, -1500, "pitch_cdeg letto da UART backup");
    EXPECT_EQ_INT(u.h7_cmd_v_mms, 150, "h7_cmd_v letto da UART backup");
    EXPECT_EQ_INT(u.h7_cmd_w_mrads, -300, "h7_cmd_w letto da UART backup");
    EXPECT_TRUE(b.uart_link.stats.fallback_used_count >= 3U, "fallback_used_count incrementato");

    /* Verifica anche ingresso diretto g4_app_bridge_on_uart_frame (usato da g4_uart_backup_poll_rx) */
    make_tof_dist(&f, 420U, &s_tof);
    EXPECT_TRUE(g4_app_bridge_on_uart_frame(&b, &f, 260U), "on_uart_frame 0x30 accettato");
    f.id = ROVER_ESP32_JOYSTICK_FRAME_ID;
    EXPECT_TRUE(!g4_app_bridge_on_uart_frame(&b, &f, 260U), "on_uart_frame rifiuta 0x3A non ammesso su UART");
    EXPECT_TRUE(g4_app_bridge_build_supervisor_in(&b, 270U, &u), "build_in dopo on_uart_frame");
    EXPECT_EQ_INT((int)u.tof_min_mm, 420, "tof_min_mm aggiornato da on_uart_frame");
}

static void test_h7_isolation_no_double_fault_and_isolate_tx(void)
{
    g4_app_bridge_t b;
    uint8_t s_cmd = 1U;
    uint8_t s_tof = 1U;
    uint8_t s_att = 1U;
    uint8_t s_joy = 1U;
    uint8_t s_g0 = 1U;
    rover_can_frame_t f;
    rover_can_frame_t tx_can;
    struct rover_isolate_g4_t iso_dec;
    uint32_t k;

    reset_supervisor();
    g4_app_bridge_init(&b, G4_CAN_MODE_NORMAL, G4_UART_MODE_NORMAL);
    g4_app_bridge_set_selftest_ok(&b, true);
    g4_app_bridge_update_env(&b, 2048U, 2048U, 931U, 1733U, 10U);

    /* Avvio in OPERATIONAL con H7 e ESP32 vivi */
    for (k = 1U; k <= 3U; k++) {
        uint32_t t = k * 20U;
        feed_nominal_can(&b, t, 500, 0, 0U, &s_cmd, &s_tof, &s_att, &s_joy, &s_g0);
        (void)g4_app_bridge_build_supervisor_in(&b, t, &g4_supervisor_U);
        g4_supervisor_step();
        (void)g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y);
    }
    EXPECT_EQ_INT((int)g4_supervisor_Y.fsm_state, 1, "avvio OPERATIONAL");

    /* H7 smette di trasmettere; ESP32 e G0 continuano a inviare 0x3A e 0x40 ogni 20 ms per 240 ms */
    for (k = 4U; k <= 16U; k++) {
        uint32_t t = k * 20U;
        make_joy(&f, 500, 0, 0U, (uint8_t)ROVER_JOY_HEALTH_OK, &s_joy);
        (void)g4_app_bridge_on_can_rx(&b, &f, t);
        make_g0_wheel(&f, 0, 0, 0U, &s_g0);
        (void)g4_app_bridge_on_can_rx(&b, &f, t);
        (void)g4_app_bridge_build_supervisor_in(&b, t, &g4_supervisor_U);
        g4_supervisor_step();
        (void)g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y);
    }

    EXPECT_EQ_INT((int)g4_supervisor_Y.h7_isolated, 1, "H7 isolata dopo silenzio > 100 ms");
    EXPECT_EQ_INT((int)g4_supervisor_Y.fsm_state, 2, "DEGRADED su H7 isolata");
    EXPECT_EQ_INT((int)g4_supervisor_Y.degraded_level, 1, "DEGRADED_L1 (nessun doppio conteggio ToF)");
    EXPECT_EQ_INT((int)g4_supervisor_U.sensor_fault_mask, 0, "sensor_fault_mask == 0 con H7 isolata");
    EXPECT_TRUE(b.mode.h7_isolated, "mode.h7_isolated == true");

    /* Prossima TX deve essere 0x19 ISOLATE_G4 con target H7 */
    EXPECT_TRUE(g4_app_bridge_next_tx(&b, 400U, &tx_can, NULL), "emette 0x19 ISOLATE_G4");
    EXPECT_EQ_INT((int)tx_can.id, (int)ROVER_ISOLATE_G4_FRAME_ID, "ID == 0x19 ISOLATE_G4");
    EXPECT_EQ_INT(rover_isolate_g4_unpack(&iso_dec, tx_can.data, ROVER_CAN_DLC), 0, "unpack 0x19");
    EXPECT_EQ_INT((int)iso_dec.target_board, (int)ROVER_BOARD_H7, "target_board == H7");
}

static void test_estop_bypass_and_fail_silent(void)
{
    g4_app_bridge_t b;
    uint8_t s_cmd = 1U;
    uint8_t s_tof = 1U;
    uint8_t s_att = 1U;
    uint8_t s_joy = 1U;
    uint8_t s_g0 = 1U;
    rover_can_frame_t tx_can;
    struct rover_estop_g4_t estop_dec;

    reset_supervisor();
    g4_app_bridge_init(&b, G4_CAN_MODE_NORMAL, G4_UART_MODE_NORMAL);
    g4_app_bridge_set_selftest_ok(&b, true);
    g4_app_bridge_update_env(&b, 2048U, 2048U, 931U, 1733U, 10U);

    feed_nominal_can(&b, 100U, 0, 0, 0U, &s_cmd, &s_tof, &s_att, &s_joy, &s_g0);
    (void)g4_app_bridge_build_supervisor_in(&b, 100U, &g4_supervisor_U);
    g4_supervisor_step();
    (void)g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y);

    /* Emette un frame periodico a t=100 ms (aggiorna last_tx_ms = 100) */
    EXPECT_TRUE(g4_app_bridge_next_tx(&b, 100U, &tx_can, NULL), "TX periodico t=100");
    EXPECT_EQ_INT((int)tx_can.id, (int)ROVER_G4_SONAR_TEMP_FRAME_ID, "periodico 0x39");

    /* 1 ms dopo (t=101 < pacing 4 ms): scatta E-Stop locale -> 0x11 DEVE bypassare pacing! */
    g4_app_bridge_set_local_estop(&b, true);
    (void)g4_app_bridge_build_supervisor_in(&b, 101U, &g4_supervisor_U);
    g4_supervisor_step();
    (void)g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y);

    EXPECT_TRUE(g4_app_bridge_next_tx(&b, 101U, &tx_can, NULL), "0x11 bypassa pacing 4 ms a +1 ms");
    EXPECT_EQ_INT((int)tx_can.id, (int)ROVER_ESTOP_G4_FRAME_ID, "ID == 0x11 ESTOP_G4");
    EXPECT_EQ_INT(rover_estop_g4_unpack(&estop_dec, tx_can.data, ROVER_CAN_DLC), 0, "unpack 0x11");
    EXPECT_EQ_INT((int)estop_dec.source_board, (int)ROVER_BOARD_G4, "source_board == G4");
    EXPECT_EQ_INT((int)estop_dec.reason, 1, "reason == fault_code 1 (E-Stop HW)");

    /* 3 deadline miss consecutivi -> fail-silent totale su CAN e UART */
    g4_app_bridge_notify_deadline_fault(&b);
    EXPECT_TRUE(b.mode.tx_inhibited, "tx_inhibited == true");
    EXPECT_EQ_INT((int)b.mode.mode, (int)ROVER_MODE_STOP, "mode == STOP");
    EXPECT_TRUE(!g4_app_bridge_next_tx(&b, 200U, &tx_can, NULL), "fail-silent blocca ogni TX");
}

static void test_remote_events_and_g0_encoder_fault(void)
{
    g4_app_bridge_t b;
    uint8_t s_cmd = 1U;
    uint8_t s_tof = 1U;
    uint8_t s_att = 1U;
    uint8_t s_joy = 1U;
    uint8_t s_g0 = 1U;
    uint8_t s_iso = 1U;
    uint8_t s_estop = 1U;
    rover_can_frame_t f;
    struct rover_isolate_h7_t iso_msg;
    struct rover_estop_h7_t estop_msg;

    reset_supervisor();
    g4_app_bridge_init(&b, G4_CAN_MODE_NORMAL, G4_UART_MODE_NORMAL);
    g4_app_bridge_set_selftest_ok(&b, true);
    g4_app_bridge_update_env(&b, 2048U, 2048U, 931U, 1733U, 10U);

    /* Encoder SX guasto da G0 (0x40) -> bit5 in sensor_fault_mask -> DEGRADED_L2 */
    feed_nominal_can(&b, 20U, 1000, 0, ROVER_G0_FAULT_ENC_LEFT, &s_cmd, &s_tof, &s_att, &s_joy, &s_g0);
    (void)g4_app_bridge_build_supervisor_in(&b, 20U, &g4_supervisor_U);
    EXPECT_TRUE((g4_supervisor_U.sensor_fault_mask & (uint16_t)(1U << 5U)) != 0U, "enc_L bit5 settato");
    g4_supervisor_step();
    (void)g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y);

    feed_nominal_can(&b, 40U, 1000, 0, ROVER_G0_FAULT_ENC_LEFT, &s_cmd, &s_tof, &s_att, &s_joy, &s_g0);
    (void)g4_app_bridge_build_supervisor_in(&b, 40U, &g4_supervisor_U);
    g4_supervisor_step();
    (void)g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y);
    EXPECT_EQ_INT((int)g4_supervisor_Y.degraded_level, 2, "enc_L -> DEGRADED_L2");
    EXPECT_EQ_INT(g4_supervisor_Y.v_cmd_mms, 100, "DEGRADED_L2 -> 100 mm/s");

    /* 0x18 ISOLATE_H7 con target G4: flag diagnostico (non inibisce TX, Spec. Sez. 4.5) */
    (void)memset(&iso_msg, 0, sizeof(iso_msg));
    (void)memset(&f, 0, sizeof(f));
    iso_msg.target_board = (uint8_t)ROVER_BOARD_G4;
    f.id = ROVER_ISOLATE_H7_FRAME_ID;
    f.dlc = ROVER_CAN_DLC;
    (void)rover_isolate_h7_pack(f.data, &iso_msg, ROVER_CAN_DLC);
    (void)rover_msg_tx_finalize(f.data, &s_iso);
    EXPECT_EQ_INT(g4_app_bridge_on_can_rx(&b, &f, 50U), G4_CAN_RX_OK, "RX 0x18 ISOLATE_H7");
    EXPECT_TRUE(g4_app_bridge_is_isolated_by_h7(&b), "is_isolated_by_h7 == true");
    EXPECT_TRUE(!b.mode.tx_inhibited, "0x18 non inibisce TX G4");

    /* 0x10 ESTOP_H7 -> porta G4 in FAULT_STOP immediato SENZA eco 0x11 ESTOP_G4 sul bus */
    (void)memset(&estop_msg, 0, sizeof(estop_msg));
    (void)memset(&f, 0, sizeof(f));
    estop_msg.reason = 2U;
    estop_msg.source_board = (uint8_t)ROVER_BOARD_H7;
    f.id = ROVER_ESTOP_H7_FRAME_ID;
    f.dlc = ROVER_CAN_DLC;
    (void)rover_estop_h7_pack(f.data, &estop_msg, ROVER_CAN_DLC);
    (void)rover_msg_tx_finalize(f.data, &s_estop);
    EXPECT_EQ_INT(g4_app_bridge_on_can_rx(&b, &f, 60U), G4_CAN_RX_OK, "RX 0x10 ESTOP_H7");
    (void)g4_app_bridge_build_supervisor_in(&b, 60U, &g4_supervisor_U);
    g4_supervisor_step();
    (void)g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y);
    EXPECT_EQ_INT((int)g4_supervisor_Y.fsm_state, 3, "ESTOP_H7 -> FAULT_STOP");
    EXPECT_EQ_INT((int)g4_supervisor_Y.estop_req, 1, "estop_req == 1");
    EXPECT_TRUE(!b.pending_estop_tx, "ESTOP remoto non genera eco 0x11 ESTOP_G4");
    {
        rover_can_frame_t tx_after_remote;
        EXPECT_TRUE(g4_app_bridge_next_tx(&b, 60U, &tx_after_remote, NULL), "TX periodico continua");
        EXPECT_TRUE(tx_after_remote.id != ROVER_ESTOP_G4_FRAME_ID, "nessun eco 0x11 dopo ESTOP_H7");
    }
}

static void test_degraded_recovery_and_temp_hw_fault(void)
{
    g4_app_bridge_t b;
    uint8_t s_cmd = 1U;
    uint8_t s_tof = 1U;
    uint8_t s_att = 1U;
    uint8_t s_joy = 1U;
    uint8_t s_g0 = 1U;
    uint32_t k;

    reset_supervisor();
    g4_app_bridge_init(&b, G4_CAN_MODE_NORMAL, G4_UART_MODE_NORMAL);
    g4_app_bridge_set_selftest_ok(&b, true);
    g4_app_bridge_update_env(&b, 2048U, 2048U, 928U, 1733U, 10U);

    /* 1. Entra in OPERATIONAL */
    for (k = 1U; k <= 3U; k++) {
        uint32_t t = k * 20U;
        feed_nominal_can(&b, t, 800, 0, 0U, &s_cmd, &s_tof, &s_att, &s_joy, &s_g0);
        (void)g4_app_bridge_build_supervisor_in(&b, t, &g4_supervisor_U);
        g4_supervisor_step();
        (void)g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y);
    }
    EXPECT_EQ_INT((int)b.mode.mode, (int)ROVER_MODE_NORMAL, "avvio NORMAL");

    /* 2a. Estremi banda valida sensore interno STM32G474 [600..1400] NON alzano bit 7,
     *     mentre i valori immediatamente fuori fascia (599 e 1401) lo accendono. */
    g4_app_bridge_update_env(&b, 2048U, 2048U, 600U, 1733U, 10U);
    EXPECT_TRUE(!b.temp_sensor_hw_fault, "temp ADC=600 dentro banda valida");
    g4_app_bridge_update_env(&b, 2048U, 2048U, 1400U, 1733U, 10U);
    EXPECT_TRUE(!b.temp_sensor_hw_fault, "temp ADC=1400 dentro banda valida");
    g4_app_bridge_update_env(&b, 2048U, 2048U, 599U, 1733U, 10U);
    EXPECT_TRUE(b.temp_sensor_hw_fault, "temp ADC=599 appena sotto soglia setta fault");
    g4_app_bridge_update_env(&b, 2048U, 2048U, 1401U, 1733U, 10U);
    EXPECT_TRUE(b.temp_sensor_hw_fault, "temp ADC=1401 appena sopra soglia setta fault");

    /* 2b. Lettura bloccata bassa non nulla (500 < 600) -> bit 7 in sensor_fault_mask -> DEGRADED_L1 */
    g4_app_bridge_update_env(&b, 2048U, 2048U, 500U, 1733U, 10U);
    feed_nominal_can(&b, 80U, 800, 0, 0U, &s_cmd, &s_tof, &s_att, &s_joy, &s_g0);
    (void)g4_app_bridge_build_supervisor_in(&b, 80U, &g4_supervisor_U);
    EXPECT_TRUE((g4_supervisor_U.sensor_fault_mask & 0x0080U) != 0U, "temp ADC=500 setta bit 7");
    g4_supervisor_step();
    (void)g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y);
    EXPECT_EQ_INT((int)g4_supervisor_Y.op_mode, (int)ROVER_MODE_DEGRADED_L1, "temp HW fault (500) -> DEGRADED_L1");
    EXPECT_EQ_INT((int)b.mode.mode, (int)ROVER_MODE_DEGRADED_L1, "mode sync DEGRADED_L1");

    /* 2c. Lettura bloccata alta (1500 > 1400) e corto a GND (0) mantengono bit 7 attivo */
    g4_app_bridge_update_env(&b, 2048U, 2048U, 1500U, 1733U, 10U);
    feed_nominal_can(&b, 100U, 800, 0, 0U, &s_cmd, &s_tof, &s_att, &s_joy, &s_g0);
    (void)g4_app_bridge_build_supervisor_in(&b, 100U, &g4_supervisor_U);
    EXPECT_TRUE((g4_supervisor_U.sensor_fault_mask & 0x0080U) != 0U, "temp ADC=1500 setta bit 7");

    g4_app_bridge_update_env(&b, 2048U, 2048U, 0U, 1733U, 10U);
    feed_nominal_can(&b, 120U, 800, 0, 0U, &s_cmd, &s_tof, &s_att, &s_joy, &s_g0);
    (void)g4_app_bridge_build_supervisor_in(&b, 120U, &g4_supervisor_U);
    EXPECT_TRUE((g4_supervisor_U.sensor_fault_mask & 0x0080U) != 0U, "temp ADC=0 setta bit 7");
    /* Anche con ADC=0 il frame TX 0x39 resta nel range DBC [-400..1250] */
    {
        rover_can_frame_t tx_f;
        struct rover_g4_sonar_temp_t st_dec;
        EXPECT_TRUE(g4_app_bridge_next_tx(&b, 120U, &tx_f, NULL), "TX 0x39 con temp ADC=0");
        EXPECT_EQ_INT((int)tx_f.id, (int)ROVER_G4_SONAR_TEMP_FRAME_ID, "primo slot periodico e 0x39");
        EXPECT_EQ_INT(rover_g4_sonar_temp_unpack(&st_dec, tx_f.data, ROVER_CAN_DLC), 0, "unpack 0x39");
        EXPECT_EQ_INT((int)st_dec.temp_deci_c, -400, "0x39 temp_deci_c clampata a -40.0 C (range DBC)");
        EXPECT_TRUE(rover_g4_sonar_temp_temp_deci_c_is_in_range(st_dec.temp_deci_c), "0x39 nel range DBC");
    }

    /* 3. Ripristino sensore interno (raw = 928 -> ~25 C) + 55 cicli puliti (1.1 s) -> recovery DEGRADED -> NORMAL! */
    g4_app_bridge_update_env(&b, 2048U, 2048U, 928U, 1733U, 10U);
    for (k = 7U; k <= 62U; k++) {
        uint32_t t = k * 20U;
        feed_nominal_can(&b, t, 800, 0, 0U, &s_cmd, &s_tof, &s_att, &s_joy, &s_g0);
        (void)g4_app_bridge_build_supervisor_in(&b, t, &g4_supervisor_U);
        g4_supervisor_step();
        (void)g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y);
    }
    EXPECT_EQ_INT((int)(g4_supervisor_U.sensor_fault_mask & 0x0080U), 0, "temp MCU sano azzera bit 7");
    EXPECT_EQ_INT((int)g4_supervisor_Y.op_mode, (int)ROVER_MODE_NORMAL, "supervisor torna NORMAL dopo 1 s");
    EXPECT_EQ_INT((int)b.mode.mode, (int)ROVER_MODE_NORMAL, "ctx->mode sincronizzato su NORMAL dopo recovery");
}

static void test_batt_4cells_hold_and_g0_silent(void)
{
    g4_app_bridge_t b;
    uint8_t s_cmd = 1U;
    uint8_t s_tof = 1U;
    uint8_t s_att = 1U;
    uint8_t s_joy = 1U;
    uint8_t s_g0 = 1U;
    rover_can_frame_t f;
    uint32_t k;

    reset_supervisor();
    g4_app_bridge_init(&b, G4_CAN_MODE_NORMAL, G4_UART_MODE_NORMAL);
    g4_app_bridge_set_selftest_ok(&b, true);

    /* 1. Pacco 4x AA a 6,0 V (raw=1733) tenuto per 2,2 s (110 cicli): resta NORMAL con batt_pct==100
     *    (con 6 celle AA sarebbe 0% -> FAULT_STOP al ciclo 100). */
    for (k = 1U; k <= 110U; k++) {
        uint32_t t = k * 20U;
        g4_app_bridge_update_env(&b, 2048U, 2048U, 931U, 1733U, 20U);
        feed_nominal_can(&b, t, 400, 0, 0U, &s_cmd, &s_tof, &s_att, &s_joy, &s_g0);
        (void)g4_app_bridge_build_supervisor_in(&b, t, &g4_supervisor_U);
        g4_supervisor_step();
        (void)g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y);
    }
    EXPECT_EQ_INT((int)g4_supervisor_U.batt_pct, 100, "4x AA a 6.0 V -> batt_pct == 100");
    EXPECT_EQ_INT((int)g4_supervisor_Y.fsm_state, 1, "4x AA a 6.0 V per 2.2 s resta OPERATIONAL");
    EXPECT_EQ_INT((int)g4_supervisor_Y.estop_req, 0, "nessun E-Stop su 4x AA carica");

    /* 2. G0 smette di trasmettere 0x40 mentre H7 ed ESP32 continuano a parlare -> FAULT_STOP (fc=8) */
    for (k = 111U; k <= 130U; k++) {
        uint32_t t = k * 20U;
        make_cmd_h7(&f, 0, 0, 1U, &s_cmd);
        (void)g4_app_bridge_on_can_rx(&b, &f, t);
        make_tof_dist(&f, 1500U, &s_tof);
        (void)g4_app_bridge_on_can_rx(&b, &f, t);
        make_att_tof(&f, 0, 1U, 0U, &s_att);
        (void)g4_app_bridge_on_can_rx(&b, &f, t);
        make_joy(&f, 0, 0, 0U, (uint8_t)ROVER_JOY_HEALTH_OK, &s_joy);
        (void)g4_app_bridge_on_can_rx(&b, &f, t);
        (void)g4_app_bridge_build_supervisor_in(&b, t, &g4_supervisor_U);
        g4_supervisor_step();
        (void)g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y);
    }
    EXPECT_EQ_INT((int)g4_supervisor_Y.fsm_state, 3, "G0 muto -> FAULT_STOP");
    EXPECT_EQ_INT((int)g4_supervisor_Y.estop_req, 1, "G0 muto -> estop_req == 1");
    EXPECT_EQ_INT((int)g4_supervisor_Y.fault_code, 8, "G0 muto -> fault_code == 8");
}

static int16_t ramp_wheel_step(int16_t cur, int16_t target, int16_t max_delta)
{
    int32_t diff = (int32_t)target - (int32_t)cur;
    int32_t next = (int32_t)target;
    if (diff > (int32_t)max_delta) {
        next = (int32_t)cur + (int32_t)max_delta;
    } else if (diff < -(int32_t)max_delta) {
        next = (int32_t)cur - (int32_t)max_delta;
    }
    return (int16_t)next;
}

static void test_closed_loop_manual_escape_no_chatter(void)
{
    uint32_t k;
    int16_t vl = 0;
    int16_t vr = 0;
    uint32_t brake_glitches = 0U;

    /* 1. Pareti a 800 mm + ostacolo improvviso 600 mm + levetta indietro per 2 s (rampa 0.5 m/s^2 = 10 mm/s/ciclo) */
    reset_supervisor();
    for (k = 0U; k < 105U; k++) {
        int16_t tgt_l;
        int16_t tgt_r;
        g4_supervisor_U.selftest_ok = 1U;
        g4_supervisor_U.esp32_alive = 1U;
        g4_supervisor_U.h7_alive = 1U;
        g4_supervisor_U.g0_alive = 1U;
        g4_supervisor_U.joy_health = 1U;
        g4_supervisor_U.sonar_valid_mask = 7U;
        g4_supervisor_U.sonar_left_mm = 800U;
        g4_supervisor_U.sonar_right_mm = 800U;
        g4_supervisor_U.sonar_front_mm = (k < 3U) ? 2500U : 600U;
        g4_supervisor_U.tof_min_mm = 1200U;
        g4_supervisor_U.tof_flags = 1U;
        g4_supervisor_U.batt_pct = 85U;
        g4_supervisor_U.temp_deci_c = 280;
        g4_supervisor_U.joy_y = (k < 5U) ? 0 : -1000;
        g4_supervisor_U.joy_x = 0;
        g4_supervisor_U.v_left_mms = vl;
        g4_supervisor_U.v_right_mms = vr;
        g4_supervisor_step();

        if (k >= 5U) {
            if ((g4_supervisor_Y.v_cmd_mms != -100) || (g4_supervisor_Y.brake_mode != 0U)) {
                brake_glitches++;
            }
        }
        tgt_l = (int16_t)(g4_supervisor_Y.v_cmd_mms - ((g4_supervisor_Y.w_cmd_mrads * 135) / 2000));
        tgt_r = (int16_t)(g4_supervisor_Y.v_cmd_mms + ((g4_supervisor_Y.w_cmd_mrads * 135) / 2000));
        vl = ramp_wheel_step(vl, tgt_l, (g4_supervisor_Y.brake_mode == 2U) ? 20 : 10);
        vr = ramp_wheel_step(vr, tgt_r, (g4_supervisor_Y.brake_mode == 2U) ? 20 : 10);
    }
    EXPECT_EQ_INT((long)brake_glitches, 0L, "fuga retro 8c ad anello chiuso: 0 scatti");
    EXPECT_EQ_INT(vl, -100, "fuga retro 8c ad anello chiuso raggiunge -100 mm/s");

    /* 2. Pareti a 800 mm + ostacolo improvviso 600 mm + rotazione sul posto per 2 s ad anello chiuso */
    reset_supervisor();
    vl = 0;
    vr = 0;
    brake_glitches = 0U;
    for (k = 0U; k < 105U; k++) {
        int16_t tgt_l;
        int16_t tgt_r;
        g4_supervisor_U.selftest_ok = 1U;
        g4_supervisor_U.esp32_alive = 1U;
        g4_supervisor_U.h7_alive = 1U;
        g4_supervisor_U.g0_alive = 1U;
        g4_supervisor_U.joy_health = 1U;
        g4_supervisor_U.sonar_valid_mask = 7U;
        g4_supervisor_U.sonar_left_mm = 800U;
        g4_supervisor_U.sonar_right_mm = 800U;
        g4_supervisor_U.sonar_front_mm = (k < 3U) ? 2500U : 600U;
        g4_supervisor_U.tof_min_mm = 1200U;
        g4_supervisor_U.tof_flags = 1U;
        g4_supervisor_U.batt_pct = 85U;
        g4_supervisor_U.temp_deci_c = 280;
        g4_supervisor_U.joy_y = 0;
        g4_supervisor_U.joy_x = (k < 5U) ? 0 : -500;
        g4_supervisor_U.v_left_mms = vl;
        g4_supervisor_U.v_right_mms = vr;
        g4_supervisor_step();

        if (k >= 5U) {
            if ((g4_supervisor_Y.w_cmd_mrads != 1000) || (g4_supervisor_Y.brake_mode != 0U)) {
                brake_glitches++;
            }
        }
        tgt_l = (int16_t)(g4_supervisor_Y.v_cmd_mms - ((g4_supervisor_Y.w_cmd_mrads * 135) / 2000));
        tgt_r = (int16_t)(g4_supervisor_Y.v_cmd_mms + ((g4_supervisor_Y.w_cmd_mrads * 135) / 2000));
        vl = ramp_wheel_step(vl, tgt_l, (g4_supervisor_Y.brake_mode == 2U) ? 20 : 10);
        vr = ramp_wheel_step(vr, tgt_r, (g4_supervisor_Y.brake_mode == 2U) ? 20 : 10);
    }
    EXPECT_EQ_INT((long)brake_glitches, 0L, "rotazione sul posto 8c ad anello chiuso: 0 scatti");

    /* 3. ToF <= 150 mm in manuale + levetta indietro per 2 s ad anello chiuso */
    reset_supervisor();
    vl = 0;
    vr = 0;
    brake_glitches = 0U;
    for (k = 0U; k < 105U; k++) {
        int16_t tgt_l;
        int16_t tgt_r;
        g4_supervisor_U.selftest_ok = 1U;
        g4_supervisor_U.esp32_alive = 1U;
        g4_supervisor_U.h7_alive = 1U;
        g4_supervisor_U.g0_alive = 1U;
        g4_supervisor_U.joy_health = 1U;
        g4_supervisor_U.sonar_valid_mask = 7U;
        g4_supervisor_U.sonar_left_mm = 2500U;
        g4_supervisor_U.sonar_right_mm = 2500U;
        g4_supervisor_U.sonar_front_mm = 2500U;
        g4_supervisor_U.tof_min_mm = (k < 3U) ? 1200U : 120U;
        g4_supervisor_U.tof_flags = 1U;
        g4_supervisor_U.batt_pct = 85U;
        g4_supervisor_U.temp_deci_c = 280;
        g4_supervisor_U.joy_y = (k < 5U) ? 0 : -1000;
        g4_supervisor_U.joy_x = 0;
        g4_supervisor_U.v_left_mms = vl;
        g4_supervisor_U.v_right_mms = vr;
        g4_supervisor_step();

        if (k >= 5U) {
            if ((g4_supervisor_Y.v_cmd_mms != -100) || (g4_supervisor_Y.brake_mode != 0U)) {
                brake_glitches++;
            }
        }
        tgt_l = (int16_t)(g4_supervisor_Y.v_cmd_mms - ((g4_supervisor_Y.w_cmd_mrads * 135) / 2000));
        tgt_r = (int16_t)(g4_supervisor_Y.v_cmd_mms + ((g4_supervisor_Y.w_cmd_mrads * 135) / 2000));
        vl = ramp_wheel_step(vl, tgt_l, (g4_supervisor_Y.brake_mode == 2U) ? 20 : 10);
        vr = ramp_wheel_step(vr, tgt_r, (g4_supervisor_Y.brake_mode == 2U) ? 20 : 10);
    }
    EXPECT_EQ_INT((long)brake_glitches, 0L, "fuga retro ToF 6b ad anello chiuso: 0 scatti");
    EXPECT_EQ_INT(vl, -100, "fuga retro ToF 6b ad anello chiuso raggiunge -100 mm/s");

    /* 4. Avanzamento (+200 mm/s) + ostacolo improvviso LATERALE (SX 800->500, DX 800, F 2500 libero) + stick indietro
     *    (front libero: solo la guardia v_sum_cur <= 30 in 8c impone EMERGENCY, non 8d!) */
    reset_supervisor();
    g4_supervisor_U.selftest_ok = 1U;
    g4_supervisor_U.esp32_alive = 1U;
    g4_supervisor_U.h7_alive = 1U;
    g4_supervisor_U.g0_alive = 1U;
    g4_supervisor_U.joy_health = 1U;
    g4_supervisor_U.sonar_valid_mask = 7U;
    g4_supervisor_U.sonar_left_mm = 800U;
    g4_supervisor_U.sonar_right_mm = 800U;
    g4_supervisor_U.sonar_front_mm = 2500U;
    g4_supervisor_U.tof_min_mm = 1200U;
    g4_supervisor_U.tof_flags = 1U;
    g4_supervisor_U.batt_pct = 85U;
    g4_supervisor_U.temp_deci_c = 280;
    for (k = 0U; k < 3U; k++) {
        g4_supervisor_step();
    }
    g4_supervisor_U.sonar_left_mm = 500U;
    g4_supervisor_U.joy_y = -1000;
    g4_supervisor_U.joy_x = 0;
    g4_supervisor_U.v_left_mms = 200;
    g4_supervisor_U.v_right_mms = 200;
    g4_supervisor_step();
    EXPECT_EQ_INT(g4_supervisor_Y.v_cmd_mms, 0, "8c improvviso laterale in avanzamento +200 con stick indietro frena");
    EXPECT_EQ_INT((int)g4_supervisor_Y.brake_mode, 2, "8c improvviso laterale in avanzamento +200 con stick indietro -> EMERGENCY");

    /* 5. Stesso ostacolo improvviso LATERALE (F 2500 libero) + rotazione sul posto in avanzamento +200
     *    (copre direttamente v_sum_cur <= 60 in 8c!) */
    g4_supervisor_U.joy_y = 0;
    g4_supervisor_U.joy_x = -500;
    g4_supervisor_U.v_left_mms = 200;
    g4_supervisor_U.v_right_mms = 200;
    g4_supervisor_step();
    EXPECT_EQ_INT(g4_supervisor_Y.v_cmd_mms, 0, "8c improvviso laterale in avanzamento +200 con rotazione frena");
    EXPECT_EQ_INT((int)g4_supervisor_Y.brake_mode, 2, "8c improvviso laterale in avanzamento +200 con rotazione -> EMERGENCY");

    /* 6. Eco perso (SX torna 800 >= 700 senza liberare lato > 1 m) mentre sta ancora frenando (+180 mm/s)
     *    -> guardia v_sum_cur <= 30 in 8c mantiene EMERGENCY finche non smette di avanzare */
    g4_supervisor_U.sonar_left_mm = 800U;
    g4_supervisor_U.sonar_front_mm = 4000U;
    g4_supervisor_U.joy_y = 800;
    g4_supervisor_U.joy_x = 0;
    g4_supervisor_U.v_left_mms = 180;
    g4_supervisor_U.v_right_mms = 180;
    g4_supervisor_step();
    EXPECT_EQ_INT(g4_supervisor_Y.v_cmd_mms, 0, "8c eco perso in frenata non riaccelera");
    EXPECT_EQ_INT((int)g4_supervisor_Y.brake_mode, 2, "8c eco perso in frenata resta EMERGENCY");

    /* 7. Avanzamento (+200 mm/s) + ToF <= 150 mm + stick indietro (copre v_sum_cur <= 30 in 6b)
     *    e + rotazione sul posto (copre v_sum_cur <= 60 in 6b) */
    reset_supervisor();
    g4_supervisor_U.selftest_ok = 1U;
    g4_supervisor_U.esp32_alive = 1U;
    g4_supervisor_U.h7_alive = 1U;
    g4_supervisor_U.g0_alive = 1U;
    g4_supervisor_U.joy_health = 1U;
    g4_supervisor_U.sonar_valid_mask = 7U;
    g4_supervisor_U.sonar_left_mm = 2500U;
    g4_supervisor_U.sonar_right_mm = 2500U;
    g4_supervisor_U.sonar_front_mm = 2500U;
    g4_supervisor_U.tof_min_mm = 1200U;
    g4_supervisor_U.tof_flags = 1U;
    g4_supervisor_U.batt_pct = 85U;
    g4_supervisor_U.temp_deci_c = 280;
    for (k = 0U; k < 3U; k++) {
        g4_supervisor_step();
    }
    g4_supervisor_U.tof_min_mm = 120U;
    g4_supervisor_U.joy_y = -1000;
    g4_supervisor_U.joy_x = 0;
    g4_supervisor_U.v_left_mms = 200;
    g4_supervisor_U.v_right_mms = 200;
    g4_supervisor_step();
    EXPECT_EQ_INT(g4_supervisor_Y.v_cmd_mms, 0, "6b ToF<=150 in avanzamento +200 con stick indietro frena");
    EXPECT_EQ_INT((int)g4_supervisor_Y.brake_mode, 2, "6b ToF<=150 in avanzamento +200 con stick indietro -> EMERGENCY");

    g4_supervisor_U.joy_y = 0;
    g4_supervisor_U.joy_x = -500;
    g4_supervisor_U.v_left_mms = 200;
    g4_supervisor_U.v_right_mms = 200;
    g4_supervisor_step();
    EXPECT_EQ_INT(g4_supervisor_Y.v_cmd_mms, 0, "6b ToF<=150 in avanzamento +200 con rotazione frena");
    EXPECT_EQ_INT((int)g4_supervisor_Y.brake_mode, 2, "6b ToF<=150 in avanzamento +200 con rotazione -> EMERGENCY");

    /* 8. Fuga manuale in retromarcia da 8c -> ostacolo sparisce mentre arretra -> poi si libera DX > 1 m
     *    (verifica che v_sum_cur <= 30 azzeri sudden_pending durante la retro evitando frenata/rotazione spuria) */
    reset_supervisor();
    vl = 0;
    vr = 0;
    brake_glitches = 0U;
    for (k = 0U; k < 155U; k++) {
        int16_t tgt_l;
        int16_t tgt_r;
        g4_supervisor_U.selftest_ok = 1U;
        g4_supervisor_U.esp32_alive = 1U;
        g4_supervisor_U.h7_alive = 1U;
        g4_supervisor_U.g0_alive = 1U;
        g4_supervisor_U.joy_health = 1U;
        g4_supervisor_U.sonar_valid_mask = 7U;
        g4_supervisor_U.sonar_left_mm = 800U;
        g4_supervisor_U.sonar_right_mm = (k < 105U) ? 800U : 2000U;
        g4_supervisor_U.sonar_front_mm = ((k >= 3U) && (k < 55U)) ? 600U : 2500U;
        g4_supervisor_U.tof_min_mm = 1200U;
        g4_supervisor_U.tof_flags = 1U;
        g4_supervisor_U.batt_pct = 85U;
        g4_supervisor_U.temp_deci_c = 280;
        g4_supervisor_U.joy_y = (k < 5U) ? 0 : -1000;
        g4_supervisor_U.joy_x = 0;
        g4_supervisor_U.v_left_mms = vl;
        g4_supervisor_U.v_right_mms = vr;
        g4_supervisor_step();

        if (k >= 5U) {
            if ((g4_supervisor_Y.v_cmd_mms != -100) ||
                (g4_supervisor_Y.w_cmd_mrads != 0) ||
                (g4_supervisor_Y.brake_mode != 0U)) {
                brake_glitches++;
            }
        }
        tgt_l = (int16_t)(g4_supervisor_Y.v_cmd_mms - ((g4_supervisor_Y.w_cmd_mrads * 135) / 2000));
        tgt_r = (int16_t)(g4_supervisor_Y.v_cmd_mms + ((g4_supervisor_Y.w_cmd_mrads * 135) / 2000));
        vl = ramp_wheel_step(vl, tgt_l, (g4_supervisor_Y.brake_mode == 2U) ? 20 : 10);
        vr = ramp_wheel_step(vr, tgt_r, (g4_supervisor_Y.brake_mode == 2U) ? 20 : 10);
    }
    EXPECT_EQ_INT((long)brake_glitches, 0L, "8c sblocco durante retro: 0 frenate/rotazioni autonome quando si apre lato");

    /* 9. Fuga manuale in rotazione sul posto da 8c -> ostacolo sparisce -> si libera DX > 1 m e stick torna al centro
     *    -> nessuna rotazione autonoma nel verso opposto */
    reset_supervisor();
    vl = 0;
    vr = 0;
    brake_glitches = 0U;
    for (k = 0U; k < 155U; k++) {
        int16_t tgt_l;
        int16_t tgt_r;
        g4_supervisor_U.selftest_ok = 1U;
        g4_supervisor_U.esp32_alive = 1U;
        g4_supervisor_U.h7_alive = 1U;
        g4_supervisor_U.g0_alive = 1U;
        g4_supervisor_U.joy_health = 1U;
        g4_supervisor_U.sonar_valid_mask = 7U;
        g4_supervisor_U.sonar_left_mm = 800U;
        g4_supervisor_U.sonar_right_mm = (k < 105U) ? 800U : 2000U;
        g4_supervisor_U.sonar_front_mm = ((k >= 3U) && (k < 55U)) ? 600U : 2500U;
        g4_supervisor_U.tof_min_mm = 1200U;
        g4_supervisor_U.tof_flags = 1U;
        g4_supervisor_U.batt_pct = 85U;
        g4_supervisor_U.temp_deci_c = 280;
        g4_supervisor_U.joy_y = 0;
        g4_supervisor_U.joy_x = ((k >= 5U) && (k < 105U)) ? -500 : 0;
        g4_supervisor_U.v_left_mms = vl;
        g4_supervisor_U.v_right_mms = vr;
        g4_supervisor_step();

        if ((k >= 5U) && (k < 105U)) {
            if ((g4_supervisor_Y.v_cmd_mms != 0) ||
                (g4_supervisor_Y.w_cmd_mrads <= 0) ||
                (g4_supervisor_Y.brake_mode != 0U)) {
                brake_glitches++;
            }
        } else if (k >= 105U) {
            if ((g4_supervisor_Y.v_cmd_mms != 0) ||
                (g4_supervisor_Y.w_cmd_mrads != 0) ||
                (g4_supervisor_Y.brake_mode == 2U)) {
                brake_glitches++;
            }
        }
        tgt_l = (int16_t)(g4_supervisor_Y.v_cmd_mms - ((g4_supervisor_Y.w_cmd_mrads * 135) / 2000));
        tgt_r = (int16_t)(g4_supervisor_Y.v_cmd_mms + ((g4_supervisor_Y.w_cmd_mrads * 135) / 2000));
        vl = ramp_wheel_step(vl, tgt_l, (g4_supervisor_Y.brake_mode == 2U) ? 20 : 10);
        vr = ramp_wheel_step(vr, tgt_r, (g4_supervisor_Y.brake_mode == 2U) ? 20 : 10);
    }
    EXPECT_EQ_INT((long)brake_glitches, 0L, "8c sblocco durante rotazione: 0 rotazioni autonome opposte a stick centrato");
}

static void test_h7_mag_fault_can_uart_and_isolation(void)
{
    g4_app_bridge_t b;
    uint8_t s_cmd = 1U;
    uint8_t s_tof = 1U;
    uint8_t s_att = 1U;
    uint8_t s_joy = 1U;
    uint8_t s_g0 = 1U;
    uint8_t s_hlth = 1U;
    rover_can_frame_t f;
    struct rover_h7_health_t hlth_msg;
    uint8_t uart_bytes[ROVER_UART_FRAME_LEN];
    uint32_t k;

    reset_supervisor();
    g4_app_bridge_init(&b, G4_CAN_MODE_NORMAL, G4_UART_MODE_NORMAL);
    g4_app_bridge_set_selftest_ok(&b, true);
    g4_app_bridge_record_sonar(&b, G4_SONAR_ID_FRONT, G4_SONAR_READ_VALID, 2500U, false, 10U);
    g4_app_bridge_record_sonar(&b, G4_SONAR_ID_LEFT, G4_SONAR_READ_VALID, 2200U, false, 10U);
    g4_app_bridge_record_sonar(&b, G4_SONAR_ID_RIGHT, G4_SONAR_READ_VALID, 2100U, false, 10U);
    g4_app_bridge_update_env(&b, 2048U, 2048U, 928U, 1733U, 10U);

    /* 1. Entra in OPERATIONAL */
    for (k = 1U; k <= 3U; k++) {
        uint32_t t = k * 20U;
        feed_nominal_can(&b, t, 800, 0, 0U, &s_cmd, &s_tof, &s_att, &s_joy, &s_g0);
        (void)g4_app_bridge_build_supervisor_in(&b, t, &g4_supervisor_U);
        g4_supervisor_step();
        (void)g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y);
    }
    EXPECT_EQ_INT((int)b.mode.mode, (int)ROVER_MODE_NORMAL, "mag test: avvio NORMAL");

    /* 2a. Altri bit di 0x33 H7_HEALTH.fault_flags (0xFFFE, bit 0 = 0) NON devono accendere bit 8 */
    (void)memset(&hlth_msg, 0, sizeof(hlth_msg));
    (void)memset(&f, 0, sizeof(f));
    hlth_msg.batt_mv = 6000U;
    hlth_msg.batt_pct = 100U;
    hlth_msg.fault_flags = 0xFFFEU;
    f.id = ROVER_H7_HEALTH_FRAME_ID;
    f.dlc = ROVER_CAN_DLC;
    (void)rover_h7_health_pack(f.data, &hlth_msg, ROVER_CAN_DLC);
    (void)rover_msg_tx_finalize(f.data, &s_hlth);
    EXPECT_EQ_INT(g4_app_bridge_on_can_rx(&b, &f, 70U), G4_CAN_RX_OK, "RX 0x33 fault_flags=0xFFFE");
    (void)g4_app_bridge_build_supervisor_in(&b, 70U, &g4_supervisor_U);
    EXPECT_EQ_INT((int)(g4_supervisor_U.sensor_fault_mask & 0x0100U), 0, "altri bit fault_flags (0xFFFE) non settano bit 8");

    /* 2b. RX 0x33 H7_HEALTH con bit 0 letterale (0x0001 == ROVER_H7_FAULT_MAG) via CAN -> bit 8 -> DEGRADED_L1 */
    (void)memset(&hlth_msg, 0, sizeof(hlth_msg));
    (void)memset(&f, 0, sizeof(f));
    hlth_msg.batt_mv = 6000U;
    hlth_msg.batt_pct = 100U;
    hlth_msg.fault_flags = 0x0001U;
    f.id = ROVER_H7_HEALTH_FRAME_ID;
    f.dlc = ROVER_CAN_DLC;
    (void)rover_h7_health_pack(f.data, &hlth_msg, ROVER_CAN_DLC);
    (void)rover_msg_tx_finalize(f.data, &s_hlth);
    EXPECT_EQ_INT(g4_app_bridge_on_can_rx(&b, &f, 80U), G4_CAN_RX_OK, "RX 0x33 H7_HEALTH mag_fault");
    feed_nominal_can(&b, 80U, 800, 0, 0U, &s_cmd, &s_tof, &s_att, &s_joy, &s_g0);
    (void)g4_app_bridge_build_supervisor_in(&b, 80U, &g4_supervisor_U);
    EXPECT_TRUE((g4_supervisor_U.sensor_fault_mask & 0x0100U) != 0U, "mag_fault CAN (0x0001) setta bit 8");
    g4_supervisor_step();
    (void)g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y);
    EXPECT_EQ_INT((int)g4_supervisor_Y.op_mode, (int)ROVER_MODE_DEGRADED_L1, "mag_fault singolo -> DEGRADED_L1");
    EXPECT_EQ_INT((int)g4_supervisor_Y.degraded_level, 1, "mag_fault singolo -> degraded_level 1");

    /* 3. Secondo guasto non grave (IMU su G0) insieme a mag_fault -> DEGRADED_L2 */
    feed_nominal_can(&b, 100U, 800, 0, ROVER_G0_FAULT_IMU, &s_cmd, &s_tof, &s_att, &s_joy, &s_g0);
    (void)g4_app_bridge_build_supervisor_in(&b, 100U, &g4_supervisor_U);
    EXPECT_TRUE((g4_supervisor_U.sensor_fault_mask & 0x0110U) == 0x0110U, "mag_fault + IMU settano bit 8 e bit 4");
    g4_supervisor_step();
    (void)g4_app_bridge_apply_supervisor_out(&b, &g4_supervisor_Y);
    EXPECT_EQ_INT((int)g4_supervisor_Y.op_mode, (int)ROVER_MODE_DEGRADED_L2, "mag_fault + IMU -> DEGRADED_L2");
    EXPECT_EQ_INT((int)g4_supervisor_Y.degraded_level, 2, "mag_fault + IMU -> degraded_level 2");

    /* 3b. Scadenza 0x33 oltre ROVER_TIMEOUT_BOARD_MS (100 ms): a t=180 ms ancora valido, a t=181 ms cade */
    feed_nominal_can(&b, 180U, 800, 0, 0U, &s_cmd, &s_tof, &s_att, &s_joy, &s_g0);
    (void)g4_app_bridge_build_supervisor_in(&b, 180U, &g4_supervisor_U);
    EXPECT_TRUE((g4_supervisor_U.sensor_fault_mask & 0x0100U) != 0U, "0x33 ancora valido a 100 ms esatti");
    (void)g4_app_bridge_build_supervisor_in(&b, 181U, &g4_supervisor_U);
    EXPECT_EQ_INT((int)(g4_supervisor_U.sensor_fault_mask & 0x0100U), 0, "0x33 scaduto a 101 ms azzera bit 8");

    /* 4. Fallback UART: 0x33 H7_HEALTH scade su CAN (t=300 ms) ma arriva fresco via UART */
    (void)memset(&f, 0, sizeof(f));
    f.id = ROVER_H7_HEALTH_FRAME_ID;
    f.dlc = ROVER_CAN_DLC;
    (void)rover_h7_health_pack(f.data, &hlth_msg, ROVER_CAN_DLC);
    (void)rover_msg_tx_finalize(f.data, &s_hlth);
    EXPECT_EQ_INT((int)rover_uart_encode(&f, uart_bytes), (int)ROVER_MSG_OK, "encode 0x33 su UART backup");
    for (k = 0U; k < ROVER_UART_FRAME_LEN; k++) {
        (void)g4_app_bridge_on_uart_byte(&b, uart_bytes[k], 300U);
    }
    (void)g4_app_bridge_build_supervisor_in(&b, 300U, &g4_supervisor_U);
    EXPECT_TRUE((g4_supervisor_U.sensor_fault_mask & 0x0100U) != 0U, "mag_fault via UART backup setta bit 8");

    /* 5. Con H7 isolata, mag_fault (residente su H7) NON va contato in sensor_fault_mask */
    b.mode.h7_isolated = true;
    (void)g4_app_bridge_build_supervisor_in(&b, 300U, &g4_supervisor_U);
    EXPECT_EQ_INT((int)(g4_supervisor_U.sensor_fault_mask & 0x0100U), 0, "H7 isolata sopprime bit 8 (no doppio conteggio)");
}

int main(void)
{
    /* In LOOPBACK, un frame non gestito da on_uart_frame (es. 0x21) non deve aggiornare stats/liveness */
    {
        g4_app_bridge_t lb;
        rover_can_frame_t unknown_f;

        g4_app_bridge_init(&lb, G4_CAN_MODE_NORMAL, G4_UART_MODE_LOOPBACK);
        (void)memset(&unknown_f, 0, sizeof(unknown_f));
        unknown_f.id = ROVER_CMD_G4_FRAME_ID;
        unknown_f.dlc = ROVER_CAN_DLC;
        EXPECT_TRUE(!g4_app_bridge_on_uart_frame(&lb, &unknown_f, 50U),
                    "loopback frame non gestito deve restituire false");
        EXPECT_TRUE(lb.uart_link.stats.rx_frames_ok == 0U,
                    "frame non gestito non deve incrementare rx_frames_ok");
        EXPECT_TRUE(!lb.uart_link.stats.has_rx_ok,
                    "frame non gestito non deve marcare has_rx_ok");
    }

    test_defensive_nulls();
    test_nominal_loop_sign_and_pacing();
    test_uart_backup_fallback();
    test_h7_isolation_no_double_fault_and_isolate_tx();
    test_estop_bypass_and_fail_silent();
    test_remote_events_and_g0_encoder_fault();
    test_degraded_recovery_and_temp_hw_fault();
    test_batt_4cells_hold_and_g0_silent();
    test_closed_loop_manual_escape_no_chatter();
    test_h7_mag_fault_can_uart_and_isolation();

    (void)printf("Unit test g4_app_bridge host: %lu asserzioni eseguite, %lu fallite.\n",
                 (unsigned long)g_tests_run,
                 (unsigned long)g_tests_failed);

    return (g_tests_failed == 0U) ? EXIT_SUCCESS : EXIT_FAILURE;
}
