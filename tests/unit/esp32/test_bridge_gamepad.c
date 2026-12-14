/**
 * @file test_bridge_gamepad.c
 * @brief Unit test host per modulo bridge_gamepad (scaling, deadzone, FSM click/combo, frame CAN 0x3A).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "bridge_gamepad.h"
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

/* Test 1: riposo (-4, -4) -> deadzone (0, 0) e scala/segni corretti */
static void test_deadzone_and_scaling(void)
{
    bridge_gamepad_state_t st;
    bridge_gamepad_raw_t raw = {0};
    bridge_gamepad_cmd_t cmd = {0};

    bridge_gamepad_init(&st);
    raw.connected = true;

    raw.axis_x = -4;
    raw.axis_y = -4;
    bridge_gamepad_step(&st, &raw, 100U, &cmd);
    check_cond((cmd.joy_v_permille == 0) &&
               (cmd.joy_w_permille == 0) &&
               (cmd.joy_health == (uint8_t)ROVER_JOY_HEALTH_OK),
               "test_deadzone_and_scaling", "riposo (-4,-4) assorbito in deadzone");

    /* Tutto avanti (-512) e tutto a sinistra (-512) -> +1000, +1000 */
    raw.axis_x = -512;
    raw.axis_y = -512;
    bridge_gamepad_step(&st, &raw, 120U, &cmd);
    check_cond((cmd.joy_v_permille == 1000) && (cmd.joy_w_permille == 1000),
               "test_deadzone_and_scaling", "avanti+sinistra = (+1000, +1000)");

    /* Tutto indietro (+508) e tutto a destra (+508) -> -1000, -1000 */
    raw.axis_x = 508;
    raw.axis_y = 508;
    bridge_gamepad_step(&st, &raw, 140U, &cmd);
    check_cond((cmd.joy_v_permille == -1000) && (cmd.joy_w_permille == -1000),
               "test_deadzone_and_scaling", "indietro+destra = (-1000, -1000)");
}

/* Test 2: guasto asse fuori range continuo >= 100 ms */
static void test_axis_fault_hold(void)
{
    bridge_gamepad_state_t st;
    bridge_gamepad_raw_t raw = {0};
    bridge_gamepad_cmd_t cmd = {0};

    bridge_gamepad_init(&st);
    raw.connected = true;
    raw.axis_x = 700;
    raw.axis_y = 0;

    bridge_gamepad_step(&st, &raw, 1000U, &cmd);
    check_cond(cmd.joy_health == (uint8_t)ROVER_JOY_HEALTH_OK,
               "test_axis_fault_hold", "picco singolo sotto 100 ms non ancora fault");

    bridge_gamepad_step(&st, &raw, 1080U, &cmd);
    check_cond(cmd.joy_health == (uint8_t)ROVER_JOY_HEALTH_OK,
               "test_axis_fault_hold", "80 ms non ancora fault");

    bridge_gamepad_step(&st, &raw, 1100U, &cmd);
    check_cond((cmd.joy_health == (uint8_t)ROVER_JOY_HEALTH_FAULT) &&
               (cmd.joy_v_permille == 0) &&
               (cmd.joy_w_permille == 0),
               "test_axis_fault_hold", ">= 100 ms azzera comandi e alza FAULT");

    raw.axis_x = 0;
    bridge_gamepad_step(&st, &raw, 1120U, &cmd);
    check_cond(cmd.joy_health == (uint8_t)ROVER_JOY_HEALTH_OK,
               "test_axis_fault_hold", "ritorno in range ripristina HEALTH_OK");
}

/* Test 3: bit 0 di buttons_state riservato (sempre 0, nessun E-Stop locale su B) */
static void test_bit0_reserved_always_zero(void)
{
    bridge_gamepad_state_t st;
    bridge_gamepad_raw_t raw = {0};
    bridge_gamepad_cmd_t cmd = {0};

    bridge_gamepad_init(&st);
    raw.connected = true;
    raw.buttons = 0x0002U; /* Pulsante B su 8BitDo Android */

    bridge_gamepad_step(&st, &raw, 200U, &cmd);
    check_cond(((cmd.buttons_state & ROVER_JOY_BTN_RESERVED_BIT) == 0U) &&
               (cmd.joy_health == (uint8_t)ROVER_JOY_HEALTH_OK),
               "test_bit0_reserved", "pulsante B non alza bit 0 riservato");

    raw.buttons = (uint16_t)(0x0002U | BRIDGE_GP_BTN_ACTION_MASK);
    bridge_gamepad_step(&st, &raw, 220U, &cmd);
    check_cond(((cmd.buttons_state & ROVER_JOY_BTN_RESERVED_BIT) == 0U) &&
               ((cmd.buttons_state & ROVER_JOY_BTN_ACTION_BIT) != 0U),
               "test_bit0_reserved", "bit 0 resta 0 anche con azione A premuta");
}

/* Test 4: 1 click e 2 click su A */
static void test_action_single_and_double_click(void)
{
    bridge_gamepad_state_t st;
    bridge_gamepad_raw_t raw = {0};
    bridge_gamepad_cmd_t cmd = {0};

    /* 1-click */
    bridge_gamepad_init(&st);
    raw.connected = true;
    raw.buttons = BRIDGE_GP_BTN_ACTION_MASK;
    bridge_gamepad_step(&st, &raw, 1000U, &cmd);
    check_cond((cmd.buttons_state & ROVER_JOY_BTN_ACTION_BIT) != 0U,
               "test_action_clicks", "A premuto imposta ACTION_BIT");

    raw.buttons = 0U;
    bridge_gamepad_step(&st, &raw, 1100U, &cmd);
    check_cond((cmd.buttons_state & ROVER_JOY_BTN_CLICK_180_BIT) == 0U,
               "test_action_clicks", "subito al rilascio attende finestra 400 ms");

    bridge_gamepad_step(&st, &raw, 1500U, &cmd);
    check_cond((cmd.buttons_state & ROVER_JOY_BTN_CLICK_180_BIT) != 0U,
               "test_action_clicks", "dopo 400 ms emette CLICK_180_BIT");

    bridge_gamepad_step(&st, &raw, 1620U, &cmd);
    check_cond((cmd.buttons_state & ROVER_JOY_BTN_CLICK_180_BIT) == 0U,
               "test_action_clicks", "impulso CLICK_180 si spegne dopo 100 ms");

    /* 2-click entro 400 ms */
    raw.buttons = BRIDGE_GP_BTN_ACTION_MASK;
    bridge_gamepad_step(&st, &raw, 2000U, &cmd);
    raw.buttons = 0U;
    bridge_gamepad_step(&st, &raw, 2080U, &cmd);
    raw.buttons = BRIDGE_GP_BTN_ACTION_MASK;
    bridge_gamepad_step(&st, &raw, 2180U, &cmd);
    raw.buttons = 0U;
    bridge_gamepad_step(&st, &raw, 2240U, &cmd);
    check_cond(((cmd.buttons_state & ROVER_JOY_BTN_CLICK_AUTO_BIT) != 0U) &&
               ((cmd.buttons_state & ROVER_JOY_BTN_CLICK_180_BIT) == 0U),
               "test_action_clicks", "2-click entro 400 ms emette CLICK_AUTO_BIT");
}

/* Test 5: combo retromarcia (A + stick indietro >= 800 ms) */
static void test_reverse_combo_hold(void)
{
    bridge_gamepad_state_t st;
    bridge_gamepad_raw_t raw = {0};
    bridge_gamepad_cmd_t cmd = {0};

    bridge_gamepad_init(&st);
    raw.connected = true;
    raw.axis_y = 300; /* indietro (~ -590 permille) */
    raw.buttons = BRIDGE_GP_BTN_ACTION_MASK;

    bridge_gamepad_step(&st, &raw, 5000U, &cmd);
    check_cond((cmd.buttons_state & ROVER_JOY_BTN_REV_COMBO_BIT) == 0U,
               "test_reverse_combo", "a 0 ms combo non ancora attiva");

    bridge_gamepad_step(&st, &raw, 5780U, &cmd);
    check_cond((cmd.buttons_state & ROVER_JOY_BTN_REV_COMBO_BIT) == 0U,
               "test_reverse_combo", "a 780 ms combo non ancora attiva");

    bridge_gamepad_step(&st, &raw, 5800U, &cmd);
    check_cond((cmd.buttons_state & ROVER_JOY_BTN_REV_COMBO_BIT) != 0U,
               "test_reverse_combo", "a 800 ms combo retromarcia attiva");

    /* Rilascio A disattiva combo e NON genera 1-click */
    raw.buttons = 0U;
    bridge_gamepad_step(&st, &raw, 5900U, &cmd);
    check_cond((cmd.buttons_state & ROVER_JOY_BTN_REV_COMBO_BIT) == 0U,
               "test_reverse_combo", "rilascio A disattiva REV_COMBO_BIT");
    bridge_gamepad_step(&st, &raw, 6400U, &cmd);
    check_cond((cmd.buttons_state & ROVER_JOY_BTN_CLICK_180_BIT) == 0U,
               "test_reverse_combo", "dopo combo rilascio A non genera click spuri");
}

/* Test 6: disconnessione e pack/unpack frame CAN 0x3A */
static void test_disconnect_and_can_pack(void)
{
    bridge_gamepad_state_t st;
    bridge_gamepad_raw_t raw = {0};
    bridge_gamepad_cmd_t cmd = {0};
    uint8_t frame[ROVER_CAN_DLC];
    uint8_t seq = 7U;
    rover_seq_rx_t rx_ctx;
    struct rover_esp32_joystick_t unpacked;

    bridge_gamepad_init(&st);
    rover_seq_rx_init(&rx_ctx);

    raw.connected = true;
    raw.axis_y = -254;
    raw.axis_x = 0;
    bridge_gamepad_step(&st, &raw, 100U, &cmd);

    /* Pack & validate CAN 0x3A */
    check_cond(bridge_gamepad_pack_frame(&cmd, &seq, frame),
               "test_disconnect_and_can_pack", "pack_frame ok");
    check_cond((seq == 8U) && (rover_msg_rx_validate(frame, &rx_ctx) == ROVER_MSG_OK),
               "test_disconnect_and_can_pack", "seq incrementato e rx_validate ok");
    (void)rover_esp32_joystick_init(&unpacked);
    check_cond((rover_esp32_joystick_unpack(&unpacked, frame, sizeof(frame)) == 0) &&
               (unpacked.joy_v_permille == cmd.joy_v_permille) &&
               (unpacked.joy_health == (uint8_t)ROVER_JOY_HEALTH_OK),
               "test_disconnect_and_can_pack", "unpack campo 0x3A coerente");

    /* Transizione a disconnesso */
    raw.connected = false;
    bridge_gamepad_step(&st, &raw, 120U, &cmd);
    check_cond(cmd.disconnect_event &&
               (cmd.joy_v_permille == 0) &&
               (cmd.joy_w_permille == 0) &&
               (cmd.buttons_state == 0U) &&
               (cmd.joy_health == (uint8_t)ROVER_JOY_HEALTH_DISCONNECTED),
               "test_disconnect_and_can_pack", "disconnessione azzera comandi e alza disconnect_event");

    /* Secondo step disconnesso non ripete disconnect_event e pack resta valido per TX 20 ms */
    bridge_gamepad_step(&st, &raw, 140U, &cmd);
    check_cond(!cmd.disconnect_event,
               "test_disconnect_and_can_pack", "disconnect_event solo sul fronte di perdita");

    check_cond(bridge_gamepad_pack_frame(&cmd, &seq, frame) &&
               (seq == 9U) &&
               (rover_msg_rx_validate(frame, &rx_ctx) == ROVER_MSG_OK) &&
               (rover_esp32_joystick_unpack(&unpacked, frame, sizeof(frame)) == 0) &&
               (unpacked.joy_v_permille == 0) &&
               (unpacked.joy_w_permille == 0) &&
               (unpacked.buttons_state == 0U) &&
               (unpacked.joy_health == (uint8_t)ROVER_JOY_HEALTH_DISCONNECTED),
               "test_disconnect_and_can_pack", "0x3A pacchettizzabile anche a pad disconnesso (health=0)");
}

int main(void)
{
    test_deadzone_and_scaling();
    test_axis_fault_hold();
    test_bit0_reserved_always_zero();
    test_action_single_and_double_click();
    test_reverse_combo_hold();
    test_disconnect_and_can_pack();

    printf("\nRisultato: %u/%u test superati.\n",
           g_tests_run - g_tests_failed, g_tests_run);

    return (g_tests_failed == 0U) ? 0 : 1;
}
