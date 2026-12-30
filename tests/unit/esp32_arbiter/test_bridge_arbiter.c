/**
 * @file test_bridge_arbiter.c
 * @brief Suite di unit test host per l'arbitro puro C (bridge_arbiter).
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

#include "bridge_arbiter.h"
#include "rover.h"
#include "rover_msg.h"
#include "rover_params.h"

static uint32_t g_tests_run = 0U;
static uint32_t g_tests_failed = 0U;

static void check_cond(bool cond, const char *test_name, const char *detail)
{
    g_tests_run++;
    if (cond) {
        printf("[PASS] %s: %s\n", test_name, detail);
    } else {
        printf("[FAIL] %s: %s\n", test_name, detail);
        g_tests_failed++;
    }
}

static rover_can_frame_t make_cmd_frame(bool is_h7, int16_t v_mms, int16_t w_mrads, uint8_t *seq)
{
    rover_can_frame_t frame = {0};

    frame.dlc = ROVER_CAN_DLC;
    if (is_h7) {
        struct rover_cmd_h7_t m = {0};
        m.v_cmd_mms = v_mms;
        m.omega_cmd_mrads = w_mrads;
        m.brake_mode = (uint8_t)ROVER_BRAKE_NONE;
        m.op_mode = (uint8_t)ROVER_MODE_NORMAL;
        m.fsm_state = 1U;
        frame.id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
        (void)rover_cmd_h7_pack(frame.data, &m, ROVER_CAN_DLC);
    } else {
        struct rover_cmd_g4_t m = {0};
        m.v_cmd_mms = v_mms;
        m.omega_cmd_mrads = w_mrads;
        m.brake_mode = (uint8_t)ROVER_BRAKE_NONE;
        m.op_mode = (uint8_t)ROVER_MODE_DEGRADED_L1;
        m.fsm_state = 2U;
        frame.id = (uint16_t)ROVER_CMD_G4_FRAME_ID;
        (void)rover_cmd_g4_pack(frame.data, &m, ROVER_CAN_DLC);
    }
    (void)rover_msg_tx_finalize(frame.data, seq);

    return frame;
}

static rover_can_frame_t make_cmd_g4_with_mode(int16_t v_mms,
                                               int16_t w_mrads,
                                               rover_op_mode_t op_mode,
                                               rover_brake_mode_t brake_mode,
                                               uint8_t *seq)
{
    rover_can_frame_t frame = {0};
    struct rover_cmd_g4_t m = {0};

    frame.dlc = ROVER_CAN_DLC;
    frame.id = (uint16_t)ROVER_CMD_G4_FRAME_ID;
    m.v_cmd_mms = v_mms;
    m.omega_cmd_mrads = w_mrads;
    m.brake_mode = (uint8_t)brake_mode;
    m.op_mode = (uint8_t)op_mode;
    m.fsm_state = (op_mode == ROVER_MODE_STOP) ? 4U : 2U;
    (void)rover_cmd_g4_pack(frame.data, &m, ROVER_CAN_DLC);
    (void)rover_msg_tx_finalize(frame.data, seq);

    return frame;
}

static rover_can_frame_t make_estop_frame(bool is_h7, uint8_t reason, uint8_t *seq)
{
    rover_can_frame_t frame = {0};

    frame.dlc = ROVER_CAN_DLC;
    if (is_h7) {
        struct rover_estop_h7_t m = {0};
        m.reason = reason;
        m.source_board = (uint8_t)ROVER_BOARD_H7;
        frame.id = (uint16_t)ROVER_ESTOP_H7_FRAME_ID;
        (void)rover_estop_h7_pack(frame.data, &m, ROVER_CAN_DLC);
    } else {
        struct rover_estop_g4_t m = {0};
        m.reason = reason;
        m.source_board = (uint8_t)ROVER_BOARD_G4;
        frame.id = (uint16_t)ROVER_ESTOP_G4_FRAME_ID;
        (void)rover_estop_g4_pack(frame.data, &m, ROVER_CAN_DLC);
    }
    (void)rover_msg_tx_finalize(frame.data, seq);

    return frame;
}

static rover_can_frame_t make_isolate_frame(bool from_h7, uint8_t target_board, uint8_t *seq)
{
    rover_can_frame_t frame = {0};

    frame.dlc = ROVER_CAN_DLC;
    if (from_h7) {
        struct rover_isolate_h7_t m = {0};
        m.target_board = target_board;
        m.reason = 1U;
        frame.id = (uint16_t)ROVER_ISOLATE_H7_FRAME_ID;
        (void)rover_isolate_h7_pack(frame.data, &m, ROVER_CAN_DLC);
    } else {
        struct rover_isolate_g4_t m = {0};
        m.target_board = target_board;
        m.reason = 2U;
        frame.id = (uint16_t)ROVER_ISOLATE_G4_FRAME_ID;
        (void)rover_isolate_g4_pack(frame.data, &m, ROVER_CAN_DLC);
    }
    (void)rover_msg_tx_finalize(frame.data, seq);

    return frame;
}

/* 1. Init e NULL-safety */
static void test_init_and_null_safety(void)
{
    bridge_arbiter_t arb;
    bridge_arbiter_snapshot_t snap = {0};
    bridge_arbiter_action_t act = {0};
    rover_can_frame_t frame = {0};

    bridge_arbiter_init(&arb);
    bridge_arbiter_init(NULL);

    check_cond((!bridge_arbiter_start(NULL, 100U)) &&
               (!bridge_arbiter_get_snapshot(NULL, &snap)) &&
               (!bridge_arbiter_get_snapshot(&arb, NULL)) &&
               (!bridge_arbiter_build_status_frame(NULL, 0U, 0U, false, &frame)) &&
               (!bridge_arbiter_build_status_frame(&arb, 0U, 0U, false, NULL)) &&
               (!bridge_arbiter_request_recovery(NULL, true, true, 100U)),
               "test_init_and_null_safety", "protezioni NULL sicure");

    bridge_arbiter_on_can_rx(NULL, &frame, 100U, &act);
    bridge_arbiter_on_can_rx(&arb, NULL, 100U, &act);
    bridge_arbiter_tick(NULL, 100U, true, &act);
    bridge_arbiter_force_stop(NULL, BRIDGE_ARB_STOP_EXTERNAL);

    check_cond(bridge_arbiter_get_snapshot(&arb, &snap) &&
               (snap.mode == BRIDGE_ARB_MODE_INIT) &&
               (snap.active_master == ROVER_MASTER_NONE) &&
               (snap.isolated_mask == 0U),
               "test_init_and_null_safety", "stato iniziale INIT con master NONE");
}

/* 2. NORMAL: forwarding esclusivo 0x20 CMD_H7, 0x21 in standby caldo */
static void test_normal_exclusive_forwarding(void)
{
    bridge_arbiter_t arb;
    bridge_arbiter_action_t act = {0};
    bridge_arbiter_snapshot_t snap = {0};
    uint8_t seq_h7 = 0U;
    uint8_t seq_g4 = 0U;
    rover_can_frame_t fh7;
    rover_can_frame_t fg4;

    bridge_arbiter_init(&arb);
    check_cond(bridge_arbiter_start(&arb, 1000U) && (!bridge_arbiter_start(&arb, 1010U)),
               "test_normal_fwd", "start ammette solo INIT -> NORMAL");

    fh7 = make_cmd_frame(true, (int16_t)200, (int16_t)0, &seq_h7);
    fg4 = make_cmd_frame(false, (int16_t)120, (int16_t)0, &seq_g4);

    bridge_arbiter_on_can_rx(&arb, &fh7, 1020U, &act);
    check_cond(act.forward_to_uart && (!act.trigger_estop) && (!act.entered_degraded),
               "test_normal_fwd", "0x20 CMD_H7 inoltrato in NORMAL");

    bridge_arbiter_on_can_rx(&arb, &fg4, 1025U, &act);
    check_cond((!act.forward_to_uart) && (!act.trigger_estop) && (!act.entered_degraded),
               "test_normal_fwd", "0x21 CMD_G4 non inoltrato in NORMAL");

    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond((snap.stats.fwd_h7_cmds == 1U) &&
               (snap.stats.fwd_g4_cmds == 0U) &&
               (snap.stats.rx_standby_g4_cmds == 1U) &&
               (snap.h7_last_hb_ms == 1020U) &&
               (snap.g4_last_hb_ms == 1025U),
               "test_normal_fwd", "heartbeat aggiornati e contatori esatti");
}

/* 3. Failover H7 -> G4 esatto a 149/150 ms */
static void test_failover_h7_to_g4_boundary(void)
{
    bridge_arbiter_t arb;
    bridge_arbiter_action_t act = {0};
    bridge_arbiter_snapshot_t snap = {0};
    uint8_t seq_g4 = 0U;
    rover_can_frame_t fg4;

    bridge_arbiter_init(&arb);
    (void)bridge_arbiter_start(&arb, 1000U);

    fg4 = make_cmd_frame(false, (int16_t)100, (int16_t)0, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fg4, 1100U, &act);

    bridge_arbiter_tick(&arb, 1149U, true, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond((snap.mode == BRIDGE_ARB_MODE_NORMAL) &&
               (snap.active_master == ROVER_MASTER_H7) &&
               (!act.entered_degraded),
               "test_failover_boundary", "a 149 ms resta in NORMAL su H7");

    bridge_arbiter_tick(&arb, 1150U, true, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(act.entered_degraded &&
               (!act.trigger_estop) &&
               (snap.mode == BRIDGE_ARB_MODE_DEGRADED) &&
               (snap.active_master == ROVER_MASTER_G4) &&
               (snap.isolated_mask == ROVER_ISOLATED_H7_BIT) &&
               ((snap.fault_flags & BRIDGE_ARB_FAULT_H7_TIMEOUT) != 0U) &&
               (snap.stats.failover_h7_to_g4_count == 1U),
               "test_failover_boundary", "a 150 ms commuta in DEGRADED su G4 isolando H7");
}

/* 4. Isolamento permanente H7 anche dopo riavvio */
static void test_permanent_isolation_after_reboot(void)
{
    bridge_arbiter_t arb;
    bridge_arbiter_action_t act = {0};
    bridge_arbiter_snapshot_t snap = {0};
    uint8_t seq_g4 = 0U;
    uint8_t seq_h7 = 0U;
    rover_can_frame_t fg4;
    rover_can_frame_t fh7;
    rover_can_frame_t fiso;
    rover_can_frame_t festop;

    bridge_arbiter_init(&arb);
    (void)bridge_arbiter_start(&arb, 1000U);

    fg4 = make_cmd_frame(false, (int16_t)110, (int16_t)0, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fg4, 1120U, &act);
    bridge_arbiter_tick(&arb, 1150U, true, &act);

    /* H7 si riavvia e manda 0x20, 0x18 e 0x10: tutto ignorato */
    fh7 = make_cmd_frame(true, (int16_t)250, (int16_t)0, &seq_h7);
    fiso = make_isolate_frame(true, (uint8_t)ROVER_BOARD_G4, &seq_h7);
    festop = make_estop_frame(true, 1U, &seq_h7);

    bridge_arbiter_on_can_rx(&arb, &fh7, 1160U, &act);
    check_cond(!act.forward_to_uart, "test_perm_isolation", "0x20 da H7 isolata ignorato");
    bridge_arbiter_on_can_rx(&arb, &fiso, 1165U, &act);
    check_cond((!act.trigger_estop), "test_perm_isolation", "0x18 da H7 isolata ignorato");
    bridge_arbiter_on_can_rx(&arb, &festop, 1170U, &act);
    check_cond((!act.trigger_estop), "test_perm_isolation", "0x10 da H7 isolata ignorato");

    fg4 = make_cmd_frame(false, (int16_t)115, (int16_t)50, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fg4, 1175U, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);

    check_cond(act.forward_to_uart &&
               (snap.mode == BRIDGE_ARB_MODE_DEGRADED) &&
               (snap.active_master == ROVER_MASTER_G4) &&
               (snap.isolated_mask == ROVER_ISOLATED_H7_BIT) &&
               (snap.stats.rx_ignored_isolated == 3U) &&
               (snap.stats.fwd_g4_cmds == 1U),
               "test_perm_isolation", "0x21 G4 inoltrato e contatori isolamento esatti");
}

/* 5. Doppia avaria 200 ms (sequenziale e simultanea) */
static void test_dual_timeout_stop(void)
{
    bridge_arbiter_t arb;
    bridge_arbiter_action_t act = {0};
    bridge_arbiter_snapshot_t snap = {0};
    uint8_t seq_g4 = 0U;
    rover_can_frame_t fg4;

    /* Caso A: H7 muore a 150 ms, G4 ultimo frame a 1100 ms -> muore a 1300 ms */
    bridge_arbiter_init(&arb);
    (void)bridge_arbiter_start(&arb, 1000U);
    fg4 = make_cmd_frame(false, (int16_t)100, (int16_t)0, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fg4, 1100U, &act);
    bridge_arbiter_tick(&arb, 1150U, true, &act);

    bridge_arbiter_tick(&arb, 1299U, true, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond((snap.mode == BRIDGE_ARB_MODE_DEGRADED) && (!act.trigger_estop),
               "test_dual_timeout", "a 199 ms in DEGRADED resta attiva");

    bridge_arbiter_tick(&arb, 1300U, true, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(act.trigger_estop &&
               (act.estop_reason == BRIDGE_ARB_STOP_DUAL_TIMEOUT) &&
               (snap.mode == BRIDGE_ARB_MODE_STOP) &&
               (snap.active_master == ROVER_MASTER_NONE) &&
               (snap.isolated_mask == (ROVER_ISOLATED_H7_BIT | ROVER_ISOLATED_G4_BIT)) &&
               ((snap.fault_flags & BRIDGE_ARB_FAULT_DUAL_TIMEOUT) != 0U),
               "test_dual_timeout", "a 200 ms entra in STOP DUAL_TIMEOUT");

    /* Caso B: salto diretto >= 200 ms di silenzio su entrambe in NORMAL */
    bridge_arbiter_init(&arb);
    (void)bridge_arbiter_start(&arb, 2000U);
    bridge_arbiter_tick(&arb, 2200U, true, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(act.trigger_estop &&
               (snap.mode == BRIDGE_ARB_MODE_STOP) &&
               (snap.stop_reason == BRIDGE_ARB_STOP_DUAL_TIMEOUT),
               "test_dual_timeout", "salto diretto >= 200 ms in NORMAL -> STOP");
}

/* 6. Comandi espliciti ISOLATE_H7 (0x18) e ISOLATE_G4 (0x19) - Spec. 4.5 */
static void test_isolate_commands_and_mutual_stop(void)
{
    bridge_arbiter_t arb;
    bridge_arbiter_action_t act = {0};
    bridge_arbiter_snapshot_t snap = {0};
    uint8_t seq_h7 = 0U;
    uint8_t seq_g4 = 0U;
    rover_can_frame_t fiso_g4;
    rover_can_frame_t fiso_h7;
    rover_can_frame_t fh7;
    rover_can_frame_t fg4;

    /* Spec. 4.5: con H7 viva, 0x19 ISOLATE_G4(H7) NON puo isolare H7 */
    bridge_arbiter_init(&arb);
    (void)bridge_arbiter_start(&arb, 1000U);
    fiso_g4 = make_isolate_frame(false, (uint8_t)ROVER_BOARD_H7, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fiso_g4, 1020U, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond((!act.entered_degraded) &&
               (!act.trigger_estop) &&
               (snap.mode == BRIDGE_ARB_MODE_NORMAL) &&
               (snap.active_master == ROVER_MASTER_H7) &&
               (snap.isolated_mask == 0U) &&
               (snap.g4_last_hb_ms == 1020U) &&
               (snap.stats.rx_ignored_non_master == 1U),
               "test_isolate_cmds", "0x19 ISOLATE_G4(H7) ignorato finche H7 e viva (Spec. 4.5)");

    /* Auto-isolamento 0x19 ISOLATE_G4(G4) ammesso -> DEGRADED su H7 */
    fiso_g4 = make_isolate_frame(false, (uint8_t)ROVER_BOARD_G4, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fiso_g4, 1030U, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(act.entered_degraded &&
               (snap.mode == BRIDGE_ARB_MODE_DEGRADED) &&
               (snap.active_master == ROVER_MASTER_H7) &&
               (snap.isolated_mask == ROVER_ISOLATED_G4_BIT) &&
               ((snap.fault_flags & BRIDGE_ARB_FAULT_G4_ISOLATED_CMD) != 0U),
               "test_isolate_cmds", "0x19 ISOLATE_G4(G4) auto-isolamento ammesso -> DEGRADED/H7");

    /* 0x18 da H7 isola G4 -> DEGRADED su H7, poi auto-isolamento H7 -> STOP */
    bridge_arbiter_init(&arb);
    (void)bridge_arbiter_start(&arb, 1000U);
    seq_h7 = 0U;
    seq_g4 = 0U;
    fiso_h7 = make_isolate_frame(true, (uint8_t)ROVER_BOARD_G4, &seq_h7);
    bridge_arbiter_on_can_rx(&arb, &fiso_h7, 1020U, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(act.entered_degraded &&
               (snap.mode == BRIDGE_ARB_MODE_DEGRADED) &&
               (snap.active_master == ROVER_MASTER_H7) &&
               (snap.isolated_mask == ROVER_ISOLATED_G4_BIT),
               "test_isolate_cmds", "0x18 ISOLATE_H7(G4) isola G4 e mantiene H7");

    fh7 = make_cmd_frame(true, (int16_t)120, (int16_t)0, &seq_h7);
    bridge_arbiter_on_can_rx(&arb, &fh7, 1040U, &act);
    check_cond(act.forward_to_uart, "test_isolate_cmds", "0x20 H7 continua in DEGRADED/H7");

    fg4 = make_cmd_frame(false, (int16_t)100, (int16_t)0, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fg4, 1045U, &act);
    check_cond(!act.forward_to_uart, "test_isolate_cmds", "0x21 G4 isolata ignorato");

    /* H7 isola se stessa con G4 gia isolata -> STOP BOTH_ISOLATED */
    fiso_h7 = make_isolate_frame(true, (uint8_t)ROVER_BOARD_H7, &seq_h7);
    bridge_arbiter_on_can_rx(&arb, &fiso_h7, 1060U, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(act.trigger_estop &&
               (act.estop_reason == BRIDGE_ARB_STOP_BOTH_ISOLATED) &&
               (snap.mode == BRIDGE_ARB_MODE_STOP) &&
               (snap.isolated_mask == (ROVER_ISOLATED_H7_BIT | ROVER_ISOLATED_G4_BIT)),
               "test_isolate_cmds", "isolamento di entrambe le board -> STOP BOTH_ISOLATED");
}

/* 7. Timeout G4 a 150 ms con H7 viva */
static void test_g4_timeout_with_h7_alive(void)
{
    bridge_arbiter_t arb;
    bridge_arbiter_action_t act = {0};
    bridge_arbiter_snapshot_t snap = {0};
    uint8_t seq_h7 = 0U;
    rover_can_frame_t fh7;

    bridge_arbiter_init(&arb);
    (void)bridge_arbiter_start(&arb, 1000U);

    fh7 = make_cmd_frame(true, (int16_t)180, (int16_t)0, &seq_h7);
    bridge_arbiter_on_can_rx(&arb, &fh7, 1100U, &act);
    bridge_arbiter_tick(&arb, 1150U, true, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);

    check_cond(act.entered_degraded &&
               (snap.mode == BRIDGE_ARB_MODE_DEGRADED) &&
               (snap.active_master == ROVER_MASTER_H7) &&
               (snap.isolated_mask == ROVER_ISOLATED_G4_BIT) &&
               ((snap.fault_flags & BRIDGE_ARB_FAULT_G4_TIMEOUT) != 0U) &&
               (snap.stats.g4_isolated_count == 1U),
               "test_g4_timeout", "silenzio G4 >= 150 ms -> DEGRADED con master H7");

    /* Se ora muore anche H7 per 200 ms -> STOP */
    bridge_arbiter_tick(&arb, 1300U, true, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(act.trigger_estop &&
               (snap.mode == BRIDGE_ARB_MODE_STOP) &&
               (snap.stop_reason == BRIDGE_ARB_STOP_DUAL_TIMEOUT),
               "test_g4_timeout", "perdita successiva H7 a 200 ms -> STOP");
}

/* 8. ESTOP CAN (0x10 / 0x11) secondo Spec. 4.5/4.7 e scarto comandi in STOP */
static void test_can_estop_and_drop_in_stop(void)
{
    bridge_arbiter_t arb;
    bridge_arbiter_action_t act = {0};
    bridge_arbiter_snapshot_t snap = {0};
    uint8_t seq_h7 = 0U;
    uint8_t seq_g4 = 0U;
    rover_can_frame_t festop;
    rover_can_frame_t fh7;
    rover_can_frame_t fg4;

    bridge_arbiter_init(&arb);
    (void)bridge_arbiter_start(&arb, 1000U);

    /* Spec. 4.5/4.7: con H7 viva (master), 0x11 ESTOP_G4 viene ignorato */
    festop = make_estop_frame(false, 4U, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &festop, 1020U, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond((!act.trigger_estop) &&
               (snap.mode == BRIDGE_ARB_MODE_NORMAL) &&
               (snap.active_master == ROVER_MASTER_H7) &&
               (snap.g4_last_hb_ms == 1020U) &&
               (snap.stats.rx_ignored_non_master == 1U),
               "test_can_estop", "0x11 ESTOP_G4 ignorato in NORMAL finche H7 e viva");

    /* 0x10 ESTOP_H7 da master H7 porta immediatamente in STOP */
    festop = make_estop_frame(true, 1U, &seq_h7);
    bridge_arbiter_on_can_rx(&arb, &festop, 1030U, &act);
    check_cond(act.trigger_estop && (act.estop_reason == BRIDGE_ARB_STOP_CAN_ESTOP_H7),
               "test_can_estop", "0x10 ESTOP_H7 porta immediatamente in STOP");

    fh7 = make_cmd_frame(true, (int16_t)200, (int16_t)0, &seq_h7);
    fg4 = make_cmd_frame(false, (int16_t)100, (int16_t)0, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fh7, 1040U, &act);
    check_cond(!act.forward_to_uart, "test_can_estop", "0x20 scartato in STOP");
    bridge_arbiter_on_can_rx(&arb, &fg4, 1045U, &act);
    check_cond(!act.forward_to_uart, "test_can_estop", "0x21 scartato in STOP");

    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond((snap.mode == BRIDGE_ARB_MODE_STOP) &&
               (snap.active_master == ROVER_MASTER_NONE) &&
               (snap.stats.rx_dropped_stop == 2U),
               "test_can_estop", "rx_dropped_stop == 2");

    /* Dopo failover su G4 (H7 isolata), 0x11 ESTOP_G4 e invece accettato */
    bridge_arbiter_init(&arb);
    (void)bridge_arbiter_start(&arb, 2000U);
    seq_g4 = 0U;
    fg4 = make_cmd_frame(false, (int16_t)100, (int16_t)0, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fg4, 2100U, &act);
    bridge_arbiter_tick(&arb, 2150U, true, &act);
    festop = make_estop_frame(false, 4U, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &festop, 2160U, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(act.trigger_estop &&
               (act.estop_reason == BRIDGE_ARB_STOP_CAN_ESTOP_G4) &&
               (snap.mode == BRIDGE_ARB_MODE_STOP),
               "test_can_estop", "0x11 ESTOP_G4 accettato quando G4 e master attivo");
}

/* 9. Recovery: permessi, negazioni e persistenza isolated_mask */
static void test_recovery_rules_and_isolation_persistence(void)
{
    bridge_arbiter_t arb;
    bridge_arbiter_action_t act = {0};
    bridge_arbiter_snapshot_t snap = {0};
    uint8_t seq_h7 = 0U;
    uint8_t seq_g4 = 0U;
    rover_can_frame_t festop;
    rover_can_frame_t fg4;

    /* Recovery da ESTOP recuperabile con nessuna isolata -> torna NORMAL */
    bridge_arbiter_init(&arb);
    (void)bridge_arbiter_start(&arb, 1000U);
    festop = make_estop_frame(true, 1U, &seq_h7);
    bridge_arbiter_on_can_rx(&arb, &festop, 1020U, &act);

    check_cond(!bridge_arbiter_request_recovery(&arb, false, true, 1050U),
               "test_recovery", "rifiutato se rover non fermo");
    check_cond(!bridge_arbiter_request_recovery(&arb, true, false, 1060U),
               "test_recovery", "rifiutato senza comando operatore");
    check_cond(bridge_arbiter_request_recovery(&arb, true, true, 1100U),
               "test_recovery", "accettato da fermo + operatore");
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond((snap.mode == BRIDGE_ARB_MODE_NORMAL) &&
               (snap.active_master == ROVER_MASTER_H7) &&
               (snap.stats.recovery_denied_count == 2U),
               "test_recovery", "ripristinato NORMAL senza board isolate");

    /* Se H7 era isolata e poi arriva ESTOP_G4, recovery torna in DEGRADED/G4 */
    fg4 = make_cmd_frame(false, (int16_t)100, (int16_t)0, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fg4, 1200U, &act);
    bridge_arbiter_tick(&arb, 1250U, true, &act);
    festop = make_estop_frame(false, 2U, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &festop, 1260U, &act);

    check_cond(bridge_arbiter_request_recovery(&arb, true, true, 1300U),
               "test_recovery", "recovery con H7 isolata accettato verso DEGRADED/G4");
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond((snap.mode == BRIDGE_ARB_MODE_DEGRADED) &&
               (snap.active_master == ROVER_MASTER_G4) &&
               (snap.isolated_mask == ROVER_ISOLATED_H7_BIT),
               "test_recovery", "H7 resta isolata permanentemente dopo recovery");

    /* Stop fatale DUAL_TIMEOUT: recovery sempre negato */
    bridge_arbiter_tick(&arb, 1500U, true, &act);
    check_cond(!bridge_arbiter_request_recovery(&arb, true, true, 1600U),
               "test_recovery", "recovery sempre negato dopo DUAL_TIMEOUT");
}

/* 10. Monitor G0 UART: fronte perdita -> reset_uart_rx_seq una sola volta */
static void test_g0_uart_liveness_edge(void)
{
    bridge_arbiter_t arb;
    bridge_arbiter_action_t act = {0};
    bridge_arbiter_snapshot_t snap = {0};

    bridge_arbiter_init(&arb);
    (void)bridge_arbiter_start(&arb, 1000U);

    /* Prima di vedere G0 vivo non genera timeout */
    bridge_arbiter_tick(&arb, 1010U, false, &act);
    check_cond(!act.reset_uart_rx_seq, "test_g0_edge", "nessun reset prima del primo frame G0");

    /* G0 vivo */
    bridge_arbiter_tick(&arb, 1020U, true, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(snap.g0_alive && ((snap.fault_flags & BRIDGE_ARB_FAULT_G0_TIMEOUT) == 0U),
               "test_g0_edge", "G0 vivo pulisce flag G0_TIMEOUT");

    /* Perdita G0: reset solo al primo tick */
    bridge_arbiter_tick(&arb, 1030U, false, &act);
    check_cond(act.reset_uart_rx_seq, "test_g0_edge", "fronte perdita G0 richiede reset seq_rx");
    bridge_arbiter_tick(&arb, 1040U, false, &act);
    check_cond(!act.reset_uart_rx_seq, "test_g0_edge", "tick successivo non ripete reset");

    /* G0 ritorna e poi cade di nuovo */
    bridge_arbiter_tick(&arb, 1050U, true, &act);
    bridge_arbiter_tick(&arb, 1060U, false, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(act.reset_uart_rx_seq && (snap.stats.g0_timeout_events == 2U),
               "test_g0_edge", "seconda perdita G0 genera nuovo reset (events=2)");
}

/* 11. Wraparound uint32_t su 149/150 ms e 199/200 ms */
static void test_tick_wraparound_rollover_safe(void)
{
    bridge_arbiter_t arb;
    bridge_arbiter_action_t act = {0};
    bridge_arbiter_snapshot_t snap = {0};
    uint8_t seq_g4 = 0U;
    rover_can_frame_t fg4;

    bridge_arbiter_init(&arb);
    (void)bridge_arbiter_start(&arb, 0xFFFFFF6AU); /* -150 mod 2^32 */

    fg4 = make_cmd_frame(false, (int16_t)100, (int16_t)0, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fg4, 0xFFFFFFCEU, &act); /* -50 mod 2^32 */

    /* 0xFFFFFFFF -> 149 ms da start */
    bridge_arbiter_tick(&arb, 0xFFFFFFFFU, true, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(snap.mode == BRIDGE_ARB_MODE_NORMAL,
               "test_wraparound", "149 ms pre-wraparound resta NORMAL");

    /* 0x00000000 -> 150 ms da start */
    bridge_arbiter_tick(&arb, 0x00000000U, true, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(act.entered_degraded && (snap.mode == BRIDGE_ARB_MODE_DEGRADED),
               "test_wraparound", "150 ms al wraparound 0 -> DEGRADED");

    /* G4 ultimo frame a -50 (0xFFFFFFCE) -> 199 ms = 0x00000095, 200 ms = 0x00000096 */
    bridge_arbiter_tick(&arb, 0x00000095U, true, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(snap.mode == BRIDGE_ARB_MODE_DEGRADED,
               "test_wraparound", "199 ms post-wrap resta DEGRADED");

    bridge_arbiter_tick(&arb, 0x00000096U, true, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(act.trigger_estop && (snap.mode == BRIDGE_ARB_MODE_STOP),
               "test_wraparound", "200 ms post-wrap -> STOP DUAL_TIMEOUT");
}

/* 12. ESP32_STATUS (0x58): pack, saturazione 255, bus-off, seq++ e rx_validate */
static void test_build_status_frame_and_dbc_roundtrip(void)
{
    bridge_arbiter_t arb;
    bridge_arbiter_action_t act = {0};
    rover_can_frame_t frame = {0};
    rover_seq_rx_t rx_seq;
    struct rover_esp32_status_t decoded = {0};
    uint8_t seq_g4 = 0U;
    rover_can_frame_t fg4;

    bridge_arbiter_init(&arb);
    rover_seq_rx_init(&rx_seq);
    (void)bridge_arbiter_start(&arb, 1000U);

    fg4 = make_cmd_frame(false, (int16_t)100, (int16_t)0, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fg4, 1100U, &act);
    bridge_arbiter_tick(&arb, 1150U, false, &act);

    check_cond(bridge_arbiter_build_status_frame(&arb, 300U, 17U, true, &frame),
               "test_status_0x58", "build_status_frame OK");
    check_cond((frame.id == (uint16_t)ROVER_ESP32_STATUS_FRAME_ID) &&
               (frame.dlc == ROVER_CAN_DLC) &&
               (rover_msg_rx_validate(frame.data, &rx_seq) == ROVER_MSG_OK) &&
               (rover_esp32_status_unpack(&decoded, frame.data, ROVER_CAN_DLC) >= 0),
               "test_status_0x58", "ID 0x58, CRC-8, seq=0 e unpack validi");

    check_cond((decoded.active_master == (uint8_t)ROVER_MASTER_G4) &&
               (decoded.isolated_mask == ROVER_ISOLATED_H7_BIT) &&
               (decoded.can_err_cnt == 255U) &&
               (decoded.uart_err_cnt == 17U) &&
               ((decoded.esp32_fault_flags & BRIDGE_ARB_FAULT_H7_TIMEOUT) != 0U) &&
               ((decoded.esp32_fault_flags & BRIDGE_ARB_FAULT_CAN_BUS_OFF) != 0U),
               "test_status_0x58", "campi 0x58, saturazione 255 e fault_flags corretti");

    /* Secondo frame -> seq=1 */
    check_cond(bridge_arbiter_build_status_frame(&arb, 0U, 0U, false, &frame) &&
               (rover_msg_rx_validate(frame.data, &rx_seq) == ROVER_MSG_OK) &&
               (rover_esp32_status_unpack(&decoded, frame.data, ROVER_CAN_DLC) >= 0) &&
               (decoded.seq == 1U) &&
               ((decoded.esp32_fault_flags & BRIDGE_ARB_FAULT_CAN_BUS_OFF) == 0U),
               "test_status_0x58", "seq incrementato a 1 e flag bus-off non sticky se falso");
}

/* 13. Aggiornamento liveness G0 anche in stato STOP (nota review PR #22) */
static void test_g0_liveness_in_stop_mode(void)
{
    bridge_arbiter_t arb;
    bridge_arbiter_action_t act = {0};
    bridge_arbiter_snapshot_t snap = {0};

    bridge_arbiter_init(&arb);
    (void)bridge_arbiter_start(&arb, 1000U);
    bridge_arbiter_update_g0_liveness(&arb, true, &act);
    bridge_arbiter_force_stop(&arb, BRIDGE_ARB_STOP_CAN_ESTOP_H7);

    /* Perdita G0 mentre l'arbitro e in STOP -> flag G0_TIMEOUT e reset_uart_rx_seq */
    bridge_arbiter_update_g0_liveness(&arb, false, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond((snap.mode == BRIDGE_ARB_MODE_STOP) &&
               act.reset_uart_rx_seq &&
               ((snap.fault_flags & BRIDGE_ARB_FAULT_G0_TIMEOUT) != 0U) &&
               (snap.stats.g0_timeout_events == 1U),
               "test_g0_liveness_stop", "perdita G0 in STOP aggiorna G0_TIMEOUT e resetta seq");

    /* Ripresa G0 mentre resta in STOP -> pulisce G0_TIMEOUT preservando STOP_ACTIVE */
    bridge_arbiter_update_g0_liveness(&arb, true, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond((snap.mode == BRIDGE_ARB_MODE_STOP) &&
               (!act.reset_uart_rx_seq) &&
               ((snap.fault_flags & BRIDGE_ARB_FAULT_G0_TIMEOUT) == 0U) &&
               ((snap.fault_flags & BRIDGE_ARB_FAULT_STOP_ACTIVE) != 0U),
               "test_g0_liveness_stop", "ripresa G0 in STOP pulisce G0_TIMEOUT restando in STOP");
}

/* 14. 0x21 CMD_G4 con op_mode=STOP (follow-up PR #72, Spec. 4.5/4.6) */
static void test_g4_cmd_stop_mode_handling(void)
{
    bridge_arbiter_t arb;
    bridge_arbiter_action_t act = {0};
    bridge_arbiter_snapshot_t snap = {0};
    uint8_t seq_h7 = 0U;
    uint8_t seq_g4 = 0U;
    rover_can_frame_t fh7;
    rover_can_frame_t fg4_stop;
    rover_can_frame_t fg4_ok;
    rover_can_frame_t festop_g4;

    /* Caso A: G4 va in STOP mentre H7 e viva, poi H7 cade -> 0x21(STOP) chiude in STOP */
    bridge_arbiter_init(&arb);
    (void)bridge_arbiter_start(&arb, 1000U);

    festop_g4 = make_estop_frame(false, 4U, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &festop_g4, 1020U, &act);
    fg4_stop = make_cmd_g4_with_mode((int16_t)0, (int16_t)0, ROVER_MODE_STOP,
                                     ROVER_BRAKE_EMERGENCY, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fg4_stop, 1040U, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond((snap.mode == BRIDGE_ARB_MODE_NORMAL) &&
               (snap.active_master == ROVER_MASTER_H7) &&
               (!act.trigger_estop) && (!act.forward_to_uart) &&
               (snap.stats.rx_standby_g4_cmds == 1U),
               "test_g4_cmd_stop", "con H7 viva 0x21(STOP) resta standby senza fermare H7");

    /* H7 scade a 150 ms -> DEGRADED con master G4 */
    bridge_arbiter_tick(&arb, 1150U, true, &act);
    check_cond(act.entered_degraded, "test_g4_cmd_stop", "failover H7 -> G4 dopo 150 ms");

    /* Arriva il successivo 0x21(STOP) con G4 master -> ingresso immediato in STOP */
    fg4_stop = make_cmd_g4_with_mode((int16_t)0, (int16_t)0, ROVER_MODE_STOP,
                                     ROVER_BRAKE_EMERGENCY, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fg4_stop, 1160U, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(act.trigger_estop &&
               (act.estop_reason == BRIDGE_ARB_STOP_CAN_ESTOP_G4) &&
               (!act.forward_to_uart) &&
               (snap.mode == BRIDGE_ARB_MODE_STOP) &&
               (snap.active_master == ROVER_MASTER_NONE) &&
               (snap.stop_reason == BRIDGE_ARB_STOP_CAN_ESTOP_G4) &&
               (snap.stats.fwd_g4_cmds == 0U),
               "test_g4_cmd_stop", "con G4 master 0x21(STOP) porta arbitro in STOP e attiva E-Stop");

    /* Se G4 si riavvia sana (0x21 DEGRADED_L1 a 120 mm/s), arbitro resta in STOP */
    fg4_ok = make_cmd_g4_with_mode((int16_t)120, (int16_t)0, ROVER_MODE_DEGRADED_L1,
                                   ROVER_BRAKE_NONE, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fg4_ok, 1180U, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond((!act.forward_to_uart) &&
               (snap.mode == BRIDGE_ARB_MODE_STOP) &&
               (snap.stats.rx_dropped_stop == 1U),
               "test_g4_cmd_stop", "riavvio G4 dopo STOP non fa ripartire il rover");

    /* Caso B: G4 va in STOP con H7 viva, poi G4 si riavvia sana PRIMA che H7 cada -> nessun falso STOP */
    bridge_arbiter_init(&arb);
    (void)bridge_arbiter_start(&arb, 2000U);

    festop_g4 = make_estop_frame(false, 4U, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &festop_g4, 2020U, &act);
    fg4_stop = make_cmd_g4_with_mode((int16_t)0, (int16_t)0, ROVER_MODE_STOP,
                                     ROVER_BRAKE_EMERGENCY, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fg4_stop, 2040U, &act);

    /* H7 resta viva e G4 torna sana a t=7000 ms */
    fh7 = make_cmd_frame(true, (int16_t)150, (int16_t)0, &seq_h7);
    bridge_arbiter_on_can_rx(&arb, &fh7, 7000U, &act);
    fg4_ok = make_cmd_g4_with_mode((int16_t)120, (int16_t)0, ROVER_MODE_DEGRADED_L1,
                                   ROVER_BRAKE_NONE, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fg4_ok, 7010U, &act);

    /* H7 cade 150 ms dopo -> DEGRADED con G4 sana -> 0x21(DEGRADED_L1) inoltrato normalmente */
    bridge_arbiter_tick(&arb, 7150U, true, &act);
    fg4_ok = make_cmd_g4_with_mode((int16_t)120, (int16_t)0, ROVER_MODE_DEGRADED_L1,
                                   ROVER_BRAKE_NONE, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fg4_ok, 7160U, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(act.forward_to_uart &&
               (!act.trigger_estop) &&
               (snap.mode == BRIDGE_ARB_MODE_DEGRADED) &&
               (snap.active_master == ROVER_MASTER_G4) &&
               (snap.stats.fwd_g4_cmds == 1U),
               "test_g4_cmd_stop", "G4 riavviata sana prima della perdita H7 guida regolarmente in DEGRADED");

    /* 0x21(DEGRADED_L2) a G4 master deve restare inoltrato a 0,10 m/s senza triggerare STOP */
    fg4_ok = make_cmd_g4_with_mode((int16_t)100, (int16_t)0, ROVER_MODE_DEGRADED_L2,
                                   ROVER_BRAKE_NONE, &seq_g4);
    bridge_arbiter_on_can_rx(&arb, &fg4_ok, 7180U, &act);
    (void)bridge_arbiter_get_snapshot(&arb, &snap);
    check_cond(act.forward_to_uart &&
               (!act.trigger_estop) &&
               (snap.mode == BRIDGE_ARB_MODE_DEGRADED) &&
               (snap.active_master == ROVER_MASTER_G4) &&
               (snap.stats.fwd_g4_cmds == 2U),
               "test_g4_cmd_stop", "con G4 master 0x21(DEGRADED_L2) resta inoltrato senza STOP");
}

int main(void)
{
    test_init_and_null_safety();
    test_normal_exclusive_forwarding();
    test_failover_h7_to_g4_boundary();
    test_permanent_isolation_after_reboot();
    test_dual_timeout_stop();
    test_isolate_commands_and_mutual_stop();
    test_g4_timeout_with_h7_alive();
    test_can_estop_and_drop_in_stop();
    test_recovery_rules_and_isolation_persistence();
    test_g0_uart_liveness_edge();
    test_tick_wraparound_rollover_safe();
    test_build_status_frame_and_dbc_roundtrip();
    test_g0_liveness_in_stop_mode();
    test_g4_cmd_stop_mode_handling();

    printf("\nRisultato unit test esp32_arbiter: %u/%u PASS, %u FAIL\n",
           (unsigned int)(g_tests_run - g_tests_failed),
           (unsigned int)g_tests_run,
           (unsigned int)g_tests_failed);

    return (g_tests_failed == 0U) ? 0 : 1;
}
