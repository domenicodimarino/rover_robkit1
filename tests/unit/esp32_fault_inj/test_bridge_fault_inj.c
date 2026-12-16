/**
 * @file test_bridge_fault_inj.c
 * @brief Unit test host per bridge_fault_inj (T36) ed integrazione con link CAN/UART e arbitro.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "bridge_arbiter.h"
#include "bridge_can_link.h"
#include "bridge_fault_inj.h"
#include "bridge_uart_link.h"

static uint32_t s_tests_run = 0U;

#define RUN_TEST(fn)                                    \
    do {                                                \
        (fn)();                                         \
        s_tests_run++;                                  \
    } while (0)

static void make_cmd_frame(uint16_t id, uint8_t *seq, rover_can_frame_t *out)
{
    memset(out, 0, sizeof(*out));
    out->id = id;
    out->dlc = ROVER_CAN_DLC;
    if (id == (uint16_t)ROVER_CMD_H7_FRAME_ID) {
        struct rover_cmd_h7_t m = {0};
        m.v_cmd_mms = (int16_t)150;
        m.omega_cmd_mrads = (int16_t)0;
        m.brake_mode = (uint8_t)ROVER_BRAKE_NONE;
        m.op_mode = (uint8_t)ROVER_MODE_NORMAL;
        m.fsm_state = 1U;
        assert(rover_cmd_h7_pack(out->data, &m, ROVER_CAN_DLC) == (int)ROVER_CAN_DLC);
    } else if (id == (uint16_t)ROVER_CMD_G4_FRAME_ID) {
        struct rover_cmd_g4_t m = {0};
        m.v_cmd_mms = (int16_t)100;
        m.omega_cmd_mrads = (int16_t)0;
        m.brake_mode = (uint8_t)ROVER_BRAKE_NONE;
        m.op_mode = (uint8_t)ROVER_MODE_DEGRADED_L1;
        m.fsm_state = 2U;
        assert(rover_cmd_g4_pack(out->data, &m, ROVER_CAN_DLC) == (int)ROVER_CAN_DLC);
    } else {
        out->data[0] = 0x55U;
    }
    assert(rover_msg_tx_finalize(out->data, seq) == ROVER_MSG_OK);
}

static void test_init_add_remove_and_limits(void)
{
    bridge_fi_ctx_t ctx;
    bridge_fi_stats_t st;
    bridge_fi_rule_t rule = {0};
    uint8_t slot = 0xFFU;

    bridge_fi_init(&ctx);
    assert(bridge_fi_active_count(&ctx) == 0U);

    rule.active = true;
    rule.point = BRIDGE_FI_POINT_CAN_RX;
    rule.target = BRIDGE_FI_TARGET_SINGLE_ID;
    rule.match_id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
    rule.action = BRIDGE_FI_ACT_DROP;

    for (uint8_t i = 0U; i < BRIDGE_FI_MAX_RULES; i++) {
        assert(bridge_fi_add_rule(&ctx, &rule, &slot));
        assert(slot == i);
    }
    assert(bridge_fi_active_count(&ctx) == BRIDGE_FI_MAX_RULES);
    assert(!bridge_fi_add_rule(&ctx, &rule, &slot));

    assert(bridge_fi_remove_rule(&ctx, 3U));
    assert(!bridge_fi_remove_rule(&ctx, 3U));
    assert(!bridge_fi_remove_rule(&ctx, BRIDGE_FI_MAX_RULES));
    assert(bridge_fi_active_count(&ctx) == (BRIDGE_FI_MAX_RULES - 1U));

    assert(bridge_fi_add_rule(&ctx, &rule, &slot));
    assert(slot == 3U);

    bridge_fi_clear_all(&ctx);
    assert(bridge_fi_active_count(&ctx) == 0U);
    bridge_fi_get_stats(&ctx, &st);
    assert(st.can_rx_dropped == 0U);

    /* Parametri invalidi */
    assert(!bridge_fi_add_rule(NULL, &rule, NULL));
    assert(!bridge_fi_add_rule(&ctx, NULL, NULL));
    rule.point = (bridge_fi_point_t)99;
    assert(!bridge_fi_add_rule(&ctx, &rule, NULL));
}

static void test_can_rx_targets_and_literal_any(void)
{
    bridge_fi_ctx_t ctx;
    bridge_fi_stats_t st;
    bridge_fi_rule_t rule = {0};
    rover_can_frame_t frame;
    uint8_t seq = 0U;
    uint8_t slot = 0U;

    bridge_fi_init(&ctx);

    /* BOARD_H7 colpisce 0x10, 0x18, 0x20 ma non 0x21 */
    rule.point = BRIDGE_FI_POINT_CAN_RX;
    rule.target = BRIDGE_FI_TARGET_BOARD_H7;
    rule.action = BRIDGE_FI_ACT_DROP;
    assert(bridge_fi_add_rule(&ctx, &rule, &slot));

    make_cmd_frame((uint16_t)ROVER_ESTOP_H7_FRAME_ID, &seq, &frame);
    assert(bridge_fi_apply_can_frame(&ctx, BRIDGE_FI_POINT_CAN_RX, &frame, 10U) == BRIDGE_FI_OUTCOME_DROPPED);
    make_cmd_frame((uint16_t)ROVER_ISOLATE_H7_FRAME_ID, &seq, &frame);
    assert(bridge_fi_apply_can_frame(&ctx, BRIDGE_FI_POINT_CAN_RX, &frame, 10U) == BRIDGE_FI_OUTCOME_DROPPED);
    make_cmd_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq, &frame);
    assert(bridge_fi_apply_can_frame(&ctx, BRIDGE_FI_POINT_CAN_RX, &frame, 10U) == BRIDGE_FI_OUTCOME_DROPPED);
    make_cmd_frame((uint16_t)ROVER_CMD_G4_FRAME_ID, &seq, &frame);
    assert(bridge_fi_apply_can_frame(&ctx, BRIDGE_FI_POINT_CAN_RX, &frame, 10U) == BRIDGE_FI_OUTCOME_PASS);

    assert(bridge_fi_remove_rule(&ctx, slot));

    /* TARGET_ANY su CAN_TX e letterale anche su 0x12 ESTOP_ESP32 */
    rule.point = BRIDGE_FI_POINT_CAN_TX;
    rule.target = BRIDGE_FI_TARGET_ANY;
    rule.action = BRIDGE_FI_ACT_DROP;
    assert(bridge_fi_add_rule(&ctx, &rule, &slot));
    make_cmd_frame((uint16_t)ROVER_ESTOP_ESP32_FRAME_ID, &seq, &frame);
    assert(bridge_fi_apply_can_frame(&ctx, BRIDGE_FI_POINT_CAN_TX, &frame, 20U) == BRIDGE_FI_OUTCOME_DROPPED);

    bridge_fi_get_stats(&ctx, &st);
    assert(st.can_rx_dropped == 3U);
    assert(st.can_tx_dropped == 1U);
}

static void test_can_rx_corruptions_with_can_link(void)
{
    bridge_fi_ctx_t ctx;
    bridge_can_link_t link;
    bridge_fi_rule_t rule = {0};
    rover_can_frame_t frame;
    uint8_t seq = 0U;

    bridge_fi_init(&ctx);
    bridge_can_link_init(&link, BRIDGE_CAN_MODE_NORMAL);

    /* Frame 0 valido per inizializzare seq_rx */
    make_cmd_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq, &frame);
    assert(bridge_fi_apply_can_frame(&ctx, BRIDGE_FI_POINT_CAN_RX, &frame, 10U) == BRIDGE_FI_OUTCOME_PASS);
    assert(bridge_can_link_process_rx(&link, &frame, 10U) == BRIDGE_CAN_RX_OK);

    /* 1) CORRUPT_CAN_CRC -> ERR_CRC */
    rule.point = BRIDGE_FI_POINT_CAN_RX;
    rule.target = BRIDGE_FI_TARGET_SINGLE_ID;
    rule.match_id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
    rule.action = BRIDGE_FI_ACT_CORRUPT_CAN_CRC;
    rule.remaining_count = 1U;
    assert(bridge_fi_add_rule(&ctx, &rule, NULL));

    make_cmd_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq, &frame);
    assert(bridge_fi_apply_can_frame(&ctx, BRIDGE_FI_POINT_CAN_RX, &frame, 30U) == BRIDGE_FI_OUTCOME_MODIFIED);
    assert(bridge_can_link_process_rx(&link, &frame, 30U) == BRIDGE_CAN_RX_ERR_CRC);
    assert(bridge_fi_active_count(&ctx) == 0U);

    /* Frame valido (seq=2) -> last_seq diventa 2 */
    make_cmd_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq, &frame);
    assert(bridge_can_link_process_rx(&link, &frame, 50U) == BRIDGE_CAN_RX_OK);

    /* 2) CORRUPT_SEQ_DUP (seq=3 -> 2) -> ERR_SEQ_DUP */
    rule.action = BRIDGE_FI_ACT_CORRUPT_SEQ_DUP;
    rule.remaining_count = 1U;
    assert(bridge_fi_add_rule(&ctx, &rule, NULL));

    make_cmd_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq, &frame);
    assert(bridge_fi_apply_can_frame(&ctx, BRIDGE_FI_POINT_CAN_RX, &frame, 70U) == BRIDGE_FI_OUTCOME_MODIFIED);
    assert(bridge_can_link_process_rx(&link, &frame, 70U) == BRIDGE_CAN_RX_ERR_SEQ_DUP);

    /* Frame valido (seq=4) -> last_seq diventa 4 */
    make_cmd_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq, &frame);
    assert(bridge_can_link_process_rx(&link, &frame, 90U) == BRIDGE_CAN_RX_OK);

    /* 3) CORRUPT_SEQ_OLD (seq=5 -> 3, delta=255) -> ERR_SEQ_OLD */
    rule.action = BRIDGE_FI_ACT_CORRUPT_SEQ_OLD;
    rule.remaining_count = 1U;
    assert(bridge_fi_add_rule(&ctx, &rule, NULL));

    make_cmd_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq, &frame);
    assert(bridge_fi_apply_can_frame(&ctx, BRIDGE_FI_POINT_CAN_RX, &frame, 110U) == BRIDGE_FI_OUTCOME_MODIFIED);
    assert(bridge_can_link_process_rx(&link, &frame, 110U) == BRIDGE_CAN_RX_ERR_SEQ_OLD);
}

static void test_duration_rollover_and_count(void)
{
    bridge_fi_ctx_t ctx;
    bridge_fi_stats_t st;
    bridge_fi_rule_t rule = {0};
    rover_can_frame_t frame;
    uint8_t seq = 0U;

    bridge_fi_init(&ctx);
    rule.point = BRIDGE_FI_POINT_CAN_RX;
    rule.target = BRIDGE_FI_TARGET_ANY;
    rule.action = BRIDGE_FI_ACT_DROP;
    rule.start_ms = 0xFFFFFF80U;
    rule.duration_ms = 200U;
    assert(bridge_fi_add_rule(&ctx, &rule, NULL));

    make_cmd_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq, &frame);
    assert(bridge_fi_apply_can_frame(&ctx, BRIDGE_FI_POINT_CAN_RX, &frame, 0xFFFFFFF0U) == BRIDGE_FI_OUTCOME_DROPPED);
    assert(bridge_fi_apply_can_frame(&ctx, BRIDGE_FI_POINT_CAN_RX, &frame, 0x00000047U) == BRIDGE_FI_OUTCOME_DROPPED);
    /* 0x00000048 - 0xFFFFFF80 = 200U -> scaduta */
    assert(bridge_fi_apply_can_frame(&ctx, BRIDGE_FI_POINT_CAN_RX, &frame, 0x00000048U) == BRIDGE_FI_OUTCOME_PASS);

    bridge_fi_get_stats(&ctx, &st);
    assert(st.rules_expired == 1U);
    assert(st.can_rx_dropped == 2U);
}

static void feed_uart_buf(bridge_uart_link_t *ulink,
                          const uint8_t buf[ROVER_UART_FRAME_LEN],
                          uint32_t now_ms,
                          bridge_uart_rx_status_t *out_last_status,
                          bool *out_got_frame)
{
    rover_can_frame_t rx_out;
    *out_got_frame = false;
    *out_last_status = BRIDGE_UART_RX_PENDING;
    for (uint8_t i = 0U; i < ROVER_UART_FRAME_LEN; i++) {
        bridge_uart_rx_status_t st = bridge_uart_link_feed_byte(ulink, buf[i], now_ms, &rx_out);
        *out_last_status = st;
        if (st == BRIDGE_UART_RX_FRAME_OK) {
            *out_got_frame = true;
        }
    }
}

static void test_uart_tx_and_rx_with_uart_link(void)
{
    bridge_fi_ctx_t ctx;
    bridge_uart_link_t ulink;
    bridge_fi_rule_t rule = {0};
    rover_can_frame_t frame;
    uint8_t tx_buf[ROVER_UART_FRAME_LEN];
    uint8_t seq = 0U;
    bridge_uart_rx_status_t rx_st;
    bool got_frame;

    bridge_fi_init(&ctx);
    bridge_uart_link_init(&ulink, BRIDGE_UART_MODE_LOOPBACK);

    /* Frame 0 valido per inizializzare seq UART */
    make_cmd_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq, &frame);
    assert(bridge_uart_link_encode_tx(&ulink, &frame, tx_buf) == ROVER_MSG_OK);
    assert(bridge_fi_apply_uart_tx(&ctx, frame.id, tx_buf, 10U) == BRIDGE_FI_OUTCOME_PASS);
    feed_uart_buf(&ulink, tx_buf, 10U, &rx_st, &got_frame);
    assert(got_frame && (rx_st == BRIDGE_UART_RX_FRAME_OK));

    /* 1) CORRUPT_UART_CRC -> cornice scartata dal parser */
    rule.point = BRIDGE_FI_POINT_UART_TX;
    rule.target = BRIDGE_FI_TARGET_ANY;
    rule.action = BRIDGE_FI_ACT_CORRUPT_UART_CRC;
    rule.remaining_count = 1U;
    assert(bridge_fi_add_rule(&ctx, &rule, NULL));

    make_cmd_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq, &frame);
    assert(bridge_uart_link_encode_tx(&ulink, &frame, tx_buf) == ROVER_MSG_OK);
    assert(bridge_fi_apply_uart_tx(&ctx, frame.id, tx_buf, 20U) == BRIDGE_FI_OUTCOME_MODIFIED);
    feed_uart_buf(&ulink, tx_buf, 20U, &rx_st, &got_frame);
    assert(!got_frame);

    /* 2) CORRUPT_CAN_CRC su UART_TX -> cornice OK, ma ERR_CRC payload CAN */
    rule.action = BRIDGE_FI_ACT_CORRUPT_CAN_CRC;
    rule.remaining_count = 1U;
    assert(bridge_fi_add_rule(&ctx, &rule, NULL));

    make_cmd_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq, &frame);
    assert(bridge_uart_link_encode_tx(&ulink, &frame, tx_buf) == ROVER_MSG_OK);
    assert(bridge_fi_apply_uart_tx(&ctx, frame.id, tx_buf, 30U) == BRIDGE_FI_OUTCOME_MODIFIED);
    feed_uart_buf(&ulink, tx_buf, 30U, &rx_st, &got_frame);
    assert(!got_frame && (rx_st == BRIDGE_UART_RX_ERR_MSG_CRC));

    /* Frame valido intermedio (seq=3 -> last_seq=3) */
    make_cmd_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq, &frame);
    assert(bridge_uart_link_encode_tx(&ulink, &frame, tx_buf) == ROVER_MSG_OK);
    feed_uart_buf(&ulink, tx_buf, 35U, &rx_st, &got_frame);
    assert(got_frame && (rx_st == BRIDGE_UART_RX_FRAME_OK));

    /* 3) CORRUPT_SEQ_DUP su UART_TX (seq=4 -> 3) -> ERR_SEQ_DUP */
    rule.action = BRIDGE_FI_ACT_CORRUPT_SEQ_DUP;
    rule.remaining_count = 1U;
    assert(bridge_fi_add_rule(&ctx, &rule, NULL));

    make_cmd_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq, &frame);
    assert(bridge_uart_link_encode_tx(&ulink, &frame, tx_buf) == ROVER_MSG_OK);
    assert(bridge_fi_apply_uart_tx(&ctx, frame.id, tx_buf, 40U) == BRIDGE_FI_OUTCOME_MODIFIED);
    feed_uart_buf(&ulink, tx_buf, 40U, &rx_st, &got_frame);
    assert(!got_frame && (rx_st == BRIDGE_UART_RX_ERR_SEQ_DUP));

    /* 4) UART_RX byte drop */
    rule.point = BRIDGE_FI_POINT_UART_RX;
    rule.target = BRIDGE_FI_TARGET_ANY;
    rule.action = BRIDGE_FI_ACT_DROP;
    rule.remaining_count = 1U;
    assert(bridge_fi_add_rule(&ctx, &rule, NULL));
    uint8_t b = 0xAAU;
    assert(bridge_fi_apply_uart_rx_byte(&ctx, &b, 50U) == BRIDGE_FI_OUTCOME_DROPPED);
}

static void test_presets_with_arbiter(void)
{
    bridge_fi_ctx_t ctx;
    bridge_arbiter_t arb;
    bridge_arbiter_action_t act;
    bridge_arbiter_snapshot_t snap;
    rover_can_frame_t fh7;
    rover_can_frame_t fg4;
    uint8_t seq_h7 = 0U;
    uint8_t seq_g4 = 0U;

    bridge_fi_init(&ctx);
    bridge_arbiter_init(&arb);
    assert(bridge_arbiter_start(&arb, 0U));

    /* Inietta timeout H7 per 180 ms */
    assert(bridge_fi_inject_h7_timeout(&ctx, 20U, 180U, NULL));

    for (uint32_t t = 20U; t <= 220U; t += 20U) {
        make_cmd_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq_h7, &fh7);
        if (bridge_fi_apply_can_frame(&ctx, BRIDGE_FI_POINT_CAN_RX, &fh7, t) != BRIDGE_FI_OUTCOME_DROPPED) {
            bridge_arbiter_on_can_rx(&arb, &fh7, t, &act);
        }
        make_cmd_frame((uint16_t)ROVER_CMD_G4_FRAME_ID, &seq_g4, &fg4);
        if (bridge_fi_apply_can_frame(&ctx, BRIDGE_FI_POINT_CAN_RX, &fg4, t) != BRIDGE_FI_OUTCOME_DROPPED) {
            bridge_arbiter_on_can_rx(&arb, &fg4, t, &act);
        }
        bridge_arbiter_tick(&arb, t, true, &act);
    }

    assert(bridge_arbiter_get_snapshot(&arb, &snap));
    assert(snap.mode == BRIDGE_ARB_MODE_DEGRADED);
    assert(snap.active_master == ROVER_MASTER_G4);
    assert((snap.isolated_mask & ROVER_ISOLATED_H7_BIT) != 0U);
    assert(snap.stats.rx_ignored_isolated >= 1U);

    /* Ora inietta dual timeout -> STOP entro 200 ms */
    assert(bridge_fi_inject_dual_timeout(&ctx, 240U, 0U, NULL));
    for (uint32_t t = 240U; t <= 460U; t += 20U) {
        make_cmd_frame((uint16_t)ROVER_CMD_G4_FRAME_ID, &seq_g4, &fg4);
        if (bridge_fi_apply_can_frame(&ctx, BRIDGE_FI_POINT_CAN_RX, &fg4, t) != BRIDGE_FI_OUTCOME_DROPPED) {
            bridge_arbiter_on_can_rx(&arb, &fg4, t, &act);
        }
        bridge_arbiter_tick(&arb, t, true, &act);
    }

    assert(bridge_arbiter_get_snapshot(&arb, &snap));
    assert(snap.mode == BRIDGE_ARB_MODE_STOP);
    assert(snap.stop_reason == BRIDGE_ARB_STOP_DUAL_TIMEOUT);
}

int main(void)
{
    RUN_TEST(test_init_add_remove_and_limits);
    RUN_TEST(test_can_rx_targets_and_literal_any);
    RUN_TEST(test_can_rx_corruptions_with_can_link);
    RUN_TEST(test_duration_rollover_and_count);
    RUN_TEST(test_uart_tx_and_rx_with_uart_link);
    RUN_TEST(test_presets_with_arbiter);

    printf("test_bridge_fault_inj: %u/%u PASS\n", (unsigned int)s_tests_run, (unsigned int)s_tests_run);
    return 0;
}
