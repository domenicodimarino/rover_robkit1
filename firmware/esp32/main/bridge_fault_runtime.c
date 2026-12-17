/**
 * @file bridge_fault_runtime.c
 * @brief Wrapper FreeRTOS/ESP-IDF protetto da spinlock per fault injection T36.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "bridge_fault_runtime.h"

#include <stddef.h>

#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

static portMUX_TYPE s_fi_mux = portMUX_INITIALIZER_UNLOCKED; /**< Spinlock protezione contesto FI. */
static bridge_fi_ctx_t s_fi_ctx;                             /**< Contesto globale di fault injection. */
static bool s_fi_initialized = false;                        /**< Flag di inizializzazione runtime. */

void bridge_fault_runtime_init(void)
{
    portENTER_CRITICAL(&s_fi_mux);
    bridge_fi_init(&s_fi_ctx);
    s_fi_initialized = true;
    portEXIT_CRITICAL(&s_fi_mux);
}

void bridge_fault_runtime_clear_all(void)
{
    portENTER_CRITICAL(&s_fi_mux);
    if (s_fi_initialized) {
        bridge_fi_clear_all(&s_fi_ctx);
    }
    portEXIT_CRITICAL(&s_fi_mux);
}

bool bridge_fault_runtime_add_rule(const bridge_fi_rule_t *rule, uint8_t *out_slot)
{
    bool ok = false;

    portENTER_CRITICAL(&s_fi_mux);
    if (s_fi_initialized) {
        ok = bridge_fi_add_rule(&s_fi_ctx, rule, out_slot);
    }
    portEXIT_CRITICAL(&s_fi_mux);

    return ok;
}

bool bridge_fault_runtime_remove_rule(uint8_t slot)
{
    bool ok = false;

    portENTER_CRITICAL(&s_fi_mux);
    if (s_fi_initialized) {
        ok = bridge_fi_remove_rule(&s_fi_ctx, slot);
    }
    portEXIT_CRITICAL(&s_fi_mux);

    return ok;
}

bool bridge_fault_runtime_inject_h7_timeout(uint32_t now_ms,
                                            uint32_t duration_ms,
                                            uint8_t *out_slot)
{
    bool ok = false;

    portENTER_CRITICAL(&s_fi_mux);
    if (s_fi_initialized) {
        ok = bridge_fi_inject_h7_timeout(&s_fi_ctx, now_ms, duration_ms, out_slot);
    }
    portEXIT_CRITICAL(&s_fi_mux);

    return ok;
}

bool bridge_fault_runtime_inject_g4_timeout(uint32_t now_ms,
                                            uint32_t duration_ms,
                                            uint8_t *out_slot)
{
    bool ok = false;

    portENTER_CRITICAL(&s_fi_mux);
    if (s_fi_initialized) {
        ok = bridge_fi_inject_g4_timeout(&s_fi_ctx, now_ms, duration_ms, out_slot);
    }
    portEXIT_CRITICAL(&s_fi_mux);

    return ok;
}

bool bridge_fault_runtime_inject_dual_timeout(uint32_t now_ms,
                                              uint32_t duration_ms,
                                              uint8_t *out_slot)
{
    bool ok = false;

    portENTER_CRITICAL(&s_fi_mux);
    if (s_fi_initialized) {
        ok = bridge_fi_inject_dual_timeout(&s_fi_ctx, now_ms, duration_ms, out_slot);
    }
    portEXIT_CRITICAL(&s_fi_mux);

    return ok;
}

bool bridge_fault_runtime_inject_g0_uart_loss(uint32_t now_ms,
                                              uint32_t duration_ms,
                                              uint8_t *out_slot)
{
    bool ok = false;

    portENTER_CRITICAL(&s_fi_mux);
    if (s_fi_initialized) {
        ok = bridge_fi_inject_g0_uart_loss(&s_fi_ctx, now_ms, duration_ms, out_slot);
    }
    portEXIT_CRITICAL(&s_fi_mux);

    return ok;
}

bridge_fi_outcome_t bridge_fault_runtime_apply_can_frame(bridge_fi_point_t point,
                                                      rover_can_frame_t *frame,
                                                      uint32_t now_ms)
{
    bridge_fi_outcome_t outcome = BRIDGE_FI_OUTCOME_PASS;

    portENTER_CRITICAL(&s_fi_mux);
    if (s_fi_initialized) {
        outcome = bridge_fi_apply_can_frame(&s_fi_ctx, point, frame, now_ms);
    }
    portEXIT_CRITICAL(&s_fi_mux);

    return outcome;
}

bridge_fi_outcome_t bridge_fault_runtime_apply_uart_tx(uint16_t frame_id,
                                                    uint8_t tx_buf[ROVER_UART_FRAME_LEN],
                                                    uint32_t now_ms)
{
    bridge_fi_outcome_t outcome = BRIDGE_FI_OUTCOME_PASS;

    portENTER_CRITICAL(&s_fi_mux);
    if (s_fi_initialized) {
        outcome = bridge_fi_apply_uart_tx(&s_fi_ctx, frame_id, tx_buf, now_ms);
    }
    portEXIT_CRITICAL(&s_fi_mux);

    return outcome;
}

bridge_fi_outcome_t bridge_fault_runtime_apply_uart_rx_byte(uint8_t *byte_val,
                                                         uint32_t now_ms)
{
    bridge_fi_outcome_t outcome = BRIDGE_FI_OUTCOME_PASS;

    portENTER_CRITICAL(&s_fi_mux);
    if (s_fi_initialized) {
        outcome = bridge_fi_apply_uart_rx_byte(&s_fi_ctx, byte_val, now_ms);
    }
    portEXIT_CRITICAL(&s_fi_mux);

    return outcome;
}

bool bridge_fault_runtime_get_stats(bridge_fi_stats_t *out_stats)
{
    bool ok = false;

    if (out_stats != NULL) {
        portENTER_CRITICAL(&s_fi_mux);
        if (s_fi_initialized) {
            bridge_fi_get_stats(&s_fi_ctx, out_stats);
            ok = true;
        }
        portEXIT_CRITICAL(&s_fi_mux);
    }

    return ok;
}

void bridge_fault_runtime_reset_stats(void)
{
    portENTER_CRITICAL(&s_fi_mux);
    if (s_fi_initialized) {
        bridge_fi_reset_stats(&s_fi_ctx);
    }
    portEXIT_CRITICAL(&s_fi_mux);
}
