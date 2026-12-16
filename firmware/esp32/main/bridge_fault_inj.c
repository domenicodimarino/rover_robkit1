/**
 * @file bridge_fault_inj.c
 * @brief Implementazione pura C del motore di fault injection T36 (MISRA-C:2012).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "bridge_fault_inj.h"

#include <stddef.h>

/**
 * @brief Verifica se un valore enum bridge_fi_point_t e valido.
 * @param point Valore da controllare.
 * @return true se valido, false altrimenti.
 */
static bool bridge_fi_is_point_valid(bridge_fi_point_t point)
{
    bool valid = false;

    switch (point) {
        case BRIDGE_FI_POINT_CAN_RX:
        case BRIDGE_FI_POINT_CAN_TX:
        case BRIDGE_FI_POINT_UART_TX:
        case BRIDGE_FI_POINT_UART_RX:
            valid = true;
            break;
        default:
            valid = false;
            break;
    }

    return valid;
}

/**
 * @brief Verifica se un valore enum bridge_fi_target_t e valido.
 * @param target Valore da controllare.
 * @return true se valido, false altrimenti.
 */
static bool bridge_fi_is_target_valid(bridge_fi_target_t target)
{
    bool valid = false;

    switch (target) {
        case BRIDGE_FI_TARGET_ANY:
        case BRIDGE_FI_TARGET_SINGLE_ID:
        case BRIDGE_FI_TARGET_BOARD_H7:
        case BRIDGE_FI_TARGET_BOARD_G4:
        case BRIDGE_FI_TARGET_BOARD_BOTH:
            valid = true;
            break;
        default:
            valid = false;
            break;
    }

    return valid;
}

/**
 * @brief Verifica se un valore enum bridge_fi_action_t e valido.
 * @param action Valore da controllare.
 * @return true se valido, false altrimenti.
 */
static bool bridge_fi_is_action_valid(bridge_fi_action_t action)
{
    bool valid = false;

    switch (action) {
        case BRIDGE_FI_ACT_DROP:
        case BRIDGE_FI_ACT_CORRUPT_CAN_CRC:
        case BRIDGE_FI_ACT_CORRUPT_UART_CRC:
        case BRIDGE_FI_ACT_CORRUPT_SEQ_DUP:
        case BRIDGE_FI_ACT_CORRUPT_SEQ_OLD:
            valid = true;
            break;
        default:
            valid = false;
            break;
    }

    return valid;
}

/**
 * @brief Verifica se un ID CAN appartiene ai messaggi di comando/emergenza H7.
 * @param frame_id Identificativo CAN a 11 bit.
 * @return true se appartiene a H7, false altrimenti.
 */
static bool bridge_fi_is_h7_id(uint16_t frame_id)
{
    return ((frame_id == (uint16_t)ROVER_ESTOP_H7_FRAME_ID) ||
            (frame_id == (uint16_t)ROVER_ISOLATE_H7_FRAME_ID) ||
            (frame_id == (uint16_t)ROVER_CMD_H7_FRAME_ID));
}

/**
 * @brief Verifica se un ID CAN appartiene ai messaggi di comando/emergenza G4.
 * @param frame_id Identificativo CAN a 11 bit.
 * @return true se appartiene a G4, false altrimenti.
 */
static bool bridge_fi_is_g4_id(uint16_t frame_id)
{
    return ((frame_id == (uint16_t)ROVER_ESTOP_G4_FRAME_ID) ||
            (frame_id == (uint16_t)ROVER_ISOLATE_G4_FRAME_ID) ||
            (frame_id == (uint16_t)ROVER_CMD_G4_FRAME_ID));
}

/**
 * @brief Verifica se una regola fa match su punto e ID CAN.
 * @param rule     Regola da valutare.
 * @param point    Punto corrente.
 * @param frame_id ID CAN del frame.
 * @return true se la regola si applica, false altrimenti.
 */
static bool bridge_fi_match_rule(const bridge_fi_rule_t *rule,
                                 bridge_fi_point_t point,
                                 uint16_t frame_id)
{
    bool matched = false;

    if ((rule != NULL) && rule->active && (rule->point == point)) {
        switch (rule->target) {
            case BRIDGE_FI_TARGET_ANY:
                matched = true;
                break;
            case BRIDGE_FI_TARGET_SINGLE_ID:
                matched = (frame_id == rule->match_id);
                break;
            case BRIDGE_FI_TARGET_BOARD_H7:
                matched = bridge_fi_is_h7_id(frame_id);
                break;
            case BRIDGE_FI_TARGET_BOARD_G4:
                matched = bridge_fi_is_g4_id(frame_id);
                break;
            case BRIDGE_FI_TARGET_BOARD_BOTH:
                matched = (bridge_fi_is_h7_id(frame_id) || bridge_fi_is_g4_id(frame_id));
                break;
            default:
                matched = false;
                break;
        }
    }

    return matched;
}

/**
 * @brief Aggiorna la scadenza temporale di tutte le regole attive (rollover-safe).
 * @param ctx    Puntatore al contesto di fault injection.
 * @param now_ms Timestamp corrente in millisecondi.
 */
static void bridge_fi_expire_rules(bridge_fi_ctx_t *ctx, uint32_t now_ms)
{
    if (ctx != NULL) {
        for (uint8_t i = 0U; i < BRIDGE_FI_MAX_RULES; i++) {
            bridge_fi_rule_t *r = &ctx->rules[i];

            if (r->active && (r->duration_ms > 0U)) {
                uint32_t elapsed = (uint32_t)(now_ms - r->start_ms);

                if (elapsed >= r->duration_ms) {
                    r->active = false;
                    ctx->stats.rules_expired++;
                }
            }
        }
    }
}

/**
 * @brief Consuma un colpo di una regola con remaining_count finito.
 * @param ctx  Puntatore al contesto di fault injection.
 * @param rule Puntatore alla regola appena applicata.
 */
static void bridge_fi_consume_hit(bridge_fi_ctx_t *ctx, bridge_fi_rule_t *rule)
{
    if ((ctx != NULL) && (rule != NULL) && (rule->remaining_count > 0U)) {
        rule->remaining_count--;
        if (rule->remaining_count == 0U) {
            rule->active = false;
            ctx->stats.rules_expired++;
        }
    }
}

/**
 * @brief Applica un'azione di corruzione su payload CAN da 8 byte.
 * @param data   Payload CAN da 8 byte.
 * @param action Azione da applicare.
 * @return true se il payload e stato modificato, false altrimenti.
 */
static bool bridge_fi_corrupt_can_payload(uint8_t data[ROVER_CAN_DLC],
                                          bridge_fi_action_t action)
{
    bool modified = false;

    if (data != NULL) {
        switch (action) {
            case BRIDGE_FI_ACT_CORRUPT_CAN_CRC:
                data[ROVER_MSG_CRC_INDEX] ^= BRIDGE_FI_CRC_CORRUPT_MASK;
                modified = true;
                break;
            case BRIDGE_FI_ACT_CORRUPT_SEQ_DUP:
                data[ROVER_MSG_SEQ_INDEX] = (uint8_t)(data[ROVER_MSG_SEQ_INDEX] -
                                                      BRIDGE_FI_SEQ_DUP_DELTA);
                data[ROVER_MSG_CRC_INDEX] = rover_crc8(data, ROVER_MSG_CRC_INDEX);
                modified = true;
                break;
            case BRIDGE_FI_ACT_CORRUPT_SEQ_OLD:
                data[ROVER_MSG_SEQ_INDEX] = (uint8_t)(data[ROVER_MSG_SEQ_INDEX] -
                                                      BRIDGE_FI_SEQ_OLD_DELTA);
                data[ROVER_MSG_CRC_INDEX] = rover_crc8(data, ROVER_MSG_CRC_INDEX);
                modified = true;
                break;
            case BRIDGE_FI_ACT_DROP:
            case BRIDGE_FI_ACT_CORRUPT_UART_CRC:
            default:
                modified = false;
                break;
        }
    }

    return modified;
}

/**
 * @brief Inserisce una regola preset di drop continuo su un punto/target specifico.
 * @param ctx         Puntatore al contesto.
 * @param point       Punto di iniezione.
 * @param target      Target da colpire.
 * @param now_ms      Timestamp di attivazione [ms].
 * @param duration_ms Durata [ms] (0U = illimitata).
 * @param out_slot    Puntatore opzionale per lo slot assegnato.
 * @return true se inserita, false altrimenti.
 */
static bool bridge_fi_inject_drop_preset(bridge_fi_ctx_t *ctx,
                                         bridge_fi_point_t point,
                                         bridge_fi_target_t target,
                                         uint32_t now_ms,
                                         uint32_t duration_ms,
                                         uint8_t *out_slot)
{
    bridge_fi_rule_t rule = {0};

    rule.active = true;
    rule.point = point;
    rule.target = target;
    rule.match_id = BRIDGE_FI_ID_ANY;
    rule.action = BRIDGE_FI_ACT_DROP;
    rule.remaining_count = 0U;
    rule.start_ms = now_ms;
    rule.duration_ms = duration_ms;

    return bridge_fi_add_rule(ctx, &rule, out_slot);
}

void bridge_fi_init(bridge_fi_ctx_t *ctx)
{
    if (ctx != NULL) {
        bridge_fi_clear_all(ctx);
        bridge_fi_reset_stats(ctx);
    }
}

void bridge_fi_clear_all(bridge_fi_ctx_t *ctx)
{
    if (ctx != NULL) {
        for (uint8_t i = 0U; i < BRIDGE_FI_MAX_RULES; i++) {
            ctx->rules[i].active = false;
            ctx->rules[i].point = BRIDGE_FI_POINT_CAN_RX;
            ctx->rules[i].target = BRIDGE_FI_TARGET_ANY;
            ctx->rules[i].match_id = BRIDGE_FI_ID_ANY;
            ctx->rules[i].action = BRIDGE_FI_ACT_DROP;
            ctx->rules[i].remaining_count = 0U;
            ctx->rules[i].start_ms = 0U;
            ctx->rules[i].duration_ms = 0U;
        }
    }
}

bool bridge_fi_add_rule(bridge_fi_ctx_t *ctx,
                        const bridge_fi_rule_t *rule,
                        uint8_t *out_slot)
{
    bool added = false;

    if ((ctx != NULL) && (rule != NULL) &&
        bridge_fi_is_point_valid(rule->point) &&
        bridge_fi_is_target_valid(rule->target) &&
        bridge_fi_is_action_valid(rule->action)) {
        for (uint8_t i = 0U; i < BRIDGE_FI_MAX_RULES; i++) {
            if (!ctx->rules[i].active) {
                ctx->rules[i] = *rule;
                ctx->rules[i].active = true;
                if (out_slot != NULL) {
                    *out_slot = i;
                }
                added = true;
                break;
            }
        }
    }

    return added;
}

bool bridge_fi_remove_rule(bridge_fi_ctx_t *ctx, uint8_t slot)
{
    bool removed = false;

    if ((ctx != NULL) && (slot < BRIDGE_FI_MAX_RULES) && ctx->rules[slot].active) {
        ctx->rules[slot].active = false;
        removed = true;
    }

    return removed;
}

uint8_t bridge_fi_active_count(const bridge_fi_ctx_t *ctx)
{
    uint8_t count = 0U;

    if (ctx != NULL) {
        for (uint8_t i = 0U; i < BRIDGE_FI_MAX_RULES; i++) {
            if (ctx->rules[i].active) {
                count++;
            }
        }
    }

    return count;
}

void bridge_fi_get_stats(const bridge_fi_ctx_t *ctx, bridge_fi_stats_t *out_stats)
{
    if ((ctx != NULL) && (out_stats != NULL)) {
        *out_stats = ctx->stats;
    }
}

void bridge_fi_reset_stats(bridge_fi_ctx_t *ctx)
{
    if (ctx != NULL) {
        ctx->stats.can_rx_dropped = 0U;
        ctx->stats.can_rx_corrupted = 0U;
        ctx->stats.can_tx_dropped = 0U;
        ctx->stats.can_tx_corrupted = 0U;
        ctx->stats.uart_tx_dropped = 0U;
        ctx->stats.uart_tx_corrupted = 0U;
        ctx->stats.uart_rx_dropped = 0U;
        ctx->stats.uart_rx_corrupted = 0U;
        ctx->stats.rules_expired = 0U;
    }
}

bridge_fi_outcome_t bridge_fi_apply_can_frame(bridge_fi_ctx_t *ctx,
                                              bridge_fi_point_t point,
                                              rover_can_frame_t *frame,
                                              uint32_t now_ms)
{
    bridge_fi_outcome_t outcome = BRIDGE_FI_OUTCOME_PASS;

    if ((ctx != NULL) && (frame != NULL) &&
        ((point == BRIDGE_FI_POINT_CAN_RX) || (point == BRIDGE_FI_POINT_CAN_TX))) {
        bool handled = false;
        bridge_fi_expire_rules(ctx, now_ms);

        for (uint8_t i = 0U; (i < BRIDGE_FI_MAX_RULES) && (!handled); i++) {
            bridge_fi_rule_t *r = &ctx->rules[i];

            if (bridge_fi_match_rule(r, point, frame->id)) {
                if (r->action == BRIDGE_FI_ACT_DROP) {
                    outcome = BRIDGE_FI_OUTCOME_DROPPED;
                    if (point == BRIDGE_FI_POINT_CAN_RX) {
                        ctx->stats.can_rx_dropped++;
                    } else {
                        ctx->stats.can_tx_dropped++;
                    }
                    bridge_fi_consume_hit(ctx, r);
                    handled = true;
                } else if (bridge_fi_corrupt_can_payload(frame->data, r->action)) {
                    outcome = BRIDGE_FI_OUTCOME_MODIFIED;
                    if (point == BRIDGE_FI_POINT_CAN_RX) {
                        ctx->stats.can_rx_corrupted++;
                    } else {
                        ctx->stats.can_tx_corrupted++;
                    }
                    bridge_fi_consume_hit(ctx, r);
                    handled = true;
                } else {
                    /* Azione non applicabile al payload CAN (es. CORRUPT_UART_CRC). */
                }
            }
        }
    }

    return outcome;
}

bridge_fi_outcome_t bridge_fi_apply_uart_tx(bridge_fi_ctx_t *ctx,
                                            uint16_t frame_id,
                                            uint8_t tx_buf[ROVER_UART_FRAME_LEN],
                                            uint32_t now_ms)
{
    bridge_fi_outcome_t outcome = BRIDGE_FI_OUTCOME_PASS;

    if ((ctx != NULL) && (tx_buf != NULL)) {
        bool handled = false;
        bridge_fi_expire_rules(ctx, now_ms);

        for (uint8_t i = 0U; (i < BRIDGE_FI_MAX_RULES) && (!handled); i++) {
            bridge_fi_rule_t *r = &ctx->rules[i];

            if (bridge_fi_match_rule(r, BRIDGE_FI_POINT_UART_TX, frame_id)) {
                if (r->action == BRIDGE_FI_ACT_DROP) {
                    outcome = BRIDGE_FI_OUTCOME_DROPPED;
                    ctx->stats.uart_tx_dropped++;
                    bridge_fi_consume_hit(ctx, r);
                    handled = true;
                } else if (r->action == BRIDGE_FI_ACT_CORRUPT_UART_CRC) {
                    tx_buf[BRIDGE_FI_UART_CRC_OFFSET] ^= BRIDGE_FI_CRC_CORRUPT_MASK;
                    outcome = BRIDGE_FI_OUTCOME_MODIFIED;
                    ctx->stats.uart_tx_corrupted++;
                    bridge_fi_consume_hit(ctx, r);
                    handled = true;
                } else if (bridge_fi_corrupt_can_payload(&tx_buf[BRIDGE_FI_UART_DATA_OFFSET],
                                                         r->action)) {
                    tx_buf[BRIDGE_FI_UART_CRC_OFFSET] =
                        rover_crc8(tx_buf, BRIDGE_FI_UART_CRC_OFFSET);
                    outcome = BRIDGE_FI_OUTCOME_MODIFIED;
                    ctx->stats.uart_tx_corrupted++;
                    bridge_fi_consume_hit(ctx, r);
                    handled = true;
                } else {
                    /* Nessuna modifica applicabile. */
                }
            }
        }
    }

    return outcome;
}

bridge_fi_outcome_t bridge_fi_apply_uart_rx_byte(bridge_fi_ctx_t *ctx,
                                                 uint8_t *byte_val,
                                                 uint32_t now_ms)
{
    bridge_fi_outcome_t outcome = BRIDGE_FI_OUTCOME_PASS;

    if ((ctx != NULL) && (byte_val != NULL)) {
        bool handled = false;
        bridge_fi_expire_rules(ctx, now_ms);

        for (uint8_t i = 0U; (i < BRIDGE_FI_MAX_RULES) && (!handled); i++) {
            bridge_fi_rule_t *r = &ctx->rules[i];

            if (r->active && (r->point == BRIDGE_FI_POINT_UART_RX) &&
                (r->target == BRIDGE_FI_TARGET_ANY)) {
                if (r->action == BRIDGE_FI_ACT_DROP) {
                    outcome = BRIDGE_FI_OUTCOME_DROPPED;
                    ctx->stats.uart_rx_dropped++;
                    bridge_fi_consume_hit(ctx, r);
                    handled = true;
                } else if ((r->action == BRIDGE_FI_ACT_CORRUPT_UART_CRC) ||
                           (r->action == BRIDGE_FI_ACT_CORRUPT_CAN_CRC)) {
                    *byte_val ^= BRIDGE_FI_CRC_CORRUPT_MASK;
                    outcome = BRIDGE_FI_OUTCOME_MODIFIED;
                    ctx->stats.uart_rx_corrupted++;
                    bridge_fi_consume_hit(ctx, r);
                    handled = true;
                } else {
                    /* Azione non applicabile a livello di singolo byte UART RX. */
                }
            }
        }
    }

    return outcome;
}

bool bridge_fi_inject_h7_timeout(bridge_fi_ctx_t *ctx,
                                 uint32_t now_ms,
                                 uint32_t duration_ms,
                                 uint8_t *out_slot)
{
    return bridge_fi_inject_drop_preset(ctx,
                                        BRIDGE_FI_POINT_CAN_RX,
                                        BRIDGE_FI_TARGET_BOARD_H7,
                                        now_ms,
                                        duration_ms,
                                        out_slot);
}

bool bridge_fi_inject_g4_timeout(bridge_fi_ctx_t *ctx,
                                 uint32_t now_ms,
                                 uint32_t duration_ms,
                                 uint8_t *out_slot)
{
    return bridge_fi_inject_drop_preset(ctx,
                                        BRIDGE_FI_POINT_CAN_RX,
                                        BRIDGE_FI_TARGET_BOARD_G4,
                                        now_ms,
                                        duration_ms,
                                        out_slot);
}

bool bridge_fi_inject_dual_timeout(bridge_fi_ctx_t *ctx,
                                   uint32_t now_ms,
                                   uint32_t duration_ms,
                                   uint8_t *out_slot)
{
    return bridge_fi_inject_drop_preset(ctx,
                                        BRIDGE_FI_POINT_CAN_RX,
                                        BRIDGE_FI_TARGET_BOARD_BOTH,
                                        now_ms,
                                        duration_ms,
                                        out_slot);
}

bool bridge_fi_inject_g0_uart_loss(bridge_fi_ctx_t *ctx,
                                   uint32_t now_ms,
                                   uint32_t duration_ms,
                                   uint8_t *out_slot)
{
    return bridge_fi_inject_drop_preset(ctx,
                                        BRIDGE_FI_POINT_UART_RX,
                                        BRIDGE_FI_TARGET_ANY,
                                        now_ms,
                                        duration_ms,
                                        out_slot);
}
