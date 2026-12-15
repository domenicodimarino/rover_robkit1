/**
 * @file    g4_uart_link.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Implementazione pura della cornice 14 byte, filtro ID, seq/CRC e fallback UART G4 <-> H7.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g4_uart_link.h"

#include <stddef.h>

/** @brief Indice slot non valido per ID CAN fuori contratto G4 <-> H7. */
#define G4_UART_SLOT_INVALID       (0xFFU)

#define G4_UART_SLOT_ESTOP_H7      (0U)
#define G4_UART_SLOT_ESTOP_G4      (1U)
#define G4_UART_SLOT_ISOLATE_H7    (2U)
#define G4_UART_SLOT_ISOLATE_G4    (3U)
#define G4_UART_SLOT_CMD_H7        (4U)
#define G4_UART_SLOT_CMD_G4        (5U)
#define G4_UART_SLOT_H7_TOF_DIST   (6U)
#define G4_UART_SLOT_H7_ATTITUDE   (7U)
#define G4_UART_SLOT_H7_HEADING    (8U)
#define G4_UART_SLOT_H7_HEALTH     (9U)
#define G4_UART_SLOT_G4_SONAR_DIST (10U)
#define G4_UART_SLOT_G4_SONAR_TEMP (11U)
#define G4_UART_SLOT_G4_JOYSTICK   (12U)
#define G4_UART_SLOT_G4_HEALTH     (13U)

/**
 * @brief Mappa un frame ID CAN scambiato tra G4 e H7 nel relativo slot [0..13].
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return Indice in [0..G4_UART_MAX_CHANNELS-1] oppure G4_UART_SLOT_INVALID.
 */
static uint8_t g4_uart_id_to_slot(uint16_t frame_id)
{
    uint8_t slot = G4_UART_SLOT_INVALID;

    switch (frame_id) {
        case (uint16_t)ROVER_ESTOP_H7_FRAME_ID:
            slot = G4_UART_SLOT_ESTOP_H7;
            break;
        case (uint16_t)ROVER_ESTOP_G4_FRAME_ID:
            slot = G4_UART_SLOT_ESTOP_G4;
            break;
        case (uint16_t)ROVER_ISOLATE_H7_FRAME_ID:
            slot = G4_UART_SLOT_ISOLATE_H7;
            break;
        case (uint16_t)ROVER_ISOLATE_G4_FRAME_ID:
            slot = G4_UART_SLOT_ISOLATE_G4;
            break;
        case (uint16_t)ROVER_CMD_H7_FRAME_ID:
            slot = G4_UART_SLOT_CMD_H7;
            break;
        case (uint16_t)ROVER_CMD_G4_FRAME_ID:
            slot = G4_UART_SLOT_CMD_G4;
            break;
        case (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID:
            slot = G4_UART_SLOT_H7_TOF_DIST;
            break;
        case (uint16_t)ROVER_H7_ATTITUDE_TOF_FRAME_ID:
            slot = G4_UART_SLOT_H7_ATTITUDE;
            break;
        case (uint16_t)ROVER_H7_HEADING_IMU_FRAME_ID:
            slot = G4_UART_SLOT_H7_HEADING;
            break;
        case (uint16_t)ROVER_H7_HEALTH_FRAME_ID:
            slot = G4_UART_SLOT_H7_HEALTH;
            break;
        case (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID:
            slot = G4_UART_SLOT_G4_SONAR_DIST;
            break;
        case (uint16_t)ROVER_G4_SONAR_TEMP_FRAME_ID:
            slot = G4_UART_SLOT_G4_SONAR_TEMP;
            break;
        case (uint16_t)ROVER_G4_JOYSTICK_FRAME_ID:
            slot = G4_UART_SLOT_G4_JOYSTICK;
            break;
        case (uint16_t)ROVER_G4_HEALTH_FRAME_ID:
            slot = G4_UART_SLOT_G4_HEALTH;
            break;
        default:
            slot = G4_UART_SLOT_INVALID;
            break;
    }

    return slot;
}

/**
 * @brief Azzera tutti i campi della struttura statistiche UART di backup.
 * @param stats Puntatore alla struttura da azzerare.
 */
static void g4_uart_clear_stats(g4_uart_stats_t *stats)
{
    if (stats != NULL) {
        stats->tx_frames = 0U;
        stats->tx_err_invalid = 0U;
        stats->rx_frames_ok = 0U;
        stats->rx_h7_sensor_ok = 0U;
        stats->rx_err_uart_crc = 0U;
        stats->rx_err_id = 0U;
        stats->rx_err_msg_crc = 0U;
        stats->rx_err_seq_dup = 0U;
        stats->rx_err_seq_old = 0U;
        stats->rx_ring_dropped = 0U;
        stats->rx_hw_errors = 0U;
        stats->fallback_used_count = 0U;
        stats->last_rx_ok_ms = 0U;
        stats->has_rx_ok = false;
    }
}

void g4_uart_link_init(g4_uart_link_t *ctx, g4_uart_mode_t mode)
{
    if (ctx != NULL) {
        ctx->mode = (mode == G4_UART_MODE_LOOPBACK)
                        ? G4_UART_MODE_LOOPBACK
                        : G4_UART_MODE_NORMAL;
        rover_uart_parser_init(&ctx->parser);

        for (uint8_t i = 0U; i < G4_UART_MAX_CHANNELS; i++) {
            rover_seq_rx_init(&ctx->seq_rx[i]);
        }

        g4_uart_clear_stats(&ctx->stats);
    }
}

bool g4_uart_link_is_tx_allowed(g4_uart_mode_t mode, uint16_t frame_id)
{
    bool allowed = false;
    uint8_t slot = g4_uart_id_to_slot(frame_id);

    if (slot != G4_UART_SLOT_INVALID) {
        if (mode == G4_UART_MODE_LOOPBACK) {
            allowed = true;
        } else if (mode == G4_UART_MODE_NORMAL) {
            if ((slot == G4_UART_SLOT_ESTOP_G4) ||
                (slot == G4_UART_SLOT_ISOLATE_G4) ||
                (slot == G4_UART_SLOT_CMD_G4) ||
                (slot == G4_UART_SLOT_G4_SONAR_DIST) ||
                (slot == G4_UART_SLOT_G4_SONAR_TEMP) ||
                (slot == G4_UART_SLOT_G4_JOYSTICK) ||
                (slot == G4_UART_SLOT_G4_HEALTH)) {
                allowed = true;
            }
        } else {
            allowed = false;
        }
    }

    return allowed;
}

bool g4_uart_link_is_rx_allowed(g4_uart_mode_t mode, uint16_t frame_id)
{
    bool allowed = false;
    uint8_t slot = g4_uart_id_to_slot(frame_id);

    if (slot != G4_UART_SLOT_INVALID) {
        if (mode == G4_UART_MODE_LOOPBACK) {
            allowed = true;
        } else if (mode == G4_UART_MODE_NORMAL) {
            if ((slot == G4_UART_SLOT_ESTOP_H7) ||
                (slot == G4_UART_SLOT_ISOLATE_H7) ||
                (slot == G4_UART_SLOT_CMD_H7) ||
                (slot == G4_UART_SLOT_H7_TOF_DIST) ||
                (slot == G4_UART_SLOT_H7_ATTITUDE) ||
                (slot == G4_UART_SLOT_H7_HEADING) ||
                (slot == G4_UART_SLOT_H7_HEALTH)) {
                allowed = true;
            }
        } else {
            allowed = false;
        }
    }

    return allowed;
}

rover_msg_status_t g4_uart_link_encode_tx(g4_uart_link_t *ctx,
                                          const rover_can_frame_t *frame,
                                          uint8_t out_buf[ROVER_UART_FRAME_LEN])
{
    rover_msg_status_t status = ROVER_MSG_ERR_NULL;

    if ((ctx != NULL) && (frame != NULL) && (out_buf != NULL)) {
        if (!g4_uart_link_is_tx_allowed(ctx->mode, frame->id)) {
            ctx->stats.tx_err_invalid++;
            status = ROVER_MSG_ERR_LEN;
        } else {
            status = rover_uart_encode(frame, out_buf);
            if (status != ROVER_MSG_OK) {
                ctx->stats.tx_err_invalid++;
            }
        }
    } else if (ctx != NULL) {
        ctx->stats.tx_err_invalid++;
    } else {
        /* Contesto nullo: nessuna statistica aggiornabile. */
    }

    return status;
}

g4_uart_rx_status_t g4_uart_link_feed_byte(g4_uart_link_t *ctx,
                                           uint8_t byte,
                                           uint32_t now_ms,
                                           rover_can_frame_t *out_frame)
{
    g4_uart_rx_status_t rx_status = G4_UART_RX_PENDING;

    if ((ctx != NULL) && (out_frame != NULL)) {
        uint8_t prev_pos = ctx->parser.pos;
        bool frame_ready = rover_uart_parser_feed(&ctx->parser, byte, out_frame);

        if (!frame_ready) {
            if (prev_pos == (uint8_t)(ROVER_UART_FRAME_LEN - 1U)) {
                ctx->stats.rx_err_uart_crc++;
                rx_status = G4_UART_RX_ERR_UART_CRC;
            }
        } else {
            uint8_t slot = g4_uart_id_to_slot(out_frame->id);

            if ((!g4_uart_link_is_rx_allowed(ctx->mode, out_frame->id)) ||
                (slot >= G4_UART_MAX_CHANNELS)) {
                ctx->stats.rx_err_id++;
                rx_status = G4_UART_RX_ERR_ID;
            } else {
                rover_msg_status_t msg_st = rover_msg_rx_validate(out_frame->data,
                                                                  &ctx->seq_rx[slot]);

                switch (msg_st) {
                    case ROVER_MSG_OK:
                        ctx->stats.rx_frames_ok++;
                        ctx->stats.last_rx_ok_ms = now_ms;
                        ctx->stats.has_rx_ok = true;
                        if ((slot == G4_UART_SLOT_H7_TOF_DIST) ||
                            (slot == G4_UART_SLOT_H7_ATTITUDE) ||
                            (slot == G4_UART_SLOT_H7_HEADING) ||
                            (slot == G4_UART_SLOT_H7_HEALTH)) {
                            ctx->stats.rx_h7_sensor_ok++;
                        }
                        rx_status = G4_UART_RX_FRAME_OK;
                        break;
                    case ROVER_MSG_ERR_CRC:
                        ctx->stats.rx_err_msg_crc++;
                        rx_status = G4_UART_RX_ERR_MSG_CRC;
                        break;
                    case ROVER_MSG_ERR_SEQ_DUP:
                        ctx->stats.rx_err_seq_dup++;
                        rx_status = G4_UART_RX_ERR_SEQ_DUP;
                        break;
                    case ROVER_MSG_ERR_SEQ_OLD:
                        ctx->stats.rx_err_seq_old++;
                        rx_status = G4_UART_RX_ERR_SEQ_OLD;
                        break;
                    default:
                        ctx->stats.rx_err_msg_crc++;
                        rx_status = G4_UART_RX_ERR_MSG_CRC;
                        break;
                }
            }
        }
    }

    return rx_status;
}

bool g4_uart_link_is_h7_alive(const g4_uart_link_t *ctx,
                              uint32_t now_ms,
                              uint32_t timeout_ms)
{
    bool alive = false;

    if ((ctx != NULL) && ctx->stats.has_rx_ok && (timeout_ms > 0U)) {
        if (now_ms >= ctx->stats.last_rx_ok_ms) {
            uint32_t age_ms = now_ms - ctx->stats.last_rx_ok_ms;
            if (age_ms < timeout_ms) {
                alive = true;
            }
        }
    }

    return alive;
}

g4_link_source_t g4_uart_link_select_source(g4_uart_link_t *ctx,
                                            bool can_valid,
                                            bool uart_valid)
{
    g4_link_source_t src = G4_LINK_SRC_NONE;

    if (can_valid) {
        src = G4_LINK_SRC_CAN_PRIMARY;
    } else if (uart_valid) {
        src = G4_LINK_SRC_UART_BACKUP;
        if (ctx != NULL) {
            ctx->stats.fallback_used_count++;
        }
    } else {
        src = G4_LINK_SRC_NONE;
    }

    return src;
}

void g4_uart_link_get_stats(const g4_uart_link_t *ctx, g4_uart_stats_t *out_stats)
{
    if ((ctx != NULL) && (out_stats != NULL)) {
        *out_stats = ctx->stats;
    }
}

void g4_uart_link_reset_stats(g4_uart_link_t *ctx)
{
    if (ctx != NULL) {
        g4_uart_clear_stats(&ctx->stats);
    }
}
