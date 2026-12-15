/**
 * @file bridge_uart_link.c
 * @brief Implementazione della logica pura di framing e validazione del link UART ESP32-G0.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "bridge_uart_link.h"

#include <stddef.h>

/** @brief Indice slot non valido per ID CAN non gestito. */
#define BRIDGE_UART_SLOT_INVALID      (0xFFU)

#define BRIDGE_UART_SLOT_ESTOP_H7     (0U) /**< Slot canale ESTOP_H7 (0x10). */
#define BRIDGE_UART_SLOT_ESTOP_G4     (1U) /**< Slot canale ESTOP_G4 (0x11). */
#define BRIDGE_UART_SLOT_ESTOP_ESP32  (2U) /**< Slot canale ESTOP_ESP32 (0x12). */
#define BRIDGE_UART_SLOT_CMD_H7       (3U) /**< Slot canale CMD_H7 (0x20). */
#define BRIDGE_UART_SLOT_CMD_G4       (4U) /**< Slot canale CMD_G4 (0x21). */
#define BRIDGE_UART_SLOT_G0_WHEEL     (5U) /**< Slot canale G0_WHEEL_STATE (0x40). */
#define BRIDGE_UART_SLOT_G0_IMU       (6U) /**< Slot canale G0_IMU_DIAG (0x41). */
#define BRIDGE_UART_SLOT_G0_ODO       (7U) /**< Slot canale G0_ODOMETRY (0x50). */

/**
 * @brief Mappa un frame ID CAN nello slot corrispondente di seq_rx.
 * @param frame_id Identificativo CAN a 11 bit.
 * @return Indice in [0..BRIDGE_UART_MAX_CHANNELS-1] oppure BRIDGE_UART_SLOT_INVALID.
 */
static uint8_t bridge_uart_id_to_slot(uint16_t frame_id)
{
    uint8_t slot = BRIDGE_UART_SLOT_INVALID;

    switch (frame_id) {
        case (uint16_t)ROVER_ESTOP_H7_FRAME_ID:
            slot = BRIDGE_UART_SLOT_ESTOP_H7;
            break;
        case (uint16_t)ROVER_ESTOP_G4_FRAME_ID:
            slot = BRIDGE_UART_SLOT_ESTOP_G4;
            break;
        case (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID:
            slot = BRIDGE_UART_SLOT_ESTOP_ESP32;
            break;
        case (uint16_t)ROVER_CMD_H7_FRAME_ID:
            slot = BRIDGE_UART_SLOT_CMD_H7;
            break;
        case (uint16_t)ROVER_CMD_G4_FRAME_ID:
            slot = BRIDGE_UART_SLOT_CMD_G4;
            break;
        case (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID:
            slot = BRIDGE_UART_SLOT_G0_WHEEL;
            break;
        case (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID:
            slot = BRIDGE_UART_SLOT_G0_IMU;
            break;
        case (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID:
            slot = BRIDGE_UART_SLOT_G0_ODO;
            break;
        default:
            slot = BRIDGE_UART_SLOT_INVALID;
            break;
    }

    return slot;
}

/**
 * @brief Azzera tutti i campi della struttura statistiche.
 * @param stats Puntatore alla struttura statistiche da azzerare.
 */
static void bridge_uart_clear_stats(bridge_uart_stats_t *stats)
{
    if (stats != NULL) {
        stats->tx_frames = 0U;
        stats->tx_err_invalid = 0U;
        stats->rx_frames_ok = 0U;
        stats->rx_g0_wheel_ok = 0U;
        stats->rx_g0_imu_ok = 0U;
        stats->rx_g0_odo_ok = 0U;
        stats->rx_err_uart_crc = 0U;
        stats->rx_err_id = 0U;
        stats->rx_err_msg_crc = 0U;
        stats->rx_err_seq_dup = 0U;
        stats->rx_err_seq_old = 0U;
        stats->rx_seq_resyncs = 0U;
        stats->rx_queue_dropped = 0U;
        stats->last_rx_ok_ms = 0U;
        stats->has_rx_ok = false;
    }
}

void bridge_uart_link_init(bridge_uart_link_t *ctx, bridge_uart_mode_t mode)
{
    if (ctx != NULL) {
        ctx->mode = (mode == BRIDGE_UART_MODE_LOOPBACK)
                        ? BRIDGE_UART_MODE_LOOPBACK
                        : BRIDGE_UART_MODE_NORMAL;
        rover_uart_parser_init(&ctx->parser);

        for (uint8_t i = 0U; i < BRIDGE_UART_MAX_CHANNELS; i++) {
            rover_seq_rx_init(&ctx->seq_rx[i]);
            ctx->seq_old_consec[i] = 0U;
        }

        bridge_uart_clear_stats(&ctx->stats);
    }
}

bool bridge_uart_link_is_tx_allowed(bridge_uart_mode_t mode, uint16_t frame_id)
{
    bool allowed = false;
    uint8_t slot = bridge_uart_id_to_slot(frame_id);

    if (slot != BRIDGE_UART_SLOT_INVALID) {
        if (mode == BRIDGE_UART_MODE_LOOPBACK) {
            allowed = true;
        } else if (mode == BRIDGE_UART_MODE_NORMAL) {
            if ((slot == BRIDGE_UART_SLOT_ESTOP_H7) ||
                (slot == BRIDGE_UART_SLOT_ESTOP_G4) ||
                (slot == BRIDGE_UART_SLOT_ESTOP_ESP32) ||
                (slot == BRIDGE_UART_SLOT_CMD_H7) ||
                (slot == BRIDGE_UART_SLOT_CMD_G4)) {
                allowed = true;
            }
        } else {
            allowed = false;
        }
    }

    return allowed;
}

bool bridge_uart_link_is_rx_allowed(bridge_uart_mode_t mode, uint16_t frame_id)
{
    bool allowed = false;
    uint8_t slot = bridge_uart_id_to_slot(frame_id);

    if (slot != BRIDGE_UART_SLOT_INVALID) {
        if (mode == BRIDGE_UART_MODE_LOOPBACK) {
            allowed = true;
        } else if (mode == BRIDGE_UART_MODE_NORMAL) {
            if ((slot == BRIDGE_UART_SLOT_G0_WHEEL) ||
                (slot == BRIDGE_UART_SLOT_G0_IMU) ||
                (slot == BRIDGE_UART_SLOT_G0_ODO)) {
                allowed = true;
            }
        } else {
            allowed = false;
        }
    }

    return allowed;
}

rover_msg_status_t bridge_uart_link_encode_tx(bridge_uart_link_t *ctx,
                                              const rover_can_frame_t *frame,
                                              uint8_t out_buf[ROVER_UART_FRAME_LEN])
{
    rover_msg_status_t status = ROVER_MSG_ERR_NULL;

    if ((ctx != NULL) && (frame != NULL) && (out_buf != NULL)) {
        if (!bridge_uart_link_is_tx_allowed(ctx->mode, frame->id)) {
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

void bridge_uart_link_record_tx(bridge_uart_link_t *ctx)
{
    if (ctx != NULL) {
        ctx->stats.tx_frames++;
    }
}

/**
 * @brief Registra l'accettazione di un frame RX valido aggiornando contatori e timestamp.
 * @param ctx    Puntatore al contesto del link UART.
 * @param slot   Slot canale gia validato (< BRIDGE_UART_MAX_CHANNELS).
 * @param now_ms Timestamp corrente in millisecondi.
 */
static void bridge_uart_accept_rx_frame(bridge_uart_link_t *ctx,
                                        uint8_t slot,
                                        uint32_t now_ms)
{
    if ((ctx != NULL) && (slot < BRIDGE_UART_MAX_CHANNELS)) {
        ctx->seq_old_consec[slot] = 0U;
        ctx->stats.rx_frames_ok++;
        ctx->stats.last_rx_ok_ms = now_ms;
        ctx->stats.has_rx_ok = true;
        if (slot == BRIDGE_UART_SLOT_G0_WHEEL) {
            ctx->stats.rx_g0_wheel_ok++;
        } else if (slot == BRIDGE_UART_SLOT_G0_IMU) {
            ctx->stats.rx_g0_imu_ok++;
        } else if (slot == BRIDGE_UART_SLOT_G0_ODO) {
            ctx->stats.rx_g0_odo_ok++;
        } else {
            /* Altri ID validi in modalita loopback. */
        }
    }
}

bridge_uart_rx_status_t bridge_uart_link_feed_byte(bridge_uart_link_t *ctx,
                                                   uint8_t byte,
                                                   uint32_t now_ms,
                                                   rover_can_frame_t *out_frame)
{
    bridge_uart_rx_status_t rx_status = BRIDGE_UART_RX_PENDING;

    if ((ctx != NULL) && (out_frame != NULL)) {
        uint8_t prev_pos = ctx->parser.pos;
        bool frame_ready = rover_uart_parser_feed(&ctx->parser, byte, out_frame);

        if (!frame_ready) {
            if (prev_pos == (uint8_t)(ROVER_UART_FRAME_LEN - 1U)) {
                ctx->stats.rx_err_uart_crc++;
                rx_status = BRIDGE_UART_RX_ERR_UART_CRC;
            }
        } else {
            uint8_t slot = bridge_uart_id_to_slot(out_frame->id);

            if ((!bridge_uart_link_is_rx_allowed(ctx->mode, out_frame->id)) ||
                (slot >= BRIDGE_UART_MAX_CHANNELS)) {
                ctx->stats.rx_err_id++;
                rx_status = BRIDGE_UART_RX_ERR_ID;
            } else {
                rover_msg_status_t msg_status = rover_msg_rx_validate(out_frame->data,
                                                                      &ctx->seq_rx[slot]);

                switch (msg_status) {
                    case ROVER_MSG_OK:
                        bridge_uart_accept_rx_frame(ctx, slot, now_ms);
                        rx_status = BRIDGE_UART_RX_FRAME_OK;
                        break;
                    case ROVER_MSG_ERR_CRC:
                        ctx->stats.rx_err_msg_crc++;
                        rx_status = BRIDGE_UART_RX_ERR_MSG_CRC;
                        break;
                    case ROVER_MSG_ERR_SEQ_DUP:
                        ctx->stats.rx_err_seq_dup++;
                        rx_status = BRIDGE_UART_RX_ERR_SEQ_DUP;
                        break;
                    case ROVER_MSG_ERR_SEQ_OLD:
                        ctx->seq_old_consec[slot]++;
                        if (ctx->seq_old_consec[slot] >= BRIDGE_UART_SEQ_OLD_RESYNC_LIMIT) {
                            rover_seq_rx_init(&ctx->seq_rx[slot]);
                            if (rover_msg_rx_validate(out_frame->data,
                                                      &ctx->seq_rx[slot]) == ROVER_MSG_OK) {
                                ctx->stats.rx_seq_resyncs++;
                                bridge_uart_accept_rx_frame(ctx, slot, now_ms);
                                rx_status = BRIDGE_UART_RX_FRAME_OK;
                            } else {
                                ctx->seq_old_consec[slot] = 0U;
                                ctx->stats.rx_err_seq_old++;
                                rx_status = BRIDGE_UART_RX_ERR_SEQ_OLD;
                            }
                        } else {
                            ctx->stats.rx_err_seq_old++;
                            rx_status = BRIDGE_UART_RX_ERR_SEQ_OLD;
                        }
                        break;
                    default:
                        ctx->stats.rx_err_msg_crc++;
                        rx_status = BRIDGE_UART_RX_ERR_MSG_CRC;
                        break;
                }
            }
        }
    }

    return rx_status;
}

bool bridge_uart_link_is_g0_alive(const bridge_uart_link_t *ctx,
                                  uint32_t now_ms,
                                  uint32_t timeout_ms)
{
    bool alive = false;

    if ((ctx != NULL) && ctx->stats.has_rx_ok && (timeout_ms > 0U)) {
        uint32_t age_ms = (uint32_t)(now_ms - ctx->stats.last_rx_ok_ms);
        if (age_ms < timeout_ms) {
            alive = true;
        }
    }

    return alive;
}

void bridge_uart_link_get_stats(const bridge_uart_link_t *ctx,
                                bridge_uart_stats_t *out_stats)
{
    if ((ctx != NULL) && (out_stats != NULL)) {
        *out_stats = ctx->stats;
    }
}

void bridge_uart_link_reset_rx_seq(bridge_uart_link_t *ctx)
{
    if (ctx != NULL) {
        for (uint8_t i = 0U; i < BRIDGE_UART_MAX_CHANNELS; i++) {
            rover_seq_rx_init(&ctx->seq_rx[i]);
            ctx->seq_old_consec[i] = 0U;
        }
    }
}

void bridge_uart_link_reset_stats(bridge_uart_link_t *ctx)
{
    if (ctx != NULL) {
        bridge_uart_clear_stats(&ctx->stats);
    }
}
