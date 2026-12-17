/**
 * @file    g4_can_link.c
 * @author  Domenico Di Marino (P4 - ESP32 e Bus CAN)
 * @brief   Implementazione logica pura CAN STM32G4 (filtri ID, pacing 4 ms, seq/CRC, heartbeat).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g4_can_link.h"

#include <stddef.h>

/** @brief Indice sentinella per CAN ID non censito nella tabella canali G4. */
#define G4_CAN_INVALID_CHANNEL_IDX      (0xFFU)

/**
 * @brief Mappa un CAN ID nell'indice corrispondente (0..G4_CAN_MAX_CHANNELS-1).
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return Indice del canale oppure G4_CAN_INVALID_CHANNEL_IDX se non presente.
 */
static uint8_t g4_can_find_channel_idx(uint16_t frame_id)
{
    static const uint16_t s_channel_ids[G4_CAN_MAX_CHANNELS] = {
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
    uint8_t found = G4_CAN_INVALID_CHANNEL_IDX;
    uint8_t i = 0U;

    for (i = 0U; i < G4_CAN_MAX_CHANNELS; i++) {
        if (s_channel_ids[i] == frame_id) {
            found = i;
            break;
        }
    }

    return found;
}

/**
 * @brief Azzera la struttura delle statistiche diagnostiche G4 senza usare memset su struct opache.
 * @param stats Puntatore alla struttura statistiche da azzerare.
 */
static void g4_can_zero_stats(g4_can_stats_t *stats)
{
    if (stats != NULL) {
        stats->tx_frames = 0U;
        stats->tx_pacing_deferred = 0U;
        stats->tx_err_invalid = 0U;
        stats->tx_hw_busy = 0U;
        stats->rx_frames_ok = 0U;
        stats->rx_err_len = 0U;
        stats->rx_err_id = 0U;
        stats->rx_err_crc = 0U;
        stats->rx_err_seq_dup = 0U;
        stats->rx_err_seq_old = 0U;
        stats->rx_queue_dropped = 0U;
        stats->bus_off_count = 0U;
        stats->last_h7_rx_ms = 0U;
        stats->last_esp32_rx_ms = 0U;
        stats->has_h7_rx = false;
        stats->has_esp32_rx = false;
    }
}

/**
 * @brief Determina quale nodo sorgente ha emesso un frame valido per l'heartbeat G4.
 * @param frame_id Identificativo CAN standard validato.
 * @return ROVER_BOARD_H7, ROVER_BOARD_ESP32 oppure ROVER_BOARD_NONE.
 */
static rover_board_id_t g4_can_source_board_for_id(uint16_t frame_id)
{
    rover_board_id_t board = ROVER_BOARD_NONE;

    switch (frame_id) {
        case ROVER_ESTOP_H7_FRAME_ID:
        case ROVER_ISOLATE_H7_FRAME_ID:
        case ROVER_CMD_H7_FRAME_ID:
        case ROVER_H7_TOF_DIST_FRAME_ID:
        case ROVER_H7_ATTITUDE_TOF_FRAME_ID:
        case ROVER_H7_HEADING_IMU_FRAME_ID:
        case ROVER_H7_HEALTH_FRAME_ID:
            board = ROVER_BOARD_H7;
            break;

        case ROVER_ESTOP_ESP32_FRAME_ID:
        case ROVER_ESP32_JOYSTICK_FRAME_ID:
        case ROVER_G0_WHEEL_STATE_FRAME_ID:
        case ROVER_G0_IMU_DIAG_FRAME_ID:
        case ROVER_G0_ODOMETRY_FRAME_ID:
        case ROVER_ESP32_STATUS_FRAME_ID:
            board = ROVER_BOARD_ESP32;
            break;

        default:
            board = ROVER_BOARD_NONE;
            break;
    }

    return board;
}

void g4_can_link_init(g4_can_link_t *ctx, g4_can_mode_t mode)
{
    if (ctx != NULL) {
        uint8_t i = 0U;

        ctx->mode = mode;
        for (i = 0U; i < G4_CAN_MAX_CHANNELS; i++) {
            rover_seq_rx_init(&ctx->seq_rx[i]);
            ctx->tx_seq[i] = 0U;
        }
        ctx->last_tx_ms = 0U;
        ctx->has_tx = false;
        g4_can_zero_stats(&ctx->stats);
    }
}

bool g4_can_link_is_tx_allowed(g4_can_mode_t mode, uint16_t frame_id)
{
    bool allowed = false;

    if (mode == G4_CAN_MODE_LOOPBACK) {
        allowed = (g4_can_find_channel_idx(frame_id) != G4_CAN_INVALID_CHANNEL_IDX);
    } else {
        switch (frame_id) {
            case ROVER_ESTOP_G4_FRAME_ID:
            case ROVER_ISOLATE_G4_FRAME_ID:
            case ROVER_CMD_G4_FRAME_ID:
            case ROVER_G4_SONAR_DIST_FRAME_ID:
            case ROVER_G4_SONAR_TEMP_FRAME_ID:
            case ROVER_G4_HEALTH_FRAME_ID:
                allowed = true;
                break;

            default:
                allowed = false;
                break;
        }
    }

    return allowed;
}

bool g4_can_link_is_rx_allowed(g4_can_mode_t mode, uint16_t frame_id)
{
    bool allowed = false;

    if (mode == G4_CAN_MODE_LOOPBACK) {
        allowed = (g4_can_find_channel_idx(frame_id) != G4_CAN_INVALID_CHANNEL_IDX);
    } else {
        switch (frame_id) {
            case ROVER_ESTOP_H7_FRAME_ID:
            case ROVER_ESTOP_ESP32_FRAME_ID:
            case ROVER_ISOLATE_H7_FRAME_ID:
            case ROVER_CMD_H7_FRAME_ID:
            case ROVER_H7_TOF_DIST_FRAME_ID:
            case ROVER_H7_ATTITUDE_TOF_FRAME_ID:
            case ROVER_H7_HEADING_IMU_FRAME_ID:
            case ROVER_H7_HEALTH_FRAME_ID:
            case ROVER_ESP32_JOYSTICK_FRAME_ID:
            case ROVER_G0_WHEEL_STATE_FRAME_ID:
            case ROVER_G0_IMU_DIAG_FRAME_ID:
            case ROVER_G0_ODOMETRY_FRAME_ID:
            case ROVER_ESP32_STATUS_FRAME_ID:
                allowed = true;
                break;

            default:
                allowed = false;
                break;
        }
    }

    return allowed;
}

bool g4_can_link_is_priority_bypass(g4_can_mode_t mode, uint16_t frame_id)
{
    bool bypass = false;

    if (mode == G4_CAN_MODE_LOOPBACK) {
        bypass = g4_can_link_is_estop_id(frame_id);
    } else {
        bypass = (frame_id == (uint16_t)ROVER_ESTOP_G4_FRAME_ID);
    }

    return bypass;
}

bool g4_can_link_is_estop_id(uint16_t frame_id)
{
    bool is_estop = false;

    if ((frame_id == (uint16_t)ROVER_ESTOP_H7_FRAME_ID) ||
        (frame_id == (uint16_t)ROVER_ESTOP_G4_FRAME_ID) ||
        (frame_id == (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID)) {
        is_estop = true;
    }

    return is_estop;
}

g4_can_tx_status_t g4_can_link_prepare_tx(g4_can_link_t *ctx,
                                          const rover_can_frame_t *frame,
                                          uint32_t now_ms)
{
    g4_can_tx_status_t status = G4_CAN_TX_ERR_NULL;

    if ((ctx != NULL) && (frame != NULL)) {
        if (frame->dlc != (uint8_t)ROVER_CAN_DLC) {
            ctx->stats.tx_err_invalid++;
            status = G4_CAN_TX_ERR_LEN;
        } else if (!g4_can_link_is_tx_allowed(ctx->mode, frame->id)) {
            ctx->stats.tx_err_invalid++;
            status = G4_CAN_TX_ERR_ID;
        } else {
            bool bypass = g4_can_link_is_priority_bypass(ctx->mode, frame->id);
            if ((!bypass) && ctx->has_tx) {
                uint32_t elapsed_ms = (uint32_t)(now_ms - ctx->last_tx_ms);
                if (elapsed_ms < (uint32_t)G4_CAN_PACING_MS) {
                    ctx->stats.tx_pacing_deferred++;
                    status = G4_CAN_TX_PACING_WAIT;
                } else {
                    status = G4_CAN_TX_OK;
                }
            } else {
                status = G4_CAN_TX_OK;
            }
        }
    }

    return status;
}

bool g4_can_link_stamp_tx(g4_can_link_t *ctx, rover_can_frame_t *frame)
{
    bool ok = false;

    if ((ctx != NULL) && (frame != NULL)) {
        if ((frame->dlc == (uint8_t)ROVER_CAN_DLC) &&
            g4_can_link_is_tx_allowed(ctx->mode, frame->id)) {
            uint8_t ch_idx = g4_can_find_channel_idx(frame->id);
            if (ch_idx < G4_CAN_MAX_CHANNELS) {
                if (rover_msg_tx_finalize(frame->data, &ctx->tx_seq[ch_idx]) == ROVER_MSG_OK) {
                    ok = true;
                }
            }
        }
    }

    return ok;
}

void g4_can_link_record_tx(g4_can_link_t *ctx, uint32_t now_ms)
{
    if (ctx != NULL) {
        ctx->last_tx_ms = now_ms;
        ctx->has_tx = true;
        ctx->stats.tx_frames++;
    }
}

g4_can_rx_status_t g4_can_link_process_rx(g4_can_link_t *ctx,
                                          const rover_can_frame_t *frame,
                                          uint32_t now_ms)
{
    g4_can_rx_status_t status = G4_CAN_RX_ERR_NULL;

    if ((ctx != NULL) && (frame != NULL)) {
        if (frame->dlc != (uint8_t)ROVER_CAN_DLC) {
            ctx->stats.rx_err_len++;
            status = G4_CAN_RX_ERR_LEN;
        } else if (!g4_can_link_is_rx_allowed(ctx->mode, frame->id)) {
            ctx->stats.rx_err_id++;
            status = G4_CAN_RX_ERR_ID;
        } else {
            uint8_t ch_idx = g4_can_find_channel_idx(frame->id);
            if (ch_idx >= G4_CAN_MAX_CHANNELS) {
                ctx->stats.rx_err_id++;
                status = G4_CAN_RX_ERR_ID;
            } else {
                rover_msg_status_t msg_st = rover_msg_rx_validate(frame->data, &ctx->seq_rx[ch_idx]);
                switch (msg_st) {
                    case ROVER_MSG_OK: {
                        rover_board_id_t src = g4_can_source_board_for_id(frame->id);
                        ctx->stats.rx_frames_ok++;
                        if (src == ROVER_BOARD_H7) {
                            ctx->stats.last_h7_rx_ms = now_ms;
                            ctx->stats.has_h7_rx = true;
                        } else if (src == ROVER_BOARD_ESP32) {
                            ctx->stats.last_esp32_rx_ms = now_ms;
                            ctx->stats.has_esp32_rx = true;
                        } else {
                            /* Altri ID in loopback non aggiornano l'heartbeat remoto. */
                        }
                        status = G4_CAN_RX_OK;
                        break;
                    }

                    case ROVER_MSG_ERR_CRC:
                        ctx->stats.rx_err_crc++;
                        status = G4_CAN_RX_ERR_CRC;
                        break;

                    case ROVER_MSG_ERR_SEQ_DUP:
                        ctx->stats.rx_err_seq_dup++;
                        status = G4_CAN_RX_ERR_SEQ_DUP;
                        break;

                    case ROVER_MSG_ERR_SEQ_OLD:
                        ctx->stats.rx_err_seq_old++;
                        status = G4_CAN_RX_ERR_SEQ_OLD;
                        break;

                    default:
                        ctx->stats.rx_err_len++;
                        status = G4_CAN_RX_ERR_LEN;
                        break;
                }
            }
        }
    }

    return status;
}

bool g4_can_link_is_board_alive(const g4_can_link_t *ctx,
                                rover_board_id_t board,
                                uint32_t now_ms,
                                uint32_t timeout_ms)
{
    bool alive = false;

    if ((ctx != NULL) && (timeout_ms > 0U)) {
        if ((board == ROVER_BOARD_H7) && ctx->stats.has_h7_rx) {
            uint32_t elapsed_ms = (uint32_t)(now_ms - ctx->stats.last_h7_rx_ms);
            alive = (elapsed_ms <= timeout_ms);
        } else if ((board == ROVER_BOARD_ESP32) && ctx->stats.has_esp32_rx) {
            uint32_t elapsed_ms = (uint32_t)(now_ms - ctx->stats.last_esp32_rx_ms);
            alive = (elapsed_ms <= timeout_ms);
        } else {
            alive = false;
        }
    }

    return alive;
}

void g4_can_link_get_stats(const g4_can_link_t *ctx, g4_can_stats_t *out_stats)
{
    if ((ctx != NULL) && (out_stats != NULL)) {
        *out_stats = ctx->stats;
    }
}

void g4_can_link_reset_stats(g4_can_link_t *ctx)
{
    if (ctx != NULL) {
        ctx->last_tx_ms = 0U;
        ctx->has_tx = false;
        g4_can_zero_stats(&ctx->stats);
    }
}
