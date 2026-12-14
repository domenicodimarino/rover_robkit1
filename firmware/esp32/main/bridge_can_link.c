/**
 * @file bridge_can_link.c
 * @brief Implementazione pura di filtro ID, pacing TX 4 ms, validazione seq/CRC e heartbeat CAN.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "bridge_can_link.h"

#include <stddef.h>

/** @brief Indice slot non valido per ID CAN non tracciato da ESP32. */
#define BRIDGE_CAN_SLOT_INVALID      (0xFFU)

#define BRIDGE_CAN_SLOT_ESTOP_H7     (0U)  /**< Slot canale ESTOP_H7 (0x10). */
#define BRIDGE_CAN_SLOT_ESTOP_G4     (1U)  /**< Slot canale ESTOP_G4 (0x11). */
#define BRIDGE_CAN_SLOT_ESTOP_ESP32  (2U)  /**< Slot canale ESTOP_ESP32 (0x12). */
#define BRIDGE_CAN_SLOT_ISOLATE_H7   (3U)  /**< Slot canale ISOLATE_H7 (0x18). */
#define BRIDGE_CAN_SLOT_ISOLATE_G4   (4U)  /**< Slot canale ISOLATE_G4 (0x19). */
#define BRIDGE_CAN_SLOT_CMD_H7       (5U)  /**< Slot canale CMD_H7 (0x20). */
#define BRIDGE_CAN_SLOT_CMD_G4       (6U)  /**< Slot canale CMD_G4 (0x21). */
#define BRIDGE_CAN_SLOT_JOYSTICK     (7U)  /**< Slot canale JOYSTICK (0x3A). */
#define BRIDGE_CAN_SLOT_G0_WHEEL     (8U)  /**< Slot canale G0_WHEEL_STATE (0x40). */
#define BRIDGE_CAN_SLOT_G0_IMU       (9U)  /**< Slot canale G0_IMU_DIAG (0x41). */
#define BRIDGE_CAN_SLOT_G0_ODO       (10U) /**< Slot canale G0_ODOMETRY (0x50). */
#define BRIDGE_CAN_SLOT_ESP32_STATUS (11U) /**< Slot canale ESP32_STATUS (0x58). */

/**
 * @brief Mappa un ID CAN rilevante per ESP32 nello slot corrispondente di seq_rx.
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return Indice in [0..BRIDGE_CAN_MAX_CHANNELS-1] oppure BRIDGE_CAN_SLOT_INVALID.
 */
static uint8_t bridge_can_id_to_slot(uint16_t frame_id)
{
    uint8_t slot = BRIDGE_CAN_SLOT_INVALID;

    switch (frame_id) {
        case (uint16_t)ROVER_ESTOP_H7_FRAME_ID:
            slot = BRIDGE_CAN_SLOT_ESTOP_H7;
            break;
        case (uint16_t)ROVER_ESTOP_G4_FRAME_ID:
            slot = BRIDGE_CAN_SLOT_ESTOP_G4;
            break;
        case (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID:
            slot = BRIDGE_CAN_SLOT_ESTOP_ESP32;
            break;
        case (uint16_t)ROVER_ISOLATE_H7_FRAME_ID:
            slot = BRIDGE_CAN_SLOT_ISOLATE_H7;
            break;
        case (uint16_t)ROVER_ISOLATE_G4_FRAME_ID:
            slot = BRIDGE_CAN_SLOT_ISOLATE_G4;
            break;
        case (uint16_t)ROVER_CMD_H7_FRAME_ID:
            slot = BRIDGE_CAN_SLOT_CMD_H7;
            break;
        case (uint16_t)ROVER_CMD_G4_FRAME_ID:
            slot = BRIDGE_CAN_SLOT_CMD_G4;
            break;
        case BRIDGE_CAN_JOYSTICK_FRAME_ID:
            slot = BRIDGE_CAN_SLOT_JOYSTICK;
            break;
        case (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID:
            slot = BRIDGE_CAN_SLOT_G0_WHEEL;
            break;
        case (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID:
            slot = BRIDGE_CAN_SLOT_G0_IMU;
            break;
        case (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID:
            slot = BRIDGE_CAN_SLOT_G0_ODO;
            break;
        case (uint16_t)ROVER_ESP32_STATUS_FRAME_ID:
            slot = BRIDGE_CAN_SLOT_ESP32_STATUS;
            break;
        default:
            slot = BRIDGE_CAN_SLOT_INVALID;
            break;
    }

    return slot;
}

/**
 * @brief Azzera tutti i campi della struttura statistiche CAN.
 * @param stats Puntatore alla struttura statistiche da azzerare.
 */
static void bridge_can_clear_stats(bridge_can_stats_t *stats)
{
    if (stats != NULL) {
        stats->tx_frames = 0U;
        stats->tx_pacing_deferred = 0U;
        stats->tx_err_invalid = 0U;
        stats->rx_frames_ok = 0U;
        stats->rx_ignored_other_node = 0U;
        stats->rx_err_len = 0U;
        stats->rx_err_id = 0U;
        stats->rx_err_crc = 0U;
        stats->rx_err_seq_dup = 0U;
        stats->rx_err_seq_old = 0U;
        stats->rx_queue_dropped = 0U;
        stats->bus_off_count = 0U;
        stats->last_h7_rx_ms = 0U;
        stats->last_g4_rx_ms = 0U;
        stats->has_h7_rx = false;
        stats->has_g4_rx = false;
    }
}

void bridge_can_link_init(bridge_can_link_t *ctx, bridge_can_mode_t mode)
{
    if (ctx != NULL) {
        ctx->mode = (mode == BRIDGE_CAN_MODE_LOOPBACK)
                        ? BRIDGE_CAN_MODE_LOOPBACK
                        : BRIDGE_CAN_MODE_NORMAL;

        for (uint8_t i = 0U; i < BRIDGE_CAN_MAX_CHANNELS; i++) {
            rover_seq_rx_init(&ctx->seq_rx[i]);
        }

        ctx->last_tx_ms = 0U;
        ctx->has_tx = false;
        bridge_can_clear_stats(&ctx->stats);
    }
}

bool bridge_can_link_is_tx_allowed(bridge_can_mode_t mode, uint16_t frame_id)
{
    bool allowed = false;
    uint8_t slot = bridge_can_id_to_slot(frame_id);

    if (slot != BRIDGE_CAN_SLOT_INVALID) {
        if (mode == BRIDGE_CAN_MODE_LOOPBACK) {
            allowed = true;
        } else if (mode == BRIDGE_CAN_MODE_NORMAL) {
            if ((slot == BRIDGE_CAN_SLOT_ESTOP_ESP32) ||
                (slot == BRIDGE_CAN_SLOT_JOYSTICK) ||
                (slot == BRIDGE_CAN_SLOT_G0_WHEEL) ||
                (slot == BRIDGE_CAN_SLOT_G0_IMU) ||
                (slot == BRIDGE_CAN_SLOT_G0_ODO) ||
                (slot == BRIDGE_CAN_SLOT_ESP32_STATUS)) {
                allowed = true;
            }
        } else {
            allowed = false;
        }
    }

    return allowed;
}

bool bridge_can_link_is_rx_allowed(bridge_can_mode_t mode, uint16_t frame_id)
{
    bool allowed = false;
    uint8_t slot = bridge_can_id_to_slot(frame_id);

    if (slot != BRIDGE_CAN_SLOT_INVALID) {
        if (mode == BRIDGE_CAN_MODE_LOOPBACK) {
            allowed = true;
        } else if (mode == BRIDGE_CAN_MODE_NORMAL) {
            if ((slot == BRIDGE_CAN_SLOT_ESTOP_H7) ||
                (slot == BRIDGE_CAN_SLOT_ESTOP_G4) ||
                (slot == BRIDGE_CAN_SLOT_ISOLATE_H7) ||
                (slot == BRIDGE_CAN_SLOT_ISOLATE_G4) ||
                (slot == BRIDGE_CAN_SLOT_CMD_H7) ||
                (slot == BRIDGE_CAN_SLOT_CMD_G4)) {
                allowed = true;
            }
        } else {
            allowed = false;
        }
    }

    return allowed;
}

bool bridge_can_link_is_other_node_id(uint16_t frame_id)
{
    bool other = false;

    switch (frame_id) {
        case (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID:
        case (uint16_t)ROVER_H7_ATTITUDE_TOF_FRAME_ID:
        case (uint16_t)ROVER_H7_HEADING_IMU_FRAME_ID:
        case (uint16_t)ROVER_H7_HEALTH_FRAME_ID:
        case (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID:
        case (uint16_t)ROVER_G4_SONAR_TEMP_FRAME_ID:
        case BRIDGE_CAN_JOYSTICK_FRAME_ID:
        case (uint16_t)ROVER_G4_HEALTH_FRAME_ID:
            other = true;
            break;
        default:
            other = false;
            break;
    }

    return other;
}

bool bridge_can_link_is_priority_bypass(uint16_t frame_id)
{
    bool bypass = false;

    if ((frame_id == (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID) ||
        (frame_id == (uint16_t)ROVER_ESTOP_H7_FRAME_ID) ||
        (frame_id == (uint16_t)ROVER_ESTOP_G4_FRAME_ID)) {
        bypass = true;
    }

    return bypass;
}

bridge_can_tx_status_t bridge_can_link_prepare_tx(bridge_can_link_t *ctx,
                                                  const rover_can_frame_t *frame,
                                                  uint32_t now_ms)
{
    bridge_can_tx_status_t status = BRIDGE_CAN_TX_ERR_NULL;

    if (ctx == NULL) {
        status = BRIDGE_CAN_TX_ERR_NULL;
    } else if (frame == NULL) {
        ctx->stats.tx_err_invalid++;
        status = BRIDGE_CAN_TX_ERR_NULL;
    } else if (frame->dlc != ROVER_CAN_DLC) {
        ctx->stats.tx_err_invalid++;
        status = BRIDGE_CAN_TX_ERR_LEN;
    } else if (!bridge_can_link_is_tx_allowed(ctx->mode, frame->id)) {
        ctx->stats.tx_err_invalid++;
        status = BRIDGE_CAN_TX_ERR_ID;
    } else {
        bool pacing_ok = true;

        if ((!bridge_can_link_is_priority_bypass(frame->id)) && ctx->has_tx) {
            if (now_ms >= ctx->last_tx_ms) {
                uint32_t elapsed_ms = now_ms - ctx->last_tx_ms;
                if (elapsed_ms < BRIDGE_CAN_PACING_MS) {
                    pacing_ok = false;
                }
            }
        }

        if (pacing_ok) {
            status = BRIDGE_CAN_TX_OK;
        } else {
            ctx->stats.tx_pacing_deferred++;
            status = BRIDGE_CAN_TX_PACING_WAIT;
        }
    }

    return status;
}

void bridge_can_link_record_tx(bridge_can_link_t *ctx, uint32_t now_ms)
{
    if (ctx != NULL) {
        ctx->stats.tx_frames++;
        ctx->last_tx_ms = now_ms;
        ctx->has_tx = true;
    }
}

bridge_can_rx_status_t bridge_can_link_process_rx(bridge_can_link_t *ctx,
                                                  const rover_can_frame_t *frame,
                                                  uint32_t now_ms)
{
    bridge_can_rx_status_t status = BRIDGE_CAN_RX_ERR_NULL;

    if (ctx == NULL) {
        status = BRIDGE_CAN_RX_ERR_NULL;
    } else if (frame == NULL) {
        status = BRIDGE_CAN_RX_ERR_NULL;
    } else if (frame->dlc != ROVER_CAN_DLC) {
        ctx->stats.rx_err_len++;
        status = BRIDGE_CAN_RX_ERR_LEN;
    } else if (!bridge_can_link_is_rx_allowed(ctx->mode, frame->id)) {
        if ((ctx->mode == BRIDGE_CAN_MODE_NORMAL) &&
            bridge_can_link_is_other_node_id(frame->id)) {
            ctx->stats.rx_ignored_other_node++;
            status = BRIDGE_CAN_RX_IGNORED;
        } else {
            ctx->stats.rx_err_id++;
            status = BRIDGE_CAN_RX_ERR_ID;
        }
    } else {
        uint8_t slot = bridge_can_id_to_slot(frame->id);

        if (slot >= BRIDGE_CAN_MAX_CHANNELS) {
            ctx->stats.rx_err_id++;
            status = BRIDGE_CAN_RX_ERR_ID;
        } else {
            rover_msg_status_t msg_st = rover_msg_rx_validate(frame->data, &ctx->seq_rx[slot]);

            switch (msg_st) {
                case ROVER_MSG_OK:
                    ctx->stats.rx_frames_ok++;
                    if ((slot == BRIDGE_CAN_SLOT_ESTOP_H7) ||
                        (slot == BRIDGE_CAN_SLOT_ISOLATE_H7) ||
                        (slot == BRIDGE_CAN_SLOT_CMD_H7)) {
                        ctx->stats.last_h7_rx_ms = now_ms;
                        ctx->stats.has_h7_rx = true;
                    } else if ((slot == BRIDGE_CAN_SLOT_ESTOP_G4) ||
                               (slot == BRIDGE_CAN_SLOT_ISOLATE_G4) ||
                               (slot == BRIDGE_CAN_SLOT_CMD_G4)) {
                        ctx->stats.last_g4_rx_ms = now_ms;
                        ctx->stats.has_g4_rx = true;
                    } else {
                        /* Altri ID validi in modalita loopback non aggiornano heartbeat H7/G4. */
                    }
                    status = BRIDGE_CAN_RX_OK;
                    break;
                case ROVER_MSG_ERR_CRC:
                    ctx->stats.rx_err_crc++;
                    status = BRIDGE_CAN_RX_ERR_CRC;
                    break;
                case ROVER_MSG_ERR_SEQ_DUP:
                    ctx->stats.rx_err_seq_dup++;
                    status = BRIDGE_CAN_RX_ERR_SEQ_DUP;
                    break;
                case ROVER_MSG_ERR_SEQ_OLD:
                    ctx->stats.rx_err_seq_old++;
                    status = BRIDGE_CAN_RX_ERR_SEQ_OLD;
                    break;
                default:
                    ctx->stats.rx_err_crc++;
                    status = BRIDGE_CAN_RX_ERR_CRC;
                    break;
            }
        }
    }

    return status;
}

bool bridge_can_link_is_board_alive(const bridge_can_link_t *ctx,
                                    rover_board_id_t board,
                                    uint32_t now_ms,
                                    uint32_t timeout_ms)
{
    bool alive = false;

    if ((ctx != NULL) && (timeout_ms > 0U)) {
        bool has_rx = false;
        uint32_t last_rx_ms = 0U;

        if (board == ROVER_BOARD_H7) {
            has_rx = ctx->stats.has_h7_rx;
            last_rx_ms = ctx->stats.last_h7_rx_ms;
        } else if (board == ROVER_BOARD_G4) {
            has_rx = ctx->stats.has_g4_rx;
            last_rx_ms = ctx->stats.last_g4_rx_ms;
        } else {
            has_rx = false;
        }

        if (has_rx && (now_ms >= last_rx_ms)) {
            uint32_t age_ms = now_ms - last_rx_ms;
            if (age_ms < timeout_ms) {
                alive = true;
            }
        }
    }

    return alive;
}

void bridge_can_link_get_stats(const bridge_can_link_t *ctx,
                               bridge_can_stats_t *out_stats)
{
    if ((ctx != NULL) && (out_stats != NULL)) {
        *out_stats = ctx->stats;
    }
}

void bridge_can_link_reset_stats(bridge_can_link_t *ctx)
{
    if (ctx != NULL) {
        ctx->last_tx_ms = 0U;
        ctx->has_tx = false;
        bridge_can_clear_stats(&ctx->stats);
    }
}
