/**
 * @file    g4_can_link.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Implementazione pura di filtro ID, pacing TX 4 ms, seq/CRC-8 e heartbeat CAN per G4.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g4_can_link.h"

#include <stddef.h>

/** @brief Sentinella slot non valido per ID CAN fuori rover.dbc. */
#define G4_CAN_SLOT_INVALID         (0xFFU)

#define G4_CAN_SLOT_ESTOP_H7        (0U)
#define G4_CAN_SLOT_ESTOP_G4        (1U)
#define G4_CAN_SLOT_ESTOP_ESP32     (2U)
#define G4_CAN_SLOT_ISOLATE_H7      (3U)
#define G4_CAN_SLOT_ISOLATE_G4      (4U)
#define G4_CAN_SLOT_CMD_H7          (5U)
#define G4_CAN_SLOT_CMD_G4          (6U)
#define G4_CAN_SLOT_H7_TOF_DIST     (7U)
#define G4_CAN_SLOT_H7_ATTITUDE     (8U)
#define G4_CAN_SLOT_H7_HEADING      (9U)
#define G4_CAN_SLOT_H7_HEALTH       (10U)
#define G4_CAN_SLOT_G4_SONAR_DIST   (11U)
#define G4_CAN_SLOT_G4_SONAR_TEMP   (12U)
#define G4_CAN_SLOT_G4_JOYSTICK     (13U)
#define G4_CAN_SLOT_G4_HEALTH       (14U)
#define G4_CAN_SLOT_G0_WHEEL        (15U)
#define G4_CAN_SLOT_G0_IMU          (16U)
#define G4_CAN_SLOT_G0_ODO          (17U)
#define G4_CAN_SLOT_ESP32_STATUS    (18U)

/**
 * @brief Mappa un ID CAN definito in rover.dbc nel corrispondente indice di slot [0..18].
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return Indice slot in [0..G4_CAN_MAX_CHANNELS-1] oppure G4_CAN_SLOT_INVALID.
 */
static uint8_t g4_can_id_to_slot(uint16_t frame_id)
{
    uint8_t slot = G4_CAN_SLOT_INVALID;

    switch (frame_id) {
        case (uint16_t)ROVER_ESTOP_H7_FRAME_ID:
            slot = G4_CAN_SLOT_ESTOP_H7;
            break;
        case (uint16_t)ROVER_ESTOP_G4_FRAME_ID:
            slot = G4_CAN_SLOT_ESTOP_G4;
            break;
        case (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID:
            slot = G4_CAN_SLOT_ESTOP_ESP32;
            break;
        case (uint16_t)ROVER_ISOLATE_H7_FRAME_ID:
            slot = G4_CAN_SLOT_ISOLATE_H7;
            break;
        case (uint16_t)ROVER_ISOLATE_G4_FRAME_ID:
            slot = G4_CAN_SLOT_ISOLATE_G4;
            break;
        case (uint16_t)ROVER_CMD_H7_FRAME_ID:
            slot = G4_CAN_SLOT_CMD_H7;
            break;
        case (uint16_t)ROVER_CMD_G4_FRAME_ID:
            slot = G4_CAN_SLOT_CMD_G4;
            break;
        case (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID:
            slot = G4_CAN_SLOT_H7_TOF_DIST;
            break;
        case (uint16_t)ROVER_H7_ATTITUDE_TOF_FRAME_ID:
            slot = G4_CAN_SLOT_H7_ATTITUDE;
            break;
        case (uint16_t)ROVER_H7_HEADING_IMU_FRAME_ID:
            slot = G4_CAN_SLOT_H7_HEADING;
            break;
        case (uint16_t)ROVER_H7_HEALTH_FRAME_ID:
            slot = G4_CAN_SLOT_H7_HEALTH;
            break;
        case (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID:
            slot = G4_CAN_SLOT_G4_SONAR_DIST;
            break;
        case (uint16_t)ROVER_G4_SONAR_TEMP_FRAME_ID:
            slot = G4_CAN_SLOT_G4_SONAR_TEMP;
            break;
        case (uint16_t)ROVER_G4_JOYSTICK_FRAME_ID:
            slot = G4_CAN_SLOT_G4_JOYSTICK;
            break;
        case (uint16_t)ROVER_G4_HEALTH_FRAME_ID:
            slot = G4_CAN_SLOT_G4_HEALTH;
            break;
        case (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID:
            slot = G4_CAN_SLOT_G0_WHEEL;
            break;
        case (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID:
            slot = G4_CAN_SLOT_G0_IMU;
            break;
        case (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID:
            slot = G4_CAN_SLOT_G0_ODO;
            break;
        case (uint16_t)ROVER_ESP32_STATUS_FRAME_ID:
            slot = G4_CAN_SLOT_ESP32_STATUS;
            break;
        default:
            slot = G4_CAN_SLOT_INVALID;
            break;
    }

    return slot;
}

/**
 * @brief Azzera tutti i campi della struttura statistiche CAN.
 * @param stats Puntatore alla struttura da azzerare.
 */
static void g4_can_clear_stats(g4_can_stats_t *stats)
{
    if (stats != NULL) {
        stats->tx_frames = 0U;
        stats->tx_pacing_deferred = 0U;
        stats->tx_err_invalid = 0U;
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
 * @brief Verifica se lo slot appartiene ai frame emessi da STM32H7.
 * @param slot Indice slot CAN.
 * @return true se il mittente del frame e H7, false altrimenti.
 */
static bool g4_can_is_h7_slot(uint8_t slot)
{
    bool is_h7 = false;

    if ((slot == G4_CAN_SLOT_ESTOP_H7) ||
        (slot == G4_CAN_SLOT_ISOLATE_H7) ||
        (slot == G4_CAN_SLOT_CMD_H7) ||
        (slot == G4_CAN_SLOT_H7_TOF_DIST) ||
        (slot == G4_CAN_SLOT_H7_ATTITUDE) ||
        (slot == G4_CAN_SLOT_H7_HEADING) ||
        (slot == G4_CAN_SLOT_H7_HEALTH)) {
        is_h7 = true;
    }

    return is_h7;
}

/**
 * @brief Verifica se lo slot appartiene ai frame emessi/inoltrati da ESP32 (inclusa telemetria G0).
 * @param slot Indice slot CAN.
 * @return true se il mittente sul bus CAN e ESP32, false altrimenti.
 */
static bool g4_can_is_esp32_slot(uint8_t slot)
{
    bool is_esp = false;

    if ((slot == G4_CAN_SLOT_ESTOP_ESP32) ||
        (slot == G4_CAN_SLOT_G0_WHEEL) ||
        (slot == G4_CAN_SLOT_G0_IMU) ||
        (slot == G4_CAN_SLOT_G0_ODO) ||
        (slot == G4_CAN_SLOT_ESP32_STATUS)) {
        is_esp = true;
    }

    return is_esp;
}

void g4_can_link_init(g4_can_link_t *ctx, g4_can_mode_t mode)
{
    if (ctx != NULL) {
        ctx->mode = (mode == G4_CAN_MODE_LOOPBACK)
                        ? G4_CAN_MODE_LOOPBACK
                        : G4_CAN_MODE_NORMAL;

        for (uint8_t i = 0U; i < G4_CAN_MAX_CHANNELS; i++) {
            rover_seq_rx_init(&ctx->seq_rx[i]);
            ctx->seq_tx[i] = 0U;
        }

        ctx->last_tx_ms = 0U;
        ctx->has_tx = false;
        g4_can_clear_stats(&ctx->stats);
    }
}

bool g4_can_link_is_tx_allowed(g4_can_mode_t mode, uint16_t frame_id)
{
    bool allowed = false;
    uint8_t slot = g4_can_id_to_slot(frame_id);

    if (slot != G4_CAN_SLOT_INVALID) {
        if (mode == G4_CAN_MODE_LOOPBACK) {
            allowed = true;
        } else if (mode == G4_CAN_MODE_NORMAL) {
            if ((slot == G4_CAN_SLOT_ESTOP_G4) ||
                (slot == G4_CAN_SLOT_ISOLATE_G4) ||
                (slot == G4_CAN_SLOT_CMD_G4) ||
                (slot == G4_CAN_SLOT_G4_SONAR_DIST) ||
                (slot == G4_CAN_SLOT_G4_SONAR_TEMP) ||
                (slot == G4_CAN_SLOT_G4_JOYSTICK) ||
                (slot == G4_CAN_SLOT_G4_HEALTH)) {
                allowed = true;
            }
        } else {
            allowed = false;
        }
    }

    return allowed;
}

bool g4_can_link_is_rx_allowed(g4_can_mode_t mode, uint16_t frame_id)
{
    bool allowed = false;
    uint8_t slot = g4_can_id_to_slot(frame_id);

    if (slot != G4_CAN_SLOT_INVALID) {
        if (mode == G4_CAN_MODE_LOOPBACK) {
            allowed = true;
        } else if (mode == G4_CAN_MODE_NORMAL) {
            if (g4_can_is_h7_slot(slot) || g4_can_is_esp32_slot(slot)) {
                allowed = true;
            }
        } else {
            allowed = false;
        }
    }

    return allowed;
}

bool g4_can_link_is_priority_bypass(uint16_t frame_id)
{
    bool bypass = false;

    if ((frame_id == (uint16_t)ROVER_ESTOP_G4_FRAME_ID) ||
        (frame_id == (uint16_t)ROVER_ESTOP_H7_FRAME_ID) ||
        (frame_id == (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID)) {
        bypass = true;
    }

    return bypass;
}

rover_msg_status_t g4_can_link_finalize_tx(g4_can_link_t *ctx, rover_can_frame_t *frame)
{
    rover_msg_status_t status = ROVER_MSG_ERR_NULL;

    if ((ctx != NULL) && (frame != NULL)) {
        uint8_t slot = g4_can_id_to_slot(frame->id);

        if ((frame->dlc != ROVER_CAN_DLC) || (slot >= G4_CAN_MAX_CHANNELS)) {
            status = ROVER_MSG_ERR_LEN;
        } else {
            status = rover_msg_tx_finalize(frame->data, &ctx->seq_tx[slot]);
        }
    }

    return status;
}

g4_can_tx_status_t g4_can_link_prepare_tx(g4_can_link_t *ctx,
                                          const rover_can_frame_t *frame,
                                          uint32_t now_ms)
{
    g4_can_tx_status_t status = G4_CAN_TX_ERR_NULL;

    if (ctx == NULL) {
        status = G4_CAN_TX_ERR_NULL;
    } else if (frame == NULL) {
        ctx->stats.tx_err_invalid++;
        status = G4_CAN_TX_ERR_NULL;
    } else if (frame->dlc != ROVER_CAN_DLC) {
        ctx->stats.tx_err_invalid++;
        status = G4_CAN_TX_ERR_LEN;
    } else if (!g4_can_link_is_tx_allowed(ctx->mode, frame->id)) {
        ctx->stats.tx_err_invalid++;
        status = G4_CAN_TX_ERR_ID;
    } else {
        bool pacing_ok = true;

        if ((!g4_can_link_is_priority_bypass(frame->id)) && ctx->has_tx) {
            if (now_ms >= ctx->last_tx_ms) {
                uint32_t elapsed_ms = now_ms - ctx->last_tx_ms;
                if (elapsed_ms < G4_CAN_PACING_MS) {
                    pacing_ok = false;
                }
            }
        }

        if (pacing_ok) {
            status = G4_CAN_TX_OK;
        } else {
            ctx->stats.tx_pacing_deferred++;
            status = G4_CAN_TX_PACING_WAIT;
        }
    }

    return status;
}

void g4_can_link_record_tx(g4_can_link_t *ctx, uint32_t now_ms)
{
    if (ctx != NULL) {
        ctx->stats.tx_frames++;
        ctx->last_tx_ms = now_ms;
        ctx->has_tx = true;
    }
}

g4_can_rx_status_t g4_can_link_process_rx(g4_can_link_t *ctx,
                                          const rover_can_frame_t *frame,
                                          uint32_t now_ms)
{
    g4_can_rx_status_t status = G4_CAN_RX_ERR_NULL;

    if ((ctx == NULL) || (frame == NULL)) {
        status = G4_CAN_RX_ERR_NULL;
    } else if (frame->dlc != ROVER_CAN_DLC) {
        ctx->stats.rx_err_len++;
        status = G4_CAN_RX_ERR_LEN;
    } else if (!g4_can_link_is_rx_allowed(ctx->mode, frame->id)) {
        ctx->stats.rx_err_id++;
        status = G4_CAN_RX_ERR_ID;
    } else {
        uint8_t slot = g4_can_id_to_slot(frame->id);

        if (slot >= G4_CAN_MAX_CHANNELS) {
            ctx->stats.rx_err_id++;
            status = G4_CAN_RX_ERR_ID;
        } else {
            rover_msg_status_t msg_st = rover_msg_rx_validate(frame->data, &ctx->seq_rx[slot]);

            switch (msg_st) {
                case ROVER_MSG_OK:
                    ctx->stats.rx_frames_ok++;
                    if (g4_can_is_h7_slot(slot)) {
                        ctx->stats.last_h7_rx_ms = now_ms;
                        ctx->stats.has_h7_rx = true;
                    } else if (g4_can_is_esp32_slot(slot)) {
                        ctx->stats.last_esp32_rx_ms = now_ms;
                        ctx->stats.has_esp32_rx = true;
                    } else {
                        /* Altri ID validi solo in modalita loopback non aggiornano heartbeat remoti. */
                    }
                    status = G4_CAN_RX_OK;
                    break;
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
                    ctx->stats.rx_err_crc++;
                    status = G4_CAN_RX_ERR_CRC;
                    break;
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
        bool has_rx = false;
        uint32_t last_rx_ms = 0U;

        if (board == ROVER_BOARD_H7) {
            has_rx = ctx->stats.has_h7_rx;
            last_rx_ms = ctx->stats.last_h7_rx_ms;
        } else if (board == ROVER_BOARD_ESP32) {
            has_rx = ctx->stats.has_esp32_rx;
            last_rx_ms = ctx->stats.last_esp32_rx_ms;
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
        g4_can_clear_stats(&ctx->stats);
    }
}
