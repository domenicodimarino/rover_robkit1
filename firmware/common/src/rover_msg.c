/**
 * @file rover_msg.c
 * @brief Implementazione wrapper CRC-8, sequence counter e cornice UART (MISRA-C:2012).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "rover_msg.h"

/* Soglia aritmetica modulare su uint8_t per distinguere frame vecchi da nuovi */
#define ROVER_SEQ_OLD_THRESHOLD         (128U)
#define ROVER_CRC8_MSB_MASK             (0x80U)
#define ROVER_BITS_PER_BYTE             (8U)

/* Indici dei campi nella cornice UART da 14 byte */
#define ROVER_UART_IDX_SOF0             (0U)
#define ROVER_UART_IDX_SOF1             (1U)
#define ROVER_UART_IDX_ID_LO            (2U)
#define ROVER_UART_IDX_ID_HI            (3U)
#define ROVER_UART_IDX_DLC              (4U)
#define ROVER_UART_IDX_DATA             (5U)
#define ROVER_UART_IDX_CRC              (13U)

/* Stati interni della FSM del parser UART */
#define ROVER_UART_STATE_WAIT_SOF0      (0U)
#define ROVER_UART_STATE_WAIT_SOF1      (1U)
#define ROVER_UART_STATE_READ_BODY      (2U)

/* Maschera byte basso per split uint16_t */
#define ROVER_BYTE_MASK                 (0xFFU)

uint8_t rover_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = ROVER_CRC8_INIT;

    if (data != NULL) {
        for (size_t i = 0U; i < len; i++) {
            crc ^= data[i];
            for (uint8_t bit = 0U; bit < ROVER_BITS_PER_BYTE; bit++) {
                if ((crc & ROVER_CRC8_MSB_MASK) != 0U) {
                    crc = (uint8_t)(((uint8_t)(crc << 1U)) ^ ROVER_CRC8_POLY);
                } else {
                    crc = (uint8_t)(crc << 1U);
                }
            }
        }
    }

    return crc;
}

void rover_seq_rx_init(rover_seq_rx_t *ctx)
{
    if (ctx != NULL) {
        ctx->last_seq = 0U;
        ctx->initialized = false;
    }
}

rover_msg_status_t rover_msg_tx_finalize(uint8_t data[ROVER_CAN_DLC],
                                         uint8_t *tx_seq)
{
    rover_msg_status_t status = ROVER_MSG_ERR_NULL;

    if ((data != NULL) && (tx_seq != NULL)) {
        data[ROVER_MSG_SEQ_INDEX] = *tx_seq;
        *tx_seq = (uint8_t)(*tx_seq + 1U);
        data[ROVER_MSG_CRC_INDEX] = rover_crc8(data, ROVER_MSG_CRC_INDEX);
        status = ROVER_MSG_OK;
    }

    return status;
}

rover_msg_status_t rover_msg_rx_validate(const uint8_t data[ROVER_CAN_DLC],
                                         rover_seq_rx_t *rx_ctx)
{
    rover_msg_status_t status = ROVER_MSG_ERR_NULL;

    if ((data != NULL) && (rx_ctx != NULL)) {
        uint8_t expected_crc = rover_crc8(data, ROVER_MSG_CRC_INDEX);

        if (expected_crc != data[ROVER_MSG_CRC_INDEX]) {
            status = ROVER_MSG_ERR_CRC;
        } else {
            uint8_t seq = data[ROVER_MSG_SEQ_INDEX];

            if (!rx_ctx->initialized) {
                rx_ctx->last_seq = seq;
                rx_ctx->initialized = true;
                status = ROVER_MSG_OK;
            } else {
                uint8_t delta = (uint8_t)(seq - rx_ctx->last_seq);

                if (delta == 0U) {
                    status = ROVER_MSG_ERR_SEQ_DUP;
                } else if (delta >= ROVER_SEQ_OLD_THRESHOLD) {
                    status = ROVER_MSG_ERR_SEQ_OLD;
                } else {
                    rx_ctx->last_seq = seq;
                    status = ROVER_MSG_OK;
                }
            }
        }
    }

    return status;
}

rover_msg_status_t rover_uart_encode(const rover_can_frame_t *frame,
                                     uint8_t out_buf[ROVER_UART_FRAME_LEN])
{
    rover_msg_status_t status = ROVER_MSG_ERR_NULL;

    if ((frame != NULL) && (out_buf != NULL)) {
        if (frame->dlc != ROVER_CAN_DLC) {
            status = ROVER_MSG_ERR_LEN;
        } else {
            out_buf[ROVER_UART_IDX_SOF0]  = ROVER_UART_SOF0;
            out_buf[ROVER_UART_IDX_SOF1]  = ROVER_UART_SOF1;
            out_buf[ROVER_UART_IDX_ID_LO] = (uint8_t)(frame->id & ROVER_BYTE_MASK);
            out_buf[ROVER_UART_IDX_ID_HI] = (uint8_t)((frame->id >> 8U) & ROVER_BYTE_MASK);
            out_buf[ROVER_UART_IDX_DLC]   = frame->dlc;

            for (uint8_t i = 0U; i < ROVER_CAN_DLC; i++) {
                out_buf[ROVER_UART_IDX_DATA + i] = frame->data[i];
            }

            out_buf[ROVER_UART_IDX_CRC] = rover_crc8(out_buf, ROVER_UART_IDX_CRC);
            status = ROVER_MSG_OK;
        }
    }

    return status;
}

void rover_uart_parser_init(rover_uart_parser_t *parser)
{
    if (parser != NULL) {
        parser->state = ROVER_UART_STATE_WAIT_SOF0;
        parser->pos = 0U;
        for (uint8_t i = 0U; i < ROVER_UART_FRAME_LEN; i++) {
            parser->buf[i] = 0U;
        }
    }
}

bool rover_uart_parser_feed(rover_uart_parser_t *parser,
                            uint8_t byte,
                            rover_can_frame_t *out_frame)
{
    bool frame_ready = false;

    if ((parser != NULL) && (out_frame != NULL)) {
        switch (parser->state) {
            case ROVER_UART_STATE_WAIT_SOF0:
                if (byte == ROVER_UART_SOF0) {
                    parser->buf[ROVER_UART_IDX_SOF0] = byte;
                    parser->pos = 1U;
                    parser->state = ROVER_UART_STATE_WAIT_SOF1;
                }
                break;

            case ROVER_UART_STATE_WAIT_SOF1:
                if (byte == ROVER_UART_SOF1) {
                    parser->buf[ROVER_UART_IDX_SOF1] = byte;
                    parser->pos = 2U;
                    parser->state = ROVER_UART_STATE_READ_BODY;
                } else if (byte == ROVER_UART_SOF0) {
                    parser->buf[ROVER_UART_IDX_SOF0] = byte;
                    parser->pos = 1U;
                } else {
                    parser->pos = 0U;
                    parser->state = ROVER_UART_STATE_WAIT_SOF0;
                }
                break;

            case ROVER_UART_STATE_READ_BODY:
                if (parser->pos < ROVER_UART_FRAME_LEN) {
                    parser->buf[parser->pos] = byte;
                    parser->pos = (uint8_t)(parser->pos + 1U);
                }

                if (parser->pos >= ROVER_UART_FRAME_LEN) {
                    uint8_t expected_crc = rover_crc8(parser->buf, ROVER_UART_IDX_CRC);

                    if ((parser->buf[ROVER_UART_IDX_DLC] == ROVER_CAN_DLC) &&
                        (expected_crc == parser->buf[ROVER_UART_IDX_CRC])) {
                        uint16_t id_lo = (uint16_t)parser->buf[ROVER_UART_IDX_ID_LO];
                        uint16_t id_hi = (uint16_t)parser->buf[ROVER_UART_IDX_ID_HI];

                        out_frame->id = (uint16_t)((uint16_t)(id_hi << 8U) | id_lo);
                        out_frame->dlc = parser->buf[ROVER_UART_IDX_DLC];

                        for (uint8_t i = 0U; i < ROVER_CAN_DLC; i++) {
                            out_frame->data[i] = parser->buf[ROVER_UART_IDX_DATA + i];
                        }

                        frame_ready = true;
                    }

                    parser->pos = 0U;
                    parser->state = ROVER_UART_STATE_WAIT_SOF0;
                }
                break;

            default:
                parser->pos = 0U;
                parser->state = ROVER_UART_STATE_WAIT_SOF0;
                break;
        }
    }

    return frame_ready;
}
