/**
 * @file    h7_can.c
 * @author  Domenico Di Marino (P4 - ESP32 e Bus CAN)
 * @brief   Implementazione driver CAN STM32H7 sopra MCP2515 e link CAN rover.dbc.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "h7_can.h"

#include <stddef.h>

static mcp2515_dev_t  s_mcp;                    /**< Istanza hardware controller MCP2515. */
static h7_can_link_t  s_link;                   /**< Contesto logico link CAN H7. */
static volatile bool  s_irq_pending = false;    /**< Flag interrupt EXTI pendente da MCP2515. */
static bool           s_initialized = false;    /**< Flag inizializzazione driver CAN H7. */

#ifdef HAL_SPI_MODULE_ENABLED
/** @brief Dimensione massima buffer temporaneo TX HAL SPI MCP2515 [byte]. */
#define H7_CAN_HAL_MAX_XFER_LEN         (16U)

static h7_can_hal_spi_cfg_t s_hal_cfg;          /**< Configurazione HAL SPI5/CS registrata. */

/**
 * @brief Adapter transazione SPI HAL per MCP2515 con gestione diretta Chip Select.
 * @param ctx Contesto utente (non usato, usa s_hal_cfg).
 * @param tx  Buffer byte da trasmettere.
 * @param rx  Buffer byte ricevuti (puo essere NULL).
 * @param len Numero di byte da trasferire (1..H7_CAN_HAL_MAX_XFER_LEN).
 * @return true se HAL_SPI_TransmitReceive (o Transmit) ritorna HAL_OK, false altrimenti.
 */
static bool h7_can_hal_spi_xfer(void *ctx,
                                const uint8_t *tx,
                                uint8_t *rx,
                                uint16_t len)
{
    bool ok = false;

    (void)ctx;

    if ((s_hal_cfg.hspi != NULL) && (s_hal_cfg.cs_port != NULL) &&
        (tx != NULL) && (len > 0U) && (len <= H7_CAN_HAL_MAX_XFER_LEN)) {
        uint8_t local_tx[H7_CAN_HAL_MAX_XFER_LEN] = {
            0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U
        };
        uint8_t local_rx[H7_CAN_HAL_MAX_XFER_LEN] = {
            0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U
        };
        uint16_t i = 0U;

        for (i = 0U; i < len; i++) {
            local_tx[i] = tx[i];
        }

        HAL_GPIO_WritePin(s_hal_cfg.cs_port, s_hal_cfg.cs_pin, GPIO_PIN_RESET);
        if (HAL_SPI_TransmitReceive(s_hal_cfg.hspi,
                                    local_tx,
                                    local_rx,
                                    len,
                                    s_hal_cfg.spi_timeout_ms) == HAL_OK) {
            if (rx != NULL) {
                for (i = 0U; i < len; i++) {
                    rx[i] = local_rx[i];
                }
            }
            ok = true;
        }
        HAL_GPIO_WritePin(s_hal_cfg.cs_port, s_hal_cfg.cs_pin, GPIO_PIN_SET);
    }

    return ok;
}

/**
 * @brief Adapter attesa millisecondi HAL per reset iniziale MCP2515.
 * @param ctx Contesto utente (non usato).
 * @param ms  Durata attesa [ms].
 */
static void h7_can_hal_delay_ms(void *ctx, uint32_t ms)
{
    (void)ctx;
    HAL_Delay(ms);
}

/**
 * @brief Adapter opzionale lock SPI5 condiviso con microSD.
 * @param ctx Contesto utente (non usato, usa s_hal_cfg.lock_ctx).
 * @return true se acquisito, false altrimenti.
 */
static bool h7_can_hal_spi_lock(void *ctx)
{
    bool ok = true;

    (void)ctx;
    if (s_hal_cfg.spi_lock != NULL) {
        ok = s_hal_cfg.spi_lock(s_hal_cfg.lock_ctx);
    }

    return ok;
}

/**
 * @brief Adapter opzionale unlock SPI5 condiviso con microSD.
 * @param ctx Contesto utente (non usato, usa s_hal_cfg.lock_ctx).
 */
static void h7_can_hal_spi_unlock(void *ctx)
{
    (void)ctx;
    if (s_hal_cfg.spi_unlock != NULL) {
        s_hal_cfg.spi_unlock(s_hal_cfg.lock_ctx);
    }
}

bool h7_can_init_hal_spi(const h7_can_hal_spi_cfg_t *hal_cfg,
                         mcp2515_osc_t osc,
                         h7_can_mode_t mode)
{
    bool ok = false;

    if ((hal_cfg != NULL) && (hal_cfg->hspi != NULL) && (hal_cfg->cs_port != NULL)) {
        mcp2515_ops_t ops = {0};

        s_hal_cfg = *hal_cfg;
        HAL_GPIO_WritePin(s_hal_cfg.cs_port, s_hal_cfg.cs_pin, GPIO_PIN_SET);

        ops.spi_xfer = h7_can_hal_spi_xfer;
        ops.delay_ms = h7_can_hal_delay_ms;
        ops.spi_lock = (s_hal_cfg.spi_lock != NULL) ? h7_can_hal_spi_lock : NULL;
        ops.spi_unlock = (s_hal_cfg.spi_unlock != NULL) ? h7_can_hal_spi_unlock : NULL;
        ops.user_ctx = NULL;

        ok = h7_can_init(&ops, osc, mode);
    }

    return ok;
}
#endif /* HAL_SPI_MODULE_ENABLED */

/**
 * @brief Invia un frame pronto su MCP2515 e aggiorna le statistiche del link H7.
 * @param frame  Frame CAN da 8 byte autorizzato da h7_can_link_prepare_tx.
 * @param now_ms Timestamp corrente in millisecondi.
 * @return H7_CAN_TX_OK se accettato su TXBn, altrimenti H7_CAN_TX_ERR_HW_BUSY.
 */
static h7_can_tx_status_t h7_can_hw_transmit(const rover_can_frame_t *frame, uint32_t now_ms)
{
    h7_can_tx_status_t status = H7_CAN_TX_ERR_HW_BUSY;

    if (frame != NULL) {
        bool high_prio = h7_can_link_is_estop_id(frame->id);
        mcp2515_tx_status_t mcp_st = mcp2515_send_frame(&s_mcp, frame, high_prio);

        if (mcp_st == MCP2515_TX_OK) {
            h7_can_link_record_tx(&s_link, now_ms);
            status = H7_CAN_TX_OK;
        } else {
            s_link.stats.tx_hw_busy++;
            status = H7_CAN_TX_ERR_HW_BUSY;
        }
    }

    return status;
}

bool h7_can_init(const mcp2515_ops_t *ops,
                 mcp2515_osc_t osc,
                 h7_can_mode_t mode)
{
    bool ok = false;

    s_initialized = false;
    s_irq_pending = false;

    if (ops != NULL) {
        mcp2515_mode_t mcp_mode = (mode == H7_CAN_MODE_LOOPBACK)
                                      ? MCP2515_MODE_LOOPBACK
                                      : MCP2515_MODE_NORMAL;

        if (mcp2515_init(&s_mcp, ops, osc, mcp_mode)) {
            h7_can_link_init(&s_link, mode);
            s_initialized = true;
            ok = true;
        }
    }

    return ok;
}

void h7_can_exti_isr_handler(void)
{
    s_irq_pending = true;
}

bool h7_can_has_pending_irq(void)
{
    return s_irq_pending;
}

h7_can_tx_status_t h7_can_send_frame(const rover_can_frame_t *frame, uint32_t now_ms)
{
    h7_can_tx_status_t status = H7_CAN_TX_ERR_NULL;

    if (!s_initialized) {
        status = H7_CAN_TX_ERR_HW_BUSY;
    } else if (frame == NULL) {
        status = H7_CAN_TX_ERR_NULL;
    } else {
        status = h7_can_link_prepare_tx(&s_link, frame, now_ms);
        if (status == H7_CAN_TX_OK) {
            status = h7_can_hw_transmit(frame, now_ms);
        }
    }

    return status;
}

h7_can_tx_status_t h7_can_send_payload(uint16_t frame_id,
                                       const uint8_t payload[ROVER_MSG_PAYLOAD_LEN],
                                       uint32_t now_ms)
{
    h7_can_tx_status_t status = H7_CAN_TX_ERR_NULL;

    if (!s_initialized) {
        status = H7_CAN_TX_ERR_HW_BUSY;
    } else if (payload == NULL) {
        status = H7_CAN_TX_ERR_NULL;
    } else {
        rover_can_frame_t frame = {0};
        uint8_t i = 0U;

        frame.id = frame_id;
        frame.dlc = (uint8_t)ROVER_CAN_DLC;
        for (i = 0U; i < (uint8_t)ROVER_MSG_PAYLOAD_LEN; i++) {
            frame.data[i] = payload[i];
        }
        frame.data[ROVER_MSG_SEQ_INDEX] = 0U;
        frame.data[ROVER_MSG_CRC_INDEX] = 0U;

        status = h7_can_link_prepare_tx(&s_link, &frame, now_ms);
        if (status == H7_CAN_TX_OK) {
            if (h7_can_link_stamp_tx(&s_link, &frame)) {
                status = h7_can_hw_transmit(&frame, now_ms);
            } else {
                status = H7_CAN_TX_ERR_ID;
            }
        }
    }

    return status;
}

uint8_t h7_can_service_rx(uint32_t now_ms, h7_can_rx_cb_t rx_cb, void *user_ctx)
{
    uint8_t total_drained = 0U;

    if (s_initialized) {
        uint8_t iter = 0U;
        bool keep_reading = true;
        bool bus_off = false;

        s_irq_pending = false;

        while ((iter < H7_CAN_MAX_DRAIN_ITERS) && keep_reading) {
            rover_can_frame_t batch[MCP2515_MAX_RX_BATCH];
            uint8_t batch_count = 0U;

            if ((!mcp2515_read_rx_batch(&s_mcp, batch, (uint8_t)MCP2515_MAX_RX_BATCH, &batch_count)) ||
                (batch_count == 0U)) {
                keep_reading = false;
            } else {
                uint8_t i = 0U;
                for (i = 0U; i < batch_count; i++) {
                    h7_can_rx_status_t st = h7_can_link_process_rx(&s_link, &batch[i], now_ms);
                    if (rx_cb != NULL) {
                        rx_cb(&batch[i], st, user_ctx);
                    }
                    total_drained++;
                }
            }
            iter++;
        }

        if (mcp2515_poll_errors(&s_mcp, &bus_off)) {
            if (bus_off) {
                (void)mcp2515_recover(&s_mcp);
            }
        }
    }

    return total_drained;
}

bool h7_can_is_board_alive(rover_board_id_t board,
                           uint32_t now_ms,
                           uint32_t timeout_ms)
{
    bool alive = false;

    if (s_initialized) {
        alive = h7_can_link_is_board_alive(&s_link, board, now_ms, timeout_ms);
    }

    return alive;
}

void h7_can_get_stats(h7_can_stats_t *out_stats)
{
    if (out_stats != NULL) {
        mcp2515_diag_t diag = {0};

        h7_can_link_get_stats(&s_link, out_stats);
        mcp2515_get_diag(&s_mcp, &diag);
        out_stats->rx_queue_dropped = diag.rx_overflow_count;
        out_stats->bus_off_count = diag.bus_off_count;
    }
}

void h7_can_reset_stats(void)
{
    s_irq_pending = false;
    h7_can_link_reset_stats(&s_link);
    s_mcp.diag.rx_overflow_count = 0U;
    s_mcp.diag.bus_off_count = 0U;
    s_mcp.diag.spi_err_count = 0U;
}
