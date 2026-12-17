/**
 * @file    h7_can.c
 * @author  Edmondo (P1 - STM32H7)
 * @brief   CAN della H7: unisce SPI5, controller MCP2515 e protocollo h7_can_link.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "h7_can.h"

#include <stddef.h>

#include "main.h"
#include "spi.h"

#define SPI_TIMEOUT_MS      (2U)
#define SPI_MAX_LEN         (14U) /* Transazione piu' lunga dell'MCP2515. */
#define RX_BATCHES_MAX      (4U)  /* Limite di letture per chiamata. */
#define TX_FRAMES_MAX       (3U)  /* Buffer di trasmissione dell'MCP2515. */

static mcp2515_dev_t s_chip;
static h7_can_link_t s_link;
static uint32_t      s_last_rx_ms;
static uint32_t      s_last_error_poll_ms;
static uint32_t      s_chip_resets;
static bool          s_bus_off;

/* Una transazione SPI completa: CS basso, scambio, CS alto. */
static bool spi_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    bool ok = false;

    (void)ctx;
    if (len <= SPI_MAX_LEN) {
        uint8_t discard[SPI_MAX_LEN]; /* La HAL vuole sempre un buffer di ricezione. */

        HAL_GPIO_WritePin(CAN_CS_GPIO_Port, CAN_CS_Pin, GPIO_PIN_RESET);
        ok = (HAL_SPI_TransmitReceive(&hspi5, tx, (rx != NULL) ? rx : discard,
                                      len, SPI_TIMEOUT_MS) == HAL_OK);
        HAL_GPIO_WritePin(CAN_CS_GPIO_Port, CAN_CS_Pin, GPIO_PIN_SET);
    }

    return ok;
}

static void delay_ms(void *ctx, uint32_t ms)
{
    (void)ctx;
    HAL_Delay(ms);
}

static void receive(uint32_t now_ms)
{
    uint8_t count = 1U;

    for (uint8_t i = 0U; (i < RX_BATCHES_MAX) && (count > 0U); i++) {
        rover_can_frame_t frames[MCP2515_MAX_RX_BATCH];

        /* In caso di errore SPI count dice comunque quanti messaggi sono buoni. */
        (void)mcp2515_read_rx_batch(&s_chip, frames, MCP2515_MAX_RX_BATCH, &count);
        for (uint8_t k = 0U; k < count; k++) {
            if (h7_can_link_on_rx(&s_link, &frames[k], now_ms) == H7_CAN_RX_OK) {
                s_last_rx_ms = now_ms;
            }
        }
    }
}

static void transmit(uint32_t now_ms)
{
    bool go_on = true;

    for (uint8_t i = 0U; (i < TX_FRAMES_MAX) && go_on; i++) {
        rover_can_frame_t frame;
        bool urgent = false;

        go_on = h7_can_link_tx_peek(&s_link, now_ms, &frame, &urgent) &&
                (mcp2515_send_frame(&s_chip, &frame, urgent) == MCP2515_TX_OK);
        if (go_on) {
            h7_can_link_tx_commit(&s_link, frame.id, now_ms);
        }
    }
}

bool h7_can_init(void)
{
    const mcp2515_ops_t ops = { spi_xfer, delay_ms, NULL, NULL, NULL };
    uint32_t now_ms;
    bool ok;

    HAL_GPIO_WritePin(CAN_CS_GPIO_Port, CAN_CS_Pin, GPIO_PIN_SET);
    ok = mcp2515_init(&s_chip, &ops, MCP2515_OSC_8MHZ, MCP2515_MODE_NORMAL);

    now_ms = HAL_GetTick();
    h7_can_link_init(&s_link, now_ms);
    s_last_rx_ms = now_ms;
    s_last_error_poll_ms = now_ms;
    s_chip_resets = 0U;
    s_bus_off = false;

    return ok;
}

void h7_can_poll(uint32_t now_ms)
{
    if (s_chip.initialized) {
        receive(now_ms);
        transmit(now_ms);

        if ((uint32_t)(now_ms - s_last_error_poll_ms) >= H7_CAN_ERROR_POLL_MS) {
            s_last_error_poll_ms = now_ms;
            (void)mcp2515_poll_errors(&s_chip, &s_bus_off);
        }
    } else {
        (void)mcp2515_recover_step(&s_chip, now_ms);
    }

    /* Nessun messaggio valido da un secondo: modulo scollegato, spento o bloccato.
     * Riconfigurarlo e' innocuo anche quando sono le altre schede a tacere. */
    if ((uint32_t)(now_ms - s_last_rx_ms) >= H7_CAN_SILENCE_RESET_MS) {
        s_last_rx_ms = now_ms;
        s_chip_resets++;
        (void)mcp2515_recover_start(&s_chip, now_ms);
    }
}

void h7_can_get_inputs(uint32_t now_ms, h7_can_inputs_t *in)
{
    h7_can_link_get_inputs(&s_link, now_ms, in);
}

void h7_can_set_outputs(uint32_t now_ms, const h7_can_outputs_t *out)
{
    h7_can_link_set_outputs(&s_link, out, now_ms);
}

void h7_can_get_status(h7_can_status_t *status)
{
    if (status != NULL) {
        status->chip_ok = s_chip.initialized;
        status->bus_off = s_bus_off;
        status->chip_resets = s_chip_resets;
        mcp2515_get_diag(&s_chip, &status->chip);
        status->link = s_link.stats;
    }
}
