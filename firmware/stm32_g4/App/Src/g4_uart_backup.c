/**
 * @file    g4_uart_backup.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Implementazione driver HAL USART3 non bloccante (PC10/PC11) per UART di riserva G4 <-> H7.
 *
 * Non definisce callback HAL globali (HAL_UART_*Callback) per evitare collisioni
 * con altre UART: esporre g4_uart_backup_on_rx_cplt/tx_cplt/error verso il dispatcher comune.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g4_uart_backup.h"

#include <stddef.h>

#include "stm32g4xx_hal.h"
#include "usart.h"

/** @brief Maschera modulo per ring buffer RX potenza di 2. */
#define G4_UART_RING_MASK       (G4_UART_RX_RING_LEN - 1U)

static g4_uart_link_t s_uart_link;
static volatile uint8_t s_rx_ring[G4_UART_RX_RING_LEN];
static volatile uint32_t s_rx_head = 0U;
static volatile uint32_t s_rx_tail = 0U;
static volatile uint32_t s_isr_ring_dropped = 0U;
static volatile uint32_t s_isr_hw_errors = 0U;
static uint8_t s_rx_irq_byte = 0U;
static volatile bool s_tx_busy = false;
static bool s_uart_init = false;

/**
 * @brief Salva PRIMASK e disabilita gli interrupt per brevi sezioni critiche.
 * @return Valore precedente di PRIMASK.
 */
static uint32_t g4_uart_enter_crit(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

/**
 * @brief Ripristina PRIMASK al valore salvato.
 * @param primask Valore restituito da g4_uart_enter_crit().
 */
static void g4_uart_exit_crit(uint32_t primask)
{
    __set_PRIMASK(primask);
}

void g4_uart_backup_on_rx_cplt(void)
{
    uint32_t head = s_rx_head;
    uint32_t next_head = (head + 1U) & G4_UART_RING_MASK;

    if (next_head != s_rx_tail) {
        s_rx_ring[head] = s_rx_irq_byte;
        s_rx_head = next_head;
    } else {
        s_isr_ring_dropped++;
    }

    (void)HAL_UART_Receive_IT(&huart3, &s_rx_irq_byte, 1U);
}

void g4_uart_backup_on_tx_cplt(void)
{
    s_tx_busy = false;
    s_uart_link.stats.tx_frames++;
}

void g4_uart_backup_on_error(void)
{
    s_isr_hw_errors++;
    if (huart3.gState == HAL_UART_STATE_READY) {
        s_tx_busy = false;
    }
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    __HAL_UART_CLEAR_NEFLAG(&huart3);
    __HAL_UART_CLEAR_FEFLAG(&huart3);
    (void)HAL_UART_Receive_IT(&huart3, &s_rx_irq_byte, 1U);
}

bool g4_uart_backup_init(g4_uart_mode_t mode)
{
    bool ok = false;
    uint32_t pm = g4_uart_enter_crit();

    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_isr_ring_dropped = 0U;
    s_isr_hw_errors = 0U;
    s_tx_busy = false;
    g4_uart_link_init(&s_uart_link, mode);
    g4_uart_exit_crit(pm);

    if (HAL_UART_Receive_IT(&huart3, &s_rx_irq_byte, 1U) == HAL_OK) {
        s_uart_init = true;
        ok = true;
    }

    return ok;
}

bool g4_uart_backup_send_frame(const rover_can_frame_t *frame)
{
    bool started = false;

    if (s_uart_init && (frame != NULL)) {
        static uint8_t s_tx_buf[ROVER_UART_FRAME_LEN];
        bool can_start = false;
        uint32_t pm = g4_uart_enter_crit();

        if (!s_tx_busy) {
            rover_msg_status_t enc_st = g4_uart_link_encode_tx(&s_uart_link, frame, s_tx_buf);
            if (enc_st == ROVER_MSG_OK) {
                s_tx_busy = true;
                can_start = true;
            }
        }
        g4_uart_exit_crit(pm);

        if (can_start) {
            if (HAL_UART_Transmit_IT(&huart3, s_tx_buf, ROVER_UART_FRAME_LEN) == HAL_OK) {
                started = true;
            } else {
                pm = g4_uart_enter_crit();
                s_tx_busy = false;
                g4_uart_exit_crit(pm);
            }
        }
    }

    return started;
}

bool g4_uart_backup_is_tx_busy(void)
{
    return s_tx_busy;
}

uint32_t g4_uart_backup_poll_rx(uint32_t now_ms, rover_can_frame_t *out_buf, uint32_t max_out)
{
    uint32_t accepted = 0U;

    if (s_uart_init) {
        bool output_bounded = (out_buf != NULL);
        uint32_t pm = g4_uart_enter_crit();

        s_uart_link.stats.rx_ring_dropped += s_isr_ring_dropped;
        s_isr_ring_dropped = 0U;
        s_uart_link.stats.rx_hw_errors += s_isr_hw_errors;
        s_isr_hw_errors = 0U;
        g4_uart_exit_crit(pm);

        if ((!output_bounded) || (max_out > 0U)) {
            uint32_t processed = 0U;
            bool keep_polling = true;

            while (keep_polling && (processed < G4_UART_POLL_MAX_BYTES)) {
                if (output_bounded && (accepted >= max_out)) {
                    /* Lascia i byte residui nel ring buffer ISR per la chiamata successiva. */
                    keep_polling = false;
                } else {
                    uint8_t byte_val = 0U;
                    bool has_byte = false;

                    pm = g4_uart_enter_crit();
                    if (s_rx_tail != s_rx_head) {
                        uint32_t tail = s_rx_tail;
                        byte_val = s_rx_ring[tail];
                        s_rx_tail = (tail + 1U) & G4_UART_RING_MASK;
                        has_byte = true;
                    }
                    g4_uart_exit_crit(pm);

                    if (!has_byte) {
                        keep_polling = false;
                    } else {
                        rover_can_frame_t rx_frame;
                        g4_uart_rx_status_t st;

                        pm = g4_uart_enter_crit();
                        st = g4_uart_link_feed_byte(&s_uart_link, byte_val, now_ms, &rx_frame);
                        g4_uart_exit_crit(pm);

                        if (st == G4_UART_RX_FRAME_OK) {
                            if (output_bounded) {
                                out_buf[accepted] = rx_frame;
                            }
                            accepted++;
                        }
                        processed++;
                    }
                }
            }
        }
    }

    return accepted;
}

bool g4_uart_backup_is_h7_alive(uint32_t now_ms, uint32_t timeout_ms)
{
    bool alive = false;

    if (s_uart_init) {
        uint32_t pm = g4_uart_enter_crit();
        alive = g4_uart_link_is_h7_alive(&s_uart_link, now_ms, timeout_ms);
        g4_uart_exit_crit(pm);
    }

    return alive;
}

bool g4_uart_backup_get_stats(g4_uart_stats_t *out_stats)
{
    bool ok = false;

    if (s_uart_init && (out_stats != NULL)) {
        uint32_t pm = g4_uart_enter_crit();
        g4_uart_link_get_stats(&s_uart_link, out_stats);
        g4_uart_exit_crit(pm);
        ok = true;
    }

    return ok;
}
