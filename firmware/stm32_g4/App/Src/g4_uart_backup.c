/**
 * @file    g4_uart_backup.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Implementazione driver HAL USART3 (PC10/PC11) per UART di riserva G4 <-> H7 (T31).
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

/**
 * @brief Callback HAL RX completata su USART3: accoda il byte nel ring buffer statico e riarma RX IT.
 * @param huart Handle UART sorgente.
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if ((huart != NULL) && (huart->Instance == USART3)) {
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
}

/**
 * @brief Callback HAL errore UART (ORE/FE/NE): incrementa contatore e riarma RX IT senza bloccare il sistema.
 * @param huart Handle UART sorgente.
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if ((huart != NULL) && (huart->Instance == USART3)) {
        s_isr_hw_errors++;
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        (void)HAL_UART_Receive_IT(&huart3, &s_rx_irq_byte, 1U);
    }
}

bool g4_uart_backup_init(g4_uart_mode_t mode)
{
    bool ok = false;
    uint32_t pm = g4_uart_enter_crit();

    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_isr_ring_dropped = 0U;
    s_isr_hw_errors = 0U;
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
    bool sent = false;

    if (s_uart_init && (frame != NULL)) {
        uint8_t tx_buf[ROVER_UART_FRAME_LEN];
        rover_msg_status_t enc_st;
        uint32_t pm = g4_uart_enter_crit();

        enc_st = g4_uart_link_encode_tx(&s_uart_link, frame, tx_buf);
        g4_uart_exit_crit(pm);

        if (enc_st == ROVER_MSG_OK) {
            if (HAL_UART_Transmit(&huart3, tx_buf, ROVER_UART_FRAME_LEN, G4_UART_TX_TIMEOUT_MS) == HAL_OK) {
                pm = g4_uart_enter_crit();
                s_uart_link.stats.tx_frames++;
                g4_uart_exit_crit(pm);
                sent = true;
            }
        }
    }

    return sent;
}

uint32_t g4_uart_backup_poll_rx(uint32_t now_ms, rover_can_frame_t *out_buf, uint32_t max_out)
{
    uint32_t accepted = 0U;

    if (s_uart_init) {
        uint32_t processed = 0U;
        uint32_t pm = g4_uart_enter_crit();

        s_uart_link.stats.rx_ring_dropped += s_isr_ring_dropped;
        s_isr_ring_dropped = 0U;
        s_uart_link.stats.rx_hw_errors += s_isr_hw_errors;
        s_isr_hw_errors = 0U;
        g4_uart_exit_crit(pm);

        while (processed < G4_UART_POLL_MAX_BYTES) {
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
                break;
            }

            {
                rover_can_frame_t rx_frame;
                g4_uart_rx_status_t st;

                pm = g4_uart_enter_crit();
                st = g4_uart_link_feed_byte(&s_uart_link, byte_val, now_ms, &rx_frame);
                g4_uart_exit_crit(pm);

                if (st == G4_UART_RX_FRAME_OK) {
                    if ((out_buf != NULL) && (accepted < max_out)) {
                        out_buf[accepted] = rx_frame;
                    }
                    accepted++;
                }
            }
            processed++;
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
