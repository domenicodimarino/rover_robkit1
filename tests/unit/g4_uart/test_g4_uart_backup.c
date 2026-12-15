/**
 * @file    test_g4_uart_backup.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Unit test driver-level su host per g4_uart_backup.c (poll_rx, TX IT, on_error).
 *
 * Verifica direttamente il driver g4_uart_backup con stub HAL minimale:
 * - g4_uart_backup_poll_rx() con max_out = 0 (nessun byte consumato);
 * - g4_uart_backup_poll_rx() con max_out = 1 e 3 frame in coda nel ring ISR
 *   (valore ritornato <= max_out e preservazione integrale dei byte residui);
 * - g4_uart_backup_send_frame() non bloccante (HAL_UART_Transmit_IT + s_tx_busy + on_tx_cplt);
 * - g4_uart_backup_on_error() con preservazione s_tx_busy durante TX attiva.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "stm32g4xx_hal.h"
#include "usart.h"
#include "g4_uart_backup.h"
#include "rover_msg.h"
#include "rover_params.h"

/* Stato stub HAL condiviso */
UART_HandleTypeDef huart3 = { HAL_UART_STATE_READY };

static uint8_t *s_stub_rx_ptr = NULL;
static uint32_t s_stub_rx_arm_cnt = 0U;
static uint32_t s_stub_tx_start_cnt = 0U;
static uint32_t s_stub_clear_flags = 0U;
static uint8_t  s_stub_last_tx[ROVER_UART_FRAME_LEN];
static uint16_t s_stub_last_tx_len = 0U;
static HAL_StatusTypeDef s_stub_tx_ret = HAL_OK;

static uint32_t s_tests_run = 0U;
static uint32_t s_tests_failed = 0U;

#define CHECK(cond, msg)                                                  \
    do {                                                                  \
        s_tests_run++;                                                    \
        if (!(cond)) {                                                    \
            s_tests_failed++;                                             \
            (void)printf("[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (msg));\
        }                                                                 \
    } while (0)

uint32_t stub_get_primask(void)
{
    return 0U;
}

void stub_disable_irq(void)
{
    /* No-op su host */
}

void stub_set_primask(uint32_t pm)
{
    (void)pm;
}

void stub_clear_uart_flag(UART_HandleTypeDef *huart, uint32_t flag)
{
    (void)huart;
    s_stub_clear_flags |= flag;
}

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size)
{
    (void)huart;
    if ((pData == NULL) || (Size != 1U)) {
        return HAL_ERROR;
    }
    s_stub_rx_ptr = pData;
    s_stub_rx_arm_cnt++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size)
{
    if ((huart == NULL) || (pData == NULL) || (Size != ROVER_UART_FRAME_LEN)) {
        return HAL_ERROR;
    }
    if (s_stub_tx_ret != HAL_OK) {
        return s_stub_tx_ret;
    }
    (void)memcpy(s_stub_last_tx, pData, ROVER_UART_FRAME_LEN);
    s_stub_last_tx_len = Size;
    s_stub_tx_start_cnt++;
    huart->gState = HAL_UART_STATE_BUSY_TX;
    return HAL_OK;
}

static void stub_reset(void)
{
    huart3.gState = HAL_UART_STATE_READY;
    s_stub_rx_ptr = NULL;
    s_stub_rx_arm_cnt = 0U;
    s_stub_tx_start_cnt = 0U;
    s_stub_clear_flags = 0U;
    s_stub_last_tx_len = 0U;
    s_stub_tx_ret = HAL_OK;
    (void)memset(s_stub_last_tx, 0, sizeof(s_stub_last_tx));
}

static void stub_inject_wire_bytes(const uint8_t *buf, uint32_t len)
{
    uint32_t i;
    for (i = 0U; i < len; i++) {
        if (s_stub_rx_ptr != NULL) {
            *s_stub_rx_ptr = buf[i];
            g4_uart_backup_on_rx_cplt();
        }
    }
}

static void make_valid_h7_frame(uint8_t seq_val, uint8_t payload0, rover_can_frame_t *out)
{
    uint8_t seq = seq_val;
    (void)memset(out, 0, sizeof(*out));
    out->id = 0x30U; /* H7_TOF_DIST */
    out->dlc = ROVER_CAN_DLC;
    out->data[0] = payload0;
    out->data[1] = 0x5AU;
    (void)rover_msg_tx_finalize(out->data, &seq);
}

static void test_poll_rx_bounded_and_max_out_zero(void)
{
    rover_can_frame_t f1;
    rover_can_frame_t f2;
    rover_can_frame_t f3;
    uint8_t w1[ROVER_UART_FRAME_LEN];
    uint8_t w2[ROVER_UART_FRAME_LEN];
    uint8_t w3[ROVER_UART_FRAME_LEN];
    rover_can_frame_t out[4];
    uint32_t n;

    stub_reset();
    CHECK(g4_uart_backup_init(G4_UART_MODE_NORMAL), "init NORMAL ok");
    CHECK(s_stub_rx_arm_cnt == 1U, "init arma HAL_UART_Receive_IT");

    make_valid_h7_frame(10U, 0x11U, &f1);
    make_valid_h7_frame(11U, 0x22U, &f2);
    make_valid_h7_frame(12U, 0x33U, &f3);
    CHECK(rover_uart_encode(&f1, w1) == ROVER_MSG_OK, "encode f1");
    CHECK(rover_uart_encode(&f2, w2) == ROVER_MSG_OK, "encode f2");
    CHECK(rover_uart_encode(&f3, w3) == ROVER_MSG_OK, "encode f3");

    /* Inietta tutti e 3 i frame (42 byte) nel ring buffer ISR */
    stub_inject_wire_bytes(w1, ROVER_UART_FRAME_LEN);
    stub_inject_wire_bytes(w2, ROVER_UART_FRAME_LEN);
    stub_inject_wire_bytes(w3, ROVER_UART_FRAME_LEN);

    /* max_out = 0: non deve restituire frame ne consumare byte dal ring */
    n = g4_uart_backup_poll_rx(100U, out, 0U);
    CHECK(n == 0U, "poll_rx max_out=0 ritorna 0");

    /* max_out = 1: estrae solo il 1o frame e preserva i residui nel ring */
    n = g4_uart_backup_poll_rx(105U, out, 1U);
    CHECK(n == 1U, "poll_rx max_out=1 (1a) ritorna 1");
    CHECK(out[0].id == 0x30U, "1o frame id=0x30");
    CHECK(out[0].data[0] == 0x11U, "1o frame payload=0x11");

    /* Seconda chiamata con max_out = 1: estrae il 2o frame intatto */
    n = g4_uart_backup_poll_rx(110U, out, 1U);
    CHECK(n == 1U, "poll_rx max_out=1 (2a) ritorna 1");
    CHECK(out[0].data[0] == 0x22U, "2o frame payload=0x22");

    /* Terza chiamata con max_out = 2: estrae solo il 3o frame residuo */
    n = g4_uart_backup_poll_rx(115U, out, 2U);
    CHECK(n == 1U, "poll_rx max_out=2 (3a) ritorna 1");
    CHECK(out[0].data[0] == 0x33U, "3o frame payload=0x33");

    /* Quarta chiamata: ring vuoto */
    n = g4_uart_backup_poll_rx(120U, out, 2U);
    CHECK(n == 0U, "poll_rx su ring vuoto ritorna 0");
    CHECK(g4_uart_backup_is_h7_alive(150U, 100U), "H7 viva dopo ricezione frame");
}

static void test_tx_async_and_on_error_tx_protection(void)
{
    rover_can_frame_t tx_f;
    g4_uart_stats_t st;
    uint8_t seq = 1U;

    stub_reset();
    CHECK(g4_uart_backup_init(G4_UART_MODE_NORMAL), "init NORMAL per TX");

    (void)memset(&tx_f, 0, sizeof(tx_f));
    tx_f.id = 0x21U; /* CMD_G4 */
    tx_f.dlc = ROVER_CAN_DLC;
    tx_f.data[0] = 0xAAU;
    (void)rover_msg_tx_finalize(tx_f.data, &seq);

    /* Avvia TX asincrona non bloccante */
    CHECK(g4_uart_backup_send_frame(&tx_f), "send_frame avvia TX IT");
    CHECK(g4_uart_backup_is_tx_busy(), "s_tx_busy attivo durante TX IT");
    CHECK(s_stub_tx_start_cnt == 1U, "HAL_UART_Transmit_IT chiamato 1 volta");
    CHECK(s_stub_last_tx_len == ROVER_UART_FRAME_LEN, "TX 14 byte");

    /* Secondo invio mentre TX occupata -> rifiutato senza bloccare */
    CHECK(!g4_uart_backup_send_frame(&tx_f), "send_frame rifiutato mentre busy");

    /* Errore RX mentre TX IT e ancora in corso (gState == BUSY_TX): non azzera s_tx_busy! */
    g4_uart_backup_on_error();
    CHECK(g4_uart_backup_is_tx_busy(), "errore RX non resetta s_tx_busy con TX attiva");
    CHECK((s_stub_clear_flags & 7U) == 7U, "flag ORE/NE/FE azzerati");

    /* Completamento TX libera s_tx_busy e incrementa tx_frames */
    huart3.gState = HAL_UART_STATE_READY;
    g4_uart_backup_on_tx_cplt();
    CHECK(!g4_uart_backup_is_tx_busy(), "on_tx_cplt libera s_tx_busy");

    /* Statistiche aggiornate dopo poll_rx */
    (void)g4_uart_backup_poll_rx(200U, NULL, 0U);
    CHECK(g4_uart_backup_get_stats(&st), "get_stats ok");
    CHECK(st.tx_frames == 1U, "tx_frames == 1");
    CHECK(st.rx_hw_errors == 1U, "rx_hw_errors == 1");
}

int main(void)
{
    int rc = EXIT_FAILURE;

    test_poll_rx_bounded_and_max_out_zero();
    test_tx_async_and_on_error_tx_protection();

    if (s_tests_failed == 0U) {
        (void)printf("Risultato unit test g4_uart_backup: %lu/%lu PASS, 0 FAIL\n",
                     (unsigned long)s_tests_run, (unsigned long)s_tests_run);
        rc = EXIT_SUCCESS;
    } else {
        (void)printf("Risultato unit test g4_uart_backup: %lu/%lu PASS, %lu FAIL\n",
                     (unsigned long)(s_tests_run - s_tests_failed),
                     (unsigned long)s_tests_run,
                     (unsigned long)s_tests_failed);
    }

    return rc;
}
