/**
 * @file    test_g4_uart_link.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Unit test su host PC per la logica pura della UART di riserva G4 <-> H7 (T31).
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

#include "g4_uart_link.h"

static int g_pass = 0;
static int g_fail = 0;

static void check(bool cond, const char *label)
{
    if (cond) {
        g_pass++;
        (void)printf("[PASS] %s\n", label);
    } else {
        g_fail++;
        (void)fprintf(stderr, "[FAIL] %s\n", label);
    }
}

static g4_uart_rx_status_t feed_buffer(g4_uart_link_t *ctx,
                                       const uint8_t *buf,
                                       size_t len,
                                       uint32_t now_ms,
                                       rover_can_frame_t *out_frame)
{
    g4_uart_rx_status_t last = G4_UART_RX_PENDING;

    for (size_t i = 0U; i < len; i++) {
        g4_uart_rx_status_t st = g4_uart_link_feed_byte(ctx, buf[i], now_ms, out_frame);
        if (st != G4_UART_RX_PENDING) {
            last = st;
        }
    }

    return last;
}

static void test_null_and_id_matrix(void)
{
    g4_uart_link_t link;
    rover_can_frame_t f;
    uint8_t wire[ROVER_UART_FRAME_LEN];

    g4_uart_link_init(&link, G4_UART_MODE_NORMAL);
    (void)memset(&f, 0, sizeof(f));

    check(g4_uart_link_encode_tx(NULL, &f, wire) == ROVER_MSG_ERR_NULL, "encode_tx ctx NULL");
    check(g4_uart_link_encode_tx(&link, NULL, wire) == ROVER_MSG_ERR_NULL, "encode_tx frame NULL");
    check(g4_uart_link_encode_tx(&link, &f, NULL) == ROVER_MSG_ERR_NULL, "encode_tx out_buf NULL");
    check(g4_uart_link_feed_byte(NULL, 0xAAU, 0U, &f) == G4_UART_RX_PENDING, "feed_byte ctx NULL");
    check(!g4_uart_link_is_h7_alive(NULL, 100U, 100U), "is_h7_alive ctx NULL");

    /* Matrice ID NORMAL: G4 trasmette 0x11,0x19,0x21,0x38,0x39,0x3B e riceve 0x10,0x18,0x20,0x30..0x33 */
    check(g4_uart_link_is_tx_allowed(G4_UART_MODE_NORMAL, (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID), "NORMAL TX ammette 0x38");
    check(g4_uart_link_is_tx_allowed(G4_UART_MODE_NORMAL, (uint16_t)ROVER_ESTOP_G4_FRAME_ID), "NORMAL TX ammette 0x11");
    check(!g4_uart_link_is_tx_allowed(G4_UART_MODE_NORMAL, (uint16_t)ROVER_ESP32_JOYSTICK_FRAME_ID), "NORMAL TX rifiuta 0x3A ESP32");
    check(!g4_uart_link_is_tx_allowed(G4_UART_MODE_NORMAL, (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID), "NORMAL TX rifiuta 0x30 H7");
    check(!g4_uart_link_is_tx_allowed(G4_UART_MODE_NORMAL, (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID), "NORMAL TX rifiuta 0x40 G0");

    check(g4_uart_link_is_rx_allowed(G4_UART_MODE_NORMAL, (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID), "NORMAL RX ammette 0x30 H7");
    check(g4_uart_link_is_rx_allowed(G4_UART_MODE_NORMAL, (uint16_t)ROVER_H7_ATTITUDE_TOF_FRAME_ID), "NORMAL RX ammette 0x31 H7");
    check(g4_uart_link_is_rx_allowed(G4_UART_MODE_NORMAL, (uint16_t)ROVER_CMD_H7_FRAME_ID), "NORMAL RX ammette 0x20 H7");
    check(!g4_uart_link_is_rx_allowed(G4_UART_MODE_NORMAL, (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID), "NORMAL RX rifiuta 0x38 G4");
    check(!g4_uart_link_is_rx_allowed(G4_UART_MODE_NORMAL, (uint16_t)ROVER_ESP32_JOYSTICK_FRAME_ID), "NORMAL RX rifiuta 0x3A ESP32");

    check(g4_uart_link_is_tx_allowed(G4_UART_MODE_LOOPBACK, (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID), "LOOPBACK TX ammette 0x30");
    check(g4_uart_link_is_rx_allowed(G4_UART_MODE_LOOPBACK, (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID), "LOOPBACK RX ammette 0x38");

    /* DLC != 8 rifiutato */
    f.id = (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID;
    f.dlc = 4U;
    check(g4_uart_link_encode_tx(&link, &f, wire) == ROVER_MSG_ERR_LEN, "encode_tx rifiuta DLC != 8");
}

static void test_roundtrip_noise_and_errors(void)
{
    g4_uart_link_t link_rx;
    g4_uart_link_t link_tx;
    g4_uart_stats_t st;
    rover_can_frame_t tx;
    rover_can_frame_t rx;
    uint8_t wire[ROVER_UART_FRAME_LEN];
    uint8_t noise[3] = { 0x00U, 0xAAU, 0xAAU };
    uint8_t seq = 254U;

    g4_uart_link_init(&link_tx, G4_UART_MODE_LOOPBACK);
    g4_uart_link_init(&link_rx, G4_UART_MODE_NORMAL);

    /* Roundtrip 4 frame 0x30 H7_TOF_DIST con wrap seq 254 -> 255 -> 0 -> 1 e rumore iniziale */
    for (int i = 0; i < 4; i++) {
        (void)memset(&tx, 0, sizeof(tx));
        tx.id = (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID;
        tx.dlc = ROVER_CAN_DLC;
        tx.data[0] = (uint8_t)(10U + (uint8_t)i);
        tx.data[1] = 0x01U;
        check(rover_msg_tx_finalize(tx.data, &seq) == ROVER_MSG_OK, "tx_finalize OK");
        check(g4_uart_link_encode_tx(&link_tx, &tx, wire) == ROVER_MSG_OK, "encode_tx 14 byte OK");

        if (i == 0) {
            (void)feed_buffer(&link_rx, noise, sizeof(noise), 100U, &rx);
        }
        check(feed_buffer(&link_rx, wire, sizeof(wire), (uint32_t)(100 + i * 20), &rx) == G4_UART_RX_FRAME_OK,
              "RX 0x30 roundtrip + resync + seq wrap");
        check((rx.id == tx.id) && (memcmp(rx.data, tx.data, ROVER_CAN_DLC) == 0),
              "payload trasparente identico");
    }

    /* Errore 1: CRC cornice UART corrotto */
    wire[ROVER_UART_FRAME_LEN - 1U] ^= 0xFFU;
    check(feed_buffer(&link_rx, wire, sizeof(wire), 200U, &rx) == G4_UART_RX_ERR_UART_CRC,
          "rilevato CRC cornice UART errato");

    /* Errore 2: ID non ammesso in RX NORMAL (0x38 G4_SONAR_DIST) */
    (void)memset(&tx, 0, sizeof(tx));
    tx.id = (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID;
    tx.dlc = ROVER_CAN_DLC;
    {
        uint8_t s_id = 1U;
        (void)rover_msg_tx_finalize(tx.data, &s_id);
    }
    (void)g4_uart_link_encode_tx(&link_tx, &tx, wire);
    check(feed_buffer(&link_rx, wire, sizeof(wire), 210U, &rx) == G4_UART_RX_ERR_ID,
          "rilevato ID non ammesso in RX NORMAL");

    /* Errore 3: CRC-8 payload interno corrotto (con cornice UART ricalcolata valida) */
    tx.id = (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID;
    tx.data[ROVER_MSG_CRC_INDEX] ^= 0x55U;
    (void)g4_uart_link_encode_tx(&link_tx, &tx, wire);
    check(feed_buffer(&link_rx, wire, sizeof(wire), 220U, &rx) == G4_UART_RX_ERR_MSG_CRC,
          "rilevato CRC-8 payload interno errato");

    /* Errore 4: seq duplicato (seq = 1) */
    {
        uint8_t s_dup = 1U;
        (void)rover_msg_tx_finalize(tx.data, &s_dup);
    }
    (void)g4_uart_link_encode_tx(&link_tx, &tx, wire);
    check(feed_buffer(&link_rx, wire, sizeof(wire), 230U, &rx) == G4_UART_RX_ERR_SEQ_DUP,
          "rilevato seq duplicato");

    /* Errore 5: seq vecchio (seq = 0) */
    {
        uint8_t s_old = 0U;
        (void)rover_msg_tx_finalize(tx.data, &s_old);
    }
    (void)g4_uart_link_encode_tx(&link_tx, &tx, wire);
    check(feed_buffer(&link_rx, wire, sizeof(wire), 240U, &rx) == G4_UART_RX_ERR_SEQ_OLD,
          "rilevato seq vecchio");

    /* Recovery valido (seq = 2) */
    (void)rover_msg_tx_finalize(tx.data, &seq);
    (void)g4_uart_link_encode_tx(&link_tx, &tx, wire);
    check(feed_buffer(&link_rx, wire, sizeof(wire), 250U, &rx) == G4_UART_RX_FRAME_OK,
          "recovery valido post-errori");

    g4_uart_link_get_stats(&link_rx, &st);
    check((st.rx_frames_ok == 5U) && (st.rx_h7_sensor_ok == 5U) &&
          (st.rx_err_uart_crc == 1U) && (st.rx_err_id == 1U) &&
          (st.rx_err_msg_crc == 1U) && (st.rx_err_seq_dup == 1U) &&
          (st.rx_err_seq_old == 1U),
          "tutti i contatori statistici esatti");
}

static void test_liveness_and_can_fallback(void)
{
    g4_uart_link_t link;
    g4_uart_stats_t st;
    rover_can_frame_t tx;
    rover_can_frame_t rx;
    uint8_t wire[ROVER_UART_FRAME_LEN];
    uint8_t seq = 0U;

    g4_uart_link_init(&link, G4_UART_MODE_NORMAL);
    check(!g4_uart_link_is_h7_alive(&link, 100U, ROVER_TIMEOUT_BOARD_MS), "non vivo prima del primo RX");

    (void)memset(&tx, 0, sizeof(tx));
    tx.id = (uint16_t)ROVER_H7_HEALTH_FRAME_ID;
    tx.dlc = ROVER_CAN_DLC;
    (void)rover_msg_tx_finalize(tx.data, &seq);
    (void)rover_uart_encode(&tx, wire);
    (void)feed_buffer(&link, wire, sizeof(wire), 500U, &rx);

    check(g4_uart_link_is_h7_alive(&link, 599U, ROVER_TIMEOUT_BOARD_MS), "H7 vivo su UART a +99 ms");
    check(!g4_uart_link_is_h7_alive(&link, 600U, ROVER_TIMEOUT_BOARD_MS), "H7 scaduto su UART a +100 ms");

    /* Logica di fallback CAN -> UART (Spec. Sez. 4.7) */
    check(g4_uart_link_select_source(&link, true, true) == G4_LINK_SRC_CAN_PRIMARY, "priorita a CAN se entrambi validi");
    check(g4_uart_link_select_source(&link, true, false) == G4_LINK_SRC_CAN_PRIMARY, "continua su CAN se UART guasta");
    check(g4_uart_link_select_source(&link, false, true) == G4_LINK_SRC_UART_BACKUP, "fallback su UART se CAN corrotto/assente");
    check(g4_uart_link_select_source(&link, false, false) == G4_LINK_SRC_NONE, "NONE se entrambi assenti");

    g4_uart_link_get_stats(&link, &st);
    check(st.fallback_used_count == 1U, "contatore fallback_used_count == 1");

    g4_uart_link_reset_stats(&link);
    g4_uart_link_get_stats(&link, &st);
    check((st.rx_frames_ok == 0U) && (st.fallback_used_count == 0U) && (link.mode == G4_UART_MODE_NORMAL),
          "reset_stats azzera contatori preservando mode");
}

static void test_bounded_poll_preserves_remaining_frames(void)
{
    g4_uart_link_t link;
    rover_can_frame_t tx1;
    rover_can_frame_t tx2;
    rover_can_frame_t out[1];
    uint8_t stream[ROVER_UART_FRAME_LEN * 2U];
    uint8_t seq = 5U;
    size_t pos = 0U;
    uint32_t got1 = 0U;
    uint32_t got2 = 0U;

    g4_uart_link_init(&link, G4_UART_MODE_NORMAL);
    (void)memset(&tx1, 0, sizeof(tx1));
    (void)memset(&tx2, 0, sizeof(tx2));
    tx1.id = (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID;
    tx1.dlc = ROVER_CAN_DLC;
    tx1.data[0] = 0x11U;
    (void)rover_msg_tx_finalize(tx1.data, &seq);
    (void)rover_uart_encode(&tx1, &stream[0]);

    tx2.id = (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID;
    tx2.dlc = ROVER_CAN_DLC;
    tx2.data[0] = 0x22U;
    (void)rover_msg_tx_finalize(tx2.data, &seq);
    (void)rover_uart_encode(&tx2, &stream[ROVER_UART_FRAME_LEN]);

    /* Chiamata 1 con max_out = 1: si ferma subito al primo frame lasciando il resto in coda */
    while ((pos < sizeof(stream)) && (got1 < 1U)) {
        rover_can_frame_t rx;
        if (g4_uart_link_feed_byte(&link, stream[pos], 100U, &rx) == G4_UART_RX_FRAME_OK) {
            out[got1] = rx;
            got1++;
        }
        pos++;
    }
    check((got1 == 1U) && (out[0].data[0] == 0x11U) && (pos == ROVER_UART_FRAME_LEN),
          "bounded poll (max_out=1) estrae 1o frame e lascia intatto il 2o");

    /* Chiamata 2 con max_out = 1: riprende dai byte residui ed estrae il 2o frame */
    while ((pos < sizeof(stream)) && (got2 < 1U)) {
        rover_can_frame_t rx;
        if (g4_uart_link_feed_byte(&link, stream[pos], 105U, &rx) == G4_UART_RX_FRAME_OK) {
            out[got2] = rx;
            got2++;
        }
        pos++;
    }
    check((got2 == 1U) && (out[0].data[0] == 0x22U) && (pos == sizeof(stream)),
          "bounded poll chiamata 2 estrae il 2o frame residuo senza perdite");
}

int main(void)
{
    test_null_and_id_matrix();
    test_roundtrip_noise_and_errors();
    test_liveness_and_can_fallback();
    test_bounded_poll_preserves_remaining_frames();

    (void)printf("\nRisultato unit test g4_uart: %d/%d PASS, %d FAIL\n",
                 g_pass, g_pass + g_fail, g_fail);
    return (g_fail == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}
