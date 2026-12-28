/**
 * @file test_g0_uart_link.c
 * @brief Prove su host del collegamento UART del G0, anche contro il modulo dell'ESP32.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "bridge_uart_link.h"
#include "g0_uart_link.h"
#include "rover.h"

static uint32_t s_tot = 0U;
static uint32_t s_ko = 0U;
static uint32_t s_ora_ms = 0U;

static void verifica(bool ok, const char *nome)
{
    s_tot++;
    if (!ok) {
        s_ko++;
        (void)printf("[FAIL] %s\n", nome);
    }
}

/* Comando di guida con la sequenza indicata, passato dal modulo di trasmissione dell'ESP32 */
static void cornice_cmd(uint16_t id, int16_t v, int16_t w, uint8_t freno, uint8_t seq,
                        uint8_t buf[ROVER_UART_FRAME_LEN])
{
    bridge_uart_link_t esp;
    rover_can_frame_t f = {0};
    uint8_t s = seq;

    bridge_uart_link_init(&esp, BRIDGE_UART_MODE_NORMAL);
    f.id = id;
    f.dlc = ROVER_CAN_DLC;
    if (id == (uint16_t)ROVER_CMD_H7_FRAME_ID) {
        struct rover_cmd_h7_t m = {0};
        m.v_cmd_mms = v;
        m.omega_cmd_mrads = w;
        m.brake_mode = freno;
        m.op_mode = (uint8_t)ROVER_MODE_NORMAL;
        (void)rover_cmd_h7_pack(f.data, &m, ROVER_CAN_DLC);
    } else {
        struct rover_cmd_g4_t m = {0};
        m.v_cmd_mms = v;
        m.omega_cmd_mrads = w;
        m.brake_mode = freno;
        m.op_mode = (uint8_t)ROVER_MODE_DEGRADED_L1;
        (void)rover_cmd_g4_pack(f.data, &m, ROVER_CAN_DLC);
    }
    (void)rover_msg_tx_finalize(f.data, &s);
    verifica(bridge_uart_link_encode_tx(&esp, &f, buf) == ROVER_MSG_OK, "codifica ESP32");
}

static void cornice_estop(uint16_t id, uint8_t seq, uint8_t buf[ROVER_UART_FRAME_LEN])
{
    rover_can_frame_t f = {0};
    struct rover_estop_esp32_t m = {0};
    uint8_t s = seq;

    m.reason = 1U;
    m.source_board = (uint8_t)ROVER_BOARD_ESP32;
    f.id = id;
    f.dlc = ROVER_CAN_DLC;
    (void)rover_estop_esp32_pack(f.data, &m, ROVER_CAN_DLC);
    (void)rover_msg_tx_finalize(f.data, &s);
    (void)rover_uart_encode(&f, buf);
}

/* Esito dell'ultimo byte; quelli prima devono dare "niente" */
static g0_link_esito_t manda(g0_link_rx_t *rx, const uint8_t buf[ROVER_UART_FRAME_LEN], g0_link_cmd_t *cmd)
{
    g0_link_esito_t e = G0_LINK_RX_NIENTE;

    for (uint32_t i = 0U; i < ROVER_UART_FRAME_LEN; i++) {
        verifica(e == G0_LINK_RX_NIENTE, "esito prima della fine della cornice");
        e = g0_link_rx_byte(rx, buf[i], s_ora_ms, cmd);
    }
    return e;
}

static void prova_comandi(void)
{
    g0_link_rx_t rx;
    g0_link_cmd_t cmd = {0};
    uint8_t buf[ROVER_UART_FRAME_LEN];

    g0_link_rx_init(&rx);
    cornice_cmd((uint16_t)ROVER_CMD_H7_FRAME_ID, -250, 2000, 1U, 254U, buf);
    verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_COMANDO, "CMD_H7 accettato");
    verifica((cmd.id == 0x20U) && (cmd.v_mms == -250) && (cmd.omega_mrads == 2000) &&
             (cmd.brake_mode == 1U) && (cmd.op_mode == 1U), "CMD_H7: valori");
    verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_SCARTATO, "duplicato scartato");
    for (uint8_t k = 0U; k < 4U; k++) {
        cornice_cmd((uint16_t)ROVER_CMD_H7_FRAME_ID, 100, 0, 0U, (uint8_t)(255U + k), buf);
        verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_COMANDO, "giro della sequenza 255 -> 0");
    }

    /* 0x21 ha la sua sequenza */
    cornice_cmd((uint16_t)ROVER_CMD_G4_FRAME_ID, 120, -300, 0U, 90U, buf);
    verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_COMANDO, "CMD_G4 accettato");
    verifica((cmd.id == 0x21U) && (cmd.v_mms == 120) && (cmd.omega_mrads == -300) &&
             (cmd.op_mode == 2U), "CMD_G4: valori");

    /* Fuori dai limiti: il comando di prima resta */
    cornice_cmd((uint16_t)ROVER_CMD_G4_FRAME_ID, 501, 0, 0U, 91U, buf);
    verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_SCARTATO, "v oltre il limite");
    cornice_cmd((uint16_t)ROVER_CMD_G4_FRAME_ID, 0, -3001, 0U, 92U, buf);
    verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_SCARTATO, "omega oltre il limite");
    cornice_cmd((uint16_t)ROVER_CMD_G4_FRAME_ID, 0, 0, 3U, 93U, buf);
    verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_SCARTATO, "frenata non prevista");
    verifica(cmd.v_mms == 120, "comando non toccato dagli scarti");
    verifica((rx.stat.err_valore == 3U) && (rx.stat.err_seq == 1U) && (rx.stat.comandi == 6U),
             "contatori dei comandi");

    /* CRC del messaggio errato, CRC della cornice giusto */
    cornice_cmd((uint16_t)ROVER_CMD_G4_FRAME_ID, 60, 0, 0U, 94U, buf);
    buf[5] ^= 0x01U;
    buf[13] = rover_crc8(buf, 13U);
    verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_SCARTATO, "comando con CRC del messaggio errato");
    verifica((cmd.v_mms == 120) && (rx.stat.err_crc == 1U) && (rx.stat.comandi == 6U),
             "comando di prima e contatore del CRC");
}

static void prova_sequenze(void)
{
    g0_link_rx_t rx;
    g0_link_cmd_t cmd = {0};
    uint8_t buf[ROVER_UART_FRAME_LEN];

    /* Riavvio veloce di chi manda: da 100 a 0, accettato alla terza cornice */
    g0_link_rx_init(&rx);
    cornice_cmd((uint16_t)ROVER_CMD_H7_FRAME_ID, 10, 0, 0U, 100U, buf);
    (void)manda(&rx, buf, &cmd);
    for (uint8_t k = 0U; k < 4U; k++) {
        cornice_cmd((uint16_t)ROVER_CMD_H7_FRAME_ID, 20, 0, 0U, k, buf);
        verifica(manda(&rx, buf, &cmd) == ((k < 2U) ? G0_LINK_RX_SCARTATO : G0_LINK_RX_COMANDO),
                 "risincronizzazione");
    }
    verifica((rx.stat.risincr == 1U) && (rx.stat.err_seq == 2U), "contatori della risincronizzazione");

    /* Silenzio di 250 ms: la sequenza riparte, accettato subito */
    s_ora_ms += ROVER_TIMEOUT_G0_CMD_MS;
    cornice_cmd((uint16_t)ROVER_CMD_H7_FRAME_ID, 30, 0, 0U, 200U, buf);
    verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_COMANDO, "sequenza azzerata");

    /* Comando congelato: la stessa cornice ogni 20 ms per 5 s non torna mai valida */
    for (uint32_t k = 0U; k < 250U; k++) {
        s_ora_ms += 20U;
        verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_SCARTATO, "comando congelato");
    }

    /* Il silenzio si conta per ID: 0x21 riparte anche con 0x20 presente */
    cornice_cmd((uint16_t)ROVER_CMD_G4_FRAME_ID, 50, 0, 0U, 90U, buf);
    verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_COMANDO, "CMD_G4 prima della pausa");
    for (uint8_t k = 0U; k < 13U; k++) {
        s_ora_ms += 20U;
        cornice_cmd((uint16_t)ROVER_CMD_H7_FRAME_ID, 30, 0, 0U, (uint8_t)(201U + k), buf);
        verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_COMANDO, "CMD_H7 durante la pausa di CMD_G4");
    }
    cornice_cmd((uint16_t)ROVER_CMD_G4_FRAME_ID, 50, 0, 0U, 10U, buf);
    verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_COMANDO, "CMD_G4 dopo la pausa");

    /* Cornici vecchie non di fila: nessuna risincronizzazione */
    g0_link_rx_init(&rx);
    for (uint8_t k = 0U; k < 5U; k++) {
        cornice_cmd((uint16_t)ROVER_CMD_H7_FRAME_ID, 40, 0, 0U, (uint8_t)(100U + k), buf);
        verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_COMANDO, "nuova tra le vecchie");
        cornice_cmd((uint16_t)ROVER_CMD_H7_FRAME_ID, 40, 0, 0U, 50U, buf);
        verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_SCARTATO, "vecchia isolata");
    }
    verifica(rx.stat.risincr == 0U, "nessuna risincronizzazione");
}

static void prova_estop(void)
{
    static const uint16_t ids[3] = { 0x10U, 0x11U, 0x12U };
    g0_link_rx_t rx;
    g0_link_cmd_t cmd = {0};
    uint8_t buf[ROVER_UART_FRAME_LEN];

    g0_link_rx_init(&rx);
    for (uint32_t i = 0U; i < 3U; i++) {
        cornice_estop(ids[i], 7U, buf);
        verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_ESTOP, "stop accettato");
        verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_ESTOP, "stop ripetuto con la stessa sequenza");
    }
    cornice_estop(0x12U, 3U, buf);
    verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_ESTOP, "stop con sequenza vecchia");

    /* CRC del messaggio errato, CRC della cornice giusto */
    buf[5] ^= 0x01U;
    buf[13] = rover_crc8(&buf[2], 11U);
    verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_SCARTATO, "stop con CRC del messaggio errato");
    verifica((rx.stat.estop == 7U) && (rx.stat.err_crc == 1U), "contatori dello stop");

    buf[13] ^= 0x01U;
    verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_SCARTATO, "stop con CRC della cornice errato");
    verifica((rx.stat.estop == 7U) && (rx.stat.err_crc == 2U), "contatore del CRC della cornice");
}

static void prova_disturbi(void)
{
    g0_link_rx_t rx;
    g0_link_cmd_t cmd = {0};
    uint8_t buf[ROVER_UART_FRAME_LEN];
    uint32_t accettati = 0U;

    /* Un bit alla volta in ogni punto della cornice: mai accettata */
    for (uint32_t bit = 0U; bit < (8U * ROVER_UART_FRAME_LEN); bit++) {
        g0_link_rx_init(&rx);
        cornice_cmd((uint16_t)ROVER_CMD_H7_FRAME_ID, 77, 5, 0U, 1U, buf);
        buf[bit / 8U] ^= (uint8_t)(1U << (bit % 8U));
        for (uint32_t i = 0U; i < ROVER_UART_FRAME_LEN; i++) {
            g0_link_esito_t e = g0_link_rx_byte(&rx, buf[i], s_ora_ms, &cmd);
            if ((e == G0_LINK_RX_COMANDO) || (e == G0_LINK_RX_ESTOP)) {
                accettati++;
            }
        }
    }
    verifica(accettati == 0U, "bit invertito");

    /* Byte estranei prima della cornice, poi cornice troncata e parser riportato all'inizio */
    g0_link_rx_init(&rx);
    (void)g0_link_rx_byte(&rx, 0x00U, s_ora_ms, &cmd);
    (void)g0_link_rx_byte(&rx, 0xFFU, s_ora_ms, &cmd);
    cornice_cmd((uint16_t)ROVER_CMD_H7_FRAME_ID, 1, 2, 0U, 1U, buf);
    verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_COMANDO, "cornice dopo byte estranei");
    for (uint32_t i = 0U; i < 6U; i++) {
        (void)g0_link_rx_byte(&rx, buf[i], s_ora_ms, &cmd);
    }
    g0_link_rx_riparti(&rx);
    cornice_cmd((uint16_t)ROVER_CMD_H7_FRAME_ID, 3, 4, 0U, 2U, buf);
    verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_COMANDO, "cornice dopo una troncata");

    /* ID della telemetria: non è per il G0 */
    g0_link_tx_t tx = {0};
    (void)g0_link_tx_ruote(&tx, 0, 0, 0U, 0U, buf);
    verifica(manda(&rx, buf, &cmd) == G0_LINK_RX_SCARTATO, "ID non previsto");
    verifica(rx.stat.err_id == 1U, "contatore degli ID");
    verifica(g0_link_rx_byte(NULL, 0U, s_ora_ms, &cmd) == G0_LINK_RX_NIENTE, "contesto nullo");
    verifica(g0_link_rx_byte(&rx, 0U, s_ora_ms, NULL) == G0_LINK_RX_NIENTE, "comando nullo");
}

/* Telemetria letta dal modulo di ricezione dell'ESP32 */
static bool ricevi_esp(bridge_uart_link_t *esp, const uint8_t buf[ROVER_UART_FRAME_LEN], rover_can_frame_t *f)
{
    bridge_uart_rx_status_t st = BRIDGE_UART_RX_PENDING;

    for (uint32_t i = 0U; i < ROVER_UART_FRAME_LEN; i++) {
        st = bridge_uart_link_feed_byte(esp, buf[i], 0U, f);
    }
    return (st == BRIDGE_UART_RX_FRAME_OK);
}

static void prova_telemetria(void)
{
    bridge_uart_link_t esp;
    rover_can_frame_t f = {0};
    g0_link_tx_t tx = {0};
    uint8_t buf[ROVER_UART_FRAME_LEN];

    bridge_uart_link_init(&esp, BRIDGE_UART_MODE_NORMAL);
    for (uint32_t k = 0U; k < 300U; k++) {
        struct rover_g0_wheel_state_t r;
        struct rover_g0_imu_diag_t m;
        struct rover_g0_odometry_t o;
        int16_t x = (int16_t)k;

        verifica(g0_link_tx_ruote(&tx, x, (int16_t)(-x), ROVER_G0_STATUS_READY, ROVER_G0_FAULT_IMU, buf) &&
                 ricevi_esp(&esp, buf, &f), "0x40 ricevuto dall'ESP32");
        (void)rover_g0_wheel_state_unpack(&r, f.data, ROVER_CAN_DLC);
        verifica((f.id == 0x40U) && (r.v_right_mms == x) && (r.v_left_mms == -x) &&
                 (r.g0_status_flags == ROVER_G0_STATUS_READY) &&
                 (r.g0_fault_flags == ROVER_G0_FAULT_IMU), "0x40: valori");

        verifica(g0_link_tx_imu(&tx, (int16_t)(-x), x, 6000U, buf) &&
                 ricevi_esp(&esp, buf, &f), "0x41 ricevuto dall'ESP32");
        (void)rover_g0_imu_diag_unpack(&m, f.data, ROVER_CAN_DLC);
        verifica((f.id == 0x41U) && (m.g0_accel_x_mg == -x) && (m.g0_yaw_rate_mrads == x) &&
                 (m.g0_rail_mv == 6000U), "0x41: valori");

        verifica(g0_link_tx_odo(&tx, x, (int16_t)(2 * x), -3142, buf) &&
                 ricevi_esp(&esp, buf, &f), "0x50 ricevuto dall'ESP32");
        (void)rover_g0_odometry_unpack(&o, f.data, ROVER_CAN_DLC);
        verifica((f.id == 0x50U) && (o.odom_x_mm == x) && (o.odom_y_mm == (2 * x)) &&
                 (o.odom_theta_mrad == -3142), "0x50: valori");
    }
    verifica(esp.stats.rx_frames_ok == 900U, "tutte le cornici accettate");
    verifica(!g0_link_tx_ruote(NULL, 0, 0, 0U, 0U, buf), "trasmissione con contesto nullo");
}

static void prova_sat16(void)
{
    verifica(g0_link_sat16(1.5F, 1000) == 2, "arrotondamento positivo");
    verifica(g0_link_sat16(-1.5F, 1000) == -2, "arrotondamento negativo");
    verifica(g0_link_sat16(0.4F, 1000) == 0, "arrotondamento a zero");
    verifica(g0_link_sat16(1.0e9F, 1000) == 1000, "limite positivo");
    verifica(g0_link_sat16(-1.0e9F, INT16_MAX) == -INT16_MAX, "limite negativo");
    verifica(g0_link_sat16(NAN, 1000) == 0, "NaN");
}

int main(void)
{
    prova_comandi();
    prova_sequenze();
    prova_estop();
    prova_disturbi();
    prova_telemetria();
    prova_sat16();
    (void)printf("[G0 UART] %u/%u PASS\n", (unsigned int)(s_tot - s_ko), (unsigned int)s_tot);
    return (s_ko == 0U) ? 0 : 1;
}
