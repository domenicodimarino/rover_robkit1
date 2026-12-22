/**
 * @file g0_uart_link.c
 * @brief Collegamento UART del G0 con l'ESP32: validazione dei comandi e cornici di telemetria.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g0_uart_link.h"

#include <stddef.h>

#include "rover.h"

/**
 * @brief Estrae il comando di guida e controlla i limiti dei segnali.
 * @param f   Frame con CRC e sequenza già controllati.
 * @param cmd Comando estratto.
 * @return true se tutti i segnali sono nei limiti di rover.dbc.
 */
static bool g0_link_leggi_cmd(const rover_can_frame_t *f, g0_link_cmd_t *cmd)
{
    bool ok = false;

    cmd->id = f->id;
    if (f->id == (uint16_t)ROVER_CMD_H7_FRAME_ID) {
        struct rover_cmd_h7_t m;

        if (rover_cmd_h7_unpack(&m, f->data, ROVER_CAN_DLC) == 0) {
            ok = rover_cmd_h7_v_cmd_mms_is_in_range(m.v_cmd_mms) &&
                 rover_cmd_h7_omega_cmd_mrads_is_in_range(m.omega_cmd_mrads);
            cmd->v_mms = m.v_cmd_mms;
            cmd->omega_mrads = m.omega_cmd_mrads;
            cmd->brake_mode = m.brake_mode;
            cmd->op_mode = m.op_mode;
        }
    } else {
        struct rover_cmd_g4_t m;

        if (rover_cmd_g4_unpack(&m, f->data, ROVER_CAN_DLC) == 0) {
            ok = rover_cmd_g4_v_cmd_mms_is_in_range(m.v_cmd_mms) &&
                 rover_cmd_g4_omega_cmd_mrads_is_in_range(m.omega_cmd_mrads);
            cmd->v_mms = m.v_cmd_mms;
            cmd->omega_mrads = m.omega_cmd_mrads;
            cmd->brake_mode = m.brake_mode;
            cmd->op_mode = m.op_mode;
        }
    }

    return ok && (cmd->brake_mode <= (uint8_t)ROVER_BRAKE_EMERGENCY) &&
           (cmd->op_mode <= (uint8_t)ROVER_MODE_STOP);
}

/**
 * @brief Azzera la sequenza di un comando.
 * @param rx Contesto di ricezione.
 * @param i  Indice della sequenza.
 */
static void g0_link_azzera_seq(g0_link_rx_t *rx, uint8_t i)
{
    rover_seq_rx_init(&rx->seq[i]);
    rx->vecchie[i] = 0U;
}

/**
 * @brief Controlla CRC e sequenza di un comando; dopo un riavvio veloce di chi lo manda la
 *        sequenza riparte da capo e, dopo G0_LINK_MAX_SEQ_OLD cornici vecchie, si accetta.
 * @param rx Contesto di ricezione.
 * @param f  Frame ricevuto.
 * @param i  Indice della sequenza (0 = CMD_H7, 1 = CMD_G4).
 * @param ora_ms Tempo corrente [ms].
 * @return ROVER_MSG_OK se il comando è nuovo e integro.
 */
static rover_msg_status_t g0_link_controlla(g0_link_rx_t *rx, const rover_can_frame_t *f, uint8_t i,
                                            uint32_t ora_ms)
{
    rover_msg_status_t st;

    if ((uint32_t)(ora_ms - rx->ultima_ms[i]) >= ROVER_TIMEOUT_G0_CMD_MS) {
        g0_link_azzera_seq(rx, i);
    }
    st = rover_msg_rx_validate(f->data, &rx->seq[i]);
    if (st != ROVER_MSG_ERR_CRC) {
        rx->ultima_ms[i] = ora_ms;
    }

    if (st == ROVER_MSG_ERR_SEQ_OLD) {
        rx->vecchie[i]++;
        if (rx->vecchie[i] >= G0_LINK_MAX_SEQ_OLD) {
            rover_seq_rx_init(&rx->seq[i]);
            st = rover_msg_rx_validate(f->data, &rx->seq[i]);
            rx->stat.risincr++;
        }
    }
    if (st == ROVER_MSG_OK) {
        rx->vecchie[i] = 0U;
    }

    return st;
}

/**
 * @brief Smista una cornice integra in base all'ID.
 * @param rx  Contesto di ricezione.
 * @param f   Frame ricevuto.
 * @param ora_ms Tempo corrente [ms].
 * @param cmd Comando, scritto solo se valido.
 * @return Esito della cornice.
 */
static g0_link_esito_t g0_link_frame(g0_link_rx_t *rx, const rover_can_frame_t *f, uint32_t ora_ms,
                                     g0_link_cmd_t *cmd)
{
    g0_link_esito_t esito = G0_LINK_RX_SCARTATO;

    switch (f->id) {
        case (uint16_t)ROVER_ESTOP_H7_FRAME_ID:
        case (uint16_t)ROVER_ESTOP_G4_FRAME_ID:
        case (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID:
            if (rover_crc8(f->data, ROVER_MSG_CRC_INDEX) == f->data[ROVER_MSG_CRC_INDEX]) {
                rx->stat.estop++;
                esito = G0_LINK_RX_ESTOP;
            } else {
                rx->stat.err_crc++;
            }
            break;
        case (uint16_t)ROVER_CMD_H7_FRAME_ID:
        case (uint16_t)ROVER_CMD_G4_FRAME_ID: {
            uint8_t i = (uint8_t)((f->id == (uint16_t)ROVER_CMD_H7_FRAME_ID) ? 0U : 1U);
            rover_msg_status_t st = g0_link_controlla(rx, f, i, ora_ms);

            if (st == ROVER_MSG_OK) {
                g0_link_cmd_t nuovo = {0};

                if (g0_link_leggi_cmd(f, &nuovo)) {
                    *cmd = nuovo;
                    rx->stat.comandi++;
                    esito = G0_LINK_RX_COMANDO;
                } else {
                    rx->stat.err_valore++;
                }
            } else if (st == ROVER_MSG_ERR_CRC) {
                rx->stat.err_crc++;
            } else {
                rx->stat.err_seq++;
            }
            break;
        }
        default:
            rx->stat.err_id++;
            break;
    }

    return esito;
}

void g0_link_rx_init(g0_link_rx_t *rx)
{
    if (rx != NULL) {
        const g0_link_stat_t zero = {0};

        rx->stat = zero;
        g0_link_rx_riparti(rx);
        for (uint8_t i = 0U; i < G0_LINK_N_CMD; i++) {
            g0_link_azzera_seq(rx, i);
            rx->ultima_ms[i] = 0U;
        }
    }
}

void g0_link_rx_riparti(g0_link_rx_t *rx)
{
    if (rx != NULL) {
        rover_uart_parser_init(&rx->parser);
    }
}

g0_link_esito_t g0_link_rx_byte(g0_link_rx_t *rx, uint8_t byte, uint32_t ora_ms, g0_link_cmd_t *cmd)
{
    g0_link_esito_t esito = G0_LINK_RX_NIENTE;

    if ((rx != NULL) && (cmd != NULL)) {
        rover_can_frame_t f = {0};
        uint8_t pos = rx->parser.pos;

        if (rover_uart_parser_feed(&rx->parser, byte, &f)) {
            esito = g0_link_frame(rx, &f, ora_ms, cmd);
        } else if (pos == (uint8_t)(ROVER_UART_FRAME_LEN - 1U)) {
            rx->stat.err_crc++;
            esito = G0_LINK_RX_SCARTATO;
        } else {
            /* cornice in corso */
        }
    }

    return esito;
}

int16_t g0_link_sat16(float x, int16_t limite)
{
    float lim = (float)limite;
    int16_t y = 0;

    if ((x > -lim) && (x < lim)) {
        y = (int16_t)((x >= 0.0F) ? (x + 0.5F) : (x - 0.5F));
    } else if (x >= lim) {
        y = limite;
    } else if (x <= -lim) {
        y = (int16_t)(-limite);
    } else {
        /* non è un numero: resta 0 */
    }

    return y;
}

/**
 * @brief Aggiunge sequenza e CRC al messaggio e lo mette nella cornice UART.
 * @param f   Frame con il payload già scritto.
 * @param len Esito della codifica del payload.
 * @param seq Contatore di sequenza del messaggio.
 * @param buf Cornice da trasmettere.
 * @return true se la cornice è pronta.
 */
static bool g0_link_chiudi(rover_can_frame_t *f, int len, uint8_t *seq,
                           uint8_t buf[ROVER_UART_FRAME_LEN])
{
    bool ok = false;

    f->dlc = ROVER_CAN_DLC;
    if (len == (int)ROVER_CAN_DLC) {
        if (rover_msg_tx_finalize(f->data, seq) == ROVER_MSG_OK) {
            ok = (rover_uart_encode(f, buf) == ROVER_MSG_OK);
        }
    }

    return ok;
}

bool g0_link_tx_ruote(g0_link_tx_t *tx, int16_t v_r_mms, int16_t v_l_mms, uint8_t stato,
                      uint8_t guasti, uint8_t buf[ROVER_UART_FRAME_LEN])
{
    bool ok = false;

    if ((tx != NULL) && (buf != NULL)) {
        struct rover_g0_wheel_state_t m = {0};
        rover_can_frame_t f = {0};

        m.v_right_mms = v_r_mms;
        m.v_left_mms = v_l_mms;
        m.g0_status_flags = stato;
        m.g0_fault_flags = guasti;
        f.id = (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID;
        ok = g0_link_chiudi(&f, rover_g0_wheel_state_pack(f.data, &m, ROVER_CAN_DLC),
                            &tx->seq_ruote, buf);
    }

    return ok;
}

bool g0_link_tx_imu(g0_link_tx_t *tx, int16_t acc_mg, int16_t yaw_mrads, uint16_t rail_mv,
                    uint8_t buf[ROVER_UART_FRAME_LEN])
{
    bool ok = false;

    if ((tx != NULL) && (buf != NULL)) {
        struct rover_g0_imu_diag_t m = {0};
        rover_can_frame_t f = {0};

        m.g0_accel_x_mg = acc_mg;
        m.g0_yaw_rate_mrads = yaw_mrads;
        m.g0_rail_mv = rail_mv;
        f.id = (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID;
        ok = g0_link_chiudi(&f, rover_g0_imu_diag_pack(f.data, &m, ROVER_CAN_DLC),
                            &tx->seq_imu, buf);
    }

    return ok;
}

bool g0_link_tx_odo(g0_link_tx_t *tx, int16_t x_mm, int16_t y_mm, int16_t theta_mrad,
                    uint8_t buf[ROVER_UART_FRAME_LEN])
{
    bool ok = false;

    if ((tx != NULL) && (buf != NULL)) {
        struct rover_g0_odometry_t m = {0};
        rover_can_frame_t f = {0};

        m.odom_x_mm = x_mm;
        m.odom_y_mm = y_mm;
        m.odom_theta_mrad = theta_mrad;
        f.id = (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID;
        ok = g0_link_chiudi(&f, rover_g0_odometry_pack(f.data, &m, ROVER_CAN_DLC),
                            &tx->seq_odo, buf);
    }

    return ok;
}
