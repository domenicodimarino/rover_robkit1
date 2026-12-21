/**
 * @file g0_uart_link.h
 * @brief Collegamento UART del G0 con l'ESP32: validazione dei comandi e cornici di telemetria.
 *
 * Logica pura, senza HAL né FreeRTOS. Le due direzioni hanno contesti separati,
 * perché ricezione e trasmissione girano in task diversi.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G0_UART_LINK_H
#define G0_UART_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "rover_msg.h"

/** @brief Comandi di guida ricevuti: CMD_H7 (0x20) e CMD_G4 (0x21), una sequenza ciascuno. */
#define G0_LINK_N_CMD              (2U)

/** @brief Sequenze vecchie di fila sullo stesso ID dopo le quali si riparte dalla nuova. */
#define G0_LINK_MAX_SEQ_OLD        (3U)

/** @brief Esito di un byte ricevuto. */
typedef enum {
    G0_LINK_RX_NIENTE   = 0, /**< Cornice non ancora completa. */
    G0_LINK_RX_COMANDO  = 1, /**< Nuovo comando di guida valido. */
    G0_LINK_RX_ESTOP    = 2, /**< Stop di emergenza (0x10, 0x11, 0x12). */
    G0_LINK_RX_SCARTATO = 3  /**< Cornice completa ma non valida. */
} g0_link_esito_t;

/** @brief Comando di guida. */
typedef struct {
    uint16_t id;
    int16_t  v_mms;
    int16_t  omega_mrads;
    uint8_t  brake_mode;
    uint8_t  op_mode;
} g0_link_cmd_t;

/** @brief Contatori della ricezione. */
typedef struct {
    uint32_t comandi;
    uint32_t estop;
    uint32_t err_crc;    /**< CRC della cornice o del messaggio, DLC diverso da 8. */
    uint32_t err_id;
    uint32_t err_seq;
    uint32_t err_valore; /**< Segnali fuori dai limiti di rover.dbc. */
    uint32_t risincr;    /**< Sequenze riprese dopo G0_LINK_MAX_SEQ_OLD cornici vecchie. */
} g0_link_stat_t;

/** @brief Contesto di ricezione. */
typedef struct {
    rover_uart_parser_t parser;
    rover_seq_rx_t      seq[G0_LINK_N_CMD];
    uint8_t             vecchie[G0_LINK_N_CMD];
    uint32_t            ultima_ms[G0_LINK_N_CMD]; /**< Ultima cornice integra, anche ripetuta o vecchia. */
    g0_link_stat_t      stat;
} g0_link_rx_t;

/** @brief Contatori di sequenza in trasmissione, uno per messaggio. */
typedef struct {
    uint8_t seq_ruote;
    uint8_t seq_imu;
    uint8_t seq_odo;
} g0_link_tx_t;

/**
 * @brief Azzera parser, sequenze e contatori.
 * @param rx Contesto di ricezione.
 */
void g0_link_rx_init(g0_link_rx_t *rx);

/**
 * @brief Scarta la cornice in corso, dopo un errore della periferica.
 * @param rx Contesto di ricezione.
 */
void g0_link_rx_riparti(g0_link_rx_t *rx);

/**
 * @brief Elabora un byte ricevuto. Lo stop di emergenza si accetta con il solo controllo del CRC.
 *
 * La sequenza di un comando riparte da capo dopo ROVER_TIMEOUT_G0_CMD_MS senza cornici integre
 * con quell'ID: chi lo manda può essersi riavviato. Una cornice ripetuta non conta come silenzio,
 * altrimenti un comando congelato tornerebbe valido a ogni scadenza.
 * @param rx     Contesto di ricezione.
 * @param byte   Byte ricevuto.
 * @param ora_ms Tempo corrente [ms].
 * @param cmd    Comando, scritto solo con esito G0_LINK_RX_COMANDO.
 * @return Esito del byte.
 */
g0_link_esito_t g0_link_rx_byte(g0_link_rx_t *rx, uint8_t byte, uint32_t ora_ms, g0_link_cmd_t *cmd);

/**
 * @brief Arrotonda all'intero più vicino e limita a [-limite, limite].
 * @param x      Valore, già nell'unità del messaggio.
 * @param limite Limite positivo.
 * @return Valore intero; 0 se x non è un numero.
 */
int16_t g0_link_sat16(float x, int16_t limite);

/**
 * @brief Cornice di G0_WHEEL_STATE (0x40).
 * @param tx       Contesto di trasmissione.
 * @param v_r_mms  Velocità della ruota destra [mm/s].
 * @param v_l_mms  Velocità della ruota sinistra [mm/s].
 * @param stato    Bit ROVER_G0_STATUS_*.
 * @param guasti   Bit ROVER_G0_FAULT_*.
 * @param buf      Cornice da trasmettere.
 * @return true se la cornice è pronta.
 */
bool g0_link_tx_ruote(g0_link_tx_t *tx, int16_t v_r_mms, int16_t v_l_mms, uint8_t stato,
                      uint8_t guasti, uint8_t buf[ROVER_UART_FRAME_LEN]);

/**
 * @brief Cornice di G0_IMU_DIAG (0x41).
 * @param tx         Contesto di trasmissione.
 * @param acc_mg     Accelerazione longitudinale [mg], positiva in avanti.
 * @param yaw_mrads  Velocità di imbardata [mrad/s], positiva verso sinistra.
 * @param rail_mv    Tensione del rail dei motori [mV].
 * @param buf        Cornice da trasmettere.
 * @return true se la cornice è pronta.
 */
bool g0_link_tx_imu(g0_link_tx_t *tx, int16_t acc_mg, int16_t yaw_mrads, uint16_t rail_mv,
                    uint8_t buf[ROVER_UART_FRAME_LEN]);

/**
 * @brief Cornice di G0_ODOMETRY (0x50).
 * @param tx          Contesto di trasmissione.
 * @param x_mm        Posizione x [mm].
 * @param y_mm        Posizione y [mm].
 * @param theta_mrad  Orientamento [mrad].
 * @param buf         Cornice da trasmettere.
 * @return true se la cornice è pronta.
 */
bool g0_link_tx_odo(g0_link_tx_t *tx, int16_t x_mm, int16_t y_mm, int16_t theta_mrad,
                    uint8_t buf[ROVER_UART_FRAME_LEN]);

#endif /* G0_UART_LINK_H */
