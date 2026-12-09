/**
 * @file rover_msg.h
 * @brief Wrapper comune per sequence counter, CRC-8 e cornice UART dei frame CAN.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef ROVER_MSG_H
#define ROVER_MSG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "rover_params.h"

/** @brief Codici di esito per validazione e codifica dei messaggi. */
typedef enum {
    ROVER_MSG_OK          = 0,
    ROVER_MSG_ERR_NULL    = 1,
    ROVER_MSG_ERR_LEN     = 2,
    ROVER_MSG_ERR_CRC     = 3,
    ROVER_MSG_ERR_SEQ_DUP = 4,
    ROVER_MSG_ERR_SEQ_OLD = 5
} rover_msg_status_t;

/** @brief Stato del contatore di sequenza in ricezione per un canale/ID CAN. */
typedef struct {
    uint8_t last_seq;
    bool    initialized;
} rover_seq_rx_t;

/** @brief Frame CAN generico condiviso tra bus CAN e cornice UART. */
typedef struct {
    uint16_t id;
    uint8_t  dlc;
    uint8_t  data[ROVER_CAN_DLC];
} rover_can_frame_t;

/** @brief Stato del parser byte-per-byte per la cornice UART da 14 byte. */
typedef struct {
    uint8_t state;
    uint8_t pos;
    uint8_t buf[ROVER_UART_FRAME_LEN];
} rover_uart_parser_t;

/**
 * @brief Calcola il CRC-8 (polinomio 0x07, init 0x00) su un buffer di byte.
 * @param data Puntatore ai dati in ingresso (se NULL restituisce ROVER_CRC8_INIT).
 * @param len  Numero di byte da elaborare.
 * @return Valore CRC-8 calcolato.
 */
uint8_t rover_crc8(const uint8_t *data, size_t len);

/**
 * @brief Inizializza lo stato del contatore di sequenza in ricezione.
 * @param ctx Puntatore al contesto RX da azzerare.
 */
void rover_seq_rx_init(rover_seq_rx_t *ctx);

/**
 * @brief Completa un payload CAN da 8 byte scrivendo seq (Byte 6) e CRC-8 (Byte 7).
 * @param data   Buffer da 8 byte gia popolato con il payload nei Byte 0..5.
 * @param tx_seq Puntatore al contatore di sequenza TX (incrementato automaticamente).
 * @return ROVER_MSG_OK oppure ROVER_MSG_ERR_NULL.
 */
rover_msg_status_t rover_msg_tx_finalize(uint8_t data[ROVER_CAN_DLC],
                                         uint8_t *tx_seq);

/**
 * @brief Verifica CRC-8 e numero di sequenza di un payload CAN da 8 byte ricevuto.
 * @param data   Buffer da 8 byte ricevuto.
 * @param rx_ctx Contesto RX del canale/ID (aggiornato solo se il frame e valido).
 * @return ROVER_MSG_OK se valido, altrimenti codice di errore specifico.
 */
rover_msg_status_t rover_msg_rx_validate(const uint8_t data[ROVER_CAN_DLC],
                                         rover_seq_rx_t *rx_ctx);

/**
 * @brief Codifica un frame CAN nella cornice UART da 14 byte con SOF e CRC-8.
 * @param frame   Frame CAN sorgente (dlc deve essere pari a ROVER_CAN_DLC).
 * @param out_buf Buffer di uscita da ROVER_UART_FRAME_LEN (14) byte.
 * @return ROVER_MSG_OK, ROVER_MSG_ERR_NULL oppure ROVER_MSG_ERR_LEN.
 */
rover_msg_status_t rover_uart_encode(const rover_can_frame_t *frame,
                                     uint8_t out_buf[ROVER_UART_FRAME_LEN]);

/**
 * @brief Inizializza (o resetta) il parser byte-per-byte della cornice UART.
 * @param parser Puntatore allo stato del parser UART.
 */
void rover_uart_parser_init(rover_uart_parser_t *parser);

/**
 * @brief Alimenta il parser UART con un singolo byte ricevuto dalla seriale.
 * @param parser    Stato del parser UART.
 * @param byte      Byte appena ricevuto.
 * @param out_frame Frame CAN decodificato (valido solo se la funzione ritorna true).
 * @return true se e stata completata una cornice UART valida con CRC corretto, false altrimenti.
 */
bool rover_uart_parser_feed(rover_uart_parser_t *parser,
                            uint8_t byte,
                            rover_can_frame_t *out_frame);

#endif /* ROVER_MSG_H */
