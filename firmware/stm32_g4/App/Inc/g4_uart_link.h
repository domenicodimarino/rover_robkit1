/**
 * @file    g4_uart_link.h
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Logica pura del link UART di riserva G4 <-> H7 (cornice 14 byte, seq/CRC, fallback CAN).
 *
 * Implementa la copia di riserva dei frame sensoriali e di sicurezza tra STM32G4 e STM32H7
 * (Spec. Sez. 4.7): se un frame CAN arriva corrotto o manca, G4 puo usare la copia ricevuta
 * su USART3; se la UART di riserva si guasta, il sistema continua regolarmente sul bus CAN.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G4_UART_LINK_H
#define G4_UART_LINK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "rover.h"
#include "rover_msg.h"
#include "rover_params.h"

/** @brief Numero di canali CAN scambiati tra G4 e H7 sulla UART di backup (6 TX + 7 RX). */
#define G4_UART_MAX_CHANNELS          (13U)

/** @brief Modalita operativa del link UART di riserva G4 <-> H7. */
typedef enum {
    G4_UART_MODE_NORMAL   = 0, /**< TX frame G4 (0x11,0x19,0x21,0x38,0x39,0x3B), RX frame H7 (0x10,0x18,0x20,0x30..0x33). */
    G4_UART_MODE_LOOPBACK = 1  /**< Loopback fisico (PC10 <-> PC11): tutti i 13 ID ammessi in TX e RX. */
} g4_uart_mode_t;

/** @brief Esito della elaborazione di un singolo byte ricevuto su USART3. */
typedef enum {
    G4_UART_RX_PENDING      = 0, /**< Cornice incompleta o attesa SOF 0xAA 0x55. */
    G4_UART_RX_FRAME_OK     = 1, /**< Frame completo valido (CRC UART, ID, CRC-8 e seq OK). */
    G4_UART_RX_ERR_UART_CRC = 2, /**< Cornice 14 byte con DLC != 8 o CRC-8 UART errato. */
    G4_UART_RX_ERR_ID       = 3, /**< ID CAN non ammesso in RX nella modalita corrente. */
    G4_UART_RX_ERR_MSG_CRC  = 4, /**< Payload CAN con CRC-8 interno (Byte 7) errato. */
    G4_UART_RX_ERR_SEQ_DUP  = 5, /**< Sequence counter duplicato. */
    G4_UART_RX_ERR_SEQ_OLD  = 6  /**< Sequence counter vecchio/fuori ordine. */
} g4_uart_rx_status_t;

/** @brief Sorgente selezionata dalla logica di ridondanza CAN + UART backup. */
typedef enum {
    G4_LINK_SRC_NONE        = 0, /**< Nessuna sorgente valida disponibile. */
    G4_LINK_SRC_CAN_PRIMARY = 1, /**< Utilizzato frame ricevuto sul bus CAN primario. */
    G4_LINK_SRC_UART_BACKUP = 2  /**< Utilizzata copia di riserva ricevuta su USART3. */
} g4_link_source_t;

/** @brief Statistiche diagnostiche e stato liveness della UART di riserva G4 <-> H7. */
typedef struct {
    uint32_t tx_frames;           /**< Frame codificati e inviati su USART3. */
    uint32_t tx_err_invalid;      /**< Richieste TX scartate (NULL, DLC != 8 o ID non permesso). */
    uint32_t rx_frames_ok;        /**< Frame RX validati con successo. */
    uint32_t rx_h7_sensor_ok;     /**< Frame sensoriali H7 (0x30..0x33) validi ricevuti. */
    uint32_t rx_err_uart_crc;     /**< Errori CRC/DLC cornice UART 14 byte. */
    uint32_t rx_err_id;           /**< Frame scartati per ID non permesso. */
    uint32_t rx_err_msg_crc;      /**< Frame scartati per CRC-8 payload interno errato. */
    uint32_t rx_err_seq_dup;      /**< Frame scartati per seq duplicato. */
    uint32_t rx_err_seq_old;      /**< Frame scartati per seq vecchio. */
    uint32_t rx_ring_dropped;     /**< Byte persi per overflow ring buffer ISR (aggiornato da HAL). */
    uint32_t rx_hw_errors;        /**< Errori hardware UART (ORE/FE/NE, aggiornato da HAL). */
    uint32_t fallback_used_count; /**< Volte in cui la copia UART ha sostituito un CAN assente/corrotto. */
    uint32_t last_rx_ok_ms;       /**< Timestamp ultimo frame valido ricevuto da H7 [ms]. */
    bool     has_rx_ok;           /**< True dopo almeno un frame valido ricevuto. */
} g4_uart_stats_t;

/** @brief Contesto completo (privo di dipendenze HAL/RTOS) del link UART di backup G4 <-> H7. */
typedef struct {
    g4_uart_mode_t      mode;                            /**< Modalita operativa corrente. */
    rover_uart_parser_t parser;                          /**< Parser FSM cornice UART 14 byte. */
    rover_seq_rx_t      seq_rx[G4_UART_MAX_CHANNELS];    /**< Contatori seq RX indipendenti per ID. */
    g4_uart_stats_t     stats;                           /**< Contatori diagnostici e liveness. */
} g4_uart_link_t;

/**
 * @brief Inizializza il contesto UART di backup, il parser, i contesti seq RX e le statistiche.
 * @param ctx  Puntatore al contesto da inizializzare.
 * @param mode Modalita operativa (NORMAL o LOOPBACK).
 */
void g4_uart_link_init(g4_uart_link_t *ctx, g4_uart_mode_t mode);

/**
 * @brief Verifica se un ID CAN e autorizzato in TX da G4 sulla UART di backup.
 * @param mode     Modalita operativa del link.
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return true se ammesso in TX, false altrimenti.
 */
bool g4_uart_link_is_tx_allowed(g4_uart_mode_t mode, uint16_t frame_id);

/**
 * @brief Verifica se un ID CAN e autorizzato in RX su G4 dalla UART di backup.
 * @param mode     Modalita operativa del link.
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return true se ammesso in RX, false altrimenti.
 */
bool g4_uart_link_is_rx_allowed(g4_uart_mode_t mode, uint16_t frame_id);

/**
 * @brief Valida e incapsula un frame CAN nella cornice UART da 14 byte senza alterarne seq/CRC.
 * @param ctx     Puntatore al contesto UART di backup.
 * @param frame   Frame CAN sorgente (DLC = 8, payload gia finalizzato).
 * @param out_buf Buffer uscita da ROVER_UART_FRAME_LEN (14) byte.
 * @return ROVER_MSG_OK se codificato, ROVER_MSG_ERR_NULL o ROVER_MSG_ERR_LEN altrimenti.
 */
rover_msg_status_t g4_uart_link_encode_tx(g4_uart_link_t *ctx,
                                          const rover_can_frame_t *frame,
                                          uint8_t out_buf[ROVER_UART_FRAME_LEN]);

/**
 * @brief Alimenta il parser UART con un byte ricevuto e valida l'eventuale frame completo.
 * @param ctx       Puntatore al contesto UART di backup.
 * @param byte      Byte appena letto da USART3.
 * @param now_ms    Timestamp corrente [ms].
 * @param out_frame Frame CAN estratto (valido se ritorna G4_UART_RX_FRAME_OK).
 * @return Stato di avanzamento o codice errore della ricezione.
 */
g4_uart_rx_status_t g4_uart_link_feed_byte(g4_uart_link_t *ctx,
                                           uint8_t byte,
                                           uint32_t now_ms,
                                           rover_can_frame_t *out_frame);

/**
 * @brief Verifica se la UART di riserva sta ricevendo regolarmente dati da H7 entro timeout_ms.
 * @param ctx        Puntatore al contesto UART di backup.
 * @param now_ms     Timestamp corrente [ms].
 * @param timeout_ms Timeout massimo di silenzio [ms].
 * @return true se e stato ricevuto un frame valido entro timeout_ms, false altrimenti.
 */
bool g4_uart_link_is_h7_alive(const g4_uart_link_t *ctx,
                              uint32_t now_ms,
                              uint32_t timeout_ms);

/**
 * @brief Seleziona la sorgente migliore tra CAN primario e copia UART di riserva (Spec. Sez. 4.7).
 * @param ctx        Puntatore al contesto UART (aggiorna fallback_used_count se usa UART).
 * @param can_valid  True se il frame primario su bus CAN e stato ricevuto integro e fresco.
 * @param uart_valid True se la copia su UART backup e valida e fresca.
 * @return G4_LINK_SRC_CAN_PRIMARY, G4_LINK_SRC_UART_BACKUP oppure G4_LINK_SRC_NONE.
 */
g4_link_source_t g4_uart_link_select_source(g4_uart_link_t *ctx,
                                            bool can_valid,
                                            bool uart_valid);

/**
 * @brief Copia in sicurezza le statistiche correnti del link UART di backup.
 * @param ctx       Puntatore al contesto UART di backup.
 * @param out_stats Struttura di destinazione.
 */
void g4_uart_link_get_stats(const g4_uart_link_t *ctx, g4_uart_stats_t *out_stats);

/**
 * @brief Azzera i contatori diagnostici preservando la modalita corrente.
 * @param ctx Puntatore al contesto UART di backup.
 */
void g4_uart_link_reset_stats(g4_uart_link_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* G4_UART_LINK_H */
