/**
 * @file    g4_can_link.h
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Logica pura del link CAN lato STM32G4 (filtro ID, pacing 4 ms, seq/CRC-8, heartbeat H7).
 *
 * Modulo privo di dipendenze HAL o FreeRTOS: testabile direttamente su host PC
 * e riutilizzato dal driver hardware g4_can.c su FDCAN1.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G4_CAN_LINK_H
#define G4_CAN_LINK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "rover.h"
#include "rover_msg.h"
#include "rover_params.h"

/** @brief Numero totale di canali CAN definiti in rover.dbc tracciati da G4. */
#define G4_CAN_MAX_CHANNELS       (19U)

/** @brief Intervallo minimo di pacing TX sul bus CAN [ms] (protegge RXB0/RXB1 MCP2515 H7). */
#define G4_CAN_PACING_MS          (ROVER_CAN_PACING_MS)

/** @brief Modalita operativa del link CAN su STM32G4. */
typedef enum {
    G4_CAN_MODE_NORMAL   = 0, /**< Modalita nominale sul bus CAN 500 kbit/s del rover. */
    G4_CAN_MODE_LOOPBACK = 1  /**< Modalita self-test loopback interno FDCAN1: tutti gli ID ammessi. */
} g4_can_mode_t;

/** @brief Esito della preparazione/controllo TX di un frame CAN da G4. */
typedef enum {
    G4_CAN_TX_OK          = 0, /**< Frame autorizzato e pronto per la trasmissione immediata. */
    G4_CAN_TX_PACING_WAIT = 1, /**< Trasmissione rinviata per rispettare il pacing minimo 4 ms. */
    G4_CAN_TX_ERR_NULL    = 2, /**< Puntatore nullo in ingresso. */
    G4_CAN_TX_ERR_LEN     = 3, /**< DLC diverso da ROVER_CAN_DLC (8 byte). */
    G4_CAN_TX_ERR_ID      = 4  /**< ID CAN non autorizzato in TX per G4 nella modalita corrente. */
} g4_can_tx_status_t;

/** @brief Esito della validazione di un frame CAN ricevuto da G4. */
typedef enum {
    G4_CAN_RX_OK          = 0, /**< Frame valido per G4 (DLC, ID, CRC-8 e seq OK). */
    G4_CAN_RX_ERR_NULL    = 1, /**< Puntatore nullo in ingresso. */
    G4_CAN_RX_ERR_LEN     = 2, /**< DLC diverso da ROVER_CAN_DLC (8 byte). */
    G4_CAN_RX_ERR_ID      = 3, /**< ID CAN sconosciuto o non ammesso in RX per G4. */
    G4_CAN_RX_ERR_CRC     = 4, /**< Verifica CRC-8 (Byte 7) fallita. */
    G4_CAN_RX_ERR_SEQ_DUP = 5, /**< Sequence counter duplicato rispetto all'ultimo valido. */
    G4_CAN_RX_ERR_SEQ_OLD = 6  /**< Sequence counter vecchio o fuori ordine. */
} g4_can_rx_status_t;

/** @brief Statistiche diagnostiche e stato heartbeat del bus CAN lato STM32G4. */
typedef struct {
    uint32_t tx_frames;          /**< Frame trasmessi con successo sul bus CAN. */
    uint32_t tx_pacing_deferred; /**< Richieste TX rinviate per pacing 4 ms. */
    uint32_t tx_err_invalid;     /**< Richieste TX scartate (NULL, DLC != 8 o ID non permesso). */
    uint32_t rx_frames_ok;       /**< Frame RX validati con successo (CRC-8 + seq OK). */
    uint32_t rx_err_len;         /**< Frame RX scartati per DLC != 8. */
    uint32_t rx_err_id;          /**< Frame RX scartati per ID sconosciuto o non ammesso. */
    uint32_t rx_err_crc;         /**< Frame RX scartati per errore CRC-8. */
    uint32_t rx_err_seq_dup;     /**< Frame RX scartati per sequence counter duplicato. */
    uint32_t rx_err_seq_old;     /**< Frame RX scartati per sequence counter vecchio. */
    uint32_t rx_queue_dropped;   /**< Frame persi per coda RX piena (aggiornato dal driver HAL). */
    uint32_t bus_off_count;      /**< Numero di eventi bus-off rilevati su FDCAN1. */
    uint32_t last_h7_rx_ms;      /**< Timestamp ultimo frame valido ricevuto da H7 [ms]. */
    uint32_t last_esp32_rx_ms;   /**< Timestamp ultimo frame valido ricevuto da ESP32/G0 [ms]. */
    bool     has_h7_rx;          /**< True dopo il primo frame valido da H7. */
    bool     has_esp32_rx;       /**< True dopo il primo frame valido da ESP32/G0. */
} g4_can_stats_t;

/** @brief Contesto completo (privo di dipendenze OS/HW) del link CAN STM32G4. */
typedef struct {
    g4_can_mode_t  mode;                           /**< Modalita operativa corrente. */
    rover_seq_rx_t seq_rx[G4_CAN_MAX_CHANNELS];    /**< Contatori seq RX indipendenti per ID. */
    uint8_t        seq_tx[G4_CAN_MAX_CHANNELS];    /**< Contatori seq TX indipendenti per ID. */
    uint32_t       last_tx_ms;                     /**< Timestamp ultima TX accettata [ms]. */
    bool           has_tx;                         /**< True dopo almeno una TX registrata. */
    g4_can_stats_t stats;                          /**< Contatori diagnostici e heartbeat. */
} g4_can_link_t;

/**
 * @brief Inizializza il contesto CAN G4, i contatori seq RX/TX e le statistiche.
 * @param ctx  Puntatore al contesto da inizializzare.
 * @param mode Modalita operativa (NORMAL o LOOPBACK).
 */
void g4_can_link_init(g4_can_link_t *ctx, g4_can_mode_t mode);

/**
 * @brief Verifica se un ID CAN e autorizzato in trasmissione da STM32G4.
 * @param mode     Modalita operativa del link.
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return true se l'ID e ammesso in TX, false altrimenti.
 */
bool g4_can_link_is_tx_allowed(g4_can_mode_t mode, uint16_t frame_id);

/**
 * @brief Verifica se un ID CAN e autorizzato in ricezione su STM32G4.
 * @param mode     Modalita operativa del link.
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return true se l'ID e ammesso in RX, false altrimenti.
 */
bool g4_can_link_is_rx_allowed(g4_can_mode_t mode, uint16_t frame_id);

/**
 * @brief Verifica se un ID CAN ha priorita di emergenza con bypass del pacing 4 ms.
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return true per frame E-Stop (0x10, 0x11, 0x12), false altrimenti.
 */
bool g4_can_link_is_priority_bypass(uint16_t frame_id);

/**
 * @brief Finalizza payload (seq + CRC-8) su un frame TX usando il contatore seq interno dell'ID.
 * @param ctx   Puntatore al contesto link CAN.
 * @param frame Frame CAN sorgente con id, dlc=8 e Byte 0..5 gia impacchettati.
 * @return ROVER_MSG_OK se finalizzato, ROVER_MSG_ERR_NULL o ROVER_MSG_ERR_LEN altrimenti.
 */
rover_msg_status_t g4_can_link_finalize_tx(g4_can_link_t *ctx, rover_can_frame_t *frame);

/**
 * @brief Valida un frame in trasmissione rispetto a DLC, ID permesso e pacing 4 ms.
 * @param ctx    Puntatore al contesto link CAN.
 * @param frame  Frame CAN pronto per la trasmissione.
 * @param now_ms Timestamp corrente in millisecondi.
 * @return G4_CAN_TX_OK se autorizzato all'invio immediato, altrimenti attesa o errore.
 */
g4_can_tx_status_t g4_can_link_prepare_tx(g4_can_link_t *ctx,
                                          const rover_can_frame_t *frame,
                                          uint32_t now_ms);

/**
 * @brief Registra l'avvenuta accettazione di una TX da parte di FDCAN1 aggiornando il pacing.
 * @param ctx    Puntatore al contesto link CAN.
 * @param now_ms Timestamp corrente in millisecondi.
 */
void g4_can_link_record_tx(g4_can_link_t *ctx, uint32_t now_ms);

/**
 * @brief Valida un frame CAN ricevuto (DLC, filtro ID, CRC-8, seq) e aggiorna l'heartbeat.
 * @param ctx    Puntatore al contesto link CAN.
 * @param frame  Frame CAN ricevuto dal bus.
 * @param now_ms Timestamp corrente in millisecondi.
 * @return Esito dettagliato della validazione RX.
 */
g4_can_rx_status_t g4_can_link_process_rx(g4_can_link_t *ctx,
                                          const rover_can_frame_t *frame,
                                          uint32_t now_ms);

/**
 * @brief Verifica se una board remota (H7 o ESP32) risulta attiva rispetto al timeout dato.
 * @param ctx        Puntatore al contesto link CAN.
 * @param board      Identificativo board da controllare (ROVER_BOARD_H7 o ROVER_BOARD_ESP32).
 * @param now_ms     Timestamp corrente in millisecondi.
 * @param timeout_ms Timeout massimo di silenzio ammesso [ms].
 * @return true se e stato ricevuto un frame valido entro timeout_ms, false altrimenti.
 */
bool g4_can_link_is_board_alive(const g4_can_link_t *ctx,
                                rover_board_id_t board,
                                uint32_t now_ms,
                                uint32_t timeout_ms);

/**
 * @brief Copia in sicurezza le statistiche correnti del link CAN.
 * @param ctx       Puntatore al contesto link CAN.
 * @param out_stats Struttura statistiche di destinazione.
 */
void g4_can_link_get_stats(const g4_can_link_t *ctx, g4_can_stats_t *out_stats);

/**
 * @brief Azzera contatori diagnostici, heartbeat e pacing preservando la modalita corrente.
 * @param ctx Puntatore al contesto link CAN.
 */
void g4_can_link_reset_stats(g4_can_link_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* G4_CAN_LINK_H */
