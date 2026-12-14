/**
 * @file bridge_can_link.h
 * @brief Logica pura di filtro ID, pacing TX 4 ms, validazione seq/CRC e heartbeat CAN ESP32.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef BRIDGE_CAN_LINK_H
#define BRIDGE_CAN_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "rover.h"
#include "rover_msg.h"
#include "rover_params.h"

/** @brief Numero di canali CAN rilevanti per ESP32 (0x10..0x12, 0x18..0x19, 0x20..0x21, 0x3A, 0x40..0x41, 0x50, 0x58). */
#define BRIDGE_CAN_MAX_CHANNELS        (12U)

/** @brief ID CAN del messaggio joystick (0x3A, compatibile pre/post migrazione ESP32_JOYSTICK). */
#define BRIDGE_CAN_JOYSTICK_FRAME_ID   (0x3AU)

/** @brief Intervallo minimo di pacing TX sul bus CAN per proteggere RXB0/RXB1 di H7 [ms]. */
#define BRIDGE_CAN_PACING_MS           (ROVER_CAN_PACING_MS)

/** @brief Modalita operativa del driver CAN ESP32. */
typedef enum {
    BRIDGE_CAN_MODE_NORMAL   = 0, /**< Modalita nominale sul bus rover (500 kbit/s). */
    BRIDGE_CAN_MODE_LOOPBACK = 1  /**< Modalita self-test loopback: tutti i 12 ID ammessi in TX/RX. */
} bridge_can_mode_t;

/** @brief Esito della validazione di un frame CAN ricevuto. */
typedef enum {
    BRIDGE_CAN_RX_OK          = 0, /**< Frame valido per ESP32 (DLC, ID, CRC-8 e seq OK). */
    BRIDGE_CAN_RX_IGNORED     = 1, /**< Frame rover.dbc di altri nodi (H7 <-> G4) ignorato senza errore. */
    BRIDGE_CAN_RX_ERR_NULL    = 2, /**< Puntatore nullo in ingresso. */
    BRIDGE_CAN_RX_ERR_LEN     = 3, /**< Lunghezza DLC diversa da ROVER_CAN_DLC (8 byte). */
    BRIDGE_CAN_RX_ERR_ID      = 4, /**< Identificativo CAN sconosciuto o non ammesso in RX. */
    BRIDGE_CAN_RX_ERR_CRC     = 5, /**< Verifica CRC-8 (Byte 7) fallita. */
    BRIDGE_CAN_RX_ERR_SEQ_DUP = 6, /**< Sequence counter duplicato rispetto all'ultimo frame valido. */
    BRIDGE_CAN_RX_ERR_SEQ_OLD = 7  /**< Sequence counter vecchio o fuori ordine. */
} bridge_can_rx_status_t;

/** @brief Esito della preparazione/controllo TX di un frame CAN verso il bus. */
typedef enum {
    BRIDGE_CAN_TX_OK          = 0, /**< Frame autorizzato e pronto per la trasmissione immediata. */
    BRIDGE_CAN_TX_PACING_WAIT = 1, /**< Trasmissione rinviata per rispettare il pacing minimo di 4 ms. */
    BRIDGE_CAN_TX_ERR_NULL    = 2, /**< Puntatore nullo in ingresso. */
    BRIDGE_CAN_TX_ERR_LEN     = 3, /**< Lunghezza DLC diversa da ROVER_CAN_DLC (8 byte). */
    BRIDGE_CAN_TX_ERR_ID      = 4  /**< Identificativo CAN non autorizzato in trasmissione. */
} bridge_can_tx_status_t;

/** @brief Statistiche diagnostiche e stato heartbeat del bus CAN lato ESP32. */
typedef struct {
    uint32_t tx_frames;             /**< Numero totale di frame trasmessi con successo sul bus CAN. */
    uint32_t tx_pacing_deferred;    /**< Numero di richieste TX rinviate per pacing 4 ms. */
    uint32_t tx_err_invalid;        /**< Richieste TX scartate (NULL, DLC != 8 o ID non ammesso). */
    uint32_t rx_frames_ok;          /**< Frame RX destinati a ESP32 validati (CRC + seq OK). */
    uint32_t rx_ignored_other_node; /**< Frame rover.dbc H7 <-> G4 ignorati in modo silente. */
    uint32_t rx_err_len;            /**< Frame RX scartati per DLC != 8. */
    uint32_t rx_err_id;             /**< Frame RX scartati per ID sconosciuto o non ammesso. */
    uint32_t rx_err_crc;            /**< Frame RX scartati per errore CRC-8. */
    uint32_t rx_err_seq_dup;        /**< Frame RX scartati per sequence counter duplicato. */
    uint32_t rx_err_seq_old;        /**< Frame RX scartati per sequence counter vecchio. */
    uint32_t rx_queue_dropped;      /**< Frame persi per coda RX piena (aggiornato dal driver HW). */
    uint32_t bus_off_count;         /**< Numero di eventi bus-off rilevati dal driver TWAI. */
    uint32_t last_h7_rx_ms;         /**< Timestamp ultimo frame valido ricevuto da H7 [ms]. */
    uint32_t last_g4_rx_ms;         /**< Timestamp ultimo frame valido ricevuto da G4 [ms]. */
    bool     has_h7_rx;             /**< True dopo il primo frame valido ricevuto da H7. */
    bool     has_g4_rx;             /**< True dopo il primo frame valido ricevuto da G4. */
} bridge_can_stats_t;

/** @brief Contesto completo (senza dipendenze OS/HW) del link CAN ESP32. */
typedef struct {
    bridge_can_mode_t  mode;                             /**< Modalita corrente (NORMAL o LOOPBACK). */
    rover_seq_rx_t     seq_rx[BRIDGE_CAN_MAX_CHANNELS];  /**< Contatori seq RX indipendenti per ID. */
    uint32_t           last_tx_ms;                       /**< Timestamp dell'ultima TX committata [ms]. */
    bool               has_tx;                           /**< True dopo almeno una TX committata. */
    bridge_can_stats_t stats;                            /**< Contatori diagnostici e heartbeat. */
} bridge_can_link_t;

/**
 * @brief Inizializza il contesto CAN, i contesti seq RX per i 12 canali e le statistiche.
 * @param ctx  Puntatore al contesto da inizializzare.
 * @param mode Modalita operativa (BRIDGE_CAN_MODE_NORMAL o BRIDGE_CAN_MODE_LOOPBACK).
 */
void bridge_can_link_init(bridge_can_link_t *ctx, bridge_can_mode_t mode);

/**
 * @brief Verifica se un ID CAN e autorizzato alla trasmissione da ESP32.
 * @param mode     Modalita operativa del link CAN.
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return true se l'ID e ammesso in TX, false altrimenti.
 */
bool bridge_can_link_is_tx_allowed(bridge_can_mode_t mode, uint16_t frame_id);

/**
 * @brief Verifica se un ID CAN e destinato alla ricezione ed elaborazione su ESP32.
 * @param mode     Modalita operativa del link CAN.
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return true se l'ID va validato ed elaborato da ESP32, false altrimenti.
 */
bool bridge_can_link_is_rx_allowed(bridge_can_mode_t mode, uint16_t frame_id);

/**
 * @brief Verifica se un ID CAN appartiene al traffico broadcast H7 <-> G4 in rover.dbc.
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return true per 0x30..0x33, 0x38, 0x39, 0x3A, 0x3B; false altrimenti.
 */
bool bridge_can_link_is_other_node_id(uint16_t frame_id);

/**
 * @brief Verifica se un frame CAN ha priorita di emergenza con bypass del pacing 4 ms.
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return true per ESTOP (0x10, 0x11, 0x12), false altrimenti.
 */
bool bridge_can_link_is_priority_bypass(uint16_t frame_id);

/**
 * @brief Valida un frame in trasmissione rispetto a DLC, ID permesso e pacing 4 ms.
 * @param ctx    Puntatore al contesto del link CAN.
 * @param frame  Puntatore al frame CAN sorgente.
 * @param now_ms Timestamp corrente in millisecondi.
 * @return Esito BRIDGE_CAN_TX_OK se pronto all'invio, altrimenti motivo attesa o errore.
 */
bridge_can_tx_status_t bridge_can_link_prepare_tx(bridge_can_link_t *ctx,
                                                  const rover_can_frame_t *frame,
                                                  uint32_t now_ms);

/**
 * @brief Registra l'avvenuta accettazione di una TX dal driver hardware aggiornando il pacing.
 * @param ctx    Puntatore al contesto del link CAN.
 * @param now_ms Timestamp corrente in millisecondi.
 */
void bridge_can_link_record_tx(bridge_can_link_t *ctx, uint32_t now_ms);

/**
 * @brief Valida un frame CAN ricevuto (DLC, filtro ID, CRC-8, seq) e aggiorna l'heartbeat.
 * @param ctx    Puntatore al contesto del link CAN.
 * @param frame  Puntatore al frame CAN ricevuto dal bus.
 * @param now_ms Timestamp corrente in millisecondi.
 * @return Esito dettagliato della validazione RX.
 */
bridge_can_rx_status_t bridge_can_link_process_rx(bridge_can_link_t *ctx,
                                                  const rover_can_frame_t *frame,
                                                  uint32_t now_ms);

/**
 * @brief Verifica se H7 o G4 risulta attiva rispetto al timeout di heartbeat specificato.
 * @param ctx        Puntatore al contesto del link CAN.
 * @param board      Identificativo board da verificare (ROVER_BOARD_H7 o ROVER_BOARD_G4).
 * @param now_ms     Timestamp corrente in millisecondi.
 * @param timeout_ms Timeout massimo ammesso dall'ultimo frame valido [ms].
 * @return true se e stato ricevuto un frame valido dalla board entro timeout_ms, false altrimenti.
 */
bool bridge_can_link_is_board_alive(const bridge_can_link_t *ctx,
                                    rover_board_id_t board,
                                    uint32_t now_ms,
                                    uint32_t timeout_ms);

/**
 * @brief Copia in sicurezza la struttura delle statistiche correnti del link CAN.
 * @param ctx       Puntatore al contesto del link CAN.
 * @param out_stats Puntatore alla struttura statistiche di destinazione.
 */
void bridge_can_link_get_stats(const bridge_can_link_t *ctx,
                               bridge_can_stats_t *out_stats);

/**
 * @brief Azzera contatori diagnostici, heartbeat e stato pacing preservando la modalita.
 * @param ctx Puntatore al contesto del link CAN.
 */
void bridge_can_link_reset_stats(bridge_can_link_t *ctx);

#endif /* BRIDGE_CAN_LINK_H */
