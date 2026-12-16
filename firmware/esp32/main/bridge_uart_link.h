/**
 * @file bridge_uart_link.h
 * @brief Logica pura di framing, filtro ID e validazione seq/CRC del link UART ESP32-G0.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef BRIDGE_UART_LINK_H
#define BRIDGE_UART_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "rover.h"
#include "rover_msg.h"

/** @brief Numero di canali CAN tracciati dal link UART (0x10..0x12, 0x20..0x21, 0x40..0x41, 0x50). */
#define BRIDGE_UART_MAX_CHANNELS          (8U)

/** @brief Numero di SEQ_OLD consecutivi sullo stesso ID che attiva il resync seq_rx (riavvio veloce G0). */
#define BRIDGE_UART_SEQ_OLD_RESYNC_LIMIT  (3U)

/** @brief Modalita operativa del link UART verso STM32G0. */
typedef enum {
    BRIDGE_UART_MODE_NORMAL   = 0, /**< Modalita nominale: TX comandi/E-Stop, RX telemetria G0. */
    BRIDGE_UART_MODE_LOOPBACK = 1  /**< Modalita loopback fisico: tutti gli 8 ID ammessi in TX e RX. */
} bridge_uart_mode_t;

/** @brief Esito della elaborazione di un singolo byte ricevuto su UART. */
typedef enum {
    BRIDGE_UART_RX_PENDING      = 0, /**< Cornice incompleta o byte di sincronizzazione atteso. */
    BRIDGE_UART_RX_FRAME_OK     = 1, /**< Frame completo valido (CRC UART, ID, CRC-8 e seq OK). */
    BRIDGE_UART_RX_ERR_UART_CRC = 2, /**< Cornice UART da 14 byte con DLC o CRC-8 UART errato. */
    BRIDGE_UART_RX_ERR_ID       = 3, /**< ID CAN non ammesso in ricezione nella modalita corrente. */
    BRIDGE_UART_RX_ERR_MSG_CRC  = 4, /**< Payload CAN con CRC-8 interno (Byte 7) errato. */
    BRIDGE_UART_RX_ERR_SEQ_DUP  = 5, /**< Payload CAN con sequence counter duplicato. */
    BRIDGE_UART_RX_ERR_SEQ_OLD  = 6  /**< Payload CAN con sequence counter vecchio/fuori ordine. */
} bridge_uart_rx_status_t;

/** @brief Contatori diagnostici e stato liveness del collegamento UART ESP32 <-> G0. */
typedef struct {
    uint32_t tx_frames;        /**< Numero totale di frame inviati con successo su UART. */
    uint32_t tx_err_invalid;   /**< Numero di richieste TX scartate (NULL, DLC o ID non ammesso). */
    uint32_t rx_frames_ok;     /**< Numero totale di frame RX validati (CRC UART + ID + msg). */
    uint32_t rx_g0_wheel_ok;   /**< Numero di frame 0x40 (G0_WHEEL_STATE) ricevuti validi. */
    uint32_t rx_g0_imu_ok;     /**< Numero di frame 0x41 (G0_IMU_DIAG) ricevuti validi. */
    uint32_t rx_g0_odo_ok;     /**< Numero di frame 0x50 (G0_ODOMETRY) ricevuti validi. */
    uint32_t rx_err_uart_crc;  /**< Errori di cornice UART (CRC-8 cornice o DLC != 8). */
    uint32_t rx_err_id;        /**< Frame scartati per ID CAN non ammesso in RX. */
    uint32_t rx_err_msg_crc;   /**< Frame scartati per CRC-8 interno (Byte 7) errato. */
    uint32_t rx_err_seq_dup;   /**< Frame scartati per sequence counter duplicato. */
    uint32_t rx_err_seq_old;   /**< Frame scartati per sequence counter vecchio. */
    uint32_t rx_seq_resyncs;   /**< Resync automatici seq_rx dopo BRIDGE_UART_SEQ_OLD_RESYNC_LIMIT SEQ_OLD consecutivi. */
    uint32_t rx_queue_dropped; /**< Frame validi persi per coda RX FreeRTOS piena. */
    uint32_t last_rx_ok_ms;    /**< Timestamp [ms] dell'ultimo frame RX valido ricevuto. */
    bool     has_rx_ok;        /**< True dopo la ricezione di almeno un frame RX valido. */
} bridge_uart_stats_t;

/** @brief Contesto completo (senza dipendenze OS/HW) del link UART ESP32 <-> G0. */
typedef struct {
    bridge_uart_mode_t  mode;                              /**< Modalita corrente (NORMAL o LOOPBACK). */
    rover_uart_parser_t parser;                                  /**< Parser FSM cornice UART da 14 byte. */
    rover_seq_rx_t      seq_rx[BRIDGE_UART_MAX_CHANNELS];        /**< Contatori seq RX per singolo ID. */
    uint8_t             seq_old_consec[BRIDGE_UART_MAX_CHANNELS];/**< Contatore SEQ_OLD consecutivi per ID. */
    bridge_uart_stats_t stats;                                   /**< Contatori diagnostici e watchdog RX. */
} bridge_uart_link_t;

/**
 * @brief Inizializza il contesto del link UART, il parser, i contesti seq RX e le statistiche.
 * @param ctx  Puntatore al contesto da inizializzare.
 * @param mode Modalita operativa del link (NORMAL o LOOPBACK).
 */
void bridge_uart_link_init(bridge_uart_link_t *ctx, bridge_uart_mode_t mode);

/**
 * @brief Verifica se un ID CAN e autorizzato alla trasmissione verso UART nella modalita data.
 * @param mode     Modalita operativa del link.
 * @param frame_id Identificativo CAN a 11 bit.
 * @return true se l'ID e ammesso in TX, false altrimenti.
 */
bool bridge_uart_link_is_tx_allowed(bridge_uart_mode_t mode, uint16_t frame_id);

/**
 * @brief Verifica se un ID CAN e autorizzato alla ricezione da UART nella modalita data.
 * @param mode     Modalita operativa del link.
 * @param frame_id Identificativo CAN a 11 bit.
 * @return true se l'ID e ammesso in RX, false altrimenti.
 */
bool bridge_uart_link_is_rx_allowed(bridge_uart_mode_t mode, uint16_t frame_id);

/**
 * @brief Valida e incapsula un frame CAN nella cornice UART da 14 byte in inoltro trasparente.
 * @note  Non incrementa tx_frames: chiamare bridge_uart_link_record_tx() a scrittura UART riuscita.
 * @param ctx     Puntatore al contesto del link UART.
 * @param frame   Frame CAN sorgente (payload 8 byte gia finalizzato con seq e CRC-8).
 * @param out_buf Buffer di uscita da ROVER_UART_FRAME_LEN (14) byte.
 * @return ROVER_MSG_OK se codificato correttamente, ROVER_MSG_ERR_NULL o ROVER_MSG_ERR_LEN altrimenti.
 */
rover_msg_status_t bridge_uart_link_encode_tx(bridge_uart_link_t *ctx,
                                              const rover_can_frame_t *frame,
                                              uint8_t out_buf[ROVER_UART_FRAME_LEN]);

/**
 * @brief Registra una trasmissione UART completata incrementando il contatore tx_frames.
 * @param ctx Puntatore al contesto del link UART.
 */
void bridge_uart_link_record_tx(bridge_uart_link_t *ctx);

/**
 * @brief Alimenta il parser UART con un byte ricevuto e valida l'eventuale frame completo.
 * @param ctx       Puntatore al contesto del link UART.
 * @param byte      Byte appena letto dalla seriale.
 * @param now_ms    Timestamp corrente in millisecondi.
 * @param out_frame Frame CAN estratto (valido quando la funzione ritorna BRIDGE_UART_RX_FRAME_OK).
 * @return Stato di avanzamento o codice di errore della ricezione.
 */
bridge_uart_rx_status_t bridge_uart_link_feed_byte(bridge_uart_link_t *ctx,
                                                   uint8_t byte,
                                                   uint32_t now_ms,
                                                   rover_can_frame_t *out_frame);

/**
 * @brief Verifica se STM32G0 risulta attivo in base all'ultimo frame RX valido.
 * @param ctx        Puntatore al contesto del link UART.
 * @param now_ms     Timestamp corrente in millisecondi.
 * @param timeout_ms Timeout massimo di silenzio ammesso [ms].
 * @return true se e stato ricevuto almeno un frame valido entro timeout_ms, false altrimenti.
 */
bool bridge_uart_link_is_g0_alive(const bridge_uart_link_t *ctx,
                                  uint32_t now_ms,
                                  uint32_t timeout_ms);

/**
 * @brief Copia in sicurezza la struttura delle statistiche correnti del link UART.
 * @param ctx       Puntatore al contesto del link UART.
 * @param out_stats Puntatore alla struttura di destinazione.
 */
void bridge_uart_link_get_stats(const bridge_uart_link_t *ctx,
                                bridge_uart_stats_t *out_stats);

/**
 * @brief Azzera i contesti seq RX (es. dopo timeout/riavvio di STM32G0) preservando stats e mode.
 * @param ctx Puntatore al contesto del link UART.
 */
void bridge_uart_link_reset_rx_seq(bridge_uart_link_t *ctx);

/**
 * @brief Azzera i contatori diagnostici e lo stato liveness preservando la modalita corrente.
 * @param ctx Puntatore al contesto del link UART.
 */
void bridge_uart_link_reset_stats(bridge_uart_link_t *ctx);

#endif /* BRIDGE_UART_LINK_H */
