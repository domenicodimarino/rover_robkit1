/**
 * @file bridge_can.h
 * @brief Driver hardware CAN TWAI ESP-IDF v6.1.1 (500 kbit/s) per ESP32-S3.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef BRIDGE_CAN_H
#define BRIDGE_CAN_H

#include <stdbool.h>
#include <stdint.h>

#include "bridge_can_link.h"
#include "sdkconfig.h"

/** @brief Profondita coda TX hardware del controller TWAI. */
#define BRIDGE_CAN_TX_QUEUE_DEPTH      (16U)
/** @brief Numero di slot statici nel pool TX (coda TWAI + slot HW in volo). */
#define BRIDGE_CAN_TX_POOL_SLOTS       (BRIDGE_CAN_TX_QUEUE_DEPTH + 2U)
/** @brief Profondita coda statica RX grezza riempita dalla ISR TWAI. */
#define BRIDGE_CAN_RAW_RX_QUEUE_LEN    (32U)
/** @brief Profondita coda statica RX validata verso l'applicazione. */
#define BRIDGE_CAN_VALID_RX_QUEUE_LEN  (16U)
/** @brief Numero massimo di frame elaborati per singola chiamata a bridge_can_poll_rx. */
#define BRIDGE_CAN_POLL_MAX_FRAMES     (8U)
/** @brief Timeout acquisizione mutex TX CAN [ms]. */
#define BRIDGE_CAN_TX_MUTEX_TIMEOUT_MS (2U)
/** @brief Timeout acquisizione mutex stato link CAN [ms]. */
#define BRIDGE_CAN_LOCK_TIMEOUT_MS     (2U)

/**
 * @brief Inizializza controller TWAI a 500 kbit/s, callback ISR e primitive statiche.
 * @param mode Modalita operativa (BRIDGE_CAN_MODE_NORMAL o BRIDGE_CAN_MODE_LOOPBACK).
 * @return true se il nodo TWAI e abilitato correttamente, false altrimenti.
 */
bool bridge_can_init(bridge_can_mode_t mode);

/**
 * @brief Valida (ID, DLC, pacing 4 ms) e accoda un frame CAN al controller TWAI.
 * @param frame  Puntatore al frame CAN sorgente (8 byte gia protetti da seq e CRC-8).
 * @param now_ms Timestamp corrente in millisecondi.
 * @return Esito BRIDGE_CAN_TX_OK se accodato in TX, oppure attesa pacing / errore.
 */
bridge_can_tx_status_t bridge_can_send_frame(const rover_can_frame_t *frame,
                                             uint32_t now_ms);

/**
 * @brief Costruisce e trasmette immediatamente su CAN il frame ESTOP_ESP32 (0x12).
 * @param reason_code Codice motivo arresto di emergenza (bridge_stop_reason_t).
 * @param now_ms      Timestamp corrente in millisecondi.
 * @return true se il frame E-Stop e stato accodato su TWAI, false altrimenti.
 */
bool bridge_can_send_estop_esp32(uint8_t reason_code, uint32_t now_ms);

/**
 * @brief Drena fino a BRIDGE_CAN_POLL_MAX_FRAMES dalla coda ISR, valida e accoda i validi.
 * @param now_ms Timestamp corrente in millisecondi per l'aggiornamento heartbeat H7/G4.
 * @return Numero di frame validi estratti e accodati in questa chiamata.
 */
uint32_t bridge_can_poll_rx(uint32_t now_ms);

/**
 * @brief Estrae un frame CAN validato dalla coda RX applicativa statica.
 * @param out_frame  Puntatore al frame di destinazione.
 * @param timeout_ms Timeout di attesa in millisecondi (0 = non bloccante).
 * @return true se un frame e stato estratto, false altrimenti.
 */
bool bridge_can_pop_rx_frame(rover_can_frame_t *out_frame, uint32_t timeout_ms);

/**
 * @brief Legge in modo thread-safe le statistiche correnti del driver CAN.
 * @param out_stats Puntatore alla struttura statistiche di destinazione.
 * @return true se la lettura e riuscita, false altrimenti.
 */
bool bridge_can_get_stats(bridge_can_stats_t *out_stats);

/**
 * @brief Verifica se H7 o G4 risulta viva sul bus CAN rispetto al timeout indicato.
 * @param board      Identificativo board (ROVER_BOARD_H7 o ROVER_BOARD_G4).
 * @param now_ms     Timestamp corrente in millisecondi.
 * @param timeout_ms Timeout massimo ammesso dall'ultimo frame valido [ms].
 * @return true se attiva entro timeout_ms, false altrimenti.
 */
bool bridge_can_is_board_alive(rover_board_id_t board,
                               uint32_t now_ms,
                               uint32_t timeout_ms);

#ifdef CONFIG_BRIDGE_CAN_LOOPBACK_TEST
/**
 * @brief Avvia su Core 0 il task di validazione self-test loopback TWAI a 500 kbit/s.
 * @return true se il task e stato creato correttamente, false altrimenti.
 */
bool bridge_can_loopback_test_start(void);
#endif

#endif /* BRIDGE_CAN_H */
