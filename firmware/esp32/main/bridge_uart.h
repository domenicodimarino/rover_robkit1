/**
 * @file bridge_uart.h
 * @brief Driver UART ESP-IDF (UART_NUM_1 @ 460800 baud) per il link ESP32 <-> STM32G0.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef BRIDGE_UART_H
#define BRIDGE_UART_H

#include <stdbool.h>
#include <stdint.h>

#include "bridge_uart_link.h"
#include "sdkconfig.h"

/** @brief Timeout acquisizione mutex TX UART [ms]. */
#define BRIDGE_UART_TX_MUTEX_TIMEOUT_MS  (2U)
/** @brief Timeout acquisizione mutex stato link UART [ms]. */
#define BRIDGE_UART_LOCK_TIMEOUT_MS      (2U)
/** @brief Profondita coda statica RX frame CAN validati da G0. */
#define BRIDGE_UART_RX_QUEUE_LEN         (16U)
/** @brief Dimensione massima singolo chunk di lettura non bloccante [byte]. */
#define BRIDGE_UART_POLL_CHUNK_BYTES     (64U)
/** @brief Numero massimo di chunk letti per singola chiamata a bridge_uart_poll_rx. */
#define BRIDGE_UART_POLL_MAX_CHUNKS      (4U)

/**
 * @brief Inizializza periferica UART, primitive FreeRTOS statiche e stato link.
 * @param mode Modalita operativa del link (NORMAL o LOOPBACK).
 * @return true se inizializzazione completata con successo, false altrimenti.
 */
bool bridge_uart_init(bridge_uart_mode_t mode);

/**
 * @brief Codifica e trasmette un frame CAN verso STM32G0 nella cornice UART da 14 byte.
 * @param frame Puntatore al frame CAN sorgente (DLC = 8, payload gia finalizzato).
 * @return true se tutti i 14 byte sono stati accodati al driver UART, false altrimenti.
 */
bool bridge_uart_send_frame(const rover_can_frame_t *frame);

/**
 * @brief Costruisce e trasmette su UART il frame ESTOP_ESP32 (0x12) verso G0.
 * @param reason_code Codice motivo arresto di emergenza (bridge_stop_reason_t).
 * @return true se il frame E-Stop e stato trasmesso con successo, false altrimenti.
 */
bool bridge_uart_send_estop_esp32(uint8_t reason_code);

/**
 * @brief Esegue il polling non bloccante della RX UART, valida i frame e li accoda.
 * @param now_ms Timestamp corrente in millisecondi per aggiornare il watchdog G0.
 * @return Numero di frame CAN validi estratti e accodati in questa chiamata.
 */
uint32_t bridge_uart_poll_rx(uint32_t now_ms);

/**
 * @brief Estrae un frame CAN validato dalla coda RX statica della UART.
 * @param out_frame  Puntatore al frame di destinazione.
 * @param timeout_ms Timeout di attesa in millisecondi (0 = non bloccante).
 * @return true se un frame e stato estratto, false se coda vuota o parametri invalidi.
 */
bool bridge_uart_pop_rx_frame(rover_can_frame_t *out_frame, uint32_t timeout_ms);

/**
 * @brief Legge in modo thread-safe le statistiche correnti del driver UART.
 * @param out_stats Puntatore alla struttura statistiche di destinazione.
 * @return true se la lettura e riuscita, false altrimenti.
 */
bool bridge_uart_get_stats(bridge_uart_stats_t *out_stats);

/**
 * @brief Verifica se STM32G0 risulta vivo rispetto al timeout UART specificato.
 * @param now_ms     Timestamp corrente in millisecondi.
 * @param timeout_ms Timeout massimo ammesso dall'ultimo frame valido [ms].
 * @return true se G0 e attivo entro timeout_ms, false altrimenti.
 */
bool bridge_uart_is_g0_alive(uint32_t now_ms, uint32_t timeout_ms);

/**
 * @brief Azzera i contesti seq RX del link UART (da usare su timeout/riavvio di G0).
 */
void bridge_uart_reset_rx_seq(void);

#ifdef CONFIG_BRIDGE_UART_LOOPBACK_TEST
/**
 * @brief Avvia su Core 0 il task di validazione loopback fisico (GPIO 6 <-> GPIO 7).
 * @return true se il task e stato creato correttamente, false altrimenti.
 */
bool bridge_uart_loopback_test_start(void);
#endif

#endif /* BRIDGE_UART_H */
