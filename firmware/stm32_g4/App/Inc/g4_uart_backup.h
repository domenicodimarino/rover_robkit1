/**
 * @file    g4_uart_backup.h
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Driver HAL USART3 (PC10 TX / PC11 RX) per la UART di riserva G4 <-> H7 (T31).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G4_UART_BACKUP_H
#define G4_UART_BACKUP_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "g4_uart_link.h"

/** @brief Profondita ring buffer statico RX riempito da ISR USART3 (potenza di 2). */
#define G4_UART_RX_RING_LEN         (128U)
/** @brief Numero massimo di byte elaborati per singola chiamata a g4_uart_backup_poll_rx(). */
#define G4_UART_POLL_MAX_BYTES      (64U)
/** @brief Timeout trasmissione singolo frame 14 byte su USART3 [ms] (~1.2 ms a 115200 baud). */
#define G4_UART_TX_TIMEOUT_MS       (5U)

/**
 * @brief Inizializza lo stato del link UART di backup e avvia la ricezione interrupt su USART3.
 * @param mode G4_UART_MODE_NORMAL (G4 <-> H7) o G4_UART_MODE_LOOPBACK (ponticello PC10 <-> PC11).
 * @return true se la ricezione RX interrupt e stata avviata correttamente, false altrimenti.
 */
bool g4_uart_backup_init(g4_uart_mode_t mode);

/**
 * @brief Codifica nella cornice da 14 byte e trasmette un frame CAN su USART3 verso H7.
 * @param frame Frame CAN sorgente (DLC = 8, payload gia finalizzato con seq e CRC-8).
 * @return true se tutti i 14 byte sono stati trasmessi correttamente, false altrimenti.
 */
bool g4_uart_backup_send_frame(const rover_can_frame_t *frame);

/**
 * @brief Drena fino a G4_UART_POLL_MAX_BYTES dal ring buffer ISR e valida i frame ricevuti.
 * @param now_ms  Timestamp corrente [ms] per aggiornare la liveness di H7.
 * @param out_buf Buffer opzionale dove copiare i frame validi estratti (puo essere NULL).
 * @param max_out Capacita massima di out_buf in numero di frame.
 * @return Numero di frame CAN validi ricevuti in questa chiamata.
 */
uint32_t g4_uart_backup_poll_rx(uint32_t now_ms, rover_can_frame_t *out_buf, uint32_t max_out);

/**
 * @brief Verifica se la UART di backup riceve regolarmente frame validi da H7.
 * @param now_ms     Timestamp corrente [ms].
 * @param timeout_ms Timeout massimo di silenzio [ms].
 * @return true se attiva entro timeout_ms, false altrimenti.
 */
bool g4_uart_backup_is_h7_alive(uint32_t now_ms, uint32_t timeout_ms);

/**
 * @brief Legge in modo atomico le statistiche correnti del driver USART3.
 * @param out_stats Puntatore alla struttura di destinazione.
 * @return true se il driver e inizializzato e la lettura e riuscita.
 */
bool g4_uart_backup_get_stats(g4_uart_stats_t *out_stats);

#ifdef __cplusplus
}
#endif

#endif /* G4_UART_BACKUP_H */
