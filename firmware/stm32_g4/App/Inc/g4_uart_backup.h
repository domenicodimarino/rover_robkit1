/**
 * @file    g4_uart_backup.h
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Driver HAL USART3 (PC10 TX / PC11 RX) per la UART di riserva G4 <-> H7 (T31).
 *
 * Architettura non bloccante e priva di callback HAL globali proprietarie:
 *   - RX interrupt-driven su ring buffer statico da 128 byte;
 *   - TX asincrona non bloccante via HAL_UART_Transmit_IT() su buffer statico 14 byte;
 *   - Il dispatcher UART globale di progetto (es. in Core/Src) smista gli eventi di
 *     USART3 verso g4_uart_backup_on_rx_cplt(), g4_uart_backup_on_tx_cplt() e
 *     g4_uart_backup_on_error() senza collisioni con altre UART (es. LPUART1).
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

/**
 * @brief Inizializza lo stato del link UART di backup e avvia la ricezione interrupt su USART3.
 * @param mode G4_UART_MODE_NORMAL (G4 <-> H7) o G4_UART_MODE_LOOPBACK (ponticello PC10 <-> PC11).
 * @return true se la ricezione RX interrupt e stata avviata correttamente, false altrimenti.
 */
bool g4_uart_backup_init(g4_uart_mode_t mode);

/**
 * @brief Codifica nella cornice da 14 byte e avvia una TX non bloccante (IT) su USART3 verso H7.
 * @param frame Frame CAN sorgente (DLC = 8, payload gia finalizzato con seq e CRC-8).
 * @return true se la trasmissione IT e stata avviata, false se TX occupata o parametri invalidi.
 */
bool g4_uart_backup_send_frame(const rover_can_frame_t *frame);

/**
 * @brief Indica se una trasmissione asincrona su USART3 e attualmente in corso.
 * @return true se TX occupata, false se libera per un nuovo frame.
 */
bool g4_uart_backup_is_tx_busy(void);

/**
 * @brief Drena fino a G4_UART_POLL_MAX_BYTES dal ring buffer ISR e valida i frame ricevuti.
 *
 * Contratto su out_buf / max_out:
 * - Se out_buf != NULL e max_out == 0: ritorna immediatamente 0 senza consumare byte.
 * - Se out_buf != NULL e max_out > 0: estrae al massimo max_out frame validi; appena
 *   accepted == max_out interrompe il ciclo lasciando i byte residui nel ring buffer ISR
 *   per la chiamata successiva (nessun frame perso, valore ritornato sempre <= max_out).
 * - Se out_buf == NULL: drena fino a G4_UART_POLL_MAX_BYTES aggiornando statistiche e liveness.
 *
 * @param now_ms  Timestamp corrente [ms] per aggiornare la liveness di H7.
 * @param out_buf Buffer opzionale dove copiare i frame validi estratti (puo essere NULL).
 * @param max_out Capacita massima di out_buf in numero di frame.
 * @return Numero di frame memorizzati in out_buf (<= max_out se out_buf != NULL).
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

/**
 * @brief Handler evento RX byte completato su USART3 (chiamato dal dispatcher HAL_UART_RxCpltCallback).
 */
void g4_uart_backup_on_rx_cplt(void);

/**
 * @brief Handler evento TX frame completata su USART3 (chiamato dal dispatcher HAL_UART_TxCpltCallback).
 */
void g4_uart_backup_on_tx_cplt(void);

/**
 * @brief Handler evento errore linea USART3 (chiamato dal dispatcher HAL_UART_ErrorCallback).
 */
void g4_uart_backup_on_error(void);

#ifdef __cplusplus
}
#endif

#endif /* G4_UART_BACKUP_H */
