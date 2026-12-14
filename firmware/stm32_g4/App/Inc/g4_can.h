/**
 * @file    g4_can.h
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Driver HAL FDCAN1 (500 kbit/s) con filtri HW, coda RX ISR, pacing 4 ms e self-test loopback.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G4_CAN_H
#define G4_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "g4_can_link.h"

/** @brief Profondita ring buffer statico RX grezzo riempito dalla ISR FDCAN1 (potenza di 2). */
#define G4_CAN_RAW_RX_RING_LEN      (32U)
/** @brief Numero massimo di frame elaborati per chiamata a g4_can_poll_rx() (limita WCET). */
#define G4_CAN_POLL_MAX_FRAMES      (16U)
/** @brief Intervallo ID standard accettati dal filtro hardware FDCAN1 (min..max). */
#define G4_CAN_HW_FILTER_ID_MIN     (0x010U)
#define G4_CAN_HW_FILTER_ID_MAX     (0x058U)

/**
 * @brief Inizializza FDCAN1 (filtri HW standard 0x010..0x058, interrupt RX FIFO0 e stato link).
 * @param mode G4_CAN_MODE_NORMAL (bus fisico) o G4_CAN_MODE_LOOPBACK (self-test interno).
 * @return true se FDCAN1 e stato avviato correttamente, false altrimenti.
 */
bool g4_can_init(g4_can_mode_t mode);

/**
 * @brief Valida (ID, DLC, pacing 4 ms) e trasmette un frame CAN su FDCAN1 in modo atomico.
 * @param frame  Frame CAN da trasmettere (payload gia finalizzato con seq e CRC-8).
 * @param now_ms Timestamp corrente in millisecondi.
 * @return G4_CAN_TX_OK se accettato dalla TX FIFO, altrimenti motivo di attesa o errore.
 */
g4_can_tx_status_t g4_can_send_frame(const rover_can_frame_t *frame, uint32_t now_ms);

/**
 * @brief Costruisce, finalizza (seq/CRC) e trasmette subito ESTOP_G4 (0x11) bypassando il pacing.
 * @param reason_code Codice motivo arresto (g4_stop_reason_t / rover_params).
 * @param fault_mask  Maschera guasti G4 corrente.
 * @param now_ms      Timestamp corrente in millisecondi.
 * @return true se il frame ESTOP_G4 e stato accodato su FDCAN1, false altrimenti.
 */
bool g4_can_send_estop_g4(uint8_t reason_code, uint8_t fault_mask, uint32_t now_ms);

/**
 * @brief Drena la coda RX riempita dalla ISR, valida CRC/seq e chiama la callback utente per ogni frame valido.
 * @param now_ms   Timestamp corrente in millisecondi per aggiornare heartbeat H7/ESP32.
 * @param out_buf  Buffer opzionale dove salvare i frame validi estratti (puo essere NULL).
 * @param max_out  Capacita massima di out_buf in numero di frame.
 * @return Numero di frame CAN validi elaborati in questa chiamata.
 */
uint32_t g4_can_poll_rx(uint32_t now_ms, rover_can_frame_t *out_buf, uint32_t max_out);

/**
 * @brief Verifica se una board remota (H7 o ESP32) risulta attiva entro timeout_ms.
 * @param board      ROVER_BOARD_H7 o ROVER_BOARD_ESP32.
 * @param now_ms     Timestamp corrente [ms].
 * @param timeout_ms Timeout massimo [ms] (es. ROVER_TIMEOUT_BOARD_MS = 100 ms).
 * @return true se attiva, false altrimenti.
 */
bool g4_can_is_board_alive(rover_board_id_t board, uint32_t now_ms, uint32_t timeout_ms);

/**
 * @brief Legge in modo atomico le statistiche correnti del driver FDCAN1.
 * @param out_stats Puntatore alla struttura statistiche di destinazione.
 * @return true se il driver e inizializzato e la lettura e riuscita.
 */
bool g4_can_get_stats(g4_can_stats_t *out_stats);

#ifdef G4_CAN_LOOPBACK_TEST
/**
 * @brief Esegue la suite hardware di validazione FDCAN1 in loopback interno su NUCLEO-G474RE.
 *
 * Stampa i risultati su LPUART1 (senza stdio):
 *   - Fase 1: round-trip 14 ID chiave di rover.dbc @ 500 kbit/s;
 *   - Fase 2: stress 500 frame @ 200 frame/s con RTT min/avg/max [us];
 *   - Fase 3: pacing 4 ms, bypass ESTOP_G4 (0x11) e fault injection CRC/seq_dup/seq_old.
 * @return true se tutte e 3 le fasi superano la verifica, false altrimenti.
 */
bool g4_can_run_internal_loopback_suite(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* G4_CAN_H */
