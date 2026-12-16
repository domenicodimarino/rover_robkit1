/**
 * @file    g4_can.h
 * @author  Domenico Di Marino (P4 - ESP32 e Bus CAN)
 * @brief   Driver HAL FDCAN1 (500 kbit/s) per STM32G474RE sopra MX_FDCAN1_Init.
 *
 * Architettura priva di callback HAL globali proprietarie (allineata a g4_uart_backup.h):
 * il dispatcher HAL centrale del progetto STM32G4 smista HAL_FDCAN_RxFifo0Callback() e
 * HAL_FDCAN_ErrorStatusCallback() verso g4_can_on_rx_fifo0_callback() e
 * g4_can_on_error_status_callback().
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G4_CAN_H
#define G4_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "fdcan.h"
#include "g4_can_link.h"

/** @brief Capienza del ring buffer RX popolato in ISR (potenza di 2). */
#define G4_CAN_RX_RING_SIZE             (32U)

/**
 * @brief Callback opzionale invocata in contesto ISR al ricevimento di un frame standard CAN.
 * @param frame_id Identificativo CAN standard a 11 bit appena ricevuto in FIFO 0.
 */
typedef void (*g4_can_rx_isr_cb_t)(uint16_t frame_id);

/**
 * @brief Inizializza il driver FDCAN1, configura i filtri hardware e avvia la ricezione IRQ.
 * @param hfdcan Puntatore all'handle FDCAN1 generato da CubeMX (tipicamente &hfdcan1).
 * @param mode   Modalita operativa (G4_CAN_MODE_NORMAL o G4_CAN_MODE_LOOPBACK).
 * @param rx_cb  Callback ISR opzionale notificata su ogni RX (puo essere NULL).
 * @return true se FDCAN1 e stato configurato e avviato con successo, false altrimenti.
 */
bool g4_can_init(FDCAN_HandleTypeDef *hfdcan,
                 g4_can_mode_t mode,
                 g4_can_rx_isr_cb_t rx_cb);

/**
 * @brief Invia un frame CAN gia finalizzato (8 byte con seq e CRC) rispettando il pacing 4 ms.
 * @param frame  Puntatore al frame CAN sorgente (dlc deve essere 8).
 * @param now_ms Timestamp corrente in millisecondi.
 * @return Esito trasmissione (G4_CAN_TX_OK, G4_CAN_TX_PACING_WAIT o codice errore).
 */
g4_can_tx_status_t g4_can_send_frame(const rover_can_frame_t *frame, uint32_t now_ms);

/**
 * @brief Verifica pacing/ID, applica seq e CRC-8 al payload da 6 byte e trasmette su FDCAN1.
 * @param frame_id Identificativo CAN standard autorizzato per G4.
 * @param payload  Buffer payload da 6 byte (Byte 0..5); Byte 6..7 vengono calcolati qui.
 * @param now_ms   Timestamp corrente in millisecondi.
 * @return Esito trasmissione; i frame rinviati per pacing non consumano sequence counter.
 */
g4_can_tx_status_t g4_can_send_payload(uint16_t frame_id,
                                       const uint8_t payload[ROVER_MSG_PAYLOAD_LEN],
                                       uint32_t now_ms);

/**
 * @brief Estrae un frame dal ring buffer ISR e lo valida (DLC, ID, CRC-8, seq, heartbeat).
 * @param out_frame  Puntatore al frame decodificato (puo essere NULL se non richiesto).
 * @param now_ms     Timestamp corrente in millisecondi per l'aggiornamento heartbeat.
 * @param out_status Puntatore opzionale all'esito dettagliato della validazione RX.
 * @return true se un frame era presente nel ring buffer ed e stato processato, false se vuoto.
 */
bool g4_can_poll_rx(rover_can_frame_t *out_frame,
                    uint32_t now_ms,
                    g4_can_rx_status_t *out_status);

/**
 * @brief Gestisce l'eventuale recovery da stato Bus-Off di FDCAN1 (da chiamare periodicamente).
 * @return true se e stato eseguito un tentativo di recovery con successo o bus attivo, false su errore.
 */
bool g4_can_service(void);

/**
 * @brief Verifica se H7 o ESP32 hanno inviato un frame valido entro timeout_ms.
 * @param board      Identificativo nodo (ROVER_BOARD_H7 o ROVER_BOARD_ESP32).
 * @param now_ms     Timestamp corrente in millisecondi.
 * @param timeout_ms Timeout massimo di silenzio ammesso [ms].
 * @return true se il nodo risulta vivo sul bus CAN, false altrimenti.
 */
bool g4_can_is_board_alive(rover_board_id_t board,
                           uint32_t now_ms,
                           uint32_t timeout_ms);

/**
 * @brief Copia le statistiche correnti del driver FDCAN1 e del link CAN G4.
 * @param out_stats Puntatore alla struttura statistiche di destinazione.
 */
void g4_can_get_stats(g4_can_stats_t *out_stats);

/**
 * @brief Azzera contatori statistici, pacing e flag di errore Bus-Off/overflow.
 */
void g4_can_reset_stats(void);

/**
 * @brief Handler eventi RX FIFO 0 di FDCAN1 (chiamato dal dispatcher HAL_FDCAN_RxFifo0Callback).
 * @param hfdcan       Handle FDCAN1 sorgente.
 * @param rx_fifo0_its Maschera dei flag interrupt attivi su RX FIFO 0.
 */
void g4_can_on_rx_fifo0_callback(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_fifo0_its);

/**
 * @brief Handler stato errori FDCAN1 (chiamato dal dispatcher HAL_FDCAN_ErrorStatusCallback).
 * @param hfdcan           Handle FDCAN1 sorgente.
 * @param error_status_its Maschera dei flag di stato errore attivi.
 */
void g4_can_on_error_status_callback(FDCAN_HandleTypeDef *hfdcan, uint32_t error_status_its);

#ifdef __cplusplus
}
#endif

#endif /* G4_CAN_H */
