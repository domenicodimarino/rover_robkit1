/**
 * @file bridge_fault_inj.h
 * @brief Logica pura C di fault injection T36 su frame CAN e UART ESP32.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef BRIDGE_FAULT_INJ_H
#define BRIDGE_FAULT_INJ_H

#include <stdbool.h>
#include <stdint.h>

#include "rover.h"
#include "rover_msg.h"
#include "rover_params.h"

/** @brief Numero massimo di regole di fault injection attive in contemporanea. */
#define BRIDGE_FI_MAX_RULES          (8U)
/** @brief Valore sentinella per match_id quando non e richiesto un singolo ID. */
#define BRIDGE_FI_ID_ANY             (0xFFFFU)
/** @brief Maschera XOR usata per corrompere il byte CRC-8. */
#define BRIDGE_FI_CRC_CORRUPT_MASK   (0x01U)
/** @brief Decremento applicato a seq per simulare un frame duplicato (seq_dup). */
#define BRIDGE_FI_SEQ_DUP_DELTA      (1U)
/** @brief Decremento applicato a seq per simulare un frame vecchio (seq_old). */
#define BRIDGE_FI_SEQ_OLD_DELTA      (2U)
/** @brief Offset del payload CAN da 8 byte dentro la cornice UART da 14 byte. */
#define BRIDGE_FI_UART_DATA_OFFSET   (5U)
/** @brief Offset del byte CRC-8 di cornice dentro la cornice UART da 14 byte. */
#define BRIDGE_FI_UART_CRC_OFFSET    (ROVER_UART_FRAME_LEN - 1U)

/** @brief Punto del percorso dati ESP32 su cui agisce una regola di fault injection. */
typedef enum {
    BRIDGE_FI_POINT_CAN_RX  = 0, /**< Frame CAN grezzo prima di bridge_can_link_process_rx(). */
    BRIDGE_FI_POINT_CAN_TX  = 1, /**< Frame CAN prima di twai_node_transmit(). */
    BRIDGE_FI_POINT_UART_TX = 2, /**< Cornice UART 14 B prima di uart_write_bytes() verso G0. */
    BRIDGE_FI_POINT_UART_RX = 3  /**< Byte grezzo da G0 prima di bridge_uart_link_feed_byte(). */
} bridge_fi_point_t;

/** @brief Criterio di selezione dei frame/byte colpiti dalla regola. */
typedef enum {
    BRIDGE_FI_TARGET_ANY        = 0, /**< Tutti i frame o byte del punto selezionato. */
    BRIDGE_FI_TARGET_SINGLE_ID  = 1, /**< Solo il frame CAN con ID uguale a match_id. */
    BRIDGE_FI_TARGET_BOARD_H7   = 2, /**< Tutti gli ID RX di H7 (0x10, 0x18, 0x20). */
    BRIDGE_FI_TARGET_BOARD_G4   = 3, /**< Tutti gli ID RX di G4 (0x11, 0x19, 0x21). */
    BRIDGE_FI_TARGET_BOARD_BOTH = 4  /**< Tutti gli ID RX di H7 e G4 (timeout doppia board). */
} bridge_fi_target_t;

/** @brief Azione applicata ai frame o byte che soddisfano la regola. */
typedef enum {
    BRIDGE_FI_ACT_DROP             = 0, /**< Scarta il frame (o il byte su UART RX). */
    BRIDGE_FI_ACT_CORRUPT_CAN_CRC  = 1, /**< Corrompe il CRC-8 del payload CAN (Byte 7). */
    BRIDGE_FI_ACT_CORRUPT_UART_CRC = 2, /**< Corrompe il CRC-8 della cornice UART (Byte 13). */
    BRIDGE_FI_ACT_CORRUPT_SEQ_DUP  = 3, /**< Forza seq = seq - 1 e ricalcola il CRC-8. */
    BRIDGE_FI_ACT_CORRUPT_SEQ_OLD  = 4  /**< Forza seq = seq - 2 e ricalcola il CRC-8. */
} bridge_fi_action_t;

/** @brief Esito dell'applicazione delle regole su un singolo frame o byte. */
typedef enum {
    BRIDGE_FI_OUTCOME_PASS     = 0, /**< Nessuna regola applicata: dato invariato. */
    BRIDGE_FI_OUTCOME_MODIFIED = 1, /**< Dato modificato in-place (CRC o seq). */
    BRIDGE_FI_OUTCOME_DROPPED  = 2  /**< Dato scartato (non inoltrato al ricevitore/bus). */
} bridge_fi_outcome_t;

/** @brief Singola regola di fault injection configurabile. */
typedef struct {
    bool               active;          /**< True se lo slot contiene una regola attiva. */
    bridge_fi_point_t  point;           /**< Punto di iniezione (CAN RX/TX, UART TX/RX). */
    bridge_fi_target_t target;          /**< Filtro target (ANY, SINGLE_ID, H7, G4, BOTH). */
    uint16_t           match_id;        /**< ID CAN usato se target == BRIDGE_FI_TARGET_SINGLE_ID. */
    bridge_fi_action_t action;          /**< Azione da applicare (drop o corruzione). */
    uint32_t           remaining_count; /**< 0U = illimitato; > 0U = colpisce N volte poi disattiva. */
    uint32_t           start_ms;        /**< Timestamp di attivazione [ms]. */
    uint32_t           duration_ms;     /**< 0U = nessuna scadenza; > 0U = finestra temporale [ms]. */
} bridge_fi_rule_t;

/** @brief Contatori statistici di fault injection. */
typedef struct {
    uint32_t can_rx_dropped;    /**< Frame CAN RX scartati dalle regole. */
    uint32_t can_rx_corrupted;  /**< Frame CAN RX corrotti (CRC o seq). */
    uint32_t can_tx_dropped;    /**< Frame CAN TX scartati dalle regole. */
    uint32_t can_tx_corrupted;  /**< Frame CAN TX corrotti (CRC o seq). */
    uint32_t uart_tx_dropped;   /**< Cornici UART TX scartate dalle regole. */
    uint32_t uart_tx_corrupted; /**< Cornici UART TX corrotte (CRC o seq). */
    uint32_t uart_rx_dropped;   /**< Byte UART RX scartati dalle regole. */
    uint32_t uart_rx_corrupted; /**< Byte UART RX corrotti dalle regole. */
    uint32_t rules_expired;     /**< Regole disattivate per scadenza duration_ms o count. */
} bridge_fi_stats_t;

/** @brief Contesto completo (senza dipendenze OS/HW) del motore di fault injection. */
typedef struct {
    bridge_fi_rule_t  rules[BRIDGE_FI_MAX_RULES]; /**< Tabella statica delle regole attive. */
    bridge_fi_stats_t stats;                      /**< Contatori statistici cumulativi. */
} bridge_fi_ctx_t;

/**
 * @brief Inizializza il contesto di fault injection azzerando regole e statistiche.
 * @param ctx Puntatore al contesto da inizializzare.
 */
void bridge_fi_init(bridge_fi_ctx_t *ctx);

/**
 * @brief Disattiva tutte le regole attive preservando i contatori statistici.
 * @param ctx Puntatore al contesto di fault injection.
 */
void bridge_fi_clear_all(bridge_fi_ctx_t *ctx);

/**
 * @brief Aggiunge una regola al primo slot libero della tabella statica.
 * @param ctx      Puntatore al contesto di fault injection.
 * @param rule     Regola da copiare e attivare.
 * @param out_slot Puntatore opzionale (puo essere NULL) per ricevere l'indice di slot.
 * @return true se la regola e valida ed e stata inserita, false altrimenti.
 */
bool bridge_fi_add_rule(bridge_fi_ctx_t *ctx,
                        const bridge_fi_rule_t *rule,
                        uint8_t *out_slot);

/**
 * @brief Disattiva una regola specifica tramite il suo indice di slot.
 * @param ctx  Puntatore al contesto di fault injection.
 * @param slot Indice dello slot [0 .. BRIDGE_FI_MAX_RULES - 1].
 * @return true se lo slot era valido ed e stato disattivato, false altrimenti.
 */
bool bridge_fi_remove_rule(bridge_fi_ctx_t *ctx, uint8_t slot);

/**
 * @brief Restituisce il numero di regole attualmente attive nella tabella.
 * @param ctx Puntatore al contesto di fault injection.
 * @return Numero di slot attivi.
 */
uint8_t bridge_fi_active_count(const bridge_fi_ctx_t *ctx);

/**
 * @brief Copia in sicurezza le statistiche correnti di fault injection.
 * @param ctx       Puntatore al contesto di fault injection.
 * @param out_stats Puntatore alla struttura di destinazione.
 */
void bridge_fi_get_stats(const bridge_fi_ctx_t *ctx, bridge_fi_stats_t *out_stats);

/**
 * @brief Azzera i contatori statistici preservando le regole attive.
 * @param ctx Puntatore al contesto di fault injection.
 */
void bridge_fi_reset_stats(bridge_fi_ctx_t *ctx);

/**
 * @brief Applica le regole di fault injection a un frame CAN (RX o TX).
 * @param ctx    Puntatore al contesto di fault injection.
 * @param point  Punto di applicazione (BRIDGE_FI_POINT_CAN_RX o BRIDGE_FI_POINT_CAN_TX).
 * @param frame  Puntatore al frame CAN da ispezionare/modificare in-place.
 * @param now_ms Timestamp corrente in millisecondi.
 * @return Esito dell'applicazione (PASS, MODIFIED o DROPPED).
 */
bridge_fi_outcome_t bridge_fi_apply_can_frame(bridge_fi_ctx_t *ctx,
                                              bridge_fi_point_t point,
                                              rover_can_frame_t *frame,
                                              uint32_t now_ms);

/**
 * @brief Applica le regole di fault injection a una cornice UART TX da 14 byte.
 * @param ctx      Puntatore al contesto di fault injection.
 * @param frame_id Identificativo CAN incapsulato nella cornice UART.
 * @param tx_buf   Buffer da 14 byte della cornice UART (modificabile in-place).
 * @param now_ms   Timestamp corrente in millisecondi.
 * @return Esito dell'applicazione (PASS, MODIFIED o DROPPED).
 */
bridge_fi_outcome_t bridge_fi_apply_uart_tx(bridge_fi_ctx_t *ctx,
                                            uint16_t frame_id,
                                            uint8_t tx_buf[ROVER_UART_FRAME_LEN],
                                            uint32_t now_ms);

/**
 * @brief Applica le regole di fault injection a un singolo byte UART RX.
 * @param ctx      Puntatore al contesto di fault injection.
 * @param byte_val Puntatore al byte ricevuto (modificabile in-place).
 * @param now_ms   Timestamp corrente in millisecondi.
 * @return Esito dell'applicazione (PASS, MODIFIED o DROPPED).
 */
bridge_fi_outcome_t bridge_fi_apply_uart_rx_byte(bridge_fi_ctx_t *ctx,
                                                 uint8_t *byte_val,
                                                 uint32_t now_ms);

/**
 * @brief Preset: simula il silenzio/timeout di STM32H7 droppando i suoi frame CAN RX.
 * @param ctx         Puntatore al contesto di fault injection.
 * @param now_ms      Timestamp di attivazione [ms].
 * @param duration_ms Durata della finestra di drop [ms] (0U = illimitata).
 * @param out_slot    Puntatore opzionale per ricevere lo slot assegnato.
 * @return true se la regola e stata inserita, false altrimenti.
 */
bool bridge_fi_inject_h7_timeout(bridge_fi_ctx_t *ctx,
                                 uint32_t now_ms,
                                 uint32_t duration_ms,
                                 uint8_t *out_slot);

/**
 * @brief Preset: simula il silenzio/timeout di STM32G4 droppando i suoi frame CAN RX.
 * @param ctx         Puntatore al contesto di fault injection.
 * @param now_ms      Timestamp di attivazione [ms].
 * @param duration_ms Durata della finestra di drop [ms] (0U = illimitata).
 * @param out_slot    Puntatore opzionale per ricevere lo slot assegnato.
 * @return true se la regola e stata inserita, false altrimenti.
 */
bool bridge_fi_inject_g4_timeout(bridge_fi_ctx_t *ctx,
                                 uint32_t now_ms,
                                 uint32_t duration_ms,
                                 uint8_t *out_slot);

/**
 * @brief Preset: simula la perdita simultanea di H7 e G4 su CAN RX.
 * @param ctx         Puntatore al contesto di fault injection.
 * @param now_ms      Timestamp di attivazione [ms].
 * @param duration_ms Durata della finestra di drop [ms] (0U = illimitata).
 * @param out_slot    Puntatore opzionale per ricevere lo slot assegnato.
 * @return true se la regola e stata inserita, false altrimenti.
 */
bool bridge_fi_inject_dual_timeout(bridge_fi_ctx_t *ctx,
                                   uint32_t now_ms,
                                   uint32_t duration_ms,
                                   uint8_t *out_slot);

/**
 * @brief Preset: simula la perdita del link UART RX da STM32G0.
 * @param ctx         Puntatore al contesto di fault injection.
 * @param now_ms      Timestamp di attivazione [ms].
 * @param duration_ms Durata della finestra di drop [ms] (0U = illimitata).
 * @param out_slot    Puntatore opzionale per ricevere lo slot assegnato.
 * @return true se la regola e stata inserita, false altrimenti.
 */
bool bridge_fi_inject_g0_uart_loss(bridge_fi_ctx_t *ctx,
                                   uint32_t now_ms,
                                   uint32_t duration_ms,
                                   uint8_t *out_slot);

#endif /* BRIDGE_FAULT_INJ_H */
