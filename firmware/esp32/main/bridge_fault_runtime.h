/**
 * @file bridge_fault_runtime.h
 * @brief Wrapper runtime thread-safe per gli hook di fault injection T36 (attivo solo con Kconfig).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef BRIDGE_FAULT_RUNTIME_H
#define BRIDGE_FAULT_RUNTIME_H

#include <stdbool.h>
#include <stdint.h>

#include "bridge_fault_inj.h"
#include "sdkconfig.h"

#ifdef CONFIG_BRIDGE_FAULT_INJECTION

/**
 * @brief Inizializza il contesto runtime di fault injection protetto da spinlock.
 */
void bridge_fault_runtime_init(void);

/**
 * @brief Disattiva tutte le regole attive di fault injection.
 */
void bridge_fault_runtime_clear_all(void);

/**
 * @brief Aggiunge in sicurezza una regola di fault injection al contesto runtime.
 * @param rule     Puntatore alla regola da inserire.
 * @param out_slot Puntatore opzionale per ricevere lo slot assegnato.
 * @return true se inserita, false altrimenti.
 */
bool bridge_fault_runtime_add_rule(const bridge_fi_rule_t *rule, uint8_t *out_slot);

/**
 * @brief Rimuove una regola attiva tramite il suo indice di slot.
 * @param slot Indice dello slot.
 * @return true se rimossa, false altrimenti.
 */
bool bridge_fault_runtime_remove_rule(uint8_t slot);

/**
 * @brief Preset runtime: inietta timeout CAN RX di STM32H7.
 * @param now_ms      Timestamp corrente [ms].
 * @param duration_ms Durata della finestra di drop [ms] (0U = illimitata).
 * @param out_slot    Puntatore opzionale per ricevere lo slot assegnato.
 * @return true se inserita, false altrimenti.
 */
bool bridge_fault_runtime_inject_h7_timeout(uint32_t now_ms,
                                            uint32_t duration_ms,
                                            uint8_t *out_slot);

/**
 * @brief Preset runtime: inietta timeout CAN RX di STM32G4.
 * @param now_ms      Timestamp corrente [ms].
 * @param duration_ms Durata della finestra di drop [ms] (0U = illimitata).
 * @param out_slot    Puntatore opzionale per ricevere lo slot assegnato.
 * @return true se inserita, false altrimenti.
 */
bool bridge_fault_runtime_inject_g4_timeout(uint32_t now_ms,
                                            uint32_t duration_ms,
                                            uint8_t *out_slot);

/**
 * @brief Preset runtime: inietta timeout simultaneo CAN RX di H7 e G4.
 * @param now_ms      Timestamp corrente [ms].
 * @param duration_ms Durata della finestra di drop [ms] (0U = illimitata).
 * @param out_slot    Puntatore opzionale per ricevere lo slot assegnato.
 * @return true se inserita, false altrimenti.
 */
bool bridge_fault_runtime_inject_dual_timeout(uint32_t now_ms,
                                              uint32_t duration_ms,
                                              uint8_t *out_slot);

/**
 * @brief Preset runtime: inietta perdita del link UART RX da STM32G0.
 * @param now_ms      Timestamp corrente [ms].
 * @param duration_ms Durata della finestra di drop [ms] (0U = illimitata).
 * @param out_slot    Puntatore opzionale per ricevere lo slot assegnato.
 * @return true se inserita, false altrimenti.
 */
bool bridge_fault_runtime_inject_g0_uart_loss(uint32_t now_ms,
                                              uint32_t duration_ms,
                                              uint8_t *out_slot);

/**
 * @brief Applica le regole runtime a un frame CAN (RX o TX).
 * @param point  Punto di applicazione (CAN_RX o CAN_TX).
 * @param frame  Frame CAN modificabile in-place.
 * @param now_ms Timestamp corrente [ms].
 * @return Esito dell'applicazione.
 */
bridge_fi_outcome_t bridge_fault_runtime_apply_can_frame(bridge_fi_point_t point,
                                                      rover_can_frame_t *frame,
                                                      uint32_t now_ms);

/**
 * @brief Applica le regole runtime a una cornice UART TX da 14 byte.
 * @param frame_id ID CAN incapsulato nella cornice UART.
 * @param tx_buf   Buffer da 14 byte modificabile in-place.
 * @param now_ms   Timestamp corrente [ms].
 * @return Esito dell'applicazione.
 */
bridge_fi_outcome_t bridge_fault_runtime_apply_uart_tx(uint16_t frame_id,
                                                    uint8_t tx_buf[ROVER_UART_FRAME_LEN],
                                                    uint32_t now_ms);

/**
 * @brief Applica le regole runtime a un singolo byte UART RX.
 * @param byte_val Puntatore al byte ricevuto.
 * @param now_ms   Timestamp corrente [ms].
 * @return Esito dell'applicazione.
 */
bridge_fi_outcome_t bridge_fault_runtime_apply_uart_rx_byte(uint8_t *byte_val,
                                                         uint32_t now_ms);

/**
 * @brief Copia in sicurezza le statistiche correnti di fault injection.
 * @param out_stats Puntatore alla struttura di destinazione.
 * @return true se la lettura e riuscita, false altrimenti.
 */
bool bridge_fault_runtime_get_stats(bridge_fi_stats_t *out_stats);

/**
 * @brief Azzera i contatori statistici runtime preservando le regole attive.
 */
void bridge_fault_runtime_reset_stats(void);

#else /* !CONFIG_BRIDGE_FAULT_INJECTION */

static inline void bridge_fault_runtime_init(void)
{
}

static inline void bridge_fault_runtime_clear_all(void)
{
}

static inline bool bridge_fault_runtime_add_rule(const bridge_fi_rule_t *rule,
                                                 uint8_t *out_slot)
{
    (void)rule;
    (void)out_slot;
    return false;
}

static inline bool bridge_fault_runtime_remove_rule(uint8_t slot)
{
    (void)slot;
    return false;
}

static inline bridge_fi_outcome_t bridge_fault_runtime_apply_can_frame(bridge_fi_point_t point,
                                                                     rover_can_frame_t *frame,
                                                                     uint32_t now_ms)
{
    (void)point;
    (void)frame;
    (void)now_ms;
    return BRIDGE_FI_OUTCOME_PASS;
}

static inline bridge_fi_outcome_t bridge_fault_runtime_apply_uart_tx(uint16_t frame_id,
                                                                   uint8_t tx_buf[ROVER_UART_FRAME_LEN],
                                                                   uint32_t now_ms)
{
    (void)frame_id;
    (void)tx_buf;
    (void)now_ms;
    return BRIDGE_FI_OUTCOME_PASS;
}

static inline bridge_fi_outcome_t bridge_fault_runtime_apply_uart_rx_byte(uint8_t *byte_val,
                                                                        uint32_t now_ms)
{
    (void)byte_val;
    (void)now_ms;
    return BRIDGE_FI_OUTCOME_PASS;
}

static inline bool bridge_fault_runtime_get_stats(bridge_fi_stats_t *out_stats)
{
    (void)out_stats;
    return false;
}

static inline void bridge_fault_runtime_reset_stats(void)
{
}

#endif /* CONFIG_BRIDGE_FAULT_INJECTION */

#endif /* BRIDGE_FAULT_RUNTIME_H */
