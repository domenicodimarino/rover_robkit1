/**
 * @file    g4_mode.h
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Gestione pura delle modalita operative e transizioni RTSA della board STM32G4.
 *
 * Modulo privo di dipendenze HAL/FreeRTOS per consentire unit test su host PC e
 * futura integrazione diretta con lo schema comune di cambio modo (T11).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G4_MODE_H
#define G4_MODE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "rover_params.h"

/** @brief Causa dell'ingresso della board STM32G4 in modalita STOP. */
typedef enum {
    G4_STOP_NONE           = 0, /**< Nessuna condizione di arresto attiva. */
    G4_STOP_BTN_ESTOP      = 1, /**< Pulsante rosso di emergenza locale (PB1). */
    G4_STOP_BTN_STOP       = 2, /**< Pulsante stop/ripresa del joystick (PB2). */
    G4_STOP_CAN_ESTOP      = 3, /**< Messaggio di emergenza ricevuto da H7 o ESP32. */
    G4_STOP_DEADLINE_MISS  = 4, /**< Raggiunti 3 deadline miss consecutivi su task critico. */
    G4_STOP_FAULT_CRITICAL = 5  /**< Guasto grave o soglia critica temperatura/batteria. */
} g4_stop_reason_t;

/** @brief Stato operativo interno della board STM32G4 (protetto da mutex a livello RTOS). */
typedef struct {
    rover_op_mode_t  mode;                  /**< Modalita operativa corrente (rover_op_mode_t). */
    g4_stop_reason_t stop_reason;           /**< Causa dell'ultimo ingresso in STOP. */
    bool             h7_isolated;           /**< True se H7 e stata esclusa (permanente fino a spegnimento). */
    bool             tx_inhibited;          /**< True se la trasmissione e inibita (es. 3 deadline miss). */
    uint32_t         transitions;           /**< Contatore totale transizioni di modalita. */
    uint32_t         recovery_denied_count; /**< Contatore richieste di ripresa rifiutate. */
} g4_mode_state_t;

/**
 * @brief Inizializza lo stato operativo della G4 in ROVER_MODE_INIT.
 * @param st Puntatore allo stato da inizializzare.
 */
void g4_mode_init(g4_mode_state_t *st);

/**
 * @brief Effettua la transizione iniziale ROVER_MODE_INIT -> ROVER_MODE_NORMAL.
 * @param st Puntatore allo stato operativo.
 * @return true se la transizione e avvenuta, false altrimenti.
 */
bool g4_mode_start_normal(g4_mode_state_t *st);

/**
 * @brief Commuta verso modalita degradata (L1 o L2) senza mai uscire da STOP.
 *
 * Da NORMAL consente ingresso in DEGRADED_L1 o DEGRADED_L2; da DEGRADED_L1
 * consente ulteriore degradazione verso DEGRADED_L2.
 *
 * @param st         Puntatore allo stato operativo.
 * @param target     Livello degradato richiesto (ROVER_MODE_DEGRADED_L1 o ROVER_MODE_DEGRADED_L2).
 * @param isolate_h7 true per marcare H7 come isolata permanentemente fino allo spegnimento.
 * @return true se la modalita e cambiata (o e stato impostato l'isolamento H7), false altrimenti.
 */
bool g4_mode_enter_degraded(g4_mode_state_t *st, rover_op_mode_t target, bool isolate_h7);

/**
 * @brief Sincronizza la modalita G4 con la decisione del supervisore (incluse risalite DEGRADED -> NORMAL).
 *
 * Non esce mai da ROVER_MODE_STOP (stato terminale fino a spegnimento) ne revoca
 * h7_isolated (isolamento permanente, Spec. Sez. 4.5). Se h7_isolated e attivo,
 * una richiesta di rientro a ROVER_MODE_NORMAL viene trattenuta a ROVER_MODE_DEGRADED_L1.
 *
 * @param st         Puntatore allo stato operativo.
 * @param target     Modalita target (NORMAL, DEGRADED_L1 o DEGRADED_L2).
 * @param isolate_h7 true per marcare H7 come isolata permanentemente.
 * @return true se la modalita o il flag h7_isolated sono cambiati, false altrimenti.
 */
bool g4_mode_sync_supervisor(g4_mode_state_t *st, rover_op_mode_t target, bool isolate_h7);

/**
 * @brief Forza immediatamente lo stato sicuro ROVER_MODE_STOP.
 *
 * Se la causa e G4_STOP_DEADLINE_MISS, imposta anche tx_inhibited = true affinche la G4
 * smetta di trasmettere sul bus CAN e l'altra board possa escluderla (Spec. Sez. 4.8).
 *
 * @param st     Puntatore allo stato operativo.
 * @param reason Causa dell'arresto di emergenza.
 */
void g4_mode_enter_stop(g4_mode_state_t *st, g4_stop_reason_t reason);

/**
 * @brief Valuta la richiesta di ripresa della marcia (solo da fermo e su comando operatore).
 *
 * Se tx_inhibited e attivo (guasto deadline), il ripristino e sempre rifiutato.
 * Se h7_isolated e attivo, la board riprende in ROVER_MODE_DEGRADED_L1 per rispettare
 * la regola di esclusione permanente fino allo spegnimento (Spec. Sez. 4.5).
 *
 * @param st            Puntatore allo stato operativo.
 * @param rover_stopped true se il rover e fermo.
 * @param operator_cmd  true se l'operatore ha confermato il comando di ripresa.
 * @return true se la richiesta e stata accettata, false se rifiutata.
 */
bool g4_mode_request_resume(g4_mode_state_t *st, bool rover_stopped, bool operator_cmd);

/**
 * @brief Indica se una modalita corrisponde a funzionamento degradato (L1 o L2).
 * @param mode Modalita operativa da interrogare.
 * @return true se DEGRADED_L1 o DEGRADED_L2, false altrimenti.
 */
bool g4_mode_is_degraded(rover_op_mode_t mode);

/**
 * @brief Restituisce il nome testuale della modalita operativa.
 * @param mode Modalita operativa.
 * @return Puntatore a stringa costante ASCII.
 */
const char *g4_mode_to_str(rover_op_mode_t mode);

/**
 * @brief Restituisce il nome testuale della causa di arresto.
 * @param reason Causa di arresto.
 * @return Puntatore a stringa costante ASCII.
 */
const char *g4_stop_reason_to_str(g4_stop_reason_t reason);

#ifdef __cplusplus
}
#endif

#endif /* G4_MODE_H */
