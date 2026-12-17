/**
 * @file bridge_mode.h
 * @brief Gestione modi operativi, sincronizzazione e stato condiviso del bridge ESP32.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef BRIDGE_MODE_H
#define BRIDGE_MODE_H

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

/** @brief Bit EventGroup attivo esclusivamente in modalita NORMAL. */
#define BRIDGE_EVT_NORMAL_BIT         ((EventBits_t)(1UL << 0U))
/** @brief Bit EventGroup attivo esclusivamente in modalita DEGRADED. */
#define BRIDGE_EVT_DEGRADED_BIT       ((EventBits_t)(1UL << 1U))
/** @brief Bit EventGroup attivo in NORMAL o DEGRADED (azzerato in STOP). */
#define BRIDGE_EVT_NON_STOP_BIT       ((EventBits_t)(1UL << 2U))
/** @brief Bit EventGroup attivo esclusivamente in modalita STOP. */
#define BRIDGE_EVT_STOP_BIT           ((EventBits_t)(1UL << 3U))

/** @brief Timeout attesa mutex di stato condiviso [ms]. */
#define BRIDGE_MODE_MUTEX_TIMEOUT_MS  (5U)

/** @brief Modalita operative del bridge ESP32 (allineate a rover_op_mode_t). */
typedef enum {
    BRIDGE_MODE_INIT     = 0, /**< Fase di inizializzazione prima dell'avvio operativo. */
    BRIDGE_MODE_NORMAL   = 1, /**< Funzionamento nominale con master primario H7. */
    BRIDGE_MODE_DEGRADED = 2, /**< Failover su G4 a velocita limitata (H7 isolata). */
    BRIDGE_MODE_STOP     = 3  /**< Stato sicuro di arresto di emergenza. */
} bridge_mode_t;

/** @brief Causa dell'ingresso in modalita STOP. */
typedef enum {
    BRIDGE_STOP_NONE          = 0, /**< Nessuna condizione di arresto attiva. */
    BRIDGE_STOP_CAN_ESTOP     = 1, /**< Comando E-Stop ricevuto su bus CAN (0x10/0x11). */
    BRIDGE_STOP_DUAL_TIMEOUT  = 2, /**< Timeout contemporaneo H7 e G4 (200 ms). */
    BRIDGE_STOP_DEADLINE_MISS = 3  /**< Superata soglia di 3 deadline miss consecutivi. */
} bridge_stop_reason_t;

/** @brief Snapshot atomico dello stato condiviso letto dai task sotto mutex. */
typedef struct {
    bridge_mode_t mode;               /**< Modalita operativa corrente. */
    bridge_stop_reason_t stop_reason; /**< Causa dell'ultimo ingresso in STOP. */
    uint32_t h7_last_hb_ms;           /**< Timestamp ultimo heartbeat valido H7 [ms]. */
    uint32_t g4_last_hb_ms;           /**< Timestamp ultimo heartbeat valido G4 [ms]. */
    bool h7_isolated;                 /**< True se H7 e stata isolata logicamente. */
    bool g4_isolated;                 /**< True se G4 e stata isolata logicamente. */
    uint32_t mode_transitions;        /**< Numero totale di transizioni di modo. */
    uint32_t recovery_denied_count;   /**< Numero di richieste di ripristino rifiutate. */
} bridge_mode_snapshot_t;

/**
 * @brief Inizializza mutex statico (Priority Inheritance), EventGroup e stato iniziale.
 * @return true se l'inizializzazione e riuscita, false altrimenti.
 */
bool bridge_mode_init(void);

/**
 * @brief Avvia la modalita NORMAL da INIT e inizializza i timestamp di heartbeat.
 * @param now_ms Tempo corrente in millisecondi.
 * @return true se la transizione e avvenuta, false altrimenti.
 */
bool bridge_mode_start_normal(uint32_t now_ms);

/**
 * @brief Commuta da NORMAL a DEGRADED isolando la board primaria H7 se richiesto.
 * @param isolate_h7 true per marcare H7 come isolata.
 * @return true se il sistema e entrato in DEGRADED, false se bloccato (es. in STOP).
 */
bool bridge_mode_enter_degraded(bool isolate_h7);

/**
 * @brief Forza immediatamente la modalita STOP e disabilita i task non critici.
 * @param reason Causa dell'arresto di emergenza.
 */
void bridge_mode_enter_stop(bridge_stop_reason_t reason);

/**
 * @brief Richiede il ripristino a NORMAL (ammesso solo da fermo e su comando operatore).
 * @param rover_stopped true se il veicolo e fermo.
 * @param operator_cmd  true se l'operatore ha impartito il comando di ripresa.
 * @param now_ms        Tempo corrente in millisecondi per resettare i watchdog.
 * @return true se il ripristino e stato accettato, false se rifiutato.
 */
bool bridge_mode_request_normal(bool rover_stopped, bool operator_cmd, uint32_t now_ms);

/**
 * @brief Sincronizza modo operativo, motivo STOP e flag isolamento dallo stato dell'arbitro.
 * @param mode        Modalita operativa corrente dell'arbitro.
 * @param stop_reason Motivo dell'arresto di emergenza associato.
 * @param h7_isolated True se H7 e isolata permanentemente.
 * @param g4_isolated True se G4 e isolata permanentemente.
 */
void bridge_mode_sync_arbiter(bridge_mode_t mode,
                              bridge_stop_reason_t stop_reason,
                              bool h7_isolated,
                              bool g4_isolated);

/**
 * @brief Aggiorna il timestamp dell'ultimo heartbeat valido di H7 o G4.
 * @param is_h7  true per H7, false per G4.
 * @param now_ms Timestamp corrente in millisecondi.
 */
void bridge_mode_update_heartbeat(bool is_h7, uint32_t now_ms);

/**
 * @brief Copia in modo atomico lo stato condiviso corrente sotto mutex.
 * @param out_snap Puntatore alla struttura di destinazione.
 * @return true se la lettura e riuscita, false altrimenti.
 */
bool bridge_mode_get_snapshot(bridge_mode_snapshot_t *out_snap);

/**
 * @brief Attende che uno o piu bit dell'EventGroup di modo siano attivi.
 * @param bits          Maschera di bit BRIDGE_EVT_* da attendere.
 * @param timeout_ticks Timeout massimo di attesa in tick FreeRTOS.
 * @return Maschera di bit correntemente attivi nell'EventGroup.
 */
EventBits_t bridge_mode_wait_bits(EventBits_t bits, TickType_t timeout_ticks);

/**
 * @brief Restituisce il nome leggibile di una modalita operativa.
 * @param mode Modalita operativa.
 * @return Puntatore a stringa costante.
 */
const char *bridge_mode_to_str(bridge_mode_t mode);

/**
 * @brief Restituisce il nome leggibile di una causa di arresto.
 * @param reason Causa di arresto.
 * @return Puntatore a stringa costante.
 */
const char *bridge_stop_reason_to_str(bridge_stop_reason_t reason);

#endif /* BRIDGE_MODE_H */
