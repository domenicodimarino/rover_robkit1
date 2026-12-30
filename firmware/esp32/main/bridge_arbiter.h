/**
 * @file bridge_arbiter.h
 * @brief Arbitro puro C per ridondanza H7/G4, failover 150 ms, doppia avaria 200 ms ed ESP32_STATUS (0x58).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef BRIDGE_ARBITER_H
#define BRIDGE_ARBITER_H

#include <stdbool.h>
#include <stdint.h>

#include "rover.h"
#include "rover_msg.h"
#include "rover_params.h"

/** @brief Soglia failover H7 -> G4 su silenzio CAN [ms]. */
#define BRIDGE_ARB_FAILOVER_TIMEOUT_MS   (ROVER_TIMEOUT_ESP32_FAILOVER_MS)
/** @brief Soglia stop doppia avaria o perdita board attiva in DEGRADED [ms]. */
#define BRIDGE_ARB_DUAL_STOP_TIMEOUT_MS  (ROVER_TIMEOUT_ESP32_STOP_MS)
/** @brief Valore massimo di saturazione contatori errori in ESP32_STATUS (uint8_t). */
#define BRIDGE_ARB_ERR_CNT_MAX           (255U)

/** @brief Bit fault ESP32_STATUS: timeout heartbeat H7 (>= 150 ms). */
#define BRIDGE_ARB_FAULT_H7_TIMEOUT      (0x0001U)
/** @brief Bit fault ESP32_STATUS: timeout heartbeat G4 (>= 150/200 ms). */
#define BRIDGE_ARB_FAULT_G4_TIMEOUT      (0x0002U)
/** @brief Bit fault ESP32_STATUS: H7 isolata da comando esplicito (0x18/0x19). */
#define BRIDGE_ARB_FAULT_H7_ISOLATED_CMD (0x0004U)
/** @brief Bit fault ESP32_STATUS: G4 isolata da comando esplicito (0x18/0x19). */
#define BRIDGE_ARB_FAULT_G4_ISOLATED_CMD (0x0008U)
/** @brief Bit fault ESP32_STATUS: doppia avaria H7 + G4 (200 ms). */
#define BRIDGE_ARB_FAULT_DUAL_TIMEOUT    (0x0010U)
/** @brief Bit fault ESP32_STATUS: E-Stop ricevuto da H7 o G4 su bus CAN. */
#define BRIDGE_ARB_FAULT_CAN_ESTOP       (0x0020U)
/** @brief Bit fault ESP32_STATUS: deadline miss critico (3 consecutivi su task RT). */
#define BRIDGE_ARB_FAULT_DEADLINE_MISS   (0x0040U)
/** @brief Bit fault ESP32_STATUS: link UART verso G0 scaduto (>= 250 ms). */
#define BRIDGE_ARB_FAULT_G0_TIMEOUT      (0x0080U)
/** @brief Bit fault ESP32_STATUS: rilevato almeno un evento bus-off TWAI. */
#define BRIDGE_ARB_FAULT_CAN_BUS_OFF     (0x0100U)
/** @brief Bit fault ESP32_STATUS: arbitro attualmente in stato sicuro STOP. */
#define BRIDGE_ARB_FAULT_STOP_ACTIVE     (0x0200U)

/** @brief Stato della macchina a stati dell'arbitro ESP32. */
typedef enum {
    BRIDGE_ARB_MODE_INIT     = 0, /**< Inizializzazione prima dell'avvio operativo. */
    BRIDGE_ARB_MODE_NORMAL   = 1, /**< Nominale: H7 comanda, G4 in standby caldo. */
    BRIDGE_ARB_MODE_DEGRADED = 2, /**< Degradata: una board isolata, l'altra comanda. */
    BRIDGE_ARB_MODE_STOP     = 3  /**< Stato sicuro di arresto (nessun CMD inoltrato). */
} bridge_arbiter_mode_t;

/** @brief Causa dell'ultimo ingresso in stato sicuro STOP. */
typedef enum {
    BRIDGE_ARB_STOP_NONE          = 0, /**< Nessuna condizione di arresto attiva. */
    BRIDGE_ARB_STOP_CAN_ESTOP_H7  = 1, /**< Ricevuto ESTOP_H7 (0x10) su CAN. */
    BRIDGE_ARB_STOP_CAN_ESTOP_G4  = 2, /**< Ricevuto ESTOP_G4 (0x11) o CMD_G4 STOP (0x21) a G4 master. */
    BRIDGE_ARB_STOP_DUAL_TIMEOUT  = 3, /**< Perdita entrambe le board o board attiva (200 ms). */
    BRIDGE_ARB_STOP_DEADLINE_MISS = 4, /**< Tre deadline miss consecutivi su task RT. */
    BRIDGE_ARB_STOP_BOTH_ISOLATED = 5, /**< Entrambe le board isolate permanentemente. */
    BRIDGE_ARB_STOP_EXTERNAL      = 6  /**< Arresto richiesto da evento locale/esterno. */
} bridge_arbiter_stop_reason_t;

/** @brief Azioni emesse dall'arbitro al chiamante RT su ogni evento RX/tick. */
typedef struct {
    bool forward_to_uart;                        /**< True se il CMD ricevuto va inoltrato al G0. */
    bool entered_degraded;                       /**< True se la chiamata ha causato NORMAL -> DEGRADED. */
    bool trigger_estop;                          /**< True se la chiamata richiede ingresso/notifica STOP. */
    bridge_arbiter_stop_reason_t estop_reason;   /**< Causa di arresto associata a trigger_estop. */
    bool reset_uart_rx_seq;                      /**< True sul fronte di perdita G0 per reset seq_rx UART. */
} bridge_arbiter_action_t;

/** @brief Contatori diagnostici dell'arbitro ESP32. */
typedef struct {
    uint32_t fwd_h7_cmds;            /**< Comandi 0x20 CMD_H7 autorizzati all'inoltro UART. */
    uint32_t fwd_g4_cmds;            /**< Comandi 0x21 CMD_G4 autorizzati all'inoltro UART. */
    uint32_t rx_standby_g4_cmds;     /**< Comandi 0x21 ricevuti in NORMAL (non inoltrati). */
    uint32_t rx_ignored_isolated;    /**< Frame ricevuti da board gia isolate (ignorati). */
    uint32_t rx_ignored_non_master;  /**< ESTOP/ISOLATE da G4 ignorati finche H7 e viva (Spec. 4.5). */
    uint32_t rx_dropped_stop;        /**< Comandi scartati perche arbitro in STOP o INIT. */
    uint32_t failover_h7_to_g4_count;/**< Numero di transizioni verso master G4. */
    uint32_t g4_isolated_count;      /**< Numero di isolamenti di G4 con master H7. */
    uint32_t estop_events;           /**< Numero di ingressi in stato STOP. */
    uint32_t g0_timeout_events;      /**< Numero di eventi perdita liveness G0 su UART. */
    uint32_t mode_transitions;       /**< Numero totale di transizioni di stato. */
    uint32_t recovery_denied_count;  /**< Numero di richieste recovery rifiutate. */
} bridge_arbiter_stats_t;

/** @brief Snapshot atomico dello stato dell'arbitro per telemetria, log e diagnostica. */
typedef struct {
    bridge_arbiter_mode_t mode;               /**< Modalita corrente dell'arbitro. */
    rover_active_master_t active_master;      /**< Master attivo (NONE, H7, G4). */
    uint8_t isolated_mask;                    /**< Bitmask board isolate (ROVER_ISOLATED_*). */
    bridge_arbiter_stop_reason_t stop_reason; /**< Causa dell'ultimo ingresso in STOP. */
    uint16_t fault_flags;                     /**< Bitmask fault ESP32_STATUS (BRIDGE_ARB_FAULT_*). */
    uint32_t h7_last_hb_ms;                   /**< Timestamp ultimo frame valido H7 [ms]. */
    uint32_t g4_last_hb_ms;                   /**< Timestamp ultimo frame valido G4 [ms]. */
    bool g0_alive;                            /**< Stato corrente liveness UART verso G0. */
    bridge_arbiter_stats_t stats;             /**< Contatori diagnostici cumulativi. */
} bridge_arbiter_snapshot_t;

/** @brief Contesto completo (senza dipendenze OS/HW) dell'arbitro ESP32. */
typedef struct {
    bridge_arbiter_mode_t mode;               /**< Modalita corrente. */
    rover_active_master_t active_master;      /**< Board master attiva corrente. */
    uint8_t isolated_mask;                    /**< Bitmask isolamento permanente H7/G4. */
    bridge_arbiter_stop_reason_t stop_reason; /**< Causa STOP attiva/ultima. */
    uint16_t fault_flags;                     /**< Bitmask fault cumulativa/attiva. */
    uint32_t h7_last_hb_ms;                   /**< Timestamp ultimo frame valido H7 [ms]. */
    uint32_t g4_last_hb_ms;                   /**< Timestamp ultimo frame valido G4 [ms]. */
    bool g0_alive;                            /**< Liveness corrente G0 UART. */
    bool g0_seen_alive;                       /**< True dopo almeno un ciclo G0 vivo (per fronte perdita). */
    uint8_t status_tx_seq;                    /**< Contatore seq per TX periodica ESP32_STATUS (0x58). */
    bridge_arbiter_stats_t stats;             /**< Contatori statistici. */
} bridge_arbiter_t;

/**
 * @brief Inizializza il contesto dell'arbitro nello stato INIT.
 * @param arb Puntatore al contesto arbitro da inizializzare.
 */
void bridge_arbiter_init(bridge_arbiter_t *arb);

/**
 * @brief Avvia l'arbitro in modalita NORMAL selezionando H7 come master primario.
 * @param arb    Puntatore al contesto arbitro.
 * @param now_ms Timestamp corrente in millisecondi per inizializzare i watchdog.
 * @return true se la transizione INIT -> NORMAL e avvenuta, false altrimenti.
 */
bool bridge_arbiter_start(bridge_arbiter_t *arb, uint32_t now_ms);

/**
 * @brief Elabora un frame CAN validato (CRC/seq gia verificati) e decide le azioni RT.
 * @param arb        Puntatore al contesto arbitro.
 * @param frame      Puntatore al frame CAN ricevuto.
 * @param now_ms     Timestamp corrente in millisecondi.
 * @param out_action Struttura azioni in uscita (sempre azzerata all'ingresso).
 */
void bridge_arbiter_on_can_rx(bridge_arbiter_t *arb,
                              const rover_can_frame_t *frame,
                              uint32_t now_ms,
                              bridge_arbiter_action_t *out_action);

/**
 * @brief Aggiorna la liveness UART di STM32G0 (attivo in tutti i modi, incluso STOP).
 * @param arb        Puntatore al contesto arbitro.
 * @param g0_alive   Esito corrente di bridge_uart_is_g0_alive().
 * @param out_action Struttura azioni in uscita (reset_uart_rx_seq su fronte di perdita G0).
 */
void bridge_arbiter_update_g0_liveness(bridge_arbiter_t *arb,
                                       bool g0_alive,
                                       bridge_arbiter_action_t *out_action);

/**
 * @brief Esegue il controllo periodico (10 ms) di watchdog H7/G4 e liveness UART G0.
 * @param arb        Puntatore al contesto arbitro.
 * @param now_ms     Timestamp corrente in millisecondi.
 * @param g0_alive   Esito corrente di bridge_uart_is_g0_alive().
 * @param out_action Struttura azioni in uscita (sempre azzerata all'ingresso).
 */
void bridge_arbiter_tick(bridge_arbiter_t *arb,
                         uint32_t now_ms,
                         bool g0_alive,
                         bridge_arbiter_action_t *out_action);

/**
 * @brief Forza l'ingresso immediato in stato sicuro STOP per una causa esterna/RT.
 * @param arb    Puntatore al contesto arbitro.
 * @param reason Causa di arresto da registrare.
 */
void bridge_arbiter_force_stop(bridge_arbiter_t *arb,
                               bridge_arbiter_stop_reason_t reason);

/**
 * @brief Richiede il ripristino operativo (ammesso solo da fermo e su comando operatore).
 * @note  Le board gia isolate in isolated_mask restano isolate fino allo spegnimento.
 * @param arb           Puntatore al contesto arbitro.
 * @param rover_stopped True se il rover e fermo.
 * @param operator_cmd  True se l'operatore ha comandato la ripresa.
 * @param now_ms        Timestamp corrente in millisecondi per resettare i watchdog vivi.
 * @return true se il ripristino e stato accettato, false se rifiutato.
 */
bool bridge_arbiter_request_recovery(bridge_arbiter_t *arb,
                                     bool rover_stopped,
                                     bool operator_cmd,
                                     uint32_t now_ms);

/**
 * @brief Costruisce e finalizza (seq + CRC-8) il frame CAN ESP32_STATUS (0x58).
 * @param arb            Puntatore al contesto arbitro (aggiorna status_tx_seq).
 * @param can_err_total  Totale errori CAN da saturare a 255.
 * @param uart_err_total Totale errori UART da saturare a 255.
 * @param can_bus_off    True se il controller TWAI ha registrato almeno un bus-off.
 * @param out_frame      Puntatore al frame CAN di uscita (ID 0x58, DLC 8).
 * @return true se il frame e stato costruito e finalizzato, false se parametri invalidi.
 */
bool bridge_arbiter_build_status_frame(bridge_arbiter_t *arb,
                                       uint32_t can_err_total,
                                       uint32_t uart_err_total,
                                       bool can_bus_off,
                                       rover_can_frame_t *out_frame);

/**
 * @brief Copia in sicurezza uno snapshot completo dello stato dell'arbitro.
 * @param arb      Puntatore al contesto arbitro.
 * @param out_snap Puntatore alla struttura snapshot di destinazione.
 * @return true se la lettura e riuscita, false se parametri invalidi.
 */
bool bridge_arbiter_get_snapshot(const bridge_arbiter_t *arb,
                                 bridge_arbiter_snapshot_t *out_snap);

/**
 * @brief Restituisce la descrizione leggibile di una causa di arresto dell'arbitro.
 * @param reason Causa di arresto.
 * @return Puntatore a stringa costante.
 */
const char *bridge_arbiter_stop_reason_to_str(bridge_arbiter_stop_reason_t reason);

#endif /* BRIDGE_ARBITER_H */
