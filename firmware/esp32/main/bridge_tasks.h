/**
 * @file bridge_tasks.h
 * @brief Definizione dei 5 task FreeRTOS real-time del bridge ESP32-S3 su Core 1.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef BRIDGE_TASKS_H
#define BRIDGE_TASKS_H

#include <stdbool.h>
#include <stdint.h>

#include "bridge_arbiter.h"
#include "bridge_mode.h"

/** @brief Core dedicato al task set hard real-time (APP_CPU, uniprocessore deterministico). */
#define BRIDGE_CORE_RT                    (1)

/** @brief Priorita FreeRTOS task_estop (massima, sporadico di emergenza). */
#define BRIDGE_PRIO_ESTOP                 (20U)
/** @brief Priorita FreeRTOS task_can_rx_fwd (Rate Monotonic: T = 4 ms). */
#define BRIDGE_PRIO_CAN_RX_FWD            (18U)
/** @brief Priorita FreeRTOS task_timeout (Rate Monotonic: T = 10 ms). */
#define BRIDGE_PRIO_TIMEOUT               (15U)
/** @brief Priorita FreeRTOS task_degraded (Rate Monotonic: T = 20 ms). */
#define BRIDGE_PRIO_DEGRADED              (12U)
/** @brief Priorita FreeRTOS task_status (Rate Monotonic: T = 100 ms). */
#define BRIDGE_PRIO_STATUS                (8U)

/** @brief Dimensione stack statico per ciascun task RT su Core 1 [byte]. */
#define BRIDGE_STACK_RT_BYTES             (4096U)

/** @brief Soglia watchdog failover H7 -> G4 (allineata a ROVER_TIMEOUT_ESP32_FAILOVER_MS) [ms]. */
#define BRIDGE_TIMEOUT_H7_FAILOVER_MS     (150U)
/** @brief Soglia watchdog stop doppia board (allineata a ROVER_TIMEOUT_ESP32_STOP_MS) [ms]. */
#define BRIDGE_TIMEOUT_DUAL_STOP_MS       (200U)
/** @brief Periodo di ripetizione frame ESTOP_ESP32 verso G0/CAN durante stato STOP [ms]. */
#define BRIDGE_ESTOP_REPEAT_PERIOD_MS     (50U)
/** @brief Timeout acquisizione mutex stato arbitro [ms]. */
#define BRIDGE_ARBITER_LOCK_TIMEOUT_MS    (2U)

/**
 * @brief Inizializza stato/metriche e crea staticamente i 5 task RT su Core 1.
 * @return true se tutti i moduli e task sono stati avviati correttamente, false altrimenti.
 */
bool bridge_tasks_start(void);

/**
 * @brief Avvia l'arbitro ESP32 in modalita NORMAL inizializzando i watchdog al tempo corrente.
 * @param now_ms Timestamp corrente in millisecondi.
 * @return true se la transizione INIT -> NORMAL e riuscita, false altrimenti.
 */
bool bridge_tasks_arbiter_start_normal(uint32_t now_ms);

/**
 * @brief Copia in sicurezza uno snapshot completo dello stato corrente dell'arbitro.
 * @param out_snap Puntatore alla struttura snapshot di destinazione.
 * @return true se la lettura e riuscita, false altrimenti.
 */
bool bridge_tasks_get_arbiter_snapshot(bridge_arbiter_snapshot_t *out_snap);

/**
 * @brief Richiede il ripristino dell'arbitro da STOP/DEGRADED preservando gli isolamenti.
 * @param rover_stopped True se il rover e fermo.
 * @param operator_cmd  True se l'operatore ha comandato la ripresa.
 * @param now_ms        Timestamp corrente in millisecondi.
 * @return true se il ripristino e stato accettato, false altrimenti.
 */
bool bridge_tasks_arbiter_request_recovery(bool rover_stopped,
                                           bool operator_cmd,
                                           uint32_t now_ms);

/**
 * @brief Notifica immediatamente task_estop con la causa specificata.
 * @param reason Causa dell'arresto di emergenza.
 */
void bridge_tasks_trigger_estop(bridge_stop_reason_t reason);

/**
 * @brief Configura gli heartbeat simulati di H7 e G4 (usato in fase stub/test).
 * @param h7_alive true per simulare heartbeat H7 attivo.
 * @param g4_alive true per simulare heartbeat G4 attivo.
 */
void bridge_tasks_set_sim_boards(bool h7_alive, bool g4_alive);

#endif /* BRIDGE_TASKS_H */
