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
#define BRIDGE_STACK_RT_BYTES             (3072U)

/** @brief Soglia watchdog failover H7 -> G4 (allineata a ROVER_TIMEOUT_ESP32_FAILOVER_MS) [ms]. */
#define BRIDGE_TIMEOUT_H7_FAILOVER_MS     (150U)
/** @brief Soglia watchdog stop doppia board (allineata a ROVER_TIMEOUT_ESP32_STOP_MS) [ms]. */
#define BRIDGE_TIMEOUT_DUAL_STOP_MS       (200U)

/**
 * @brief Inizializza stato/metriche e crea staticamente i 5 task RT su Core 1.
 * @return true se tutti i moduli e task sono stati avviati correttamente, false altrimenti.
 */
bool bridge_tasks_start(void);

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
