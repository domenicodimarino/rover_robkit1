/**
 * @file bridge_timing.h
 * @brief Monitoraggio temporale WCET/WCRT, stub di carico e controllo deadline del bridge ESP32.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef BRIDGE_TIMING_H
#define BRIDGE_TIMING_H

#include <stdbool.h>
#include <stdint.h>

/** @brief Numero di microsecondi in un millisecondo. */
#define BRIDGE_US_PER_MS                  (1000U)

/** @brief Soglia di deadline miss consecutivi su task critico (allineata a rover_params.h). */
#define BRIDGE_MAX_DEADLINE_MISS          (3U)

/** @brief Budget stub nominale task_estop [us] (adeguato T14 su WCET reale T32-esp 303 us). */
#define BRIDGE_BUDGET_ESTOP_US            (350U)
/** @brief Budget stub nominale task_can_rx_fwd [us]. */
#define BRIDGE_BUDGET_CAN_RX_FWD_US       (400U)
/** @brief Budget stub nominale task_timeout [us]. */
#define BRIDGE_BUDGET_TIMEOUT_US          (300U)
/** @brief Budget stub nominale task_degraded [us]. */
#define BRIDGE_BUDGET_DEGRADED_US         (500U)
/** @brief Budget stub nominale task_status [us]. */
#define BRIDGE_BUDGET_STATUS_US           (600U)

/** @brief Deadline task_estop [us] (2 ms). */
#define BRIDGE_DEADLINE_ESTOP_US          (2000U)
/** @brief Deadline task_can_rx_fwd [us] (4 ms, pacing CAN). */
#define BRIDGE_DEADLINE_CAN_RX_FWD_US     (4000U)
/** @brief Deadline task_timeout [us] (10 ms). */
#define BRIDGE_DEADLINE_TIMEOUT_US        (10000U)
/** @brief Deadline task_degraded [us] (20 ms). */
#define BRIDGE_DEADLINE_DEGRADED_US       (20000U)
/** @brief Deadline task_status [us] (100 ms). */
#define BRIDGE_DEADLINE_STATUS_US         (100000U)

/** @brief Periodo minimo inter-arrival task_estop [ms]. */
#define BRIDGE_PERIOD_ESTOP_MIN_MS        (10U)
/** @brief Periodo nominale task_can_rx_fwd [ms]. */
#define BRIDGE_PERIOD_CAN_RX_FWD_MS       (4U)
/** @brief Periodo nominale task_timeout [ms]. */
#define BRIDGE_PERIOD_TIMEOUT_MS          (10U)
/** @brief Periodo nominale task_degraded [ms]. */
#define BRIDGE_PERIOD_DEGRADED_MS         (20U)
/** @brief Periodo nominale task_status [ms]. */
#define BRIDGE_PERIOD_STATUS_MS           (100U)

/** @brief Identificativo dei 5 task real-time del bridge su Core 1. */
typedef enum {
    BRIDGE_TASK_ESTOP      = 0, /**< Task sporadico E-Stop (priorita massima). */
    BRIDGE_TASK_CAN_RX_FWD = 1, /**< Task ricezione CAN e inoltro UART verso G0. */
    BRIDGE_TASK_TIMEOUT    = 2, /**< Task periodico controllo watchdog H7/G4 (10 ms). */
    BRIDGE_TASK_DEGRADED   = 3, /**< Task periodico gestione modalita degradata (20 ms). */
    BRIDGE_TASK_STATUS     = 4, /**< Task periodico telemetria ESP32_STATUS (100 ms). */
    BRIDGE_TASK_COUNT      = 5  /**< Numero totale di task monitorati. */
} bridge_task_id_t;

/** @brief Statistiche temporali raccolte per ciascun task del bridge. */
typedef struct {
    uint32_t runs;                   /**< Numero di esecuzioni completate. */
    uint32_t exec_min_us;            /**< Tempo di esecuzione minimo osservato [us]. */
    uint32_t exec_max_us;            /**< Tempo di esecuzione massimo osservato (WCET) [us]. */
    uint64_t exec_sum_us;            /**< Somma tempi di esecuzione per calcolo media [us]. */
    uint32_t resp_max_us;            /**< Response time massimo osservato (WCRT) [us]. */
    uint32_t deadline_misses;        /**< Numero totale di deadline miss. */
    uint32_t consecutive_misses;     /**< Contatore corrente di deadline miss consecutivi. */
    uint32_t max_consecutive_misses; /**< Picco massimo di deadline miss consecutivi. */
} bridge_task_stats_t;

/**
 * @brief Inizializza le strutture di raccolta metriche e azzera i carichi extra.
 */
void bridge_timing_init(void);

/**
 * @brief Azzera i contatori statistici di tutti i task (mantenendo i carichi extra).
 */
void bridge_timing_reset_all(void);

/**
 * @brief Restituisce il tempo monotono dal boot in microsecondi (risoluzione 1 us).
 * @return Timestamp corrente in microsecondi.
 */
uint64_t bridge_timing_now_us(void);

/**
 * @brief Restituisce il tempo monotono dal boot in millisecondi.
 * @return Timestamp corrente in millisecondi.
 */
uint32_t bridge_timing_now_ms(void);

/**
 * @brief Esegue uno stub di carico CPU deterministico senza cedere il core.
 * @param duration_us Durata del carico computazionale simulato [us].
 */
void bridge_stub_busy_wait_us(uint32_t duration_us);

/**
 * @brief Registra un job completato e verifica il vincolo di deadline.
 * @param id      Identificativo del task.
 * @param exec_us Tempo di esecuzione del job (end - start) [us].
 * @param resp_us Response time dal rilascio al completamento (end - release) [us].
 * @return true se un task critico ha raggiunto BRIDGE_MAX_DEADLINE_MISS consecutivi.
 */
bool bridge_timing_record(bridge_task_id_t id, uint32_t exec_us, uint32_t resp_us);

/**
 * @brief Imposta un carico computazionale extra su un task (hook per test deadline miss).
 * @param id       Identificativo del task target.
 * @param extra_us Microsecondi aggiuntivi da sommare al budget stub (0 = disabilitato).
 */
void bridge_timing_set_extra_load(bridge_task_id_t id, uint32_t extra_us);

/**
 * @brief Legge il carico computazionale extra attualmente impostato per un task.
 * @param id Identificativo del task.
 * @return Carico extra configurato [us].
 */
uint32_t bridge_timing_get_extra_load(bridge_task_id_t id);

/**
 * @brief Imposta il livello logico della sonda hardware WCET (GPIO 8 su ESP32-S3).
 * @param high true per livello alto, false per livello basso.
 */
void bridge_timing_probe_set(bool high);

/**
 * @brief Restituisce il numero totale di deadline miss cumulati su tutti i task RT.
 * @return Somma dei deadline miss registrati nei 5 task di Core 1.
 */
uint32_t bridge_timing_get_total_misses(void);

/**
 * @brief Stampa su seriale (da Core 0) la tabella WCET/WCRT/Miss e le stats FreeRTOS.
 * @param title Titolo descrittivo dello scenario o checkpoint.
 */
void bridge_timing_print_report(const char *title);

#endif /* BRIDGE_TIMING_H */
