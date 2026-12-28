/**
 * @file    g4_timing.h
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Monitoraggio temporale WCET/WCRT, controllo deadline, precedenze e export CSV rtsa.
 *
 * Modulo puro senza dipendenze HAL/FreeRTOS (e senza stdio.h) per verifica su host PC,
 * conformita MISRA-C e futura integrazione con il monitor comune (T12).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G4_TIMING_H
#define G4_TIMING_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rover_params.h"

/** @brief Microsecondi in un millisecondo. */
#define G4_US_PER_MS                    (1000U)

/** @brief Periodo minimo inter-arrival task Stop [ms]. */
#define G4_PERIOD_STOP_MIN_MS           (10U)
/** @brief Periodo task Temperatura/Batteria [ms] (ROVER_PERIOD_FAST_MS). */
#define G4_PERIOD_TEMP_MS               ROVER_PERIOD_FAST_MS
/** @brief Periodo task Supervisione normale [ms] (ROVER_PERIOD_SUPERVISOR_MS). */
#define G4_PERIOD_SUPERVISION_MS        ROVER_PERIOD_SUPERVISOR_MS
/** @brief Periodo task Modalita Degradata [ms] (ROVER_PERIOD_SUPERVISOR_MS). */
#define G4_PERIOD_DEGRADED_MS           ROVER_PERIOD_SUPERVISOR_MS
/** @brief Periodo nominale task Trasmissione post-supervisione [ms]. */
#define G4_PERIOD_TX_MS                 ROVER_PERIOD_SUPERVISOR_MS
/** @brief Periodo task Sonar F-L-F-R [ms] (ROVER_PERIOD_SONAR_MS). */
#define G4_PERIOD_SONAR_MS              ROVER_PERIOD_SONAR_MS
/** @brief Periodo task Diagnostica [ms] (ROVER_PERIOD_SLOW_MS). */
#define G4_PERIOD_DIAG_MS               ROVER_PERIOD_SLOW_MS

/** @brief Deadline relativa task Stop [us] (2 ms). */
#define G4_DEADLINE_STOP_US             (2000U)
/** @brief Deadline relativa task Temperatura/Batteria [us] (10 ms). */
#define G4_DEADLINE_TEMP_US             (G4_PERIOD_TEMP_MS * G4_US_PER_MS)
/** @brief Deadline relativa task Supervisione [us] (20 ms). */
#define G4_DEADLINE_SUPERVISION_US      (G4_PERIOD_SUPERVISION_MS * G4_US_PER_MS)
/** @brief Deadline relativa task Degradata [us] (20 ms). */
#define G4_DEADLINE_DEGRADED_US         (G4_PERIOD_DEGRADED_MS * G4_US_PER_MS)
/** @brief Deadline relativa task Trasmissione [us] (20 ms). */
#define G4_DEADLINE_TX_US               (G4_PERIOD_TX_MS * G4_US_PER_MS)
/** @brief Deadline relativa task Sonar [us] (40 ms). */
#define G4_DEADLINE_SONAR_US            (G4_PERIOD_SONAR_MS * G4_US_PER_MS)
/** @brief Deadline relativa task Diagnostica [us] (100 ms). */
#define G4_DEADLINE_DIAG_US             (G4_PERIOD_DIAG_MS * G4_US_PER_MS)

/** @brief Budget WCET stub nominale task Stop [us]. */
#define G4_BUDGET_STOP_US               (150U)
/** @brief Budget WCET stub nominale task Temperatura/Batteria [us]. */
#define G4_BUDGET_TEMP_US               (400U)
/** @brief Budget WCET stub nominale task Supervisione [us]. */
#define G4_BUDGET_SUPERVISION_US        (1200U)
/** @brief Budget WCET stub nominale task Degradata [us]. */
#define G4_BUDGET_DEGRADED_US           (800U)
/** @brief Budget WCET stub nominale task Trasmissione [us]. */
#define G4_BUDGET_TX_US                 (500U)
/** @brief Budget WCET stub nominale task Sonar [us]. */
#define G4_BUDGET_SONAR_US              (450U)
/** @brief Budget WCET stub nominale task Diagnostica [us]. */
#define G4_BUDGET_DIAG_US               (900U)

/** @brief Identificativi dei 7 task real-time della board STM32G4 (ordine RM). */
typedef enum {
    G4_TASK_STOP        = 0, /**< Stop di emergenza (a evento, priorita massima). */
    G4_TASK_TEMP        = 1, /**< Acquisizione temperatura MCU (ADC1_IN16) e batteria VBAT (10 ms). */
    G4_TASK_SUPERVISION = 2, /**< Supervisione normale e controllo direzione (20 ms). */
    G4_TASK_DEGRADED    = 3, /**< Supervisione in modalita degradata L1/L2 (20 ms). */
    G4_TASK_TX          = 4, /**< Trasmissione CAN/UART post-supervisione (precedenza 20 ms). */
    G4_TASK_SONAR       = 5, /**< Scansione 3 sonar F-L-F-R (40 ms/slot). */
    G4_TASK_DIAG        = 6, /**< Diagnostica e telemetria RTSA (100 ms, salta in STOP). */
    G4_TASK_COUNT       = 7  /**< Numero totale di task monitorati su G4. */
} g4_task_id_t;

/** @brief Specifiche statiche di ciascun task G4. */
typedef struct {
    const char *name;        /**< Nome descrittivo del task. */
    uint32_t    period_ms;   /**< Periodo nominale o inter-arrival minimo [ms]. */
    uint32_t    deadline_us; /**< Deadline relativa [us]. */
    uint32_t    budget_us;   /**< Budget computazionale stub nominale [us]. */
    bool        is_critical; /**< True se 3 deadline miss consecutivi forzano STOP + inibizione TX. */
} g4_task_spec_t;

/** @brief Statistiche temporali aggregate per singolo task. */
typedef struct {
    uint32_t runs;                   /**< Numero di job completati. */
    uint32_t exec_min_us;            /**< Tempo netto minimo di CPU osservato [us]. */
    uint32_t exec_max_us;            /**< Tempo netto massimo di CPU osservato (WCET) [us]. */
    uint64_t exec_sum_us;            /**< Somma tempi di esecuzione per media [us]. */
    uint32_t resp_max_us;            /**< Tempo di risposta massimo osservato (WCRT) [us]. */
    uint32_t deadline_misses;        /**< Contatore totale deadline miss. */
    uint32_t consecutive_misses;     /**< Contatore corrente deadline miss consecutivi. */
    uint32_t max_consecutive_misses; /**< Picco massimo di deadline miss consecutivi. */
} g4_task_stats_t;

/** @brief Campione temporale singolo conforme allo schema CSV rtsa (log_format.md Sez. 3.5). */
typedef struct {
    uint32_t     t_ms;        /**< Timestamp in millisecondi dal boot. */
    g4_task_id_t task_id;     /**< Identificativo task G4. */
    uint32_t     release_us;  /**< Istante nominale di rilascio [us]. */
    uint32_t     start_us;    /**< Istante effettivo di inizio esecuzione [us]. */
    uint32_t     finish_us;   /**< Istante di completamento [us]. */
    uint32_t     exec_us;     /**< Tempo netto di CPU [us]. */
    uint32_t     resp_us;     /**< Tempo di risposta finish_us - release_us [us]. */
    uint32_t     deadline_us; /**< Deadline relativa [us]. */
    uint8_t      missed;      /**< 1 se resp_us > deadline_us, altrimenti 0. */
} g4_rtsa_sample_t;

/** @brief Contesto di raccolta metriche temporali, carichi extra e controllo precedenze. */
typedef struct {
    g4_task_stats_t stats[G4_TASK_COUNT];         /**< Statistiche per task. */
    uint32_t        extra_load_us[G4_TASK_COUNT]; /**< Carico extra iniettabile per test [us]. */
    uint32_t        producer_seq;                 /**< Token incrementato da Supervision/Degraded. */
    uint32_t        consumed_tx_seq;              /**< Ultimo token consumato da Task_Tx. */
    uint32_t        precedence_violations;        /**< Contatore attivazioni TX senza produttore. */
} g4_timing_ctx_t;

/**
 * @brief Inizializza l'intero contesto temporale (statistiche, carichi extra e precedenze).
 * @param ctx Puntatore al contesto temporale.
 */
void g4_timing_ctx_init(g4_timing_ctx_t *ctx);

/**
 * @brief Azzera solo i contatori statistici mantenendo i carichi extra configurati.
 * @param ctx Puntatore al contesto temporale.
 */
void g4_timing_ctx_reset_stats(g4_timing_ctx_t *ctx);

/**
 * @brief Restituisce il puntatore alle specifiche statiche di un task G4.
 * @param id Identificativo del task.
 * @return Puntatore alla specifica statica oppure NULL se id non valido.
 */
const g4_task_spec_t *g4_timing_get_spec(g4_task_id_t id);

/**
 * @brief Registra un job completato, aggiorna WCET/WCRT e verifica i deadline miss.
 * @param ctx        Puntatore al contesto temporale.
 * @param id         Identificativo del task.
 * @param t_ms       Timestamp di registrazione [ms].
 * @param release_us Istante nominale di rilascio [us].
 * @param start_us   Istante effettivo di inizio [us].
 * @param finish_us  Istante di completamento [us].
 * @param out_sample Campione rtsa popolato (opzionale, puo essere NULL).
 * @return true se un task critico ha raggiunto ROVER_MAX_DEADLINE_MISS consecutivi.
 */
bool g4_timing_record_job(g4_timing_ctx_t *ctx,
                          g4_task_id_t id,
                          uint32_t t_ms,
                          uint32_t release_us,
                          uint32_t start_us,
                          uint32_t finish_us,
                          g4_rtsa_sample_t *out_sample);

/**
 * @brief Segnala il completamento di un produttore (Supervision o Degraded) prima di Task_Tx.
 * @param ctx Puntatore al contesto temporale.
 * @return Valore aggiornato del contatore di precedenza.
 */
uint32_t g4_timing_mark_producer_done(g4_timing_ctx_t *ctx);

/**
 * @brief Verifica che Task_Tx sia stato preceduto da una nuova esecuzione di Supervision/Degraded.
 * @param ctx Puntatore al contesto temporale.
 * @return true se la precedenza e rispettata, false se violata (incrementa precedence_violations).
 */
bool g4_timing_check_tx_precedence(g4_timing_ctx_t *ctx);

/**
 * @brief Configura un carico computazionale extra su un task (hook fault injection deadline).
 * @param ctx      Puntatore al contesto temporale.
 * @param id       Identificativo del task.
 * @param extra_us Microsecondi extra da sommare al budget stub.
 */
void g4_timing_set_extra_load(g4_timing_ctx_t *ctx, g4_task_id_t id, uint32_t extra_us);

/**
 * @brief Legge il carico computazionale extra configurato per un task.
 * @param ctx Puntatore al contesto temporale.
 * @param id  Identificativo del task.
 * @return Carico extra [us] oppure 0U se parametri non validi.
 */
uint32_t g4_timing_get_extra_load(const g4_timing_ctx_t *ctx, g4_task_id_t id);

/**
 * @brief Formatta un campione temporale in riga CSV rtsa (log_format.md Sez. 3.5) senza stdio.h.
 *
 * Formato prodotto (terminato da LF):
 * t_ms,board_id,task_id,release_us,start_us,finish_us,exec_us,resp_us,deadline_us,missed\n
 *
 * @param sample  Puntatore al campione da serializzare.
 * @param buf     Buffer di destinazione ASCII.
 * @param buf_len Dimensione del buffer in byte (consigliato >= 128).
 * @return Numero di caratteri scritti (escluso terminatore NUL), 0U in caso di errore/troncamento.
 */
size_t g4_timing_format_csv_line(const g4_rtsa_sample_t *sample, char *buf, size_t buf_len);

#ifdef __cplusplus
}
#endif

#endif /* G4_TIMING_H */
