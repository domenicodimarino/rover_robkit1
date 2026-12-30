/**
 * @file    h7_rtsa_tasks.h
 * @author  Edmondo Battipaglia (P1 - STM32H7)
 * @brief   Versione a stub degli otto task della H7: carichi finti e misure dei tempi.
 *
 * Tabella dei task: docs/specs/h7_task_freertos.md. Tutti i risultati stanno in g_h7_rtsa,
 * da leggere con Live Expressions o con STM32CubeProgrammer quando done = 1.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef H7_RTSA_TASKS_H
#define H7_RTSA_TASKS_H

#include <stdint.h>

#include "h7_rtsa_config.h"

#if (H7_RTSA_STUB == 1)

/** @brief 1 solo con una periferica dedicata alla SD (mai SPI5). */
#ifndef H7_ENABLE_SD_DEDICATED
#define H7_ENABLE_SD_DEDICATED 0
#endif

/** @brief Valore di g_h7_rtsa.magic quando la struttura e' inizializzata ("H7RT"). */
#define H7_RTSA_MAGIC 0x48375254U

/** @brief Fasi della prova, eseguite in sequenza dopo l'accensione. */
typedef enum
{
  H7_PHASE_NORMAL = 0,
  H7_PHASE_DEGRADED,
  H7_PHASE_FAULT_STOP,
  H7_PHASE_MISS_3,     /**< task_sensors troppo lungo: 3 deadline mancate, la H7 deve tacere. */
  H7_PHASE_DONE
} h7_rtsa_phase_t;

/** @brief Righe delle statistiche. Fino a 8 il numero e' il task_id di system_model.json. */
typedef enum
{
  H7_STAT_STOP = 0,
  H7_STAT_CAN_RX,      /**< task_can, ricezione: deadline 0,4 ms dall'INT. */
  H7_STAT_SENSORS,
  H7_STAT_SUPERVISION,
  H7_STAT_DEGRADED,
  H7_STAT_TOF,
  H7_STAT_UART,
  H7_STAT_DIAG,
  H7_STAT_SD,
  H7_STAT_CAN_TX,      /**< task_can, trasmissione: deadline 4 ms. */
  H7_STAT_COUNT
} h7_rtsa_stat_id_t;

#define H7_RTSA_PHASES ((uint32_t)H7_PHASE_DONE)
#define H7_RTSA_STATS  ((uint32_t)H7_STAT_COUNT)
#define H7_RTSA_TASKS  9U

/** @brief Misure di un tipo di attivazione in una fase. Tempi in cicli di CPU. */
typedef struct
{
  uint32_t runs;
  uint32_t misses;          /**< Risposte oltre la deadline. */
  uint32_t max_exec_cyc;    /**< Tempo di CPU, senza gli altri task ma con gli interrupt. */
  uint32_t max_resp_cyc;    /**< Dal rilascio alla fine. */
  uint32_t max_start_cyc;   /**< Dal rilascio all'inizio. */
} h7_rtsa_stat_t;

/** @brief Contatori di una fase. */
typedef struct
{
  uint32_t chain_late;      /**< Comando non pronto all'istante fisso di 7 ms. */
  uint32_t tx_020;
  uint32_t tx_03x;
  uint32_t tx_010;
  uint32_t moving_in_stop;  /**< 0x020 non nullo dopo lo stop: deve restare 0. */
  uint32_t inhibits;        /**< Volte in cui la H7 si e' zittita. */
  uint32_t tx_after_inhibit;/**< Messaggi partiti dopo: deve restare 0. */
  uint32_t estop_cyc;       /**< Dalla richiesta di stop all'invio del primo 0x010. */
  uint32_t mutex_errors;
  uint32_t tof_timeouts;
  uint32_t wdg_refresh;     /**< Volte in cui il watchdog verrebbe ricaricato. */
} h7_rtsa_count_t;

/** @brief Cause di esito negativo in g_h7_rtsa.fail_mask. */
#define H7_FAIL_DEADLINE   0x01U  /**< Deadline mancata in NORMAL, DEGRADED o FAULT_STOP. */
#define H7_FAIL_CHAIN      0x02U  /**< Catena non chiusa entro 7 ms nelle stesse fasi. */
#define H7_FAIL_NOT_RUN    0x04U  /**< Un'attivazione prevista non e' mai stata eseguita. */
#define H7_FAIL_STOP       0x08U  /**< FAULT_STOP: manca 0x010 o 0x020, oppure comando non nullo. */
#define H7_FAIL_SILENT     0x10U  /**< 3 deadline mancate: la H7 non tace, o manda 0x010. */
#define H7_FAIL_MUTEX      0x20U  /**< Mutex non ottenuto entro 1 ms. */

/** @brief Tutti i risultati, solo parole da 32 bit per leggerli facilmente via ST-LINK. */
typedef struct
{
  uint32_t magic;
  uint32_t phases;
  uint32_t stats;
  uint32_t phase;           /**< Fase in corso (h7_rtsa_phase_t). */
  uint32_t done;            /**< 1 a prova finita: ora i valori non cambiano piu'. */
  uint32_t fail_mask;       /**< 0 = esito positivo (valido solo con done = 1). */
  uint32_t cyc_per_us;
  uint32_t cyc_per_tick;
  uint32_t loops_per_ms;    /**< Calibrazione del carico finto. */
  uint32_t deadline_us[H7_STAT_COUNT];
  uint32_t stack_free_words[H7_RTSA_TASKS];
  h7_rtsa_stat_t  stat[H7_PHASE_DONE][H7_STAT_COUNT];
  h7_rtsa_count_t count[H7_PHASE_DONE];
} h7_rtsa_result_t;

extern volatile h7_rtsa_result_t g_h7_rtsa;

/** @brief Prepara oggetti, calibrazione e generatore. Da chiamare in fondo a MX_FREERTOS_Init(). */
void h7_rtsa_init(void);

/** @brief Consuma tempo di CPU; sostituibile nella prova su PC. */
void h7_rtsa_burn_loop(uint32_t loops);

/** @brief Chiamate da FreeRTOS a ogni cambio di task (macro trace in FreeRTOSConfig.h). */
void h7_rtsa_switched_in(uint32_t task_number);
void h7_rtsa_switched_out(uint32_t task_number);

/** @brief Generatore degli eventi al posto di MCP2515, ToF e UART. */
void TIM7_IRQHandler(void);

/** @brief Corpi dei task creati da freertos.c. */
void task_stop_fn(void *argument);
void task_can_fn(void *argument);
void task_sensors_fn(void *argument);
void task_supervision_fn(void *argument);
void task_degraded_fn(void *argument);
void task_tof_fn(void *argument);
void task_uart_fn(void *argument);
void task_diag_fn(void *argument);

#endif /* H7_RTSA_STUB == 1 */

#endif /* H7_RTSA_TASKS_H */
