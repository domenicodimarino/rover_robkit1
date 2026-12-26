/**
 * @file    h7_rtsa_modules.h
 * @author  Edmondo Battipaglia (P1 - STM32H7)
 * @brief   Moduli veri al posto dei carichi finti dello stub RTSA, con la loro durata.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef H7_RTSA_MODULES_H
#define H7_RTSA_MODULES_H

#include <stdint.h>

#include "h7_rtsa_config.h"

#if (H7_RTSA_STUB == 1) && (H7_RTSA_REAL >= 1)

/** @brief Valore di g_h7_modules.magic a misura finita ("H7MO"). */
#define H7_MODULES_MAGIC 0x48374D4FU

/** @brief Durata di un modulo da solo, a interrupt chiusi. Tempi in cicli di CPU. */
typedef struct
{
  uint32_t runs;
  uint32_t min_cyc;
  uint32_t max_warm_cyc;   /**< Codice gia' in I-Cache. */
  uint32_t max_cold_cyc;   /**< I-Cache svuotata subito prima. */
} h7_module_time_t;

/** @brief Risultati, solo parole da 32 bit per leggerli via ST-LINK. */
typedef struct
{
  uint32_t magic;
  uint32_t level;                /**< H7_RTSA_REAL. */
  uint32_t overhead_cyc;         /**< Costo della sola lettura di CYCCNT, compreso nei tempi. */
  h7_module_time_t supervisor;
  h7_module_time_t tof_zones;
  uint32_t mode_runs[4];         /**< Passi della misura finiti in ogni modo del supervisore. */
  uint32_t last_mode[4];         /**< Modo del supervisore a fine di ogni fase dello stub. */
  uint32_t task_supervisor_runs;
  uint32_t task_tof_runs;
} h7_modules_result_t;

extern volatile h7_modules_result_t g_h7_modules;

/** @brief Cronometra i moduli e li inizializza. Prima dell'avvio dello scheduler. */
void h7_rtsa_modules_init(void);

/** @brief Un passo del supervisore, con ingressi coerenti con la fase. Solo da task_supervision. */
void h7_rtsa_modules_supervision(uint32_t phase);

/** @brief Un'elaborazione delle zone su un fotogramma finto. Solo da task_tof. */
void h7_rtsa_modules_tof(void);

#endif /* H7_RTSA_STUB == 1 && H7_RTSA_REAL >= 1 */

#endif /* H7_RTSA_MODULES_H */
