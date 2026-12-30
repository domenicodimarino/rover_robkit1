/**
 * @file bridge_scenarios.h
 * @brief Suite automatica di scenari di validazione temporale su Core 0 (con stub).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef BRIDGE_SCENARIOS_H
#define BRIDGE_SCENARIOS_H

#include <stdbool.h>

/** @brief Core dedicato al task di validazione e logging seriale (PRO_CPU). */
#define BRIDGE_CORE_MONITOR               (0)
/** @brief Priorita FreeRTOS del task bridge_monitor su Core 0 (non critico). */
#define BRIDGE_PRIO_MONITOR               (5U)
/** @brief Dimensione stack statico per bridge_monitor su Core 0 [byte]. */
#define BRIDGE_STACK_MONITOR_BYTES        (4096U)

/**
 * @brief Avvia staticamente su Core 0 il task di esecuzione degli scenari di test.
 * @return true se il task monitor e stato creato correttamente, false altrimenti.
 */
bool bridge_scenarios_start(void);

#ifdef CONFIG_BRIDGE_ARBITER_BENCH_TEST
/**
 * @brief Avvia su Core 0 il task di validazione hardware dell'arbitro reale in loopback TWAI.
 * @return true se il task e stato creato correttamente, false altrimenti.
 */
bool bridge_arbiter_bench_start(void);
#endif

#ifdef CONFIG_BRIDGE_FAULT_INJ_BENCH_TEST
/**
 * @brief Avvia su Core 0 il task di validazione hardware degli hook T36 in loopback TWAI.
 * @return true se il task e stato creato correttamente, false altrimenti.
 */
bool bridge_fault_inj_bench_start(void);
#endif

#ifdef CONFIG_BRIDGE_FAULT_INJ_G0_LIVE_TEST
/**
 * @brief Avvia su Core 0 il task di validazione hardware fault injection live ESP32 <-> STM32G0.
 * @return true se il task e stato creato correttamente, false altrimenti.
 */
bool bridge_fault_inj_g0_live_start(void);
#endif

#endif /* BRIDGE_SCENARIOS_H */
