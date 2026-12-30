/**
 * @file    g4_env_monitor.h
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Monitoraggio intero di temperatura MCU (ADC1_IN16), batteria e joystick con timer di persistenza.
 *
 * Implementa le soglie di Spec. Sez. 4.1 e 4.6 in aritmetica intera pura:
 *   - Temperatura >= 45.0 C per 3 s -> ROVER_TEMP_WARN (isteresi 3.0 C)
 *   - Temperatura >= 55.0 C per 5 s -> ROVER_TEMP_CRIT (latched -> STOP)
 *   - Batteria <= 25% per 2 s       -> G4_BATT_WARN (rientro >= 30%, 4600 mV su 4x AA)
 *   - Batteria <= 10% per 2 s       -> G4_BATT_CRIT (latched -> STOP)
 *   - Joystick fuori [100..3995] per 100 ms -> joy_fault (STOP)
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G4_ENV_MONITOR_H
#define G4_ENV_MONITOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "g4_hw_params.h"
#include "g4_sensors_math.h"
#include "rover_params.h"

/** @brief Livello di allarme batteria monitorato da G4. */
typedef enum {
    G4_BATT_OK   = 0, /**< Batteria carica sopra soglia di pre-allarme. */
    G4_BATT_WARN = 1, /**< Batteria <= 25% per >= 2 s (limita velocita a DEGRADED_L1). */
    G4_BATT_CRIT = 2  /**< Batteria <= 10% per >= 2 s (impone STOP sicuro). */
} g4_batt_alarm_t;

/** @brief Bitmask fault locali rilevati dal monitor analogico G4 (per G4_HEALTH.fault_flags). */
#define G4_ENV_FAULT_TEMP_WARN   (0x0001U)
#define G4_ENV_FAULT_TEMP_CRIT   (0x0002U)
#define G4_ENV_FAULT_BATT_WARN   (0x0004U)
#define G4_ENV_FAULT_BATT_CRIT   (0x0008U)
#define G4_ENV_FAULT_JOYSTICK    (0x0010U)

/** @brief Stato completo del monitor ambientale/batteria/joystick G4. */
typedef struct {
    int16_t            temp_deci_c;      /**< Ultima temperatura MCU interna [0.1 C]. */
    uint16_t           batt_mv;          /**< Ultima tensione pacco batteria [mV]. */
    uint8_t            batt_pct;         /**< Ultima carica stimata [0..100%]. */
    int16_t            joy_x_pct10;      /**< Asse X normalizzato [-1000..+1000]. */
    int16_t            joy_y_pct10;      /**< Asse Y normalizzato [-1000..+1000]. */
    rover_temp_alarm_t temp_alarm;       /**< Stato allarme termico corrente. */
    g4_batt_alarm_t    batt_alarm;       /**< Stato allarme batteria corrente. */
    bool               joy_fault;        /**< True se asse joystick fuori range per >= 100 ms. */
    uint16_t           fault_flags;      /**< Bitmask aggregata fault per G4_HEALTH. */
    uint32_t           temp_warn_ms;     /**< Accumulatore durata temp >= 45.0 C [ms]. */
    uint32_t           temp_crit_ms;     /**< Accumulatore durata temp >= 55.0 C [ms]. */
    uint32_t           batt_warn_ms;     /**< Accumulatore durata batt <= 25% [ms]. */
    uint32_t           batt_crit_ms;     /**< Accumulatore durata batt <= 10% [ms]. */
    uint32_t           joy_fault_ms;     /**< Accumulatore durata joystick invalido [ms]. */
} g4_env_monitor_t;

/**
 * @brief Inizializza lo stato del monitor analogico a valori nominali sani.
 * @param mon Puntatore allo stato del monitor.
 */
void g4_env_monitor_init(g4_env_monitor_t *mon);

/**
 * @brief Aggiorna tutte le conversioni e i timer di persistenza con un campione ADC1 (4 canali).
 * @param mon          Puntatore allo stato del monitor.
 * @param joy_x_raw    Lettura grezza ADC1_IN1 (0..4095).
 * @param joy_y_raw    Lettura grezza ADC1_IN2 (0..4095).
 * @param temp_raw     Lettura grezza sensore interno STM32G474 ADC1_IN16 (0..4095).
 * @param batt_raw     Lettura grezza ADC1_IN7 (0..4095).
 * @param dt_ms        Intervallo trascorso dall'ultimo aggiornamento [ms] (nominale 10 ms).
 */
void g4_env_monitor_update(g4_env_monitor_t *mon,
                           uint16_t joy_x_raw,
                           uint16_t joy_y_raw,
                           uint16_t temp_raw,
                           uint16_t batt_raw,
                           uint32_t dt_ms);

/**
 * @brief Indica se almeno una condizione critica richiede lo STOP immediato del rover.
 * @param mon Puntatore allo stato del monitor.
 * @return true se temp CRIT, batt CRIT o joy_fault attivi; false altrimenti.
 */
bool g4_env_monitor_requires_stop(const g4_env_monitor_t *mon);

/**
 * @brief Indica se almeno una condizione di pre-allarme richiede riduzione a DEGRADED_L1.
 * @param mon Puntatore allo stato del monitor.
 * @return true se temp WARN o batt WARN attivi (senza STOP); false altrimenti.
 */
bool g4_env_monitor_requires_degraded(const g4_env_monitor_t *mon);

#ifdef __cplusplus
}
#endif

#endif /* G4_ENV_MONITOR_H */
