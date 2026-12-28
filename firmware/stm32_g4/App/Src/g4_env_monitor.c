/**
 * @file    g4_env_monitor.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Implementazione monitoraggio temperatura MCU (ADC1_IN16), batteria e joystick in interi puri.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g4_env_monitor.h"

#include <stddef.h>

/** @brief Valore massimo saturazione timer di persistenza [ms] per evitare overflow. */
#define G4_ENV_TIMER_SAT_MS      (60000U)

/**
 * @brief Somma saturata per accumulatori temporali in millisecondi.
 * @param acc   Valore corrente accumulatore [ms].
 * @param dt_ms Incremento [ms].
 * @return Somma saturata a G4_ENV_TIMER_SAT_MS.
 */
static uint32_t g4_env_add_sat(uint32_t acc, uint32_t dt_ms)
{
    uint32_t res = G4_ENV_TIMER_SAT_MS;

    if (acc < G4_ENV_TIMER_SAT_MS) {
        uint32_t rem = G4_ENV_TIMER_SAT_MS - acc;
        if (dt_ms < rem) {
            res = acc + dt_ms;
        }
    }

    return res;
}

/**
 * @brief Verifica se un campione grezzo ADC joystick cade nella fascia guasto hardware.
 * @param raw Valore ADC 12 bit (0..4095).
 * @return true se fuori fascia valida [G4_JOY_FAULT_MIN_RAW..G4_JOY_FAULT_MAX_RAW].
 */
static bool g4_env_joy_raw_invalid(uint16_t raw)
{
    bool invalid = false;

    if ((raw < G4_JOY_FAULT_MIN_RAW) || (raw > G4_JOY_FAULT_MAX_RAW)) {
        invalid = true;
    }

    return invalid;
}

void g4_env_monitor_init(g4_env_monitor_t *mon)
{
    if (mon != NULL) {
        mon->temp_deci_c = 250;
        mon->batt_mv = (uint16_t)(G4_BATT_CELL_COUNT * G4_BATT_CELL_FULL_MV);
        mon->batt_pct = 100U;
        mon->joy_x_pct10 = 0;
        mon->joy_y_pct10 = 0;
        mon->temp_alarm = ROVER_TEMP_OK;
        mon->batt_alarm = G4_BATT_OK;
        mon->joy_fault = false;
        mon->fault_flags = 0U;
        mon->temp_warn_ms = 0U;
        mon->temp_crit_ms = 0U;
        mon->batt_warn_ms = 0U;
        mon->batt_crit_ms = 0U;
        mon->joy_fault_ms = 0U;
    }
}

void g4_env_monitor_update(g4_env_monitor_t *mon,
                           uint16_t joy_x_raw,
                           uint16_t joy_y_raw,
                           uint16_t temp_raw,
                           uint16_t batt_raw,
                           uint32_t dt_ms)
{
    if (mon != NULL) {
        int16_t temp_dc = g4_adc_to_temp_dc(temp_raw);
        uint16_t batt_mv = g4_adc_to_batt_mv(batt_raw);
        uint8_t batt_pct = g4_batt_mv_to_pct(batt_mv);
        bool joy_bad = g4_env_joy_raw_invalid(joy_x_raw) || g4_env_joy_raw_invalid(joy_y_raw);
        int16_t temp_hyst_dc = (int16_t)(ROVER_TEMP_WARN_DECI_C - G4_TEMP_HYST_DECI_C);
        uint16_t batt_clear_mv = (uint16_t)(G4_BATT_WARN_MV + G4_BATT_HYST_MV);
        uint32_t flags = 0U;

        mon->temp_deci_c = temp_dc;
        mon->batt_mv = batt_mv;
        mon->batt_pct = batt_pct;
        mon->joy_x_pct10 = g4_joy_raw_to_pct10(joy_x_raw);
        mon->joy_y_pct10 = g4_joy_raw_to_pct10(joy_y_raw);

        /* --- 1. Temperatura MCU interna (45 C / 3 s WARN, 55 C / 5 s CRIT) --- */
        if (temp_dc >= ROVER_TEMP_CRIT_DECI_C) {
            mon->temp_crit_ms = g4_env_add_sat(mon->temp_crit_ms, dt_ms);
        } else {
            mon->temp_crit_ms = 0U;
        }

        if (temp_dc >= ROVER_TEMP_WARN_DECI_C) {
            mon->temp_warn_ms = g4_env_add_sat(mon->temp_warn_ms, dt_ms);
        } else {
            mon->temp_warn_ms = 0U;
        }

        if (mon->temp_crit_ms >= ROVER_TEMP_CRIT_HOLD_MS) {
            mon->temp_alarm = ROVER_TEMP_CRIT;
        } else if (mon->temp_alarm != ROVER_TEMP_CRIT) {
            if (mon->temp_warn_ms >= ROVER_TEMP_WARN_HOLD_MS) {
                mon->temp_alarm = ROVER_TEMP_WARN;
            } else if ((mon->temp_alarm == ROVER_TEMP_WARN) && (temp_dc <= temp_hyst_dc)) {
                mon->temp_alarm = ROVER_TEMP_OK;
            } else {
                /* Mantiene stato precedente nella banda di isteresi. */
            }
        } else {
            /* ROVER_TEMP_CRIT resta latched fino a reset/intervento operatore. */
        }

        /* --- 2. Batteria (<=25% / 2 s WARN, <=10% / 2 s CRIT) --- */
        if (batt_pct <= (uint8_t)ROVER_BATT_CRIT_PCT) {
            mon->batt_crit_ms = g4_env_add_sat(mon->batt_crit_ms, dt_ms);
        } else {
            mon->batt_crit_ms = 0U;
        }

        if (batt_pct <= (uint8_t)ROVER_BATT_WARN_PCT) {
            mon->batt_warn_ms = g4_env_add_sat(mon->batt_warn_ms, dt_ms);
        } else {
            mon->batt_warn_ms = 0U;
        }

        if (mon->batt_crit_ms >= ROVER_BATT_HOLD_MS) {
            mon->batt_alarm = G4_BATT_CRIT;
        } else if (mon->batt_alarm != G4_BATT_CRIT) {
            if (mon->batt_warn_ms >= ROVER_BATT_HOLD_MS) {
                mon->batt_alarm = G4_BATT_WARN;
            } else if ((mon->batt_alarm == G4_BATT_WARN) && (batt_mv >= batt_clear_mv)) {
                mon->batt_alarm = G4_BATT_OK;
            } else {
                /* Mantiene stato precedente nella banda di isteresi. */
            }
        } else {
            /* G4_BATT_CRIT resta latched fino a sostituzione/ricarica batteria. */
        }

        /* --- 3. Guasto joystick analogico (fuori range per >= 100 ms) --- */
        if (joy_bad) {
            mon->joy_fault_ms = g4_env_add_sat(mon->joy_fault_ms, dt_ms);
            if (mon->joy_fault_ms >= G4_JOY_FAULT_HOLD_MS) {
                mon->joy_fault = true;
            }
        } else {
            mon->joy_fault_ms = 0U;
        }

        /* --- 4. Bitmask fault aggregata --- */
        if (mon->temp_alarm == ROVER_TEMP_WARN) {
            flags |= G4_ENV_FAULT_TEMP_WARN;
        } else if (mon->temp_alarm == ROVER_TEMP_CRIT) {
            flags |= G4_ENV_FAULT_TEMP_WARN;
            flags |= G4_ENV_FAULT_TEMP_CRIT;
        } else {
            /* Nessun fault termico. */
        }

        if (mon->batt_alarm == G4_BATT_WARN) {
            flags |= G4_ENV_FAULT_BATT_WARN;
        } else if (mon->batt_alarm == G4_BATT_CRIT) {
            flags |= G4_ENV_FAULT_BATT_WARN;
            flags |= G4_ENV_FAULT_BATT_CRIT;
        } else {
            /* Nessun fault batteria. */
        }

        if (mon->joy_fault) {
            flags |= G4_ENV_FAULT_JOYSTICK;
        }

        mon->fault_flags = (uint16_t)flags;
    }
}

bool g4_env_monitor_requires_stop(const g4_env_monitor_t *mon)
{
    bool req = false;

    if (mon != NULL) {
        if ((mon->temp_alarm == ROVER_TEMP_CRIT) ||
            (mon->batt_alarm == G4_BATT_CRIT) ||
            mon->joy_fault) {
            req = true;
        }
    }

    return req;
}

bool g4_env_monitor_requires_degraded(const g4_env_monitor_t *mon)
{
    bool req = false;

    if (mon != NULL) {
        bool stop_req = g4_env_monitor_requires_stop(mon);
        if ((!stop_req) &&
            ((mon->temp_alarm == ROVER_TEMP_WARN) ||
             (mon->batt_alarm == G4_BATT_WARN))) {
            req = true;
        }
    }

    return req;
}
