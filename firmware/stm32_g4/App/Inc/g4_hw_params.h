/**
 * @file    g4_hw_params.h
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Parametri hardware specifici della board NUCLEO-G474RE (ADC, sensore temp MCU, partitore, sonar).
 *
 * I parametri di sistema condivisi tra tutte le board sono definiti in rover_params.h.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G4_HW_PARAMS_H
#define G4_HW_PARAMS_H

#include <stdint.h>
#include "rover_params.h"

/* =========================================================================
 * 1. ADC 12 BIT, JOYSTICK E PULSANTI G4
 * ========================================================================= */
#define G4_ADC_VREF_MV              (3300U)    /**< Tensione di riferimento ADC [mV] */
#define G4_ADC_RAW_MIN              (0U)       /**< Valore minimo ADC 12 bit [LSB] */
#define G4_ADC_RAW_MAX              (4095U)    /**< Valore massimo ADC 12 bit [LSB] */
#define G4_JOY_ADC_CENTER           (2048U)    /**< Centro nominale assi joystick [LSB] */
/** Zona morta in LSB derivata da ROVER_JOY_DEADZONE_PERMILLE (+/-5% di 2048). */
#define G4_JOY_DEADZONE_RAW         ((G4_JOY_ADC_CENTER * (uint32_t)ROVER_JOY_DEADZONE_PERMILLE) / 1000U)
#define G4_JOY_FAULT_MIN_RAW        (100U)     /**< Soglia inferiore valore impossibile */
#define G4_JOY_FAULT_MAX_RAW        (3995U)    /**< Soglia superiore valore impossibile */
#define G4_JOY_FAULT_HOLD_MS        (100U)     /**< Durata guasto joystick per stop [ms] */

#define G4_BTN_DEBOUNCE_MS          (30U)      /**< Debounce software pulsanti [ms] */
#define G4_BTN_ESTOP_RESET_HOLD_MS  (2000U)    /**< Pressione continua reset E-Stop [ms] */
#define G4_BTN_REVERSE_COMBO_MS     (800U)     /**< Combo pulsante joy + indietro [ms] */

/* =========================================================================
 * 2. SONAR G4 (TIM1 A 1 MHz)
 * ========================================================================= */
#define G4_SONAR_TRIG_PULSE_US      (12U)      /**< Impulso trigger minimo >= 10 us */
#define G4_SONAR_SOUND_SPEED_MS     (343U)     /**< Velocita del suono a 20 C [m/s] */
#define G4_SONAR_ECHO_TIMEOUT_US    (25000U)   /**< Timeout eco (~4,2 m) [us] */
#define G4_SONAR_MAX_VALID_MM       (4000U)    /**< Portata fisica massima HC-SR04/US-100 [mm] */
#define G4_SONAR_BLIND_ZONE_MM      (80U)      /**< Soglia zona cieca sonar [mm] */
#define G4_SONAR_BRAKE_TARGET_MM    (850U)     /**< Target arresto frenata dolce / isteresi ESTOP [mm] */

/* =========================================================================
 * 3. SENSORE TEMPERATURA INTERNO STM32G474 (ADC1_IN16) E PARTITORE BATTERIA (ADC1_IN7)
 * ========================================================================= */
#define G4_MCU_TEMP_CAL_VREF_MV     (3000U)    /**< Tensione VREF+ di calibrazione ST in fabbrica [mV] */
#define G4_MCU_TEMP_CAL1_DECI_C     (300)      /**< Temperatura calibrazione TS_CAL1: 30,0 C [0.1 C] */
#define G4_MCU_TEMP_CAL2_DECI_C     (1300)     /**< Temperatura calibrazione TS_CAL2: 130,0 C [0.1 C] */
#define G4_MCU_TEMP_CAL1_TYP_RAW    (1038U)    /**< TS_CAL1 tipico a 30 C / 3,0 V (0,76 V, DS12288) [LSB] */
#define G4_MCU_TEMP_CAL2_TYP_RAW    (1379U)    /**< TS_CAL2 tipico a 130 C / 3,0 V (2,5 mV/C, DS12288) [LSB] */
#define G4_TEMP_HYST_DECI_C         (30)       /**< Isteresi rientro temperatura: 3,0 C */

#define G4_BATT_DIVIDER_R1_OHM      (33000U)   /**< Resistenza lato V_BATT+ [Ohm] */
#define G4_BATT_DIVIDER_R2_OHM      (10000U)   /**< Resistenza lato GND [Ohm] */
#define G4_BATT_CELL_COUNT          (4U)       /**< Celle AA in serie sul pacco monitorato VCC1 (4x AA, 6 V nominali) */
#define G4_BATT_CELL_EMPTY_MV       (1000U)    /**< 0% carica per cella alcalina [mV] */
#define G4_BATT_CELL_FULL_MV        (1500U)    /**< 100% carica per cella alcalina [mV] */
#define G4_BATT_EMPTY_MV            (G4_BATT_CELL_COUNT * G4_BATT_CELL_EMPTY_MV) /**< 0% carica pacco: 4000 mV (4x AA) */
#define G4_BATT_FULL_MV             (G4_BATT_CELL_COUNT * G4_BATT_CELL_FULL_MV)  /**< 100% carica pacco: 6000 mV (4x AA) */
#define G4_BATT_SPAN_MV             (G4_BATT_FULL_MV - G4_BATT_EMPTY_MV)         /**< Escursione utile 0..100%: 2000 mV */
#define G4_BATT_CLEAR_PCT           (30U)      /**< Soglia rientro pre-allarme batteria (Spec. Sez. 4.6) [%] */
#define G4_BATT_WARN_MV             (G4_BATT_EMPTY_MV + ((G4_BATT_SPAN_MV * ROVER_BATT_WARN_PCT) / 100U)) /**< 25% carica: 4500 mV (4x AA) */
#define G4_BATT_CRIT_MV             (G4_BATT_EMPTY_MV + ((G4_BATT_SPAN_MV * ROVER_BATT_CRIT_PCT) / 100U)) /**< 10% carica: 4200 mV (4x AA) */
#define G4_BATT_HYST_MV             ((G4_BATT_SPAN_MV * (G4_BATT_CLEAR_PCT - ROVER_BATT_WARN_PCT)) / 100U) /**< Isteresi rientro (+5% -> 30% = 4600 mV) [mV] */

#endif /* G4_HW_PARAMS_H */
