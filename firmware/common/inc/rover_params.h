/**
 * @file    rover_params.h
 * @author  Gruppo Mini Rover (Sezione G4: P2 - Giovanni Adinolfi)
 * @brief   Parametri di configurazione, soglie di sicurezza e costanti di sistema (T03).
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef ROVER_PARAMS_H
#define ROVER_PARAMS_H

#include <stdint.h>

/* =========================================================================
 * 1. INTERFACCIA UTENTE - JOYSTICK E PULSANTI (REQ-OBB-01..04)
 * ========================================================================= */
/** Scelta REQ-OBB-03: Opzione A (proporzionale diretto con zona morta). */
#define JOY_ADC_MIN                 (0U)
#define JOY_ADC_MAX                 (4095U)
#define JOY_ADC_CENTER              (2048U)
#define JOY_DEADZONE_RAW            (150U)     /**< Zona morta attorno al centro [LSB] */
#define BTN_DEBOUNCE_MS             (30U)      /**< Tempo di debounce software pulsanti [ms] */

/* =========================================================================
 * 2. SONAR E RILEVAMENTO OSTACOLI (REQ-OBB-09..14)
 * ========================================================================= */
#define SONAR_TRIG_PULSE_US         (12U)      /**< Impulso trigger minimo >= 10 us */
#define SONAR_SOUND_SPEED_MS        (343U)     /**< Velocita del suono a 20 C [m/s] */
#define SONAR_SLOT_PERIOD_MS        (40U)      /**< Periodo slot sequenza F-L-F-R [ms] */
#define SONAR_ECHO_TIMEOUT_US       (25000U)   /**< Timeout eco (~4,2 m) [us] */
#define SONAR_MIN_VALID_MM          (20U)      /**< Portata minima valida [mm] */
#define SONAR_MAX_VALID_MM          (4000U)    /**< Portata massima valida [mm] */

#define OBSTACLE_DETECT_MAX_MM      (3000U)    /**< Portata obbligatoria rilevamento [mm] */
#define OBSTACLE_MOVING_MIN_MM      (1500U)    /**< Limite inferiore fascia ostacolo mobile [mm] */
#define OBSTACLE_MOVING_MAX_MM      (3000U)    /**< Limite superiore fascia ostacolo mobile [mm] */
#define OBSTACLE_BRAKE_START_MM     (1000U)    /**< Inizio rampa frenata dolce (T26) [mm] */
#define OBSTACLE_BRAKE_TARGET_MM    (850U)     /**< Target arresto frenata dolce (T26) [mm] */
#define OBSTACLE_STOP_EMERG_MM      (750U)     /**< Arresto vincolante sotto 75 cm (REQ-OBB-14) [mm] */
#define OBSTACLE_SUDDEN_MM          (700U)     /**< Frenata emergenza + rotazione lato libero (REQ-OBB-11) [mm] */

/** Finestra temporale per classificazione ostacolo in movimento (REQ-OBB-14):
 *  - minimo 2 slot (80 ms) per filtrare crosstalk acustico;
 *  - massimo 1500 ms per attraversamento nella fascia 1,5 - 3,0 m. */
#define MOVING_OBS_WIN_MIN_MS       (80U)
#define MOVING_OBS_WIN_MAX_MS       (1500U)

/* =========================================================================
 * 3. SENSORE TOF 8x8 E ASSETTO (REQ-OBB-19, EDC T24)
 * ========================================================================= */
#define TOF_STOP_THRESHOLD_MM       (150U)     /**< Arresto/inversione ostacolo ToF [mm] */
#define TOF_CLIFF_THRESHOLD_MM      (250U)     /**< Soglia rilevamento dislivello (cliff) [mm] */
#define IMU_PITCH_LIMIT_DEG         (20)       /**< Soglia beccheggio salita/discesa (+/- 20 deg) */

/* =========================================================================
 * 4. VELOCITA, MODALITA DEGRADATA, TEMPERATURA E BATTERIA (REQ-OBB-17, 18)
 * ========================================================================= */
#define VEL_MIN_CTRL_MMS            (100)      /**< Velocita minima controllata (0,10 m/s) [mm/s] */
#define VEL_MAX_NOMINAL_MMS         (500)      /**< Velocita massima nominale [mm/s] (da allineare con P3) */
#define VEL_MAX_DEGRADED_MMS        (250)      /**< Limite in modalita degradata: 50% nominale [mm/s] */

/** Temperatura interna da sensore TMP36 espressa in decimi di grado Celsius
 *  (es. 500 = 50,0 C). Parametri formali per Guasto 9 (REQ-OBB-18). */
#define TMP36_OFFSET_MV             (500)      /**< Tensione TMP36 a 0,0 C [mV] (10 mV/C) */
#define TEMP_ALARM_THRESHOLD_DC     (500)      /**< Soglia allarme termico: 50,0 C */
#define TEMP_ALARM_HYST_DC          (30)       /**< Isteresi di rientro: 3,0 C (rientro a 47,0 C) */
#define TEMP_ALARM_HOLD_MS          (3000U)    /**< Durata continua richiesta per allarme [ms] */

/** Monitoraggio batteria su ADC1_IN7 (PC1) tramite partitore 33 kOhm / 10 kOhm.
 *  Valore tarato sul pacco motori da 6x AA alcaline (9,0 V nom., soglia 1,15 V/cella).
 *  Per pacco logica 4x AA alcaline usare 4600 mV. */
#define BATT_DIVIDER_R1_OHM         (33000U)   /**< Resistenza lato V_BATT+ [Ohm] */
#define BATT_DIVIDER_R2_OHM         (10000U)   /**< Resistenza lato GND [Ohm] */
#define ADC_VREF_MV                 (3300U)    /**< Tensione di riferimento ADC [mV] */
#define BATT_LOW_THRESHOLD_MV       (6900U)    /**< Soglia allarme batteria scarica (6x AA) [mV] */
#define BATT_LOW_HYST_MV            (300U)     /**< Isteresi rientro allarme batteria [mV] */

/* =========================================================================
 * 5. TIMING REAL-TIME E COMUNICAZIONE (RTSA / CAN)
 * ========================================================================= */
#define E2E_MAX_LATENCY_MS          (250U)     /**< Latenza massima end-to-end sensore -> motore [ms] */
#define CAN_CYCLE_PERIOD_MS         (20U)      /**< Periodo nominale scambio frame CAN [ms] */
#define BOARD_HEARTBEAT_TIMEOUT_MS  (150U)     /**< Timeout heartbeat per isolamento board [ms] */

#endif /* ROVER_PARAMS_H */
