/**
 * @file    rover_params.h
 * @author  Gruppo Mini Rover (Sezione G4: P2 - Giovanni Adinolfi)
 * @brief   Parametri di configurazione, soglie di sicurezza e costanti di sistema (T03).
 *
 * Tutti i valori sono allineati a Specifiche_di_progetto.md (v1.2) ed espressi
 * in interi scalati per l'aritmetica intera (int16/int32) della board STM32G4.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef ROVER_PARAMS_H
#define ROVER_PARAMS_H

#include <stdint.h>

/* =========================================================================
 * 1. INTERFACCIA UTENTE - JOYSTICK E PULSANTI (Sez. 4.1, REQ-OBB-01..04)
 * ========================================================================= */
#define JOY_ADC_MIN                 (0U)
#define JOY_ADC_MAX                 (4095U)
#define JOY_ADC_CENTER              (2048U)
#define JOY_DEADZONE_PCT            (5U)       /**< Zona morta +/-5% (Sez. 4.1) */
#define JOY_DEADZONE_RAW            (102U)     /**< 5% di 2048 LSB */
#define JOY_FAULT_MIN_RAW           (100U)     /**< Soglia inferiore valore impossibile */
#define JOY_FAULT_MAX_RAW           (3995U)    /**< Soglia superiore valore impossibile */
#define JOY_FAULT_HOLD_MS           (100U)     /**< Durata guasto joystick per stop [ms] */

#define BTN_DEBOUNCE_MS             (30U)      /**< Debounce software pulsanti [ms] */
#define BTN_ESTOP_RESET_HOLD_MS     (2000U)    /**< Pressione continua reset E-Stop da fermo [ms] */
#define BTN_REVERSE_COMBO_HOLD_MS   (800U)     /**< Combo pulsante joy + indietro per retromarcia [ms] */

/* =========================================================================
 * 2. SONAR E RILEVAMENTO OSTACOLI (Sez. 4.3, REQ-OBB-09..14)
 * ========================================================================= */
#define SONAR_TRIG_PULSE_US         (12U)      /**< Impulso trigger minimo >= 10 us */
#define SONAR_SOUND_SPEED_MS        (343U)     /**< Velocita del suono a 20 C [m/s] */
#define SONAR_SLOT_PERIOD_MS        (40U)      /**< Periodo slot sequenza F-L-F-R [ms] */
#define SONAR_CYCLE_PERIOD_MS       (160U)     /**< Giro completo 4 slot F-L-F-R [ms] */
#define SONAR_ECHO_TIMEOUT_US       (25000U)   /**< Timeout eco (~4,2 m) [us] */
#define SONAR_MIN_VALID_MM          (20U)      /**< Portata minima valida [mm] */
#define SONAR_MAX_VALID_MM          (4000U)    /**< Portata massima valida [mm] */

#define OBSTACLE_DETECT_MAX_MM      (3000U)    /**< Portata obbligatoria rilevamento [mm] */
#define OBSTACLE_MOVING_MIN_MM      (1500U)    /**< Limite inferiore fascia ostacolo mobile [mm] */
#define OBSTACLE_MOVING_MAX_MM      (3000U)    /**< Limite superiore fascia ostacolo mobile [mm] */
#define OBSTACLE_BRAKE_START_MM     (1000U)    /**< Inizio frenata dolce / blocco avanzamento da fermo [mm] */
#define OBSTACLE_BRAKE_TARGET_MM    (850U)     /**< Target arresto frenata dolce (T26) [mm] */
#define OBSTACLE_STOP_EMERG_MM      (750U)     /**< Arresto vincolante sotto 75 cm [mm] */
#define OBSTACLE_SUDDEN_MM          (700U)     /**< Ostacolo improvviso: emergenza + rotazione [mm] */
#define OBSTACLE_SUDDEN_DROP_MM     (300U)     /**< Calo improvviso tra due letture (> 30 cm) [mm] */
#define OBSTACLE_SIDE_FREE_MM       (1000U)    /**< Soglia lato libero per rotazione (> 1 m) [mm] */

/** Finestra temporale ostacolo in movimento (Sez. 4.3):
 *  - minimo 160 ms (un giro completo F-L-F-R);
 *  - massimo 1500 ms a 1,5 m fino a 3000 ms a 3,0 m (v_ost >= 0,5 m/s). */
#define MOVING_OBS_WIN_MIN_MS       (160U)
#define MOVING_OBS_WIN_MAX_NEAR_MS  (1500U)
#define MOVING_OBS_WIN_MAX_FAR_MS   (3000U)

/* =========================================================================
 * 3. SENSORE TOF 8x8 E ASSETTO IMU (Sez. 3.3 / 4.3, EDC T24)
 * ========================================================================= */
#define TOF_STOP_THRESHOLD_MM       (150U)     /**< Arresto/rotazione ostacolo basso ToF [mm] */
#define TOF_CLIFF_THRESHOLD_MM      (250U)     /**< Rilevamento vuoto (cliff) [mm] */
#define IMU_PITCH_LIMIT_DEG         (20)       /**< Soglia beccheggio salita/discesa (+/- 20 deg) */

/* =========================================================================
 * 4. VELOCITA, RAMPE E MODALITA DEGRADATA (Sez. 4.2 / 4.4 / 4.6)
 * ========================================================================= */
#define VEL_MAX_NOMINAL_MMS         (250)      /**< Velocita massima nominale (0,25 m/s) [mm/s] */
#define VEL_DEGRADED_L1_MMS         (120)      /**< Degradata Livello 1 (0,12 m/s, 1 guasto / pre-allarme) */
#define VEL_DEGRADED_L2_MMS         (100)      /**< Degradata Livello 2 (0,10 m/s, 2 guasti / retromarcia) */
#define VEL_REVERSE_MAX_MMS         (100)      /**< Velocita massima retromarcia diretta (0,10 m/s) */
#define OMEGA_MAX_MRADS             (2000)     /**< Velocita di rotazione massima (2,0 rad/s) [mrad/s] */

#define ACCEL_RAMP_MMS2             (500)      /**< Rampa accelerazione (0,50 m/s^2) [mm/s^2] */
#define BRAKE_SMOOTH_MMS2           (350)      /**< Rampa frenata dolce (0,35 m/s^2) [mm/s^2] */
#define BRAKE_EMERG_MMS2            (1000)     /**< Rampa frenata emergenza (>= 1,0 m/s^2) [mm/s^2] */

/* =========================================================================
 * 5. TEMPERATURA (TMP36) E BATTERIA (Sez. 4.6, REQ-OBB-18)
 * ========================================================================= */
/** Temperatura TMP36 in decimi di grado Celsius (es. 450 = 45,0 C). */
#define TMP36_OFFSET_MV             (500)      /**< Tensione TMP36 a 0,0 C [mV] (10 mV/C) */
#define TEMP_WARN_THRESHOLD_DC      (450)      /**< Pre-allarme Livello 1: >= 45,0 C */
#define TEMP_WARN_HOLD_MS           (3000U)    /**< Durata pre-allarme temperatura: 3 s */
#define TEMP_STOP_THRESHOLD_DC      (550)      /**< Stop critico: >= 55,0 C */
#define TEMP_STOP_HOLD_MS           (5000U)    /**< Durata stop critico temperatura: 5 s */
#define TEMP_HYST_DC                (30)       /**< Isteresi di rientro: 3,0 C */

/** Monitoraggio batteria su ADC1_IN7 (PC1) tramite partitore 33 kOhm / 10 kOhm.
 *  Tarato sul pacco motori 6x AA alcaline (cambiare BATT_CELL_COUNT a 4U per pacco 4x AA). */
#define BATT_DIVIDER_R1_OHM         (33000U)   /**< Resistenza lato V_BATT+ [Ohm] */
#define BATT_DIVIDER_R2_OHM         (10000U)   /**< Resistenza lato GND [Ohm] */
#define ADC_VREF_MV                 (3300U)    /**< Tensione di riferimento ADC [mV] */
#define BATT_CELL_COUNT             (6U)       /**< Numero celle AA in serie sul pacco monitorato */
#define BATT_CELL_EMPTY_MV          (1000U)    /**< 0% carica per cella alcalina [mV] */
#define BATT_CELL_FULL_MV           (1500U)    /**< 100% carica per cella alcalina [mV] */
#define BATT_WARN_PCT               (25U)      /**< Pre-allarme Livello 1: <= 25% */
#define BATT_STOP_PCT               (10U)      /**< Stop critico: <= 10% */
#define BATT_ALARM_HOLD_MS          (2000U)    /**< Durata continua allarme batteria: 2 s */
#define BATT_WARN_THRESHOLD_MV      (BATT_CELL_COUNT * 1200U) /**< ~25% carica: 7200 mV (6x AA) */
#define BATT_STOP_THRESHOLD_MV      (BATT_CELL_COUNT * 1100U) /**< ~10% carica: 6600 mV (6x AA) */
#define BATT_HYST_MV                (300U)     /**< Isteresi rientro batteria [mV] */

/* =========================================================================
 * 6. CONSENSO, TIMEOUT BOARD E COMUNICAZIONE CAN (Sez. 4.5 / 4.7 / 4.8)
 * ========================================================================= */
#define CAN_BITRATE_KBPS            (500U)     /**< Velocita bus CAN: 500 kbit/s */
#define CAN_CYCLE_PERIOD_MS         (20U)      /**< Periodo ciclo supervisione/CAN [ms] */
#define CAN_TX_PACING_MS            (4U)       /**< Spaziatura invio frame CAN [ms] */
#define E2E_MAX_LATENCY_MS          (250U)     /**< Latenza max sensore -> motore [ms] */

#define CONSENSUS_TOL_VEL_MMS       (30)       /**< Tolleranza consenso velocita (0,03 m/s) [mm/s] */
#define CONSENSUS_TOL_OMEGA_MRADS   (250)      /**< Tolleranza consenso rotazione (0,25 rad/s) [mrad/s] */
#define CONSENSUS_DISAGREE_MAX_MS   (500U)     /**< Disaccordo continuo prima di degradata [ms] */

#define BOARD_SILENT_DEGRADED_MS    (100U)     /**< Board muta -> altra board in degradata [ms] */
#define ESP32_SWITCH_TIMEOUT_MS     (150U)     /**< ESP32 passa all'altra board [ms] */
#define ESP32_STOP_TIMEOUT_MS       (200U)     /**< ESP32 ferma i motori [ms] */
#define G0_STOP_TIMEOUT_MS          (250U)     /**< G0 ferma i motori autonomamente [ms] */

#endif /* ROVER_PARAMS_H */
