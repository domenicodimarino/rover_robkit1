/**
 * @file rover_params.h
 * @brief Parametri comuni, soglie, tempi ed enum condivisi tra tutte le board.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef ROVER_PARAMS_H
#define ROVER_PARAMS_H

#include <stdint.h>

/* ==================== 1. Parametri meccanici ==================== */
#define ROVER_WHEEL_DIAMETER_MM         (65U)
#define ROVER_WHEEL_RADIUS_M            (0.0325F)
#define ROVER_WHEEL_BASE_MM             (135U)
#define ROVER_WHEEL_BASE_M              (0.135F)
#define ROVER_ENCODER_TICKS_PER_REV     (1092U)       /**< 1092 tick/giro ruota confermati su kit (3 impulsi * 4 fronti * riduttore ~1:91 dedotto; UM3457 riporta 1:45 teorico) */
#define ROVER_ENCODER_M_PER_TICK        (0.00018700F) /**< 2*pi*0.0325 / 1092 [m/tick] */

/* ==================== 2. Limiti di velocita, rotazione e rampe ==================== */
#define ROVER_V_MAX_MMS                 (250)
#define ROVER_V_MAX_MS                  (0.25F)
#define ROVER_V_DEGRADED_L1_MMS         (120)
#define ROVER_V_DEGRADED_L2_MMS         (100)
#define ROVER_OMEGA_MAX_MRADS           (2000)
#define ROVER_OMEGA_MAX_RADS            (2.0F)
#define ROVER_ACCEL_RAMP_MS2            (0.50F)
#define ROVER_BRAKE_SMOOTH_MS2          (0.35F)
#define ROVER_BRAKE_EMERG_MS2           (1.00F)
#define ROVER_JOY_DEADZONE_PERMILLE     (50)

/* ==================== 3. Periodi task, pacing CAN e timeout FDIR ==================== */
#define ROVER_PERIOD_FAST_MS            (10U)
#define ROVER_PERIOD_SUPERVISOR_MS      (20U)
#define ROVER_PERIOD_SONAR_MS           (40U)
#define ROVER_PERIOD_IMU_DIAG_MS        (50U)
#define ROVER_PERIOD_SLOW_MS            (100U)
#define ROVER_PERIOD_SD_MS              (200U)

#define ROVER_CAN_PACING_MS             (4U)

#define ROVER_TIMEOUT_BOARD_MS          (100U)
#define ROVER_TIMEOUT_ESP32_FAILOVER_MS (150U)
#define ROVER_TIMEOUT_ESP32_STOP_MS     (200U)
#define ROVER_TIMEOUT_G0_CMD_MS         (250U)  /**< Scadenza comandi sul G0: arresto autonomo senza frame da ESP32 [ms] */
#define ROVER_TIMEOUT_G0_ALIVE_MS       (250U)  /**< Timeout liveness G0 lato ESP32 su link UART [ms] */
#define ROVER_TIMEOUT_DISAGREE_MS       (500U)

#define ROVER_CONSENSUS_DV_MMS          (30)
#define ROVER_CONSENSUS_DW_MRADS        (250)

#define ROVER_MAX_DEADLINE_MISS         (3U)
#define ROVER_MAX_BAD_CYCLES            (3U)

/* ==================== 4. Soglie ostacoli, assetto, temperatura e batteria ==================== */
#define ROVER_SONAR_MAX_RANGE_MM        (3000U)
#define ROVER_SONAR_MOVING_MIN_MM       (1500U)
#define ROVER_SONAR_MOVING_MAX_MM       (3000U)
#define ROVER_SONAR_SMOOTH_STOP_MM      (1000U)
#define ROVER_SONAR_EMERG_STOP_MM       (750U)
#define ROVER_SONAR_SUDDEN_MM           (700U)
#define ROVER_SONAR_SUDDEN_DELTA_MM     (300U)

#define ROVER_TOF_STOP_MM               (150U)
#define ROVER_TOF_CLIFF_MM              (250U)

#define ROVER_PITCH_LIMIT_CDEG          (2000)

#define ROVER_TEMP_WARN_DECI_C          (450)
#define ROVER_TEMP_WARN_HOLD_MS         (3000U)
#define ROVER_TEMP_CRIT_DECI_C          (550)
#define ROVER_TEMP_CRIT_HOLD_MS         (5000U)

#define ROVER_BATT_WARN_PCT             (25U)
#define ROVER_BATT_CRIT_PCT             (10U)
#define ROVER_BATT_HOLD_MS              (2000U)

/* ==================== 5. Protocollo CAN / CRC-8 / Cornice UART ==================== */
#define ROVER_CAN_BITRATE_BPS           (500000U)
#define ROVER_CAN_DLC                   (8U)
#define ROVER_MSG_PAYLOAD_LEN           (6U)
#define ROVER_MSG_SEQ_INDEX             (6U)
#define ROVER_MSG_CRC_INDEX             (7U)

#define ROVER_CRC8_POLY                 (0x07U)
#define ROVER_CRC8_INIT                 (0x00U)

#define ROVER_UART_SOF0                 (0xAAU)
#define ROVER_UART_SOF1                 (0x55U)
#define ROVER_UART_FRAME_LEN            (14U) /* SOF(2) + ID(2) + DLC(1) + DATA(8) + CRC(1) */

/* ==================== 6. Enum e bitmask allineati a rover.dbc ==================== */

/** @brief Identificativo univoco delle board del sistema. */
typedef enum {
    ROVER_BOARD_NONE  = 0,
    ROVER_BOARD_H7    = 1,
    ROVER_BOARD_G4    = 2,
    ROVER_BOARD_ESP32 = 3,
    ROVER_BOARD_G0    = 4
} rover_board_id_t;

/** @brief Modalita di frenata (allineata a VAL_ brake_mode in rover.dbc). */
typedef enum {
    ROVER_BRAKE_NONE      = 0,
    ROVER_BRAKE_SMOOTH    = 1,
    ROVER_BRAKE_EMERGENCY = 2
} rover_brake_mode_t;

/** @brief Modalita operativa del sistema (allineata a VAL_ op_mode in rover.dbc). */
typedef enum {
    ROVER_MODE_INIT        = 0,
    ROVER_MODE_NORMAL      = 1,
    ROVER_MODE_DEGRADED_L1 = 2,
    ROVER_MODE_DEGRADED_L2 = 3,
    ROVER_MODE_STOP        = 4
} rover_op_mode_t;

/** @brief Livello di allarme termico (allineato a VAL_ temp_alarm in rover.dbc). */
typedef enum {
    ROVER_TEMP_OK   = 0,
    ROVER_TEMP_WARN = 1,
    ROVER_TEMP_CRIT = 2
} rover_temp_alarm_t;

/** @brief Board attiva selezionata dall'arbitro ESP32 (allineata a VAL_ active_master). */
typedef enum {
    ROVER_MASTER_NONE = 0,
    ROVER_MASTER_H7   = 1,
    ROVER_MASTER_G4   = 2
} rover_active_master_t;

/* Bitmask board isolate in ESP32_STATUS.isolated_mask (0x58) */
#define ROVER_ISOLATED_H7_BIT           ((uint8_t)(1U << 0U))
#define ROVER_ISOLATED_G4_BIT           ((uint8_t)(1U << 1U))

/* Bitmask guasti H7 in H7_HEALTH.fault_flags (0x33).
 * Nota: maschera distinta da fault_flags del log CSV in log_format.md (bit 0..8 = guasti 1..9 catalogo). */
#define ROVER_H7_FAULT_MAG              ((uint16_t)0x0001U) /**< Magnetometro LIS2MDL guasto (non grave, Spec. Sez. 4.6) */

/* Bitmask guasti attuazione G0 in G0_WHEEL_STATE.g0_fault_flags (0x40) */
#define ROVER_G0_FAULT_DRV_LEFT         ((uint8_t)(1U << 0U))
#define ROVER_G0_FAULT_DRV_RIGHT        ((uint8_t)(1U << 1U))
#define ROVER_G0_FAULT_ENC_LEFT         ((uint8_t)(1U << 2U))
#define ROVER_G0_FAULT_ENC_RIGHT        ((uint8_t)(1U << 3U))
#define ROVER_G0_FAULT_STALL_LEFT       ((uint8_t)(1U << 4U))
#define ROVER_G0_FAULT_STALL_RIGHT      ((uint8_t)(1U << 5U))
#define ROVER_G0_FAULT_IMU              ((uint8_t)(1U << 6U))
#define ROVER_G0_FAULT_RAIL_6V          ((uint8_t)(1U << 7U))

/* Bitmask stato del G0 in G0_WHEEL_STATE.g0_status_flags (0x40). In fail-silent il G0 non trasmette */
#define ROVER_G0_STATUS_READY           ((uint8_t)(1U << 0U)) /**< G0 avviato e in funzione */
#define ROVER_G0_STATUS_CMD_OK          ((uint8_t)(1U << 1U)) /**< Comandi dell'ESP32 validi e recenti */
#define ROVER_G0_STATUS_CMD_TIMEOUT     ((uint8_t)(1U << 2U)) /**< Nessun comando per ROVER_TIMEOUT_G0_CMD_MS dopo il primo valido */
#define ROVER_G0_STATUS_ESTOP           ((uint8_t)(1U << 3U)) /**< Stop di emergenza attivo sul G0 */

/* Bitmask pulsanti e stato salute in ESP32_JOYSTICK (0x3A) */
#define ROVER_JOY_BTN_RESERVED_BIT      ((uint8_t)(1U << 0U)) /**< Bit 0 riservato (sempre 0, non usato) */
#define ROVER_JOY_BTN_ACTION_BIT        ((uint8_t)(1U << 1U)) /**< Pulsante azione joystick premuto (A su gamepad BLE) */
#define ROVER_JOY_BTN_CLICK_180_BIT     ((uint8_t)(1U << 2U)) /**< Impulso di 100 ms per 1 click su A (rotazione 180 gradi): i ricevitori (H7/G4) usano il fronte di salita */
#define ROVER_JOY_BTN_CLICK_AUTO_BIT    ((uint8_t)(1U << 3U)) /**< Impulso di 100 ms per 2 click su A (guida autonoma / double_click): i ricevitori (H7/G4) usano il fronte di salita */
#define ROVER_JOY_BTN_REV_COMBO_BIT     ((uint8_t)(1U << 4U)) /**< Combo retromarcia diretta (A + stick indietro >= 800 ms) */

/** @brief Stato di salute del controller joystick in ESP32_JOYSTICK.joy_health (0x3A). */
typedef enum {
    ROVER_JOY_HEALTH_DISCONNECTED = 0, /**< Gamepad BLE non connesso o disconnesso. */
    ROVER_JOY_HEALTH_OK           = 1, /**< Gamepad connesso con assi e comandi validi. */
    ROVER_JOY_HEALTH_FAULT        = 2  /**< Guasto asse (valore fuori range continuo >= 100 ms). */
} rover_joy_health_t;

#endif /* ROVER_PARAMS_H */
