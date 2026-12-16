/**
 * @file bridge_gamepad.h
 * @brief Logica pura di elaborazione comandi gamepad BLE (8BitDo Ultimate 2C) e impacchettamento CAN.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef BRIDGE_GAMEPAD_H
#define BRIDGE_GAMEPAD_H

#include <stdbool.h>
#include <stdint.h>

#include "rover_params.h"

/** @brief Fondo scala nominale assi stick analogici di Bluepad32. */
#define BRIDGE_GP_AXIS_NOMINAL_MAX    (508)
/** @brief Soglia massima assoluta plausibile per gli assi prima del fault. */
#define BRIDGE_GP_AXIS_ABS_LIMIT      (600)
/** @brief Fondo scala comando normalizzato in permille [-1000..+1000]. */
#define BRIDGE_GP_PERMILLE_MAX        (1000)
/** @brief Durata continua fuori range per dichiarare guasto asse [ms]. */
#define BRIDGE_GP_AXIS_FAULT_HOLD_MS  (100U)
/** @brief Durata massima di una pressione breve su A per contare come click [ms]. */
#define BRIDGE_GP_SHORT_PRESS_MAX_MS  (500U)
/** @brief Finestra di attesa del secondo click su A [ms]. */
#define BRIDGE_GP_DOUBLE_CLICK_MS     (400U)
/** @brief Durata dell'impulso logico emesso per 1-click e 2-click [ms]. */
#define BRIDGE_GP_CLICK_PULSE_MS      (100U)
/** @brief Durata di tenuta (A + stick indietro) per combo retromarcia diretta [ms]. */
#define BRIDGE_GP_REV_COMBO_HOLD_MS   (800U)
/** @brief Soglia comando velocita indietro richiesta per combo retromarcia [permille]. */
#define BRIDGE_GP_REV_COMBO_THRES     (-200)

/** @brief Bitmask pulsante azione su 8BitDo Ultimate 2C BLE (pulsante A in profilo Android). */
#define BRIDGE_GP_BTN_ACTION_MASK     (0x0001U)

/** @brief Campione grezzo in ingresso proveniente da Bluepad32. */
typedef struct {
    int32_t axis_x;   /**< Asse X stick sinistro (-512=SX .. +508=DX). */
    int32_t axis_y;   /**< Asse Y stick sinistro (-512=AVANTI .. +508=INDIETRO). */
    uint16_t buttons; /**< Bitmask pulsanti fisici Bluepad32. */
    bool connected;   /**< True se il controller BLE e connesso e pronto. */
} bridge_gamepad_raw_t;

/** @brief Comando normalizzato pronto per ESP32_JOYSTICK (0x3A). */
typedef struct {
    int16_t joy_v_permille; /**< Velocita longitudinale [-1000..+1000] (avanti positivo). */
    int16_t joy_w_permille; /**< Rotazione angolare [-1000..+1000] (antiorario/SX positivo). */
    uint8_t buttons_state;  /**< Bitmask ROVER_JOY_BTN_* definita in rover_params.h (bit 0 sempre 0). */
    uint8_t joy_health;     /**< Stato salute (rover_joy_health_t). */
    bool disconnect_event;  /**< True nel ciclo di perdita connessione gamepad (solo log). */
} bridge_gamepad_cmd_t;

/** @brief Stato interno persistente della FSM di click, combo e fault assi. */
typedef struct {
    bool was_connected;           /**< Stato connessione al campione precedente. */
    bool prev_action_pressed;     /**< Stato pulsante A al campione precedente. */
    bool axis_fault_active;       /**< True durante finestra fuori range assi. */
    uint32_t axis_fault_start_ms; /**< Inizio persistenza asse fuori range [ms]. */
    bool axis_fault_latched;      /**< True se fault assi confermato (>= 100 ms). */
    uint32_t action_press_start_ms; /**< Timestamp pressione pulsante A [ms]. */
    uint8_t pending_clicks;       /**< Numero click in attesa nella finestra double-click. */
    uint32_t first_click_rel_ms;  /**< Timestamp rilascio primo click su A [ms]. */
    bool click_180_pulse_active;  /**< True durante impulso 1-click da 100 ms. */
    uint32_t click_180_start_ms;  /**< Inizio impulso 1-click [ms]. */
    bool click_auto_pulse_active; /**< True durante impulso 2-click da 100 ms. */
    uint32_t click_auto_start_ms; /**< Inizio impulso 2-click [ms]. */
    bool rev_hold_active;         /**< True mentre (A + stick indietro) e mantenuto. */
    uint32_t rev_hold_start_ms;   /**< Inizio tenuta combo retromarcia [ms]. */
    bool rev_combo_active;        /**< True con combo retromarcia diretta attiva. */
    bool rev_combo_used;          /**< True se la pressione corrente di A ha attivato combo. */
} bridge_gamepad_state_t;

/**
 * @brief Inizializza/azzera lo stato interno del modulo di elaborazione gamepad.
 * @param state Puntatore allo stato persistente.
 */
void bridge_gamepad_init(bridge_gamepad_state_t *state);

/**
 * @brief Esegue un passo di elaborazione del campione gamepad e aggiorna la FSM pulsanti.
 * @param state   Puntatore allo stato persistente.
 * @param raw     Campione grezzo proveniente da Bluepad32.
 * @param now_ms  Timestamp monotono corrente [ms].
 * @param out_cmd Struttura di comando normalizzato in uscita.
 */
void bridge_gamepad_step(bridge_gamepad_state_t *state,
                         const bridge_gamepad_raw_t *raw,
                         uint32_t now_ms,
                         bridge_gamepad_cmd_t *out_cmd);

/**
 * @brief Impacchetta il comando nel frame CAN 0x3A (ESP32_JOYSTICK) con seq e CRC-8.
 * @param cmd       Comando normalizzato da trasmettere.
 * @param seq_io    Contatore di sequenza 0..255 incrementato ad ogni pacchetto.
 * @param out_frame Buffer di uscita da 8 byte (ROVER_CAN_DLC).
 * @return true se il frame e stato impacchettato e finalizzato correttamente, false altrimenti.
 */
bool bridge_gamepad_pack_frame(const bridge_gamepad_cmd_t *cmd,
                               uint8_t *seq_io,
                               uint8_t out_frame[ROVER_CAN_DLC]);

#endif /* BRIDGE_GAMEPAD_H */
