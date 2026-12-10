/**
 * @file bridge_gamepad.c
 * @brief Implementazione logica di scaling assi, deadzone, FSM click/combo e frame CAN 0x3A.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "bridge_gamepad.h"

#include <stddef.h>

#include "rover.h"
#include "rover_msg.h"

/**
 * @brief Converte un asse grezzo Bluepad32 in comando normalizzato [-1000..+1000] con deadzone.
 * @param raw_val Valore asse grezzo.
 * @param invert  true per invertire il segno (es. stick avanti/sinistra negativi -> positivi).
 * @return Valore scalato e filtrato con zona morta in permille.
 */
static int16_t bridge_gamepad_scale_axis(int32_t raw_val, bool invert)
{
    int32_t clamped = raw_val;
    int32_t signed_val;
    int32_t scaled;
    int16_t result;

    if (clamped > BRIDGE_GP_AXIS_ABS_LIMIT) {
        clamped = BRIDGE_GP_AXIS_ABS_LIMIT;
    } else if (clamped < -BRIDGE_GP_AXIS_ABS_LIMIT) {
        clamped = -BRIDGE_GP_AXIS_ABS_LIMIT;
    } else {
        /* Entro il limite assoluto: nessun clamp necessario. */
    }

    signed_val = invert ? (-clamped) : clamped;
    scaled = (signed_val * (int32_t)BRIDGE_GP_PERMILLE_MAX) / (int32_t)BRIDGE_GP_AXIS_NOMINAL_MAX;

    if (scaled > (int32_t)BRIDGE_GP_PERMILLE_MAX) {
        scaled = (int32_t)BRIDGE_GP_PERMILLE_MAX;
    } else if (scaled < -(int32_t)BRIDGE_GP_PERMILLE_MAX) {
        scaled = -(int32_t)BRIDGE_GP_PERMILLE_MAX;
    } else {
        /* Entro [-1000..+1000]. */
    }

    if ((scaled > -(int32_t)ROVER_JOY_DEADZONE_PERMILLE) &&
        (scaled < (int32_t)ROVER_JOY_DEADZONE_PERMILLE)) {
        result = 0;
    } else {
        result = (int16_t)scaled;
    }

    return result;
}

/**
 * @brief Verifica se un campione asse supera la soglia di plausibilita.
 * @param raw Campione grezzo corrente.
 * @return true se |axis_x| > limit oppure |axis_y| > limit.
 */
static bool bridge_gamepad_axis_out_of_range(const bridge_gamepad_raw_t *raw)
{
    bool x_bad = (raw->axis_x > BRIDGE_GP_AXIS_ABS_LIMIT) || (raw->axis_x < -BRIDGE_GP_AXIS_ABS_LIMIT);
    bool y_bad = (raw->axis_y > BRIDGE_GP_AXIS_ABS_LIMIT) || (raw->axis_y < -BRIDGE_GP_AXIS_ABS_LIMIT);

    return (x_bad || y_bad);
}

/**
 * @brief Aggiorna la macchina a stati dei pulsanti A (1-click, 2-click, combo retro) e B (E-Stop).
 * @param state      Stato persistente del controller.
 * @param raw        Campione grezzo Bluepad32.
 * @param v_permille Velocita longitudinale normalizzata gia filtrata.
 * @param joy_ok     true se gli assi sono validi (assenza di axis fault).
 * @param now_ms     Timestamp corrente [ms].
 * @param out_cmd    Struttura di uscita da popolare per i pulsanti.
 */
static void bridge_gamepad_update_buttons(bridge_gamepad_state_t *state,
                                          const bridge_gamepad_raw_t *raw,
                                          int16_t v_permille,
                                          bool joy_ok,
                                          uint32_t now_ms,
                                          bridge_gamepad_cmd_t *out_cmd)
{
    bool estop_now = ((raw->buttons & (uint16_t)BRIDGE_GP_BTN_ESTOP_MASK) != 0U);
    bool action_now = ((raw->buttons & (uint16_t)BRIDGE_GP_BTN_ACTION_MASK) != 0U);
    uint8_t btn_bits = 0U;

    if (estop_now && (!state->prev_estop_pressed)) {
        out_cmd->estop_rising = true;
    }
    state->prev_estop_pressed = estop_now;

    /* Spegne eventuali impulsi da 100 ms giunti a scadenza. */
    if (state->click_180_pulse_active &&
        ((now_ms - state->click_180_start_ms) >= BRIDGE_GP_CLICK_PULSE_MS)) {
        state->click_180_pulse_active = false;
    }
    if (state->click_auto_pulse_active &&
        ((now_ms - state->click_auto_start_ms) >= BRIDGE_GP_CLICK_PULSE_MS)) {
        state->click_auto_pulse_active = false;
    }

    if (action_now && (!state->prev_action_pressed)) {
        state->action_press_start_ms = now_ms;
        state->rev_combo_used = false;
    } else if ((!action_now) && state->prev_action_pressed) {
        uint32_t held_ms = now_ms - state->action_press_start_ms;

        if ((!state->rev_combo_used) && (held_ms <= BRIDGE_GP_SHORT_PRESS_MAX_MS)) {
            if ((state->pending_clicks >= 1U) &&
                ((now_ms - state->first_click_rel_ms) <= BRIDGE_GP_DOUBLE_CLICK_MS)) {
                state->pending_clicks = 0U;
                state->click_auto_pulse_active = true;
                state->click_auto_start_ms = now_ms;
                state->click_180_pulse_active = false;
            } else {
                state->pending_clicks = 1U;
                state->first_click_rel_ms = now_ms;
            }
        }
        state->rev_hold_active = false;
        state->rev_combo_active = false;
    } else {
        /* Nessuna transizione del pulsante A in questo campione. */
    }
    state->prev_action_pressed = action_now;

    if ((state->pending_clicks == 1U) &&
        (!action_now) &&
        ((now_ms - state->first_click_rel_ms) >= BRIDGE_GP_DOUBLE_CLICK_MS)) {
        state->pending_clicks = 0U;
        state->click_180_pulse_active = true;
        state->click_180_start_ms = now_ms;
    }

    if (action_now && joy_ok && (v_permille <= (int16_t)BRIDGE_GP_REV_COMBO_THRES)) {
        if (!state->rev_hold_active) {
            state->rev_hold_active = true;
            state->rev_hold_start_ms = now_ms;
        }
        if ((now_ms - state->rev_hold_start_ms) >= BRIDGE_GP_REV_COMBO_HOLD_MS) {
            state->rev_combo_active = true;
            state->rev_combo_used = true;
            state->pending_clicks = 0U;
        }
    } else {
        state->rev_hold_active = false;
        state->rev_combo_active = false;
    }

    if (estop_now) {
        btn_bits |= ROVER_JOY_BTN_ESTOP_BIT;
    }
    if (action_now) {
        btn_bits |= ROVER_JOY_BTN_ACTION_BIT;
    }
    if (state->click_180_pulse_active) {
        btn_bits |= ROVER_JOY_BTN_CLICK_180_BIT;
    }
    if (state->click_auto_pulse_active) {
        btn_bits |= ROVER_JOY_BTN_CLICK_AUTO_BIT;
    }
    if (state->rev_combo_active) {
        btn_bits |= ROVER_JOY_BTN_REV_COMBO_BIT;
    }
    out_cmd->buttons_state = btn_bits;
}

void bridge_gamepad_init(bridge_gamepad_state_t *state)
{
    if (state != NULL) {
        bridge_gamepad_state_t zero_state = {0};
        *state = zero_state;
    }
}

void bridge_gamepad_step(bridge_gamepad_state_t *state,
                         const bridge_gamepad_raw_t *raw,
                         uint32_t now_ms,
                         bridge_gamepad_cmd_t *out_cmd)
{
    if ((state != NULL) && (raw != NULL) && (out_cmd != NULL)) {
        bridge_gamepad_cmd_t empty_cmd = {0};
        *out_cmd = empty_cmd;

        if (!raw->connected) {
            bool was_conn = state->was_connected;
            bridge_gamepad_init(state);
            out_cmd->joy_health = (uint8_t)ROVER_JOY_HEALTH_DISCONNECTED;
            out_cmd->disconnect_event = was_conn;
        } else {
            bool joy_ok;
            state->was_connected = true;

            if (bridge_gamepad_axis_out_of_range(raw)) {
                if (!state->axis_fault_active) {
                    state->axis_fault_active = true;
                    state->axis_fault_start_ms = now_ms;
                }
                if ((now_ms - state->axis_fault_start_ms) >= BRIDGE_GP_AXIS_FAULT_HOLD_MS) {
                    state->axis_fault_latched = true;
                }
            } else {
                state->axis_fault_active = false;
                state->axis_fault_latched = false;
            }

            if (state->axis_fault_latched) {
                out_cmd->joy_v_permille = 0;
                out_cmd->joy_w_permille = 0;
                out_cmd->joy_health = (uint8_t)ROVER_JOY_HEALTH_FAULT;
                joy_ok = false;
            } else {
                out_cmd->joy_v_permille = bridge_gamepad_scale_axis(raw->axis_y, true);
                out_cmd->joy_w_permille = bridge_gamepad_scale_axis(raw->axis_x, true);
                out_cmd->joy_health = (uint8_t)ROVER_JOY_HEALTH_OK;
                joy_ok = true;
            }

            bridge_gamepad_update_buttons(state, raw, out_cmd->joy_v_permille, joy_ok, now_ms, out_cmd);
        }
    }
}

bool bridge_gamepad_pack_frame(const bridge_gamepad_cmd_t *cmd,
                               uint8_t *seq_io,
                               uint8_t out_frame[ROVER_CAN_DLC])
{
    bool ok = false;

    if ((cmd != NULL) && (seq_io != NULL) && (out_frame != NULL)) {
        struct rover_esp32_joystick_t msg;
        int pack_len;

        (void)rover_esp32_joystick_init(&msg);
        msg.joy_v_permille = cmd->joy_v_permille;
        msg.joy_w_permille = cmd->joy_w_permille;
        msg.buttons_state = cmd->buttons_state;
        msg.joy_health = cmd->joy_health;

        pack_len = rover_esp32_joystick_pack(out_frame, &msg, ROVER_CAN_DLC);
        if (pack_len == (int)ROVER_ESP32_JOYSTICK_LENGTH) {
            if (rover_msg_tx_finalize(out_frame, seq_io) == ROVER_MSG_OK) {
                ok = true;
            }
        }
    }

    return ok;
}
