/**
 * @file    g4_mode.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Implementazione della macchina a stati delle modalita operative STM32G4.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g4_mode.h"

#include <stddef.h>

void g4_mode_init(g4_mode_state_t *st)
{
    if (st != NULL) {
        st->mode = ROVER_MODE_INIT;
        st->stop_reason = G4_STOP_NONE;
        st->h7_isolated = false;
        st->tx_inhibited = false;
        st->transitions = 0U;
        st->recovery_denied_count = 0U;
    }
}

bool g4_mode_start_normal(g4_mode_state_t *st)
{
    bool ok = false;

    if (st != NULL) {
        if (st->mode == ROVER_MODE_INIT) {
            st->mode = ROVER_MODE_NORMAL;
            st->stop_reason = G4_STOP_NONE;
            st->transitions += 1U;
            ok = true;
        }
    }

    return ok;
}

bool g4_mode_enter_degraded(g4_mode_state_t *st, rover_op_mode_t target, bool isolate_h7)
{
    bool changed = false;
    bool target_is_deg = g4_mode_is_degraded(target);

    if ((st != NULL) && target_is_deg) {
        bool curr_is_deg = g4_mode_is_degraded(st->mode);

        if (st->mode == ROVER_MODE_NORMAL) {
            st->mode = target;
            if (isolate_h7) {
                st->h7_isolated = true;
            }
            st->transitions += 1U;
            changed = true;
        } else if ((st->mode == ROVER_MODE_DEGRADED_L1) && (target == ROVER_MODE_DEGRADED_L2)) {
            st->mode = ROVER_MODE_DEGRADED_L2;
            if (isolate_h7) {
                st->h7_isolated = true;
            }
            st->transitions += 1U;
            changed = true;
        } else if (curr_is_deg && isolate_h7 && (!st->h7_isolated)) {
            st->h7_isolated = true;
            changed = true;
        } else {
            /* Nessuna transizione valida (es. sistema in INIT o STOP). */
        }
    }

    return changed;
}

bool g4_mode_sync_supervisor(g4_mode_state_t *st, rover_op_mode_t target, bool isolate_h7)
{
    bool changed = false;

    if ((st != NULL) && (st->mode != ROVER_MODE_STOP) && (!st->tx_inhibited)) {
        bool valid_target = ((target == ROVER_MODE_NORMAL) || g4_mode_is_degraded(target));

        if (valid_target) {
            rover_op_mode_t effective = target;

            if (isolate_h7 && (!st->h7_isolated)) {
                st->h7_isolated = true;
                changed = true;
            }

            if (st->h7_isolated && (effective == ROVER_MODE_NORMAL)) {
                effective = ROVER_MODE_DEGRADED_L1;
            }

            if (st->mode != effective) {
                st->mode = effective;
                st->stop_reason = G4_STOP_NONE;
                st->transitions += 1U;
                changed = true;
            }
        }
    }

    return changed;
}

void g4_mode_enter_stop(g4_mode_state_t *st, g4_stop_reason_t reason)
{
    if (st != NULL) {
        if (reason == G4_STOP_DEADLINE_MISS) {
            st->tx_inhibited = true;
        }

        if (st->mode != ROVER_MODE_STOP) {
            st->mode = ROVER_MODE_STOP;
            st->stop_reason = reason;
            st->transitions += 1U;
        } else if (st->stop_reason == G4_STOP_NONE) {
            st->stop_reason = reason;
        } else {
            /* Causa originale di STOP preservata per tracciabilita. */
        }
    }
}

bool g4_mode_request_resume(g4_mode_state_t *st, bool rover_stopped, bool operator_cmd)
{
    bool accepted = false;

    if (st != NULL) {
        bool curr_is_deg = g4_mode_is_degraded(st->mode);
        bool in_recoverable_mode = ((st->mode == ROVER_MODE_STOP) || curr_is_deg);
        if (in_recoverable_mode && rover_stopped && operator_cmd && (!st->tx_inhibited)) {
            rover_op_mode_t next_mode = st->h7_isolated
                                            ? ROVER_MODE_DEGRADED_L1
                                            : ROVER_MODE_NORMAL;
            if ((st->mode != next_mode) || (st->stop_reason != G4_STOP_NONE)) {
                st->mode = next_mode;
                st->stop_reason = G4_STOP_NONE;
                st->transitions += 1U;
            }
            accepted = true;
        } else {
            st->recovery_denied_count += 1U;
        }
    }

    return accepted;
}

bool g4_mode_is_degraded(rover_op_mode_t mode)
{
    bool degraded = ((mode == ROVER_MODE_DEGRADED_L1) ||
                     (mode == ROVER_MODE_DEGRADED_L2));
    return degraded;
}

const char *g4_mode_to_str(rover_op_mode_t mode)
{
    const char *str = "UNKNOWN";

    switch (mode) {
        case ROVER_MODE_INIT:
            str = "INIT";
            break;
        case ROVER_MODE_NORMAL:
            str = "NORMAL";
            break;
        case ROVER_MODE_DEGRADED_L1:
            str = "DEGRADED_L1";
            break;
        case ROVER_MODE_DEGRADED_L2:
            str = "DEGRADED_L2";
            break;
        case ROVER_MODE_STOP:
            str = "STOP";
            break;
        default:
            str = "UNKNOWN";
            break;
    }

    return str;
}

const char *g4_stop_reason_to_str(g4_stop_reason_t reason)
{
    const char *str = "UNKNOWN";

    switch (reason) {
        case G4_STOP_NONE:
            str = "NONE";
            break;
        case G4_STOP_BTN_ESTOP:
            str = "BTN_ESTOP";
            break;
        case G4_STOP_BTN_STOP:
            str = "BTN_STOP";
            break;
        case G4_STOP_CAN_ESTOP:
            str = "CAN_ESTOP";
            break;
        case G4_STOP_DEADLINE_MISS:
            str = "DEADLINE_MISS_3X";
            break;
        case G4_STOP_FAULT_CRITICAL:
            str = "FAULT_CRITICAL";
            break;
        default:
            str = "UNKNOWN";
            break;
    }

    return str;
}
