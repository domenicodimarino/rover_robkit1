/**
 * @file bridge_arbiter.c
 * @brief Implementazione pura C dell'arbitro ESP32 (failover 150 ms, doppia avaria 200 ms, 0x58).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "bridge_arbiter.h"

#include <stddef.h>

/**
 * @brief Azzera una struttura di azioni dell'arbitro.
 * @param action Puntatore alla struttura azioni da azzerare.
 */
static void bridge_arbiter_clear_action(bridge_arbiter_action_t *action)
{
    if (action != NULL) {
        action->forward_to_uart = false;
        action->entered_degraded = false;
        action->trigger_estop = false;
        action->estop_reason = BRIDGE_ARB_STOP_NONE;
        action->reset_uart_rx_seq = false;
    }
}

/**
 * @brief Verifica se la board indicata e marcata come isolata permanentemente.
 * @param arb   Puntatore al contesto arbitro.
 * @param board Identificativo board (ROVER_BOARD_H7 o ROVER_BOARD_G4).
 * @return true se la board e isolata, false altrimenti.
 */
static bool bridge_arbiter_is_isolated(const bridge_arbiter_t *arb,
                                       rover_board_id_t board)
{
    bool isolated = false;

    if (arb != NULL) {
        if (board == ROVER_BOARD_H7) {
            isolated = ((arb->isolated_mask & ROVER_ISOLATED_H7_BIT) != 0U);
        } else if (board == ROVER_BOARD_G4) {
            isolated = ((arb->isolated_mask & ROVER_ISOLATED_G4_BIT) != 0U);
        } else {
            isolated = false;
        }
    }

    return isolated;
}

/**
 * @brief Imposta uno o piu bit di fault su fault_flags senza violare MISRA 10.8.
 * @param flags Puntatore al campo fault_flags (uint16_t).
 * @param mask  Maschera di bit da impostare.
 */
static void bridge_arbiter_set_faults(uint16_t *flags, uint32_t mask)
{
    if (flags != NULL) {
        uint32_t next = (uint32_t)(*flags) | mask;
        *flags = (uint16_t)next;
    }
}

/**
 * @brief Azzera uno o piu bit di fault su fault_flags senza violare MISRA 10.8.
 * @param flags Puntatore al campo fault_flags (uint16_t).
 * @param mask  Maschera di bit da azzerare.
 */
static void bridge_arbiter_clear_faults(uint16_t *flags, uint32_t mask)
{
    if (flags != NULL) {
        uint32_t next = (uint32_t)(*flags) & (~mask);
        *flags = (uint16_t)next;
    }
}

/**
 * @brief Satura un contatore errori uint32_t sul range uint8_t [0..255] di ESP32_STATUS.
 * @param value Valore sorgente.
 * @return Valore saturato a BRIDGE_ARB_ERR_CNT_MAX.
 */
static uint8_t bridge_arbiter_sat_u8(uint32_t value)
{
    uint8_t out = 0U;

    if (value >= (uint32_t)BRIDGE_ARB_ERR_CNT_MAX) {
        out = (uint8_t)BRIDGE_ARB_ERR_CNT_MAX;
    } else {
        out = (uint8_t)value;
    }

    return out;
}

/**
 * @brief Applica i bit di fault associati a una causa di arresto.
 * @param arb    Puntatore al contesto arbitro.
 * @param reason Causa di arresto.
 */
static void bridge_arbiter_apply_stop_faults(bridge_arbiter_t *arb,
                                             bridge_arbiter_stop_reason_t reason)
{
    if (arb != NULL) {
        bridge_arbiter_set_faults(&arb->fault_flags, BRIDGE_ARB_FAULT_STOP_ACTIVE);
        switch (reason) {
            case BRIDGE_ARB_STOP_CAN_ESTOP_H7:
            case BRIDGE_ARB_STOP_CAN_ESTOP_G4:
                bridge_arbiter_set_faults(&arb->fault_flags, BRIDGE_ARB_FAULT_CAN_ESTOP);
                break;
            case BRIDGE_ARB_STOP_DUAL_TIMEOUT:
                bridge_arbiter_set_faults(&arb->fault_flags, BRIDGE_ARB_FAULT_DUAL_TIMEOUT);
                break;
            case BRIDGE_ARB_STOP_DEADLINE_MISS:
                bridge_arbiter_set_faults(&arb->fault_flags, BRIDGE_ARB_FAULT_DEADLINE_MISS);
                break;
            case BRIDGE_ARB_STOP_BOTH_ISOLATED:
            case BRIDGE_ARB_STOP_EXTERNAL:
            case BRIDGE_ARB_STOP_NONE:
            default:
                break;
        }
    }
}

/**
 * @brief Porta l'arbitro in stato sicuro STOP aggiornando master, fault e contatori.
 * @param arb    Puntatore al contesto arbitro.
 * @param reason Causa dell'arresto di emergenza.
 */
static void bridge_arbiter_enter_stop(bridge_arbiter_t *arb,
                                      bridge_arbiter_stop_reason_t reason)
{
    if (arb != NULL) {
        if (arb->mode != BRIDGE_ARB_MODE_STOP) {
            arb->mode = BRIDGE_ARB_MODE_STOP;
            arb->active_master = ROVER_MASTER_NONE;
            arb->stop_reason = reason;
            arb->stats.mode_transitions++;
            arb->stats.estop_events++;
        } else {
            arb->active_master = ROVER_MASTER_NONE;
            if (arb->stop_reason == BRIDGE_ARB_STOP_NONE) {
                arb->stop_reason = reason;
            }
        }
        bridge_arbiter_apply_stop_faults(arb, reason);
    }
}

/**
 * @brief Verifica se una causa di STOP e fatale e quindi non recuperabile da remoto.
 * @param reason Causa di arresto registrata.
 * @return true se il ripristino e vietato, false altrimenti.
 */
static bool bridge_arbiter_is_fatal_stop(bridge_arbiter_stop_reason_t reason)
{
    bool fatal = false;

    if ((reason == BRIDGE_ARB_STOP_DUAL_TIMEOUT) ||
        (reason == BRIDGE_ARB_STOP_DEADLINE_MISS) ||
        (reason == BRIDGE_ARB_STOP_BOTH_ISOLATED)) {
        fatal = true;
    }

    return fatal;
}

/**
 * @brief Isola permanentemente una board (H7 o G4) a seguito di richiesta ISOLATE_H7/G4.
 * @param arb        Puntatore al contesto arbitro.
 * @param target     Board bersaglio dell'isolamento.
 * @param out_action Azioni risultanti da notificare al layer FreeRTOS.
 */
static void bridge_arbiter_isolate_target(bridge_arbiter_t *arb,
                                          uint8_t target,
                                          bridge_arbiter_action_t *out_action)
{
    if ((arb != NULL) && (out_action != NULL)) {
        bool h7_newly_iso = false;
        bool g4_newly_iso = false;

        if (target == (uint8_t)ROVER_BOARD_H7) {
            if ((arb->isolated_mask & ROVER_ISOLATED_H7_BIT) == 0U) {
                arb->isolated_mask |= ROVER_ISOLATED_H7_BIT;
                h7_newly_iso = true;
            }
            bridge_arbiter_set_faults(&arb->fault_flags, BRIDGE_ARB_FAULT_H7_ISOLATED_CMD);
        } else if (target == (uint8_t)ROVER_BOARD_G4) {
            if ((arb->isolated_mask & ROVER_ISOLATED_G4_BIT) == 0U) {
                arb->isolated_mask |= ROVER_ISOLATED_G4_BIT;
                g4_newly_iso = true;
            }
            bridge_arbiter_set_faults(&arb->fault_flags, BRIDGE_ARB_FAULT_G4_ISOLATED_CMD);
        } else {
            /* Target non gestito per isolamento CAN (solo H7 o G4). */
        }

        if (bridge_arbiter_is_isolated(arb, ROVER_BOARD_H7) &&
            bridge_arbiter_is_isolated(arb, ROVER_BOARD_G4)) {
            bridge_arbiter_enter_stop(arb, BRIDGE_ARB_STOP_BOTH_ISOLATED);
            out_action->trigger_estop = true;
            out_action->estop_reason = BRIDGE_ARB_STOP_BOTH_ISOLATED;
        } else if ((arb->mode == BRIDGE_ARB_MODE_NORMAL) ||
                   (arb->mode == BRIDGE_ARB_MODE_DEGRADED)) {
            if (bridge_arbiter_is_isolated(arb, ROVER_BOARD_H7)) {
                arb->active_master = ROVER_MASTER_G4;
                if (arb->mode == BRIDGE_ARB_MODE_NORMAL) {
                    arb->mode = BRIDGE_ARB_MODE_DEGRADED;
                    arb->stats.mode_transitions++;
                    out_action->entered_degraded = true;
                }
                if (h7_newly_iso) {
                    arb->stats.failover_h7_to_g4_count++;
                }
            } else if (bridge_arbiter_is_isolated(arb, ROVER_BOARD_G4)) {
                arb->active_master = ROVER_MASTER_H7;
                if (arb->mode == BRIDGE_ARB_MODE_NORMAL) {
                    arb->mode = BRIDGE_ARB_MODE_DEGRADED;
                    arb->stats.mode_transitions++;
                    out_action->entered_degraded = true;
                }
                if (g4_newly_iso) {
                    arb->stats.g4_isolated_count++;
                }
            } else {
                /* Nessuna board isolata. */
            }
        } else {
            /* In INIT o STOP l'isolamento viene comunque memorizzato permanentemente. */
        }
    }
}

void bridge_arbiter_init(bridge_arbiter_t *arb)
{
    if (arb != NULL) {
        arb->mode = BRIDGE_ARB_MODE_INIT;
        arb->active_master = ROVER_MASTER_NONE;
        arb->isolated_mask = 0U;
        arb->stop_reason = BRIDGE_ARB_STOP_NONE;
        arb->fault_flags = 0U;
        arb->h7_last_hb_ms = 0U;
        arb->g4_last_hb_ms = 0U;
        arb->g0_alive = false;
        arb->g0_seen_alive = false;
        arb->status_tx_seq = 0U;
        arb->stats.fwd_h7_cmds = 0U;
        arb->stats.fwd_g4_cmds = 0U;
        arb->stats.rx_standby_g4_cmds = 0U;
        arb->stats.rx_ignored_isolated = 0U;
        arb->stats.rx_ignored_non_master = 0U;
        arb->stats.rx_dropped_stop = 0U;
        arb->stats.failover_h7_to_g4_count = 0U;
        arb->stats.g4_isolated_count = 0U;
        arb->stats.estop_events = 0U;
        arb->stats.g0_timeout_events = 0U;
        arb->stats.mode_transitions = 0U;
        arb->stats.recovery_denied_count = 0U;
    }
}

bool bridge_arbiter_start(bridge_arbiter_t *arb, uint32_t now_ms)
{
    bool started = false;

    if (arb != NULL) {
        if (arb->mode == BRIDGE_ARB_MODE_INIT) {
            arb->mode = BRIDGE_ARB_MODE_NORMAL;
            arb->active_master = ROVER_MASTER_H7;
            arb->isolated_mask = 0U;
            arb->stop_reason = BRIDGE_ARB_STOP_NONE;
            arb->fault_flags = 0U;
            arb->h7_last_hb_ms = now_ms;
            arb->g4_last_hb_ms = now_ms;
            arb->stats.mode_transitions++;
            started = true;
        }
    }

    return started;
}

void bridge_arbiter_on_can_rx(bridge_arbiter_t *arb,
                              const rover_can_frame_t *frame,
                              uint32_t now_ms,
                              bridge_arbiter_action_t *out_action)
{
    bridge_arbiter_clear_action(out_action);

    if ((arb != NULL) && (frame != NULL) && (out_action != NULL) &&
        (frame->dlc == ROVER_CAN_DLC)) {
        switch (frame->id) {
            case (uint16_t)ROVER_ESTOP_H7_FRAME_ID:
                if (bridge_arbiter_is_isolated(arb, ROVER_BOARD_H7)) {
                    arb->stats.rx_ignored_isolated++;
                } else {
                    arb->h7_last_hb_ms = now_ms;
                    bridge_arbiter_enter_stop(arb, BRIDGE_ARB_STOP_CAN_ESTOP_H7);
                    out_action->trigger_estop = true;
                    out_action->estop_reason = BRIDGE_ARB_STOP_CAN_ESTOP_H7;
                }
                break;

            case (uint16_t)ROVER_ESTOP_G4_FRAME_ID:
                if (bridge_arbiter_is_isolated(arb, ROVER_BOARD_G4)) {
                    arb->stats.rx_ignored_isolated++;
                } else {
                    arb->g4_last_hb_ms = now_ms;
                    /* Spec. 4.5/4.7: G4 puo fermare il rover solo quando e master attivo (H7 isolata). */
                    if (arb->active_master == ROVER_MASTER_G4) {
                        bridge_arbiter_enter_stop(arb, BRIDGE_ARB_STOP_CAN_ESTOP_G4);
                        out_action->trigger_estop = true;
                        out_action->estop_reason = BRIDGE_ARB_STOP_CAN_ESTOP_G4;
                    } else {
                        arb->stats.rx_ignored_non_master++;
                    }
                }
                break;

            case (uint16_t)ROVER_ISOLATE_H7_FRAME_ID:
                if (bridge_arbiter_is_isolated(arb, ROVER_BOARD_H7)) {
                    arb->stats.rx_ignored_isolated++;
                } else {
                    struct rover_isolate_h7_t iso_h7 = {0};
                    arb->h7_last_hb_ms = now_ms;
                    if (rover_isolate_h7_unpack(&iso_h7, frame->data, ROVER_CAN_DLC) >= 0) {
                        bridge_arbiter_isolate_target(arb, iso_h7.target_board, out_action);
                    }
                }
                break;

            case (uint16_t)ROVER_ISOLATE_G4_FRAME_ID:
                if (bridge_arbiter_is_isolated(arb, ROVER_BOARD_G4)) {
                    arb->stats.rx_ignored_isolated++;
                } else {
                    struct rover_isolate_g4_t iso_g4 = {0};
                    arb->g4_last_hb_ms = now_ms;
                    if (rover_isolate_g4_unpack(&iso_g4, frame->data, ROVER_CAN_DLC) >= 0) {
                        /* Spec. 4.5: G4 non puo isolare H7 finche H7 e viva; ammesso auto-isolamento G4. */
                        if ((iso_g4.target_board == (uint8_t)ROVER_BOARD_H7) &&
                            (!bridge_arbiter_is_isolated(arb, ROVER_BOARD_H7))) {
                            arb->stats.rx_ignored_non_master++;
                        } else {
                            bridge_arbiter_isolate_target(arb, iso_g4.target_board, out_action);
                        }
                    }
                }
                break;

            case (uint16_t)ROVER_CMD_H7_FRAME_ID:
                if (bridge_arbiter_is_isolated(arb, ROVER_BOARD_H7)) {
                    arb->stats.rx_ignored_isolated++;
                } else {
                    arb->h7_last_hb_ms = now_ms;
                    if (((arb->mode == BRIDGE_ARB_MODE_NORMAL) ||
                         (arb->mode == BRIDGE_ARB_MODE_DEGRADED)) &&
                        (arb->active_master == ROVER_MASTER_H7)) {
                        out_action->forward_to_uart = true;
                        arb->stats.fwd_h7_cmds++;
                    } else {
                        arb->stats.rx_dropped_stop++;
                    }
                }
                break;

            case (uint16_t)ROVER_CMD_G4_FRAME_ID:
                if (bridge_arbiter_is_isolated(arb, ROVER_BOARD_G4)) {
                    arb->stats.rx_ignored_isolated++;
                } else {
                    arb->g4_last_hb_ms = now_ms;
                    if ((arb->mode == BRIDGE_ARB_MODE_DEGRADED) &&
                        (arb->active_master == ROVER_MASTER_G4)) {
                        struct rover_cmd_g4_t cmd_g4 = {0};
                        /* Spec. 4.6: se G4 e in STOP mentre e master (es. 0x11 perso con H7 viva), entra in STOP. */
                        if ((rover_cmd_g4_unpack(&cmd_g4, frame->data, ROVER_CAN_DLC) >= 0) &&
                            (cmd_g4.op_mode == (uint8_t)ROVER_MODE_STOP)) {
                            bridge_arbiter_enter_stop(arb, BRIDGE_ARB_STOP_CAN_ESTOP_G4);
                            out_action->trigger_estop = true;
                            out_action->estop_reason = BRIDGE_ARB_STOP_CAN_ESTOP_G4;
                        } else {
                            out_action->forward_to_uart = true;
                            arb->stats.fwd_g4_cmds++;
                        }
                    } else if (arb->mode == BRIDGE_ARB_MODE_NORMAL) {
                        arb->stats.rx_standby_g4_cmds++;
                    } else {
                        arb->stats.rx_dropped_stop++;
                    }
                }
                break;

            default:
                break;
        }
    }
}

void bridge_arbiter_update_g0_liveness(bridge_arbiter_t *arb,
                                       bool g0_alive,
                                       bridge_arbiter_action_t *out_action)
{
    bridge_arbiter_clear_action(out_action);

    if ((arb != NULL) && (out_action != NULL)) {
        if (g0_alive) {
            arb->g0_seen_alive = true;
            arb->g0_alive = true;
            bridge_arbiter_clear_faults(&arb->fault_flags, BRIDGE_ARB_FAULT_G0_TIMEOUT);
        } else {
            arb->g0_alive = false;
            if (arb->g0_seen_alive) {
                arb->g0_seen_alive = false;
                arb->stats.g0_timeout_events++;
                bridge_arbiter_set_faults(&arb->fault_flags, BRIDGE_ARB_FAULT_G0_TIMEOUT);
                out_action->reset_uart_rx_seq = true;
            }
        }
    }
}

void bridge_arbiter_tick(bridge_arbiter_t *arb,
                         uint32_t now_ms,
                         bool g0_alive,
                         bridge_arbiter_action_t *out_action)
{
    bridge_arbiter_update_g0_liveness(arb, g0_alive, out_action);

    if ((arb != NULL) && (out_action != NULL)) {

        if (arb->mode == BRIDGE_ARB_MODE_NORMAL) {
            uint32_t h7_age_ms = (uint32_t)(now_ms - arb->h7_last_hb_ms);
            uint32_t g4_age_ms = (uint32_t)(now_ms - arb->g4_last_hb_ms);

            if ((h7_age_ms >= BRIDGE_ARB_DUAL_STOP_TIMEOUT_MS) &&
                (g4_age_ms >= BRIDGE_ARB_DUAL_STOP_TIMEOUT_MS)) {
                arb->isolated_mask |= (ROVER_ISOLATED_H7_BIT | ROVER_ISOLATED_G4_BIT);
                bridge_arbiter_set_faults(&arb->fault_flags,
                                          BRIDGE_ARB_FAULT_H7_TIMEOUT | BRIDGE_ARB_FAULT_G4_TIMEOUT);
                bridge_arbiter_enter_stop(arb, BRIDGE_ARB_STOP_DUAL_TIMEOUT);
                out_action->trigger_estop = true;
                out_action->estop_reason = BRIDGE_ARB_STOP_DUAL_TIMEOUT;
            } else if (h7_age_ms >= BRIDGE_ARB_FAILOVER_TIMEOUT_MS) {
                arb->isolated_mask |= ROVER_ISOLATED_H7_BIT;
                bridge_arbiter_set_faults(&arb->fault_flags, BRIDGE_ARB_FAULT_H7_TIMEOUT);

                if (g4_age_ms < BRIDGE_ARB_DUAL_STOP_TIMEOUT_MS) {
                    arb->mode = BRIDGE_ARB_MODE_DEGRADED;
                    arb->active_master = ROVER_MASTER_G4;
                    arb->stats.mode_transitions++;
                    arb->stats.failover_h7_to_g4_count++;
                    out_action->entered_degraded = true;
                } else {
                    arb->isolated_mask |= ROVER_ISOLATED_G4_BIT;
                    bridge_arbiter_set_faults(&arb->fault_flags, BRIDGE_ARB_FAULT_G4_TIMEOUT);
                    bridge_arbiter_enter_stop(arb, BRIDGE_ARB_STOP_DUAL_TIMEOUT);
                    out_action->trigger_estop = true;
                    out_action->estop_reason = BRIDGE_ARB_STOP_DUAL_TIMEOUT;
                }
            } else if (g4_age_ms >= BRIDGE_ARB_FAILOVER_TIMEOUT_MS) {
                arb->isolated_mask |= ROVER_ISOLATED_G4_BIT;
                bridge_arbiter_set_faults(&arb->fault_flags, BRIDGE_ARB_FAULT_G4_TIMEOUT);
                arb->mode = BRIDGE_ARB_MODE_DEGRADED;
                arb->active_master = ROVER_MASTER_H7;
                arb->stats.mode_transitions++;
                arb->stats.g4_isolated_count++;
                out_action->entered_degraded = true;
            } else {
                /* Entrambe le board attive entro le soglie di watchdog. */
            }
        } else if (arb->mode == BRIDGE_ARB_MODE_DEGRADED) {
            if (arb->active_master == ROVER_MASTER_G4) {
                uint32_t g4_age_ms = (uint32_t)(now_ms - arb->g4_last_hb_ms);
                if (g4_age_ms >= BRIDGE_ARB_DUAL_STOP_TIMEOUT_MS) {
                    arb->isolated_mask |= ROVER_ISOLATED_G4_BIT;
                    bridge_arbiter_set_faults(&arb->fault_flags, BRIDGE_ARB_FAULT_G4_TIMEOUT);
                    bridge_arbiter_enter_stop(arb, BRIDGE_ARB_STOP_DUAL_TIMEOUT);
                    out_action->trigger_estop = true;
                    out_action->estop_reason = BRIDGE_ARB_STOP_DUAL_TIMEOUT;
                }
            } else if (arb->active_master == ROVER_MASTER_H7) {
                uint32_t h7_age_ms = (uint32_t)(now_ms - arb->h7_last_hb_ms);
                if (h7_age_ms >= BRIDGE_ARB_DUAL_STOP_TIMEOUT_MS) {
                    arb->isolated_mask |= ROVER_ISOLATED_H7_BIT;
                    bridge_arbiter_set_faults(&arb->fault_flags, BRIDGE_ARB_FAULT_H7_TIMEOUT);
                    bridge_arbiter_enter_stop(arb, BRIDGE_ARB_STOP_DUAL_TIMEOUT);
                    out_action->trigger_estop = true;
                    out_action->estop_reason = BRIDGE_ARB_STOP_DUAL_TIMEOUT;
                }
            } else {
                bridge_arbiter_enter_stop(arb, BRIDGE_ARB_STOP_BOTH_ISOLATED);
                out_action->trigger_estop = true;
                out_action->estop_reason = BRIDGE_ARB_STOP_BOTH_ISOLATED;
            }
        } else {
            /* In INIT o STOP il watchdog di failover non emette transizioni. */
        }
    }
}

void bridge_arbiter_force_stop(bridge_arbiter_t *arb,
                               bridge_arbiter_stop_reason_t reason)
{
    bridge_arbiter_enter_stop(arb, reason);
}

bool bridge_arbiter_request_recovery(bridge_arbiter_t *arb,
                                     bool rover_stopped,
                                     bool operator_cmd,
                                     uint32_t now_ms)
{
    bool accepted = false;

    if (arb != NULL) {
        bool in_recoverable_mode = ((arb->mode == BRIDGE_ARB_MODE_STOP) ||
                                    (arb->mode == BRIDGE_ARB_MODE_DEGRADED));
        bool h7_iso = bridge_arbiter_is_isolated(arb, ROVER_BOARD_H7);
        bool g4_iso = bridge_arbiter_is_isolated(arb, ROVER_BOARD_G4);
        bool one_alive = ((!h7_iso) || (!g4_iso));
        bool fatal_stop = ((arb->mode == BRIDGE_ARB_MODE_STOP) &&
                           bridge_arbiter_is_fatal_stop(arb->stop_reason));

        if (in_recoverable_mode && rover_stopped && operator_cmd &&
            one_alive && (!fatal_stop)) {
            if ((!h7_iso) && (!g4_iso)) {
                arb->mode = BRIDGE_ARB_MODE_NORMAL;
                arb->active_master = ROVER_MASTER_H7;
                arb->h7_last_hb_ms = now_ms;
                arb->g4_last_hb_ms = now_ms;
            } else if (!g4_iso) {
                arb->mode = BRIDGE_ARB_MODE_DEGRADED;
                arb->active_master = ROVER_MASTER_G4;
                arb->g4_last_hb_ms = now_ms;
            } else {
                arb->mode = BRIDGE_ARB_MODE_DEGRADED;
                arb->active_master = ROVER_MASTER_H7;
                arb->h7_last_hb_ms = now_ms;
            }

            arb->stop_reason = BRIDGE_ARB_STOP_NONE;
            bridge_arbiter_clear_faults(&arb->fault_flags,
                                        BRIDGE_ARB_FAULT_STOP_ACTIVE | BRIDGE_ARB_FAULT_CAN_ESTOP);
            arb->stats.mode_transitions++;
            accepted = true;
        } else {
            arb->stats.recovery_denied_count++;
        }
    }

    return accepted;
}

bool bridge_arbiter_build_status_frame(bridge_arbiter_t *arb,
                                       uint32_t can_err_total,
                                       uint32_t uart_err_total,
                                       bool can_bus_off,
                                       rover_can_frame_t *out_frame)
{
    bool ok = false;

    if ((arb != NULL) && (out_frame != NULL)) {
        struct rover_esp32_status_t msg = {0};
        uint16_t fault_flags = arb->fault_flags;
        int packed_len = -1;

        if (can_bus_off) {
            bridge_arbiter_set_faults(&fault_flags, BRIDGE_ARB_FAULT_CAN_BUS_OFF);
        }

        msg.active_master = (uint8_t)arb->active_master;
        msg.isolated_mask = arb->isolated_mask;
        msg.can_err_cnt = bridge_arbiter_sat_u8(can_err_total);
        msg.uart_err_cnt = bridge_arbiter_sat_u8(uart_err_total);
        msg.esp32_fault_flags = fault_flags;
        msg.seq = 0U;
        msg.crc = 0U;

        out_frame->id = (uint16_t)ROVER_ESP32_STATUS_FRAME_ID;
        out_frame->dlc = ROVER_CAN_DLC;
        packed_len = rover_esp32_status_pack(out_frame->data, &msg, ROVER_CAN_DLC);
        if (packed_len == (int)ROVER_CAN_DLC) {
            if (rover_msg_tx_finalize(out_frame->data, &arb->status_tx_seq) == ROVER_MSG_OK) {
                ok = true;
            }
        }
    }

    return ok;
}

bool bridge_arbiter_get_snapshot(const bridge_arbiter_t *arb,
                                 bridge_arbiter_snapshot_t *out_snap)
{
    bool ok = false;

    if ((arb != NULL) && (out_snap != NULL)) {
        out_snap->mode = arb->mode;
        out_snap->active_master = arb->active_master;
        out_snap->isolated_mask = arb->isolated_mask;
        out_snap->stop_reason = arb->stop_reason;
        out_snap->fault_flags = arb->fault_flags;
        out_snap->h7_last_hb_ms = arb->h7_last_hb_ms;
        out_snap->g4_last_hb_ms = arb->g4_last_hb_ms;
        out_snap->g0_alive = arb->g0_alive;
        out_snap->stats = arb->stats;
        ok = true;
    }

    return ok;
}

const char *bridge_arbiter_stop_reason_to_str(bridge_arbiter_stop_reason_t reason)
{
    const char *str = "UNKNOWN";

    switch (reason) {
        case BRIDGE_ARB_STOP_NONE:
            str = "NONE";
            break;
        case BRIDGE_ARB_STOP_CAN_ESTOP_H7:
            str = "CAN_ESTOP_H7";
            break;
        case BRIDGE_ARB_STOP_CAN_ESTOP_G4:
            str = "CAN_ESTOP_G4";
            break;
        case BRIDGE_ARB_STOP_DUAL_TIMEOUT:
            str = "DUAL_TIMEOUT";
            break;
        case BRIDGE_ARB_STOP_DEADLINE_MISS:
            str = "DEADLINE_MISS_3X";
            break;
        case BRIDGE_ARB_STOP_BOTH_ISOLATED:
            str = "BOTH_ISOLATED";
            break;
        case BRIDGE_ARB_STOP_EXTERNAL:
            str = "EXTERNAL";
            break;
        default:
            str = "UNKNOWN";
            break;
    }

    return str;
}
