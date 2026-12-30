/**
 * @file    g4_app_bridge.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Implementazione pura del ponte applicativo CAN/UART/sensori <-> g4_supervisor.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g4_app_bridge.h"

#include <stddef.h>
#include <string.h>

/** @brief Bit 0..8 di g4_supervisor_U.sensor_fault_mask (allineati a build_g4_supervisor.m). */
#define G4_SF_BIT_SONAR_FRONT   (0x0001U)
#define G4_SF_BIT_SONAR_LEFT    (0x0002U)
#define G4_SF_BIT_SONAR_RIGHT   (0x0004U)
#define G4_SF_BIT_TOF           (0x0008U)
#define G4_SF_BIT_IMU           (0x0010U)
#define G4_SF_BIT_ENC_LEFT      (0x0020U)
#define G4_SF_BIT_ENC_RIGHT     (0x0040U)
#define G4_SF_BIT_TEMP_SENSOR   (0x0080U)
#define G4_SF_BIT_MAG           (0x0100U)

/** @brief Fascia grezza ADC valida per il sensore temperatura interno STM32G474 (-40..+125 C ~ 726..1240 LSB a 3,3 V). */
#define G4_TEMP_HW_MIN_RAW      (600U)
#define G4_TEMP_HW_MAX_RAW      (1400U)

/** @brief Limiti DBC del campo temp_deci_c in 0x39 G4_SONAR_TEMP [-40.0..+125.0 C]. */
#define G4_DBC_TEMP_MIN_DECI_C  (-400)
#define G4_DBC_TEMP_MAX_DECI_C  (1250)

/** @brief Limite scala permille joystick [-1000..+1000]. */
#define G4_JOY_PERMILLE_LIMIT   (1000)

/** @brief Distanza di default sicura ToF se non ancora ricevuta in INIT [mm]. */
#define G4_TOF_DEFAULT_MM       (4000U)

/** @brief Indici slot periodici nel ciclo da 20 ms (0x39 per primo: unlock liveness H7). */
#define G4_TX_SLOT_SONAR_TEMP   (0U)
#define G4_TX_SLOT_CMD          (1U)
#define G4_TX_SLOT_SONAR_DIST   (2U)
#define G4_TX_SLOT_HEALTH       (3U)

/** @brief Causa di isolamento board H7 inviata in 0x19 ISOLATE_G4 (timeout heartbeat). */
#define G4_ISOLATE_REASON_HB    (1U)

/**
 * @brief Verifica freschezza di una misura timestampata con gestione sicura del wrap-around.
 */
static bool is_fresh(bool has_sample, uint32_t sample_ms, uint32_t now_ms, uint32_t timeout_ms)
{
    bool fresh = false;

    if (has_sample) {
        uint32_t elapsed = now_ms - sample_ms;
        if (elapsed <= timeout_ms) {
            fresh = true;
        }
    }

    return fresh;
}

/**
 * @brief Clampa un intero a 32 bit in [min_val..max_val] restituendo int16_t.
 */
static int16_t clamp_i32_to_i16(int32_t val, int32_t min_val, int32_t max_val)
{
    int32_t clamped = val;

    if (clamped < min_val) {
        clamped = min_val;
    } else if (clamped > max_val) {
        clamped = max_val;
    } else {
        /* valore gia nei limiti */
    }

    return (int16_t)clamped;
}

/**
 * @brief Decodifica un frame H7 (0x20, 0x30..0x33) nella cache del canale sorgente (CAN o UART).
 */
static void decode_h7_frame(g4_h7_rx_cache_t *cache,
                            const rover_can_frame_t *frame,
                            uint32_t now_ms)
{
    if ((cache != NULL) && (frame != NULL)) {
        switch (frame->id) {
            case ROVER_CMD_H7_FRAME_ID:
                if (rover_cmd_h7_unpack(&cache->cmd_h7, frame->data, ROVER_CAN_DLC) == 0) {
                    cache->cmd_h7_ms = now_ms;
                    cache->has_cmd_h7 = true;
                }
                break;

            case ROVER_H7_TOF_DIST_FRAME_ID:
                if (rover_h7_tof_dist_unpack(&cache->tof_dist, frame->data, ROVER_CAN_DLC) == 0) {
                    cache->tof_dist_ms = now_ms;
                    cache->has_tof_dist = true;
                }
                break;

            case ROVER_H7_ATTITUDE_TOF_FRAME_ID:
                if (rover_h7_attitude_tof_unpack(&cache->attitude_tof, frame->data, ROVER_CAN_DLC) == 0) {
                    cache->att_ms = now_ms;
                    cache->has_att = true;
                }
                break;

            case ROVER_H7_HEADING_IMU_FRAME_ID:
                if (rover_h7_heading_imu_unpack(&cache->heading_imu, frame->data, ROVER_CAN_DLC) == 0) {
                    cache->heading_ms = now_ms;
                    cache->has_heading = true;
                }
                break;

            case ROVER_H7_HEALTH_FRAME_ID:
                if (rover_h7_health_unpack(&cache->health, frame->data, ROVER_CAN_DLC) == 0) {
                    cache->health_ms = now_ms;
                    cache->has_health = true;
                }
                break;

            default:
                break;
        }
    }
}

/**
 * @brief Elabora frame di sicurezza a evento (0x10 ESTOP_H7, 0x12 ESTOP_ESP32, 0x18 ISOLATE_H7).
 */
static void decode_event_frame(g4_app_bridge_t *ctx, const rover_can_frame_t *frame)
{
    struct rover_isolate_h7_t iso_msg;

    if ((ctx != NULL) && (frame != NULL)) {
        switch (frame->id) {
            case ROVER_ESTOP_H7_FRAME_ID:
                ctx->remote_estop_h7 = true;
                break;

            case ROVER_ESTOP_ESP32_FRAME_ID:
                ctx->remote_estop_esp32 = true;
                break;

            case ROVER_ISOLATE_H7_FRAME_ID:
                if (rover_isolate_h7_unpack(&iso_msg, frame->data, ROVER_CAN_DLC) == 0) {
                    if (iso_msg.target_board == (uint8_t)ROVER_BOARD_G4) {
                        ctx->isolated_by_h7 = true;
                    }
                }
                break;

            default:
                break;
        }
    }
}

/**
 * @brief Costruisce il payload (Byte 0..5) di uno dei 6 frame TX emessi da G4.
 */
static bool pack_tx_frame(const g4_app_bridge_t *ctx,
                          uint16_t frame_id,
                          uint32_t now_ms,
                          rover_can_frame_t *out_frame)
{
    int pack_rc = -1;

    if ((ctx != NULL) && (out_frame != NULL)) {
        (void)memset(out_frame, 0, sizeof(*out_frame));
        out_frame->id = frame_id;
        out_frame->dlc = ROVER_CAN_DLC;

        switch (frame_id) {
            case ROVER_ESTOP_G4_FRAME_ID: {
                struct rover_estop_g4_t msg;
                (void)memset(&msg, 0, sizeof(msg));
                msg.reason = ctx->last_out.fault_code;
                msg.source_board = (uint8_t)ROVER_BOARD_G4;
                msg.fault_mask = ctx->env.fault_flags;
                pack_rc = rover_estop_g4_pack(out_frame->data, &msg, ROVER_CAN_DLC);
                break;
            }

            case ROVER_ISOLATE_G4_FRAME_ID: {
                struct rover_isolate_g4_t msg;
                (void)memset(&msg, 0, sizeof(msg));
                msg.target_board = (uint8_t)ROVER_BOARD_H7;
                msg.reason = G4_ISOLATE_REASON_HB;
                msg.fault_code = (uint16_t)ctx->last_out.fault_code;
                pack_rc = rover_isolate_g4_pack(out_frame->data, &msg, ROVER_CAN_DLC);
                break;
            }

            case ROVER_CMD_G4_FRAME_ID: {
                struct rover_cmd_g4_t msg;
                (void)memset(&msg, 0, sizeof(msg));
                msg.v_cmd_mms = ctx->last_out.v_cmd_mms;
                msg.omega_cmd_mrads = ctx->last_out.w_cmd_mrads;
                msg.brake_mode = ctx->last_out.brake_mode;
                msg.op_mode = ctx->last_out.op_mode;
                msg.fsm_state = ctx->last_out.fsm_state;
                pack_rc = rover_cmd_g4_pack(out_frame->data, &msg, ROVER_CAN_DLC);
                break;
            }

            case ROVER_G4_SONAR_DIST_FRAME_ID: {
                struct rover_g4_sonar_dist_t msg;
                (void)memset(&msg, 0, sizeof(msg));
                msg.sonar_front_mm = g4_sonar_sched_get_can_mm(&ctx->sonar, G4_SONAR_ID_FRONT);
                msg.sonar_left_mm = g4_sonar_sched_get_can_mm(&ctx->sonar, G4_SONAR_ID_LEFT);
                msg.sonar_right_mm = g4_sonar_sched_get_can_mm(&ctx->sonar, G4_SONAR_ID_RIGHT);
                pack_rc = rover_g4_sonar_dist_pack(out_frame->data, &msg, ROVER_CAN_DLC);
                break;
            }

            case ROVER_G4_SONAR_TEMP_FRAME_ID: {
                struct rover_g4_sonar_temp_t msg;
                (void)memset(&msg, 0, sizeof(msg));
                /* TODO: popolare da uscita dedicata quando esposta da g4_supervisor */
                msg.moving_obs_state = 0U;
                msg.sudden_obs_flags = ctx->sonar.sudden_obs_flags;
                msg.sonar_health = ctx->sonar.sonar_health;
                msg.sonar_age_ms = g4_sonar_sched_front_age_ms(&ctx->sonar, now_ms);
                msg.temp_deci_c = clamp_i32_to_i16((int32_t)ctx->env.temp_deci_c,
                                                   G4_DBC_TEMP_MIN_DECI_C,
                                                   G4_DBC_TEMP_MAX_DECI_C);
                pack_rc = rover_g4_sonar_temp_pack(out_frame->data, &msg, ROVER_CAN_DLC);
                break;
            }

            case ROVER_G4_HEALTH_FRAME_ID: {
                struct rover_g4_health_t msg;
                (void)memset(&msg, 0, sizeof(msg));
                msg.batt_mv = ctx->env.batt_mv;
                msg.batt_pct = ctx->env.batt_pct;
                msg.temp_alarm = (uint8_t)ctx->env.temp_alarm;
                msg.fault_flags = ctx->env.fault_flags;
                pack_rc = rover_g4_health_pack(out_frame->data, &msg, ROVER_CAN_DLC);
                break;
            }

            default:
                pack_rc = -1;
                break;
        }
    }

    return (pack_rc == (int)ROVER_CAN_DLC);
}

/**
 * @brief Mappa l'indice di slot periodico [0..3] nel corrispondente ID CAN G4.
 */
static uint16_t periodic_slot_to_id(uint8_t slot)
{
    uint16_t id = ROVER_G4_SONAR_TEMP_FRAME_ID;

    switch (slot) {
        case G4_TX_SLOT_SONAR_TEMP:
            id = ROVER_G4_SONAR_TEMP_FRAME_ID;
            break;
        case G4_TX_SLOT_CMD:
            id = ROVER_CMD_G4_FRAME_ID;
            break;
        case G4_TX_SLOT_SONAR_DIST:
            id = ROVER_G4_SONAR_DIST_FRAME_ID;
            break;
        case G4_TX_SLOT_HEALTH:
        default:
            id = ROVER_G4_HEALTH_FRAME_ID;
            break;
    }

    return id;
}

void g4_app_bridge_init(g4_app_bridge_t *ctx,
                        g4_can_mode_t can_mode,
                        g4_uart_mode_t uart_mode)
{
    if (ctx != NULL) {
        (void)memset(ctx, 0, sizeof(*ctx));
        g4_can_link_init(&ctx->can_link, can_mode);
        g4_uart_link_init(&ctx->uart_link, uart_mode);
        g4_sonar_sched_init(&ctx->sonar);
        g4_env_monitor_init(&ctx->env);
        g4_mode_init(&ctx->mode);
    }
}

void g4_app_bridge_set_selftest_ok(g4_app_bridge_t *ctx, bool selftest_ok)
{
    if (ctx != NULL) {
        ctx->selftest_ok = selftest_ok;
    }
}

void g4_app_bridge_set_local_estop(g4_app_bridge_t *ctx, bool estop_hw)
{
    if (ctx != NULL) {
        ctx->local_estop_hw = estop_hw;
    }
}

void g4_app_bridge_notify_deadline_fault(g4_app_bridge_t *ctx)
{
    if (ctx != NULL) {
        g4_mode_enter_stop(&ctx->mode, G4_STOP_DEADLINE_MISS);
        ctx->pending_estop_tx = false;
        ctx->pending_isolate_h7_tx = false;
    }
}

g4_can_rx_status_t g4_app_bridge_on_can_rx(g4_app_bridge_t *ctx,
                                           const rover_can_frame_t *frame,
                                           uint32_t now_ms)
{
    g4_can_rx_status_t st = G4_CAN_RX_ERR_NULL;

    if ((ctx != NULL) && (frame != NULL)) {
        st = g4_can_link_process_rx(&ctx->can_link, frame, now_ms);
        if (st == G4_CAN_RX_OK) {
            switch (frame->id) {
                case ROVER_ESTOP_H7_FRAME_ID:
                case ROVER_ESTOP_ESP32_FRAME_ID:
                case ROVER_ISOLATE_H7_FRAME_ID:
                    decode_event_frame(ctx, frame);
                    break;

                case ROVER_CMD_H7_FRAME_ID:
                case ROVER_H7_TOF_DIST_FRAME_ID:
                case ROVER_H7_ATTITUDE_TOF_FRAME_ID:
                case ROVER_H7_HEADING_IMU_FRAME_ID:
                case ROVER_H7_HEALTH_FRAME_ID:
                    decode_h7_frame(&ctx->h7_can, frame, now_ms);
                    break;

                case ROVER_ESP32_JOYSTICK_FRAME_ID:
                    if (rover_esp32_joystick_unpack(&ctx->joy_rx, frame->data, ROVER_CAN_DLC) == 0) {
                        ctx->joy_rx_ms = now_ms;
                        ctx->has_joy_rx = true;
                    }
                    break;

                case ROVER_G0_WHEEL_STATE_FRAME_ID:
                    if (rover_g0_wheel_state_unpack(&ctx->g0_wheel_rx, frame->data, ROVER_CAN_DLC) == 0) {
                        ctx->g0_wheel_rx_ms = now_ms;
                        ctx->has_g0_wheel_rx = true;
                    }
                    break;

                case ROVER_ESP32_STATUS_FRAME_ID:
                    if (rover_esp32_status_unpack(&ctx->esp32_status_rx, frame->data, ROVER_CAN_DLC) == 0) {
                        ctx->esp32_status_rx_ms = now_ms;
                        ctx->has_esp32_status = true;
                    }
                    break;

                default:
                    break;
            }
        }
    }

    return st;
}

g4_uart_rx_status_t g4_app_bridge_on_uart_byte(g4_app_bridge_t *ctx,
                                               uint8_t byte,
                                               uint32_t now_ms)
{
    rover_can_frame_t frame;
    g4_uart_rx_status_t st = G4_UART_RX_PENDING;

    if (ctx != NULL) {
        (void)memset(&frame, 0, sizeof(frame));
        st = g4_uart_link_feed_byte(&ctx->uart_link, byte, now_ms, &frame);
        if (st == G4_UART_RX_FRAME_OK) {
            switch (frame.id) {
                case ROVER_ESTOP_H7_FRAME_ID:
                case ROVER_ISOLATE_H7_FRAME_ID:
                    decode_event_frame(ctx, &frame);
                    break;

                case ROVER_CMD_H7_FRAME_ID:
                case ROVER_H7_TOF_DIST_FRAME_ID:
                case ROVER_H7_ATTITUDE_TOF_FRAME_ID:
                case ROVER_H7_HEADING_IMU_FRAME_ID:
                case ROVER_H7_HEALTH_FRAME_ID:
                    decode_h7_frame(&ctx->h7_uart, &frame, now_ms);
                    break;

                default:
                    break;
            }
        }
    }

    return st;
}

bool g4_app_bridge_on_uart_frame(g4_app_bridge_t *ctx,
                                 const rover_can_frame_t *frame,
                                 uint32_t now_ms)
{
    bool accepted = false;

    if ((ctx != NULL) && (frame != NULL)) {
        if ((frame->dlc == ROVER_CAN_DLC) &&
            g4_uart_link_is_rx_allowed(ctx->uart_link.mode, frame->id)) {
            switch (frame->id) {
                case ROVER_ESTOP_H7_FRAME_ID:
                case ROVER_ISOLATE_H7_FRAME_ID:
                    decode_event_frame(ctx, frame);
                    accepted = true;
                    break;

                case ROVER_H7_TOF_DIST_FRAME_ID:
                case ROVER_H7_ATTITUDE_TOF_FRAME_ID:
                case ROVER_H7_HEADING_IMU_FRAME_ID:
                case ROVER_H7_HEALTH_FRAME_ID:
                    ctx->uart_link.stats.rx_h7_sensor_ok++;
                    decode_h7_frame(&ctx->h7_uart, frame, now_ms);
                    accepted = true;
                    break;

                case ROVER_CMD_H7_FRAME_ID:
                    decode_h7_frame(&ctx->h7_uart, frame, now_ms);
                    accepted = true;
                    break;

                default:
                    break;
            }

            if (accepted) {
                ctx->uart_link.stats.rx_frames_ok++;
                ctx->uart_link.stats.last_rx_ok_ms = now_ms;
                ctx->uart_link.stats.has_rx_ok = true;
            }
        }
    }

    return accepted;
}

void g4_app_bridge_record_sonar(g4_app_bridge_t *ctx,
                                g4_sonar_id_t id,
                                g4_sonar_read_status_t status,
                                uint16_t dist_mm,
                                bool is_rotating,
                                uint32_t now_ms)
{
    if (ctx != NULL) {
        g4_sonar_sched_record_status(&ctx->sonar, id, status, dist_mm, is_rotating, now_ms);
    }
}

void g4_app_bridge_update_env(g4_app_bridge_t *ctx,
                              uint16_t joy_x_raw,
                              uint16_t joy_y_raw,
                              uint16_t temp_raw,
                              uint16_t batt_raw,
                              uint32_t dt_ms)
{
    if (ctx != NULL) {
        g4_env_monitor_update(&ctx->env, joy_x_raw, joy_y_raw, temp_raw, batt_raw, dt_ms);
        /* Solo guasto HW ADC fuori banda fisica, non le soglie termiche 45/55 C gia gestite dal supervisore */
        ctx->temp_sensor_hw_fault = ((temp_raw < G4_TEMP_HW_MIN_RAW) ||
                                     (temp_raw > G4_TEMP_HW_MAX_RAW));
    }
}

bool g4_app_bridge_is_h7_alive(const g4_app_bridge_t *ctx, uint32_t now_ms)
{
    bool alive = false;

    if (ctx != NULL) {
        bool can_ok = g4_can_link_is_board_alive(&ctx->can_link,
                                                 ROVER_BOARD_H7,
                                                 now_ms,
                                                 ROVER_TIMEOUT_BOARD_MS);
        bool uart_ok = g4_uart_link_is_h7_alive(&ctx->uart_link,
                                                now_ms,
                                                ROVER_TIMEOUT_BOARD_MS);
        alive = (can_ok || uart_ok);
    }

    return alive;
}

bool g4_app_bridge_is_esp32_alive(const g4_app_bridge_t *ctx, uint32_t now_ms)
{
    bool alive = false;

    if (ctx != NULL) {
        alive = g4_can_link_is_board_alive(&ctx->can_link,
                                           ROVER_BOARD_ESP32,
                                           now_ms,
                                           ROVER_TIMEOUT_BOARD_MS);
    }

    return alive;
}

bool g4_app_bridge_is_isolated_by_h7(const g4_app_bridge_t *ctx)
{
    bool iso = false;

    if (ctx != NULL) {
        iso = ctx->isolated_by_h7;
    }

    return iso;
}

bool g4_app_bridge_build_supervisor_in(g4_app_bridge_t *ctx,
                                       uint32_t now_ms,
                                       ExtU_g4_supervisor_T *out_u)
{
    bool ok = false;

    if ((ctx != NULL) && (out_u != NULL)) {
        bool h7_alive = g4_app_bridge_is_h7_alive(ctx, now_ms);
        bool esp32_alive = g4_app_bridge_is_esp32_alive(ctx, now_ms);
        bool h7_iso = ctx->mode.h7_isolated || (ctx->has_sup_out && (ctx->last_out.h7_isolated != 0U));
        bool joy_fresh = is_fresh(ctx->has_joy_rx, ctx->joy_rx_ms, now_ms, ROVER_TIMEOUT_BOARD_MS);
        bool g0_fresh = is_fresh(ctx->has_g0_wheel_rx, ctx->g0_wheel_rx_ms, now_ms, ROVER_TIMEOUT_G0_ALIVE_MS);
        bool g0_alive = is_fresh(ctx->has_g0_wheel_rx,
                                 ctx->g0_wheel_rx_ms,
                                 now_ms,
                                 ((uint32_t)ROVER_PERIOD_SUPERVISOR_MS + (uint32_t)5U));
        uint16_t sf_mask = 0U;
        g4_link_source_t src_tof;
        g4_link_source_t src_att;
        g4_link_source_t src_health;
        g4_link_source_t src_cmd;
        uint8_t tof_flags = 0U;
        uint8_t imu_status = 0U;
        uint16_t h7_fault_flags = 0U;

        (void)memset(out_u, 0, sizeof(*out_u));

        out_u->selftest_ok = ctx->selftest_ok ? 1U : 0U;
        out_u->estop_hw = (ctx->local_estop_hw || ctx->remote_estop_h7 || ctx->remote_estop_esp32) ? 1U : 0U;
        out_u->esp32_alive = esp32_alive ? 1U : 0U;
        out_u->h7_alive = h7_alive ? 1U : 0U;
        out_u->g0_alive = g0_alive ? 1U : 0U;

        /* Joystick da ESP32 (0x3A): joy_w_permille (+SX) -> joy_x (+DX) richiede inversione di segno */
        if (joy_fresh) {
            int32_t neg_w = -((int32_t)ctx->joy_rx.joy_w_permille);
            out_u->joy_y = clamp_i32_to_i16((int32_t)ctx->joy_rx.joy_v_permille,
                                            -G4_JOY_PERMILLE_LIMIT,
                                            G4_JOY_PERMILLE_LIMIT);
            out_u->joy_x = clamp_i32_to_i16(neg_w,
                                            -G4_JOY_PERMILLE_LIMIT,
                                            G4_JOY_PERMILLE_LIMIT);
            out_u->joy_buttons = ctx->joy_rx.buttons_state;
            out_u->joy_health = ctx->joy_rx.joy_health;
        } else {
            out_u->joy_x = 0;
            out_u->joy_y = 0;
            out_u->joy_buttons = 0U;
            out_u->joy_health = (uint8_t)ROVER_JOY_HEALTH_DISCONNECTED;
        }

        /* Sonar locali G4 */
        out_u->sonar_front_mm = g4_sonar_sched_get_can_mm(&ctx->sonar, G4_SONAR_ID_FRONT);
        out_u->sonar_left_mm = g4_sonar_sched_get_can_mm(&ctx->sonar, G4_SONAR_ID_LEFT);
        out_u->sonar_right_mm = g4_sonar_sched_get_can_mm(&ctx->sonar, G4_SONAR_ID_RIGHT);
        out_u->sonar_valid_mask = (uint8_t)(ctx->sonar.sonar_health & 0x07U);

        if ((ctx->sonar.sonar_health & G4_SONAR_HEALTH_FRONT_BIT) == 0U) {
            sf_mask |= G4_SF_BIT_SONAR_FRONT;
        }
        if ((ctx->sonar.sonar_health & G4_SONAR_HEALTH_LEFT_BIT) == 0U) {
            sf_mask |= G4_SF_BIT_SONAR_LEFT;
        }
        if ((ctx->sonar.sonar_health & G4_SONAR_HEALTH_RIGHT_BIT) == 0U) {
            sf_mask |= G4_SF_BIT_SONAR_RIGHT;
        }

        /* ToF distanze da H7 (0x30): CAN primario con fallback UART */
        src_tof = g4_uart_link_select_source(
            &ctx->uart_link,
            is_fresh(ctx->h7_can.has_tof_dist, ctx->h7_can.tof_dist_ms, now_ms, ROVER_TIMEOUT_BOARD_MS),
            is_fresh(ctx->h7_uart.has_tof_dist, ctx->h7_uart.tof_dist_ms, now_ms, ROVER_TIMEOUT_BOARD_MS));
        if (src_tof == G4_LINK_SRC_CAN_PRIMARY) {
            out_u->tof_min_mm = ctx->h7_can.tof_dist.tof_front_mm;
        } else if (src_tof == G4_LINK_SRC_UART_BACKUP) {
            out_u->tof_min_mm = ctx->h7_uart.tof_dist.tof_front_mm;
        } else {
            out_u->tof_min_mm = G4_TOF_DEFAULT_MM;
        }

        /* Assetto e flag ToF da H7 (0x31): CAN primario con fallback UART */
        src_att = g4_uart_link_select_source(
            &ctx->uart_link,
            is_fresh(ctx->h7_can.has_att, ctx->h7_can.att_ms, now_ms, ROVER_TIMEOUT_BOARD_MS),
            is_fresh(ctx->h7_uart.has_att, ctx->h7_uart.att_ms, now_ms, ROVER_TIMEOUT_BOARD_MS));
        if (src_att == G4_LINK_SRC_CAN_PRIMARY) {
            out_u->pitch_cdeg = ctx->h7_can.attitude_tof.pitch_cdeg;
            tof_flags = ctx->h7_can.attitude_tof.tof_flags;
            imu_status = ctx->h7_can.attitude_tof.imu_status;
        } else if (src_att == G4_LINK_SRC_UART_BACKUP) {
            out_u->pitch_cdeg = ctx->h7_uart.attitude_tof.pitch_cdeg;
            tof_flags = ctx->h7_uart.attitude_tof.tof_flags;
            imu_status = ctx->h7_uart.attitude_tof.imu_status;
        } else {
            out_u->pitch_cdeg = 0;
            tof_flags = 0U;
            imu_status = 0U;
        }
        out_u->tof_flags = tof_flags;

        /* Salute e guasti sensori H7 (0x33 H7_HEALTH): CAN primario con fallback UART */
        src_health = g4_uart_link_select_source(
            &ctx->uart_link,
            is_fresh(ctx->h7_can.has_health, ctx->h7_can.health_ms, now_ms, ROVER_TIMEOUT_BOARD_MS),
            is_fresh(ctx->h7_uart.has_health, ctx->h7_uart.health_ms, now_ms, ROVER_TIMEOUT_BOARD_MS));
        if (src_health == G4_LINK_SRC_CAN_PRIMARY) {
            h7_fault_flags = ctx->h7_can.health.fault_flags;
        } else if (src_health == G4_LINK_SRC_UART_BACKUP) {
            h7_fault_flags = ctx->h7_uart.health.fault_flags;
        } else {
            h7_fault_flags = 0U;
        }

        /* Sensori residenti su H7: NON marcati in sensor_fault_mask quando H7 e isolata */
        if (!h7_iso) {
            if (src_att != G4_LINK_SRC_NONE) {
                if ((tof_flags & G4_TOF_FLAG_SENSOR_FAULT_BIT) != 0U) {
                    sf_mask |= G4_SF_BIT_TOF;
                }
                if (imu_status != 0U) {
                    sf_mask |= G4_SF_BIT_IMU;
                }
            }
            if ((src_health != G4_LINK_SRC_NONE) &&
                ((h7_fault_flags & ROVER_H7_FAULT_MAG) != 0U)) {
                sf_mask |= G4_SF_BIT_MAG;
            }
        }

        /* Stato ruote e guasti G0 inoltrati da ESP32 (0x40) */
        if (g0_fresh) {
            out_u->v_left_mms = ctx->g0_wheel_rx.v_left_mms;
            out_u->v_right_mms = ctx->g0_wheel_rx.v_right_mms;
            out_u->g0_fault_flags = ctx->g0_wheel_rx.g0_fault_flags;
            if ((ctx->g0_wheel_rx.g0_fault_flags & ROVER_G0_FAULT_ENC_LEFT) != 0U) {
                sf_mask |= G4_SF_BIT_ENC_LEFT;
            }
            if ((ctx->g0_wheel_rx.g0_fault_flags & ROVER_G0_FAULT_ENC_RIGHT) != 0U) {
                sf_mask |= G4_SF_BIT_ENC_RIGHT;
            }
            if ((ctx->g0_wheel_rx.g0_fault_flags & ROVER_G0_FAULT_IMU) != 0U) {
                sf_mask |= G4_SF_BIT_IMU;
            }
        } else {
            out_u->v_left_mms = 0;
            out_u->v_right_mms = 0;
            out_u->g0_fault_flags = 0U;
        }

        /* Ambiente locale G4 (batteria + temperatura MCU; bit 7 solo per guasto HW ADC temp) */
        if (ctx->temp_sensor_hw_fault) {
            sf_mask |= G4_SF_BIT_TEMP_SENSOR;
        }
        out_u->batt_pct = ctx->env.batt_pct;
        out_u->temp_deci_c = ctx->env.temp_deci_c;
        out_u->sensor_fault_mask = sf_mask;

        /* Comando H7 per monitor consenso (0x20): CAN primario con fallback UART */
        src_cmd = g4_uart_link_select_source(
            &ctx->uart_link,
            is_fresh(ctx->h7_can.has_cmd_h7, ctx->h7_can.cmd_h7_ms, now_ms, ROVER_TIMEOUT_BOARD_MS),
            is_fresh(ctx->h7_uart.has_cmd_h7, ctx->h7_uart.cmd_h7_ms, now_ms, ROVER_TIMEOUT_BOARD_MS));
        if (src_cmd == G4_LINK_SRC_CAN_PRIMARY) {
            out_u->h7_cmd_v_mms = ctx->h7_can.cmd_h7.v_cmd_mms;
            out_u->h7_cmd_w_mrads = ctx->h7_can.cmd_h7.omega_cmd_mrads;
            out_u->h7_mode = ctx->h7_can.cmd_h7.fsm_state;
        } else if (src_cmd == G4_LINK_SRC_UART_BACKUP) {
            out_u->h7_cmd_v_mms = ctx->h7_uart.cmd_h7.v_cmd_mms;
            out_u->h7_cmd_w_mrads = ctx->h7_uart.cmd_h7.omega_cmd_mrads;
            out_u->h7_mode = ctx->h7_uart.cmd_h7.fsm_state;
        } else {
            out_u->h7_cmd_v_mms = 0;
            out_u->h7_cmd_w_mrads = 0;
            out_u->h7_mode = 0U;
        }

        ok = true;
    }

    return ok;
}

bool g4_app_bridge_apply_supervisor_out(g4_app_bridge_t *ctx,
                                        const ExtY_g4_supervisor_T *out)
{
    bool ok = false;

    if ((ctx != NULL) && (out != NULL)) {
        ctx->last_out = *out;
        ctx->has_sup_out = true;

        /* Sincronizza g4_mode_state_t (senza mai revocare fail-silent da deadline miss) */
        if (!ctx->mode.tx_inhibited) {
            if ((out->estop_req != 0U) || (out->op_mode == (uint8_t)ROVER_MODE_STOP)) {
                g4_stop_reason_t reason = G4_STOP_FAULT_CRITICAL;
                bool remote_only = (ctx->remote_estop_h7 || ctx->remote_estop_esp32) &&
                                   (!ctx->local_estop_hw);
                if (ctx->local_estop_hw) {
                    reason = G4_STOP_BTN_ESTOP;
                } else if (ctx->remote_estop_h7 || ctx->remote_estop_esp32) {
                    reason = G4_STOP_CAN_ESTOP;
                } else {
                    /* guasto grave locale/classificatore */
                }
                g4_mode_enter_stop(&ctx->mode, reason);
                /* Evita eco 0x11 ESTOP_G4 sul bus se lo stop e stato originato da H7 o ESP32 */
                if ((!ctx->estop_tx_sent) && (!remote_only)) {
                    ctx->pending_estop_tx = true;
                }
            } else if (out->op_mode == (uint8_t)ROVER_MODE_DEGRADED_L2) {
                (void)g4_mode_sync_supervisor(&ctx->mode,
                                              ROVER_MODE_DEGRADED_L2,
                                              (out->h7_isolated != 0U));
            } else if (out->op_mode == (uint8_t)ROVER_MODE_DEGRADED_L1) {
                (void)g4_mode_sync_supervisor(&ctx->mode,
                                              ROVER_MODE_DEGRADED_L1,
                                              (out->h7_isolated != 0U));
            } else if (out->op_mode == (uint8_t)ROVER_MODE_NORMAL) {
                (void)g4_mode_sync_supervisor(&ctx->mode,
                                              ROVER_MODE_NORMAL,
                                              (out->h7_isolated != 0U));
            } else {
                /* INIT */
            }

            if ((out->h7_isolated != 0U) && (!ctx->isolate_h7_tx_sent)) {
                ctx->pending_isolate_h7_tx = true;
            }
        }

        ok = true;
    }

    return ok;
}

bool g4_app_bridge_next_tx(g4_app_bridge_t *ctx,
                           uint32_t now_ms,
                           rover_can_frame_t *out_can,
                           uint8_t out_uart[ROVER_UART_FRAME_LEN])
{
    bool sent = false;

    if ((ctx != NULL) && (out_can != NULL) && (!ctx->mode.tx_inhibited)) {
        uint16_t chosen_id = 0U;
        bool has_candidate = false;
        bool is_estop_ev = false;
        bool is_isolate_ev = false;
        bool is_periodic = false;
        rover_can_frame_t candidate;

        /* Gestione inizio/riavvio ciclo periodico da 20 ms */
        if (!ctx->tx_cycle_started) {
            ctx->tx_cycle_started = true;
            ctx->tx_cycle_start_ms = now_ms;
            ctx->tx_cycle_slot = 0U;
        } else if ((ctx->tx_cycle_slot >= G4_BRIDGE_PERIODIC_SLOTS) &&
                   ((uint32_t)(now_ms - ctx->tx_cycle_start_ms) >= ROVER_PERIOD_SUPERVISOR_MS)) {
            ctx->tx_cycle_start_ms = now_ms;
            ctx->tx_cycle_slot = 0U;
        } else {
            /* ciclo corrente ancora in corso o attesa prossima finestra da 20 ms */
        }

        /* Selezione priorita: 1) ESTOP_G4 (bypass pacing), 2) ISOLATE_G4, 3) slot periodici */
        if (ctx->pending_estop_tx) {
            chosen_id = ROVER_ESTOP_G4_FRAME_ID;
            is_estop_ev = true;
            has_candidate = true;
        } else if (ctx->pending_isolate_h7_tx) {
            chosen_id = ROVER_ISOLATE_G4_FRAME_ID;
            is_isolate_ev = true;
            has_candidate = true;
        } else if (ctx->tx_cycle_slot < G4_BRIDGE_PERIODIC_SLOTS) {
            chosen_id = periodic_slot_to_id(ctx->tx_cycle_slot);
            is_periodic = true;
            has_candidate = true;
        } else {
            has_candidate = false;
        }

        if (has_candidate && pack_tx_frame(ctx, chosen_id, now_ms, &candidate)) {
            g4_can_tx_status_t tx_st = g4_can_link_prepare_tx(&ctx->can_link, &candidate, now_ms);
            if ((tx_st == G4_CAN_TX_OK) && g4_can_link_stamp_tx(&ctx->can_link, &candidate)) {
                g4_can_link_record_tx(&ctx->can_link, now_ms);

                if (is_estop_ev) {
                    ctx->pending_estop_tx = false;
                    ctx->estop_tx_sent = true;
                } else if (is_isolate_ev) {
                    ctx->pending_isolate_h7_tx = false;
                    ctx->isolate_h7_tx_sent = true;
                } else if (is_periodic) {
                    ctx->tx_cycle_slot++;
                } else {
                    /* non raggiungibile */
                }

                *out_can = candidate;
                if (out_uart != NULL) {
                    (void)g4_uart_link_encode_tx(&ctx->uart_link, &candidate, out_uart);
                }
                sent = true;
            }
        }
    }

    return sent;
}
