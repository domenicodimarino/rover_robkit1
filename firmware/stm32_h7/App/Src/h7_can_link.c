/**
 * @file    h7_can_link.c
 * @author  Edmondo (P1 - STM32H7)
 * @brief   Protocollo CAN della H7: dai messaggi del bus agli ingressi del modello e viceversa.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "h7_can_link.h"

#include <stddef.h>
#include <string.h>

#include "rover.h"

/* Posizione di ogni messaggio ricevuto in ctx->rx (stesso ordine di s_rx_table). */
#define RX_SONAR_DIST   (0U)
#define RX_SONAR_TEMP   (1U)
#define RX_JOYSTICK     (2U)
#define RX_WHEEL        (3U)
#define RX_ESP_STATUS   (4U)
#define RX_NONE         (0xFFU)

/* Posizione dei contatori di sequenza TX: 0..4 periodici, poi gli eventi. */
#define TX_SEQ_ESTOP    (5U)
#define TX_SEQ_ISOLATE  (6U)

#define TX_ALL_PENDING  (0x1FU)
#define SONAR_ALL_OK    (0x07U)
#define DECI_PER_UNIT   (10.0F)
#define TOF_MAX_MM      (4000U) /* Massimo ammesso da rover.dbc per 0x30. */

#define G0_DRIVER_MASK  (ROVER_G0_FAULT_DRV_LEFT | ROVER_G0_FAULT_DRV_RIGHT | ROVER_G0_FAULT_RAIL_6V)
#define G0_STALL_MASK   (ROVER_G0_FAULT_STALL_LEFT | ROVER_G0_FAULT_STALL_RIGHT)
#define G0_ENC_MASK     (ROVER_G0_FAULT_ENC_LEFT | ROVER_G0_FAULT_ENC_RIGHT)

/* Un messaggio ascoltato: chi lo manda e se e' un evento solo da registrare. */
typedef struct {
    uint16_t         id;
    rover_board_id_t from;
    bool             event;
} rx_entry_t;

static const rx_entry_t s_rx_table[H7_CAN_RX_COUNT] = {
    { (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID,  ROVER_BOARD_G4,    false },
    { (uint16_t)ROVER_G4_SONAR_TEMP_FRAME_ID,  ROVER_BOARD_G4,    false },
    { (uint16_t)ROVER_ESP32_JOYSTICK_FRAME_ID, ROVER_BOARD_ESP32, false },
    { (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID, ROVER_BOARD_ESP32, false },
    { (uint16_t)ROVER_ESP32_STATUS_FRAME_ID,   ROVER_BOARD_ESP32, false },
    { (uint16_t)ROVER_G4_HEALTH_FRAME_ID,      ROVER_BOARD_G4,    false },
    { (uint16_t)ROVER_CMD_G4_FRAME_ID,         ROVER_BOARD_G4,    false },
    { (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID,    ROVER_BOARD_ESP32, false },
    { (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID,    ROVER_BOARD_ESP32, false },
    { (uint16_t)ROVER_ESTOP_G4_FRAME_ID,       ROVER_BOARD_G4,    true  },
    { (uint16_t)ROVER_ISOLATE_G4_FRAME_ID,     ROVER_BOARD_G4,    true  },
    { (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID,    ROVER_BOARD_ESP32, true  }
};

/* Ordine di invio nel ciclo: uno ogni ROVER_CAN_PACING_MS, il comando per primo. */
static const uint16_t s_tx_periodic[H7_CAN_TX_PERIODIC_COUNT] = {
    (uint16_t)ROVER_CMD_H7_FRAME_ID,
    (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID,
    (uint16_t)ROVER_H7_ATTITUDE_TOF_FRAME_ID,
    (uint16_t)ROVER_H7_HEADING_IMU_FRAME_ID,
    (uint16_t)ROVER_H7_HEALTH_FRAME_ID
};

static uint32_t elapsed_ms(uint32_t now_ms, uint32_t since_ms)
{
    uint32_t age = (uint32_t)(now_ms - since_ms);

    return (age < 0x80000000U) ? age : 0U;
}

/* Differenza con segno: resta giusta anche quando il contatore dei ms ricomincia da zero. */
static bool time_reached(uint32_t now_ms, uint32_t target_ms)
{
    return (uint32_t)(now_ms - target_ms) < 0x80000000U;
}

static uint8_t rx_find(uint16_t id)
{
    uint8_t found = RX_NONE;

    for (uint8_t i = 0U; i < H7_CAN_RX_COUNT; i++) {
        if (s_rx_table[i].id == id) {
            found = i;
        }
    }

    return found;
}

/* Dato ricevuto almeno una volta e non piu' vecchio di max_ms. */
static bool rx_fresh(const h7_can_link_t *ctx, uint8_t idx, uint32_t now_ms, uint32_t max_ms)
{
    return ctx->rx[idx].seen && (elapsed_ms(now_ms, ctx->rx[idx].last_ms) < max_ms);
}

static int16_t clamp_i16(int16_t value, int16_t limit)
{
    int16_t result = value;

    if (value > limit) {
        result = limit;
    } else if (value < (int16_t)(-limit)) {
        result = (int16_t)(-limit);
    } else {
        /* Valore gia' nei limiti. */
    }

    return result;
}

static uint16_t clamp_u16(uint16_t value, uint16_t limit)
{
    return (value > limit) ? limit : value;
}

void h7_can_link_init(h7_can_link_t *ctx, uint32_t now_ms)
{
    if (ctx != NULL) {
        (void)memset(ctx, 0, sizeof(*ctx));
        ctx->start_ms = now_ms;
        for (uint8_t i = 0U; i < H7_CAN_RX_COUNT; i++) {
            rover_seq_rx_init(&ctx->rx[i].seq);
        }
    }
}

h7_can_rx_status_t h7_can_link_on_rx(h7_can_link_t *ctx,
                                     const rover_can_frame_t *frame,
                                     uint32_t now_ms)
{
    h7_can_rx_status_t status = H7_CAN_RX_ERR_ARG;

    if ((ctx != NULL) && (frame != NULL)) {
        uint8_t idx = rx_find(frame->id);

        if (idx >= H7_CAN_RX_COUNT) {
            ctx->stats.rx_ignored++;
            status = H7_CAN_RX_IGNORED;
        } else if (frame->dlc != ROVER_CAN_DLC) {
            ctx->stats.rx_err_len++;
            status = H7_CAN_RX_ERR_LEN;
        } else {
            h7_can_rx_slot_t *slot = &ctx->rx[idx];
            rover_msg_status_t check;

            /* Chi si riavvia ricomincia da seq 0: dopo un lungo silenzio si accetta di nuovo. */
            if (slot->seen && (elapsed_ms(now_ms, slot->last_ms) >= H7_CAN_SEQ_RESYNC_MS)) {
                rover_seq_rx_init(&slot->seq);
            }

            check = rover_msg_rx_validate(frame->data, &slot->seq);
            if (check == ROVER_MSG_OK) {
                (void)memcpy(slot->data, frame->data, sizeof(slot->data));
                slot->last_ms = now_ms;
                slot->seen = true;
                ctx->stats.rx_ok++;
                if (s_rx_table[idx].event) {
                    ctx->stats.rx_events++;
                }
                if (s_rx_table[idx].from == ROVER_BOARD_G4) {
                    ctx->g4_new = true;
                } else {
                    ctx->esp_new = true;
                }
                status = H7_CAN_RX_OK;
            } else if (check == ROVER_MSG_ERR_CRC) {
                ctx->stats.rx_err_crc++;
                status = H7_CAN_RX_ERR_CRC;
            } else {
                ctx->stats.rx_err_seq++;
                status = H7_CAN_RX_ERR_SEQ;
            }
        }
    }

    return status;
}

static void read_g4(const h7_can_link_t *ctx, uint32_t now_ms, h7_can_inputs_t *in)
{
    if (ctx->rx[RX_SONAR_TEMP].seen) {
        struct rover_g4_sonar_temp_t msg = {0};

        (void)rover_g4_sonar_temp_unpack(&msg, ctx->rx[RX_SONAR_TEMP].data, ROVER_CAN_DLC);
        in->temp_c = (float)msg.temp_deci_c / DECI_PER_UNIT;
        in->g4_sonar_ok = rx_fresh(ctx, RX_SONAR_TEMP, now_ms, ROVER_TIMEOUT_BOARD_MS) &&
                          ((msg.sonar_health & SONAR_ALL_OK) == SONAR_ALL_OK);
    }

    if (rx_fresh(ctx, RX_SONAR_DIST, now_ms, ROVER_TIMEOUT_BOARD_MS)) {
        struct rover_g4_sonar_dist_t msg = {0};

        (void)rover_g4_sonar_dist_unpack(&msg, ctx->rx[RX_SONAR_DIST].data, ROVER_CAN_DLC);
        in->sonar_front_mm = msg.sonar_front_mm;
        in->sonar_left_mm = msg.sonar_left_mm;
        in->sonar_right_mm = msg.sonar_right_mm;
        in->sonar_dist_valid = true;
    }
}

static void read_joypad(const h7_can_link_t *ctx, uint32_t now_ms, h7_can_inputs_t *in)
{
    if (rx_fresh(ctx, RX_JOYSTICK, now_ms, ROVER_TIMEOUT_BOARD_MS)) {
        struct rover_esp32_joystick_t msg = {0};

        (void)rover_esp32_joystick_unpack(&msg, ctx->rx[RX_JOYSTICK].data, ROVER_CAN_DLC);
        if (msg.joy_health == (uint8_t)ROVER_JOY_HEALTH_OK) {
            in->joypad_ok = true;
            in->double_click = (msg.buttons_state & ROVER_JOY_BTN_CLICK_AUTO_BIT) != 0U;
            in->click_180 = (msg.buttons_state & ROVER_JOY_BTN_CLICK_180_BIT) != 0U;
            in->joy_v_permille = msg.joy_v_permille;
            in->joy_w_permille = msg.joy_w_permille;
        }
    }
}

static void read_g0(const h7_can_link_t *ctx, uint32_t now_ms, h7_can_inputs_t *in)
{
    bool g0_silent;

    if (ctx->rx[RX_WHEEL].seen) {
        struct rover_g0_wheel_state_t msg = {0};
        uint8_t enc;

        /* L'ultimo guasto noto resta valido anche se poi il G0 tace. */
        (void)rover_g0_wheel_state_unpack(&msg, ctx->rx[RX_WHEEL].data, ROVER_CAN_DLC);
        enc = msg.g0_fault_flags & G0_ENC_MASK;
        in->enc_fault = (enc != 0U);
        in->driver_fault = (msg.g0_fault_flags & G0_DRIVER_MASK) != 0U;
        in->motor_fault = ((msg.g0_fault_flags & G0_STALL_MASK) != 0U) || (enc == G0_ENC_MASK);

        g0_silent = !rx_fresh(ctx, RX_WHEEL, now_ms, ROVER_TIMEOUT_G0_ALIVE_MS);
        if (rx_fresh(ctx, RX_WHEEL, now_ms, ROVER_TIMEOUT_BOARD_MS)) {
            in->wheel_left_mms = msg.v_left_mms;
            in->wheel_right_mms = msg.v_right_mms;
            in->wheel_valid = true;
        }
    } else {
        g0_silent = elapsed_ms(now_ms, ctx->start_ms) >= H7_CAN_G0_STARTUP_MS;
    }

    if (g0_silent) {
        in->motor_fault = true;
    }
}

void h7_can_link_get_inputs(h7_can_link_t *ctx, uint32_t now_ms, h7_can_inputs_t *in)
{
    if ((ctx != NULL) && (in != NULL)) {
        (void)memset(in, 0, sizeof(*in));
        in->temp_c = H7_CAN_TEMP_DEFAULT_C;

        /* I 100 ms di silenzio li conta il modello: qui si dice solo se e' arrivato qualcosa.
         * La G4 vale solo dal primo 0x39, perche' prima lo stato dei sonar non e' noto. */
        in->g4_msg_valid = ctx->g4_new && ctx->rx[RX_SONAR_TEMP].seen;
        in->esp_msg_valid = ctx->esp_new;
        ctx->g4_new = false;
        ctx->esp_new = false;

        read_g4(ctx, now_ms, in);
        read_joypad(ctx, now_ms, in);
        read_g0(ctx, now_ms, in);

        if (ctx->rx[RX_ESP_STATUS].seen) {
            struct rover_esp32_status_t msg = {0};

            (void)rover_esp32_status_unpack(&msg, ctx->rx[RX_ESP_STATUS].data, ROVER_CAN_DLC);
            in->h7_isolated = (msg.isolated_mask & ROVER_ISOLATED_H7_BIT) != 0U;
        }
    }
}

void h7_can_link_set_outputs(h7_can_link_t *ctx, const h7_can_outputs_t *out, uint32_t now_ms)
{
    if ((ctx != NULL) && (out != NULL)) {
        for (uint8_t i = 0U; i < H7_CAN_TX_PERIODIC_COUNT; i++) {
            if ((ctx->pending & (uint8_t)(1U << i)) != 0U) {
                ctx->stats.tx_missed++;
            }
        }

        ctx->out = *out;
        ctx->cycle_ms = now_ms;
        ctx->pending = TX_ALL_PENDING;

        /* Stop: subito, poi ripetuto finche' dura. Un modo sconosciuto vale come stop. */
        if ((out->mode == H7_CAN_MODE_INIT) || (out->mode == H7_CAN_MODE_OPERATIONAL) ||
            (out->mode == H7_CAN_MODE_DEGRADED)) {
            ctx->stop_active = false;
            ctx->stop_sent = false;
        } else {
            ctx->stop_active = true;
        }

        if (out->g4_lost && (!ctx->g4_lost_prev)) {
            ctx->isolate_left = H7_CAN_ISOLATE_REPEATS;
            ctx->isolate_ms = now_ms;
        }
        ctx->g4_lost_prev = out->g4_lost;
    }
}

static void build_cmd(const h7_can_link_t *ctx, uint8_t *data)
{
    const h7_can_outputs_t *out = &ctx->out;
    struct rover_cmd_h7_t msg = {0};

    if (ctx->stop_active) {
        msg.op_mode = (uint8_t)ROVER_MODE_STOP;
        msg.fsm_state = (uint8_t)H7_CAN_MODE_FAULT_STOP;
        msg.brake_mode = (uint8_t)ROVER_BRAKE_EMERGENCY;
    } else {
        int16_t v_max = 0;

        msg.fsm_state = (uint8_t)out->mode;
        msg.brake_mode = (uint8_t)out->brake_mode;
        if (out->mode == H7_CAN_MODE_OPERATIONAL) {
            msg.op_mode = (uint8_t)ROVER_MODE_NORMAL;
            v_max = ROVER_V_MAX_MMS;
        } else if (out->mode == H7_CAN_MODE_DEGRADED) {
            if (out->speed_level == 1U) {
                msg.op_mode = (uint8_t)ROVER_MODE_DEGRADED_L1;
                v_max = ROVER_V_DEGRADED_L1_MMS;
            } else {
                msg.op_mode = (uint8_t)ROVER_MODE_DEGRADED_L2;
                v_max = ROVER_V_DEGRADED_L2_MMS;
            }
        } else {
            msg.op_mode = (uint8_t)ROVER_MODE_INIT;
        }

        /* Ultima barriera: in INIT resta tutto a zero, altrimenti vale il limite del modo. */
        if (v_max > 0) {
            msg.v_cmd_mms = clamp_i16(out->v_cmd_mms, v_max);
            msg.omega_cmd_mrads = clamp_i16(out->omega_cmd_mrads, ROVER_OMEGA_MAX_MRADS);
        }
    }

    (void)rover_cmd_h7_pack(data, &msg, ROVER_CAN_DLC);
}

static void build_periodic(const h7_can_link_t *ctx, uint8_t slot, uint8_t *data)
{
    const h7_can_outputs_t *out = &ctx->out;

    switch (s_tx_periodic[slot]) {
        case (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID: {
            struct rover_h7_tof_dist_t msg = {0};
            msg.tof_front_mm = clamp_u16(out->tof_front_mm, TOF_MAX_MM);
            msg.tof_left_mm = clamp_u16(out->tof_left_mm, TOF_MAX_MM);
            msg.tof_right_mm = clamp_u16(out->tof_right_mm, TOF_MAX_MM);
            (void)rover_h7_tof_dist_pack(data, &msg, ROVER_CAN_DLC);
            break;
        }

        case (uint16_t)ROVER_H7_ATTITUDE_TOF_FRAME_ID: {
            struct rover_h7_attitude_tof_t msg = {0};
            msg.pitch_cdeg = out->pitch_cdeg;
            msg.roll_cdeg = out->roll_cdeg;
            msg.tof_flags = out->tof_flags;
            msg.imu_status = out->imu_status;
            (void)rover_h7_attitude_tof_pack(data, &msg, ROVER_CAN_DLC);
            break;
        }

        case (uint16_t)ROVER_H7_HEADING_IMU_FRAME_ID: {
            struct rover_h7_heading_imu_t msg = {0};
            msg.heading_cdeg = out->heading_cdeg;
            msg.yaw_rate_mrads = out->yaw_rate_mrads;
            msg.accel_x_mg = out->accel_x_mg;
            (void)rover_h7_heading_imu_pack(data, &msg, ROVER_CAN_DLC);
            break;
        }

        case (uint16_t)ROVER_H7_HEALTH_FRAME_ID: {
            struct rover_h7_health_t msg = {0};
            msg.batt_mv = out->batt_mv;
            msg.batt_pct = out->batt_pct;
            msg.fault_flags = out->fault_flags;
            (void)rover_h7_health_pack(data, &msg, ROVER_CAN_DLC);
            break;
        }

        default:
            build_cmd(ctx, data);
            break;
    }
}

/* Primo messaggio periodico in attesa il cui turno e' arrivato, oppure RX_NONE. */
static uint8_t periodic_due(const h7_can_link_t *ctx, uint32_t now_ms)
{
    uint8_t due = RX_NONE;

    if ((!ctx->has_tx) || (elapsed_ms(now_ms, ctx->last_tx_ms) >= H7_CAN_TX_GAP_MIN_MS)) {
        for (uint8_t i = 0U; (i < H7_CAN_TX_PERIODIC_COUNT) && (due == RX_NONE); i++) {
            uint32_t slot_ms = ctx->cycle_ms + ((uint32_t)i * ROVER_CAN_PACING_MS);

            if (((ctx->pending & (uint8_t)(1U << i)) != 0U) && time_reached(now_ms, slot_ms)) {
                due = i;
            }
        }
    }

    return due;
}

bool h7_can_link_tx_peek(const h7_can_link_t *ctx,
                         uint32_t now_ms,
                         rover_can_frame_t *frame,
                         bool *urgent)
{
    bool ready = false;

    if ((ctx != NULL) && (frame != NULL) && (urgent != NULL)) {
        uint8_t seq_idx = RX_NONE;

        (void)memset(frame, 0, sizeof(*frame));
        frame->dlc = ROVER_CAN_DLC;
        *urgent = false;

        if (ctx->stop_active &&
            ((!ctx->stop_sent) || (elapsed_ms(now_ms, ctx->stop_ms) >= H7_CAN_EVENT_REPEAT_MS))) {
            struct rover_estop_h7_t msg = {0};

            msg.reason = ctx->out.stop_reason;
            msg.source_board = (uint8_t)ROVER_BOARD_H7;
            msg.fault_mask = ctx->out.fault_flags;
            (void)rover_estop_h7_pack(frame->data, &msg, ROVER_CAN_DLC);
            frame->id = (uint16_t)ROVER_ESTOP_H7_FRAME_ID;
            seq_idx = TX_SEQ_ESTOP;
            *urgent = true;
        } else if ((ctx->isolate_left > 0U) && time_reached(now_ms, ctx->isolate_ms)) {
            struct rover_isolate_h7_t msg = {0};

            msg.target_board = (uint8_t)ROVER_BOARD_G4;
            (void)rover_isolate_h7_pack(frame->data, &msg, ROVER_CAN_DLC);
            frame->id = (uint16_t)ROVER_ISOLATE_H7_FRAME_ID;
            seq_idx = TX_SEQ_ISOLATE;
        } else {
            uint8_t slot = periodic_due(ctx, now_ms);

            if (slot != RX_NONE) {
                build_periodic(ctx, slot, frame->data);
                frame->id = s_tx_periodic[slot];
                seq_idx = slot;
            }
        }

        if (seq_idx != RX_NONE) {
            uint8_t seq = ctx->tx_seq[seq_idx];

            ready = (rover_msg_tx_finalize(frame->data, &seq) == ROVER_MSG_OK);
        }
    }

    return ready;
}

void h7_can_link_tx_commit(h7_can_link_t *ctx, uint16_t frame_id, uint32_t now_ms)
{
    if (ctx != NULL) {
        uint8_t seq_idx = RX_NONE;

        if (frame_id == (uint16_t)ROVER_ESTOP_H7_FRAME_ID) {
            ctx->stop_sent = true;
            ctx->stop_ms = now_ms;
            seq_idx = TX_SEQ_ESTOP;
        } else if (frame_id == (uint16_t)ROVER_ISOLATE_H7_FRAME_ID) {
            if (ctx->isolate_left > 0U) {
                ctx->isolate_left--;
            }
            ctx->isolate_ms = now_ms + H7_CAN_EVENT_REPEAT_MS;
            seq_idx = TX_SEQ_ISOLATE;
        } else {
            for (uint8_t i = 0U; i < H7_CAN_TX_PERIODIC_COUNT; i++) {
                if (s_tx_periodic[i] == frame_id) {
                    ctx->pending &= (uint8_t)(~(uint8_t)(1U << i));
                    ctx->last_tx_ms = now_ms;
                    ctx->has_tx = true;
                    seq_idx = i;
                }
            }
        }

        if (seq_idx != RX_NONE) {
            ctx->tx_seq[seq_idx]++;
            ctx->stats.tx_ok++;
        }
    }
}
