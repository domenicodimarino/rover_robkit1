/**
 * @file sim_protocol.c
 * @brief Implementazione pura C (MISRA-C:2012) del simulatore e monitor CAN rover.dbc (19 ID).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "sim_protocol.h"

#include <stddef.h>

/** @brief Descrittore statico di un canale CAN rover.dbc. */
typedef struct {
    uint16_t         id;    /**< Identificativo standard CAN a 11 bit. */
    rover_board_id_t board; /**< Board sorgente del messaggio CAN. */
    const char      *name;  /**< Nome mnemonico del canale rover.dbc. */
} sim_chan_desc_t;

/** @brief Tabella statica dei 19 canali CAN definiti in rover.dbc. */
static const sim_chan_desc_t s_chan_table[SIM_CHAN_COUNT] = {
    {(uint16_t)ROVER_ESTOP_H7_FRAME_ID,          ROVER_BOARD_H7,    "ESTOP_H7"},
    {(uint16_t)ROVER_ESTOP_G4_FRAME_ID,          ROVER_BOARD_G4,    "ESTOP_G4"},
    {(uint16_t)ROVER_ESTOP_ESP32_FRAME_ID,       ROVER_BOARD_ESP32, "ESTOP_ESP32"},
    {(uint16_t)ROVER_ISOLATE_H7_FRAME_ID,        ROVER_BOARD_H7,    "ISOLATE_H7"},
    {(uint16_t)ROVER_ISOLATE_G4_FRAME_ID,        ROVER_BOARD_G4,    "ISOLATE_G4"},
    {(uint16_t)ROVER_CMD_H7_FRAME_ID,            ROVER_BOARD_H7,    "CMD_H7"},
    {(uint16_t)ROVER_CMD_G4_FRAME_ID,            ROVER_BOARD_G4,    "CMD_G4"},
    {(uint16_t)ROVER_H7_TOF_DIST_FRAME_ID,       ROVER_BOARD_H7,    "H7_TOF_DIST"},
    {(uint16_t)ROVER_H7_ATTITUDE_TOF_FRAME_ID,   ROVER_BOARD_H7,    "H7_ATTITUDE"},
    {(uint16_t)ROVER_H7_HEADING_IMU_FRAME_ID,    ROVER_BOARD_H7,    "H7_HEADING"},
    {(uint16_t)ROVER_H7_HEALTH_FRAME_ID,         ROVER_BOARD_H7,    "H7_HEALTH"},
    {(uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID,     ROVER_BOARD_G4,    "G4_SONAR_DIST"},
    {(uint16_t)ROVER_G4_SONAR_TEMP_FRAME_ID,     ROVER_BOARD_G4,    "G4_SONAR_TEMP"},
    {(uint16_t)ROVER_ESP32_JOYSTICK_FRAME_ID,    ROVER_BOARD_ESP32, "ESP32_JOY"},
    {(uint16_t)ROVER_G4_HEALTH_FRAME_ID,         ROVER_BOARD_G4,    "G4_HEALTH"},
    {(uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID,    ROVER_BOARD_G0,    "G0_WHEEL"},
    {(uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID,       ROVER_BOARD_G0,    "G0_IMU_DIAG"},
    {(uint16_t)ROVER_G0_ODOMETRY_FRAME_ID,       ROVER_BOARD_G0,    "G0_ODOMETRY"},
    {(uint16_t)ROVER_ESP32_STATUS_FRAME_ID,      ROVER_BOARD_ESP32, "ESP32_STATUS"}
};

/**
 * @brief Calcola il valore assoluto della differenza tra due velocita int16_t.
 * @param a Primo operando [mm/s].
 * @param b Secondo operando [mm/s].
 * @return Valore assoluto |a - b|.
 */
static int32_t sim_abs_diff_i16(int16_t a, int16_t b)
{
    int32_t diff = (int32_t)a - (int32_t)b;
    return (diff >= 0) ? diff : (-diff);
}

/**
 * @brief Aggiorna i campi snapshot decodificati al ricevimento di un frame valido.
 * @param mon    Puntatore al contesto monitor RX.
 * @param frame  Frame CAN appena validato.
 * @param now_ms Timestamp corrente [ms].
 */
static void sim_rx_decode_snapshot(sim_rx_monitor_t *mon,
                                   const rover_can_frame_t *frame,
                                   uint32_t now_ms)
{
    switch (frame->id) {
        case (uint16_t)ROVER_CMD_H7_FRAME_ID: {
            struct rover_cmd_h7_t m;
            if (rover_cmd_h7_unpack(&m, frame->data, ROVER_CAN_DLC) == 0) {
                mon->last_h7_v_mms = m.v_cmd_mms;
                mon->last_h7_mode = m.op_mode;
            }
            break;
        }
        case (uint16_t)ROVER_CMD_G4_FRAME_ID: {
            struct rover_cmd_g4_t m;
            if (rover_cmd_g4_unpack(&m, frame->data, ROVER_CAN_DLC) == 0) {
                mon->last_g4_v_mms = m.v_cmd_mms;
                mon->last_g4_mode = m.op_mode;
            }
            break;
        }
        case (uint16_t)ROVER_H7_HEALTH_FRAME_ID: {
            struct rover_h7_health_t m;
            if (rover_h7_health_unpack(&m, frame->data, ROVER_CAN_DLC) == 0) {
                mon->last_h7_batt_mv = m.batt_mv;
            }
            break;
        }
        case (uint16_t)ROVER_G4_HEALTH_FRAME_ID: {
            struct rover_g4_health_t m;
            if (rover_g4_health_unpack(&m, frame->data, ROVER_CAN_DLC) == 0) {
                mon->last_g4_batt_mv = m.batt_mv;
            }
            break;
        }
        case (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID: {
            struct rover_g0_wheel_state_t m;
            if (rover_g0_wheel_state_unpack(&m, frame->data, ROVER_CAN_DLC) == 0) {
                mon->last_g0_v_right_mms = m.v_right_mms;
                mon->last_g0_v_left_mms = m.v_left_mms;
            }
            break;
        }
        case (uint16_t)ROVER_ESP32_STATUS_FRAME_ID: {
            struct rover_esp32_status_t m;
            if (rover_esp32_status_unpack(&m, frame->data, ROVER_CAN_DLC) == 0) {
                mon->last_esp32_master = m.active_master;
                mon->last_esp32_isolated = m.isolated_mask;
            }
            break;
        }
        default:
            break;
    }

    sim_rx_refresh_disagree(mon, now_ms);
}

/**
 * @brief Verifica se gli ID di una board sono esclusi dalla TX (board reale presente sul bus).
 * @param gen   Puntatore al generatore TX.
 * @param board Identificativo board sorgente del messaggio.
 * @return true se la board e esclusa dalla trasmissione, false altrimenti.
 */
static bool sim_tx_is_board_excluded(const sim_tx_gen_t *gen, rover_board_id_t board)
{
    bool excluded = false;

    if (gen != NULL) {
        switch (board) {
            case ROVER_BOARD_H7:
                excluded = ((gen->exclude_boards_mask & SIM_EXCLUDE_H7_BIT) != 0U);
                break;
            case ROVER_BOARD_G4:
                excluded = ((gen->exclude_boards_mask & SIM_EXCLUDE_G4_BIT) != 0U);
                break;
            case ROVER_BOARD_ESP32:
                excluded = ((gen->exclude_boards_mask & SIM_EXCLUDE_ESP32_BIT) != 0U);
                break;
            case ROVER_BOARD_G0:
                excluded = ((gen->exclude_boards_mask & SIM_EXCLUDE_G0_BIT) != 0U);
                break;
            default:
                excluded = false;
                break;
        }
    }

    return excluded;
}

/**
 * @brief Finalizza un frame con ID, DLC=8, seq e CRC-8 e lo accoda a out_frames.
 * @param gen        Puntatore al generatore TX.
 * @param id         Identificativo CAN a 11 bit.
 * @param packed     Payload da 8 byte impacchettato da cantools.
 * @param out_frames Buffer di destinazione dei frame del ciclo.
 * @param out_count  Contatore di frame gia inseriti nel ciclo (incrementato su successo).
 */
static void sim_tx_append(sim_tx_gen_t *gen,
                          uint16_t id,
                          const uint8_t packed[ROVER_CAN_DLC],
                          rover_can_frame_t out_frames[SIM_MAX_CYCLE_FRAMES],
                          uint8_t *out_count)
{
    uint8_t ch_idx = 0U;

    if ((*out_count < SIM_MAX_CYCLE_FRAMES) &&
        sim_rx_id_to_index(id, &ch_idx) &&
        (!sim_tx_is_board_excluded(gen, s_chan_table[ch_idx].board))) {
        rover_can_frame_t *dst = &out_frames[*out_count];

        dst->id = id;
        dst->dlc = ROVER_CAN_DLC;
        for (uint8_t i = 0U; i < ROVER_CAN_DLC; i++) {
            dst->data[i] = packed[i];
        }
        if (rover_msg_tx_finalize(dst->data, &gen->seq[ch_idx]) == ROVER_MSG_OK) {
            (*out_count)++;
        }
    }
}

/**
 * @brief Impacchetta un frame CMD_H7 (0x20) e lo aggiunge al ciclo.
 * @param gen        Puntatore al generatore TX.
 * @param v_mms      Velocita lineare comandata [mm/s].
 * @param op_mode    Modalita operativa rover_op_mode_t.
 * @param fsm_state  Stato FSM supervisore.
 * @param out_frames Buffer di destinazione dei frame del ciclo.
 * @param out_count  Contatore di frame nel ciclo.
 */
static void sim_tx_add_cmd_h7(sim_tx_gen_t *gen,
                              int16_t v_mms,
                              uint8_t op_mode,
                              uint8_t fsm_state,
                              rover_can_frame_t out_frames[SIM_MAX_CYCLE_FRAMES],
                              uint8_t *out_count)
{
    struct rover_cmd_h7_t m;
    uint8_t raw[ROVER_CAN_DLC] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};

    (void)rover_cmd_h7_init(&m);
    m.v_cmd_mms = v_mms;
    m.omega_cmd_mrads = (int16_t)0;
    m.brake_mode = (uint8_t)ROVER_BRAKE_NONE;
    m.op_mode = op_mode;
    m.fsm_state = fsm_state;
    (void)rover_cmd_h7_pack(raw, &m, ROVER_CAN_DLC);
    sim_tx_append(gen, (uint16_t)ROVER_CMD_H7_FRAME_ID, raw, out_frames, out_count);
}

/**
 * @brief Impacchetta un frame CMD_G4 (0x21) e lo aggiunge al ciclo.
 * @param gen        Puntatore al generatore TX.
 * @param v_mms      Velocita lineare comandata [mm/s].
 * @param op_mode    Modalita operativa rover_op_mode_t.
 * @param fsm_state  Stato FSM supervisore.
 * @param out_frames Buffer di destinazione dei frame del ciclo.
 * @param out_count  Contatore di frame nel ciclo.
 */
static void sim_tx_add_cmd_g4(sim_tx_gen_t *gen,
                              int16_t v_mms,
                              uint8_t op_mode,
                              uint8_t fsm_state,
                              rover_can_frame_t out_frames[SIM_MAX_CYCLE_FRAMES],
                              uint8_t *out_count)
{
    struct rover_cmd_g4_t m;
    uint8_t raw[ROVER_CAN_DLC] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};

    (void)rover_cmd_g4_init(&m);
    m.v_cmd_mms = v_mms;
    m.omega_cmd_mrads = (int16_t)0;
    m.brake_mode = (uint8_t)ROVER_BRAKE_NONE;
    m.op_mode = op_mode;
    m.fsm_state = fsm_state;
    (void)rover_cmd_g4_pack(raw, &m, ROVER_CAN_DLC);
    sim_tx_append(gen, (uint16_t)ROVER_CMD_G4_FRAME_ID, raw, out_frames, out_count);
}

/**
 * @brief Impacchetta uno dei 12 frame ausiliari di rover.dbc in rotazione per lo scenario NOMINAL.
 * @param gen        Puntatore al generatore TX.
 * @param slot       Indice di rotazione [0 .. 11] (modulo 12).
 * @param out_frames Buffer di destinazione dei frame del ciclo.
 * @param out_count  Contatore di frame nel ciclo.
 */
static void sim_tx_add_nominal_aux(sim_tx_gen_t *gen,
                                   uint32_t slot,
                                   rover_can_frame_t out_frames[SIM_MAX_CYCLE_FRAMES],
                                   uint8_t *out_count)
{
    uint8_t raw[ROVER_CAN_DLC] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};

    switch (slot % 12U) {
        case 0U: {
            struct rover_h7_tof_dist_t m;
            (void)rover_h7_tof_dist_init(&m);
            m.tof_front_mm = SIM_TOF_CLEAR_MM;
            m.tof_left_mm = SIM_TOF_CLEAR_MM;
            m.tof_right_mm = SIM_TOF_CLEAR_MM;
            (void)rover_h7_tof_dist_pack(raw, &m, ROVER_CAN_DLC);
            sim_tx_append(gen, (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID, raw, out_frames, out_count);
            break;
        }
        case 1U: {
            struct rover_g4_sonar_dist_t m;
            (void)rover_g4_sonar_dist_init(&m);
            m.sonar_front_mm = SIM_SONAR_CLEAR_MM;
            m.sonar_left_mm = SIM_SONAR_CLEAR_MM;
            m.sonar_right_mm = SIM_SONAR_CLEAR_MM;
            (void)rover_g4_sonar_dist_pack(raw, &m, ROVER_CAN_DLC);
            sim_tx_append(gen, (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID, raw, out_frames, out_count);
            break;
        }
        case 2U: {
            struct rover_h7_attitude_tof_t m;
            (void)rover_h7_attitude_tof_init(&m);
            m.pitch_cdeg = (int16_t)0;
            m.roll_cdeg = (int16_t)0;
            m.tof_flags = 0U;
            m.imu_status = 0U;
            (void)rover_h7_attitude_tof_pack(raw, &m, ROVER_CAN_DLC);
            sim_tx_append(gen, (uint16_t)ROVER_H7_ATTITUDE_TOF_FRAME_ID, raw, out_frames, out_count);
            break;
        }
        case 3U: {
            struct rover_g4_sonar_temp_t m;
            (void)rover_g4_sonar_temp_init(&m);
            m.moving_obs_state = 0U;
            m.sudden_obs_flags = 0U;
            m.sonar_health = 0x07U;
            m.sonar_age_ms = 20U;
            m.temp_deci_c = (int16_t)SIM_TEMP_NOMINAL_DECI_C;
            (void)rover_g4_sonar_temp_pack(raw, &m, ROVER_CAN_DLC);
            sim_tx_append(gen, (uint16_t)ROVER_G4_SONAR_TEMP_FRAME_ID, raw, out_frames, out_count);
            break;
        }
        case 4U: {
            struct rover_h7_heading_imu_t m;
            (void)rover_h7_heading_imu_init(&m);
            m.heading_cdeg = 9000U;
            m.yaw_rate_mrads = (int16_t)0;
            m.accel_x_mg = (int16_t)0;
            (void)rover_h7_heading_imu_pack(raw, &m, ROVER_CAN_DLC);
            sim_tx_append(gen, (uint16_t)ROVER_H7_HEADING_IMU_FRAME_ID, raw, out_frames, out_count);
            break;
        }
        case 5U: {
            struct rover_h7_health_t m;
            (void)rover_h7_health_init(&m);
            m.batt_mv = SIM_BATT_4XAA_MV;
            m.batt_pct = SIM_BATT_4XAA_PCT;
            m.local_buttons = 0U;
            m.fault_flags = 0U;
            (void)rover_h7_health_pack(raw, &m, ROVER_CAN_DLC);
            sim_tx_append(gen, (uint16_t)ROVER_H7_HEALTH_FRAME_ID, raw, out_frames, out_count);
            break;
        }
        case 6U: {
            struct rover_g4_health_t m;
            (void)rover_g4_health_init(&m);
            m.batt_mv = SIM_BATT_4XAA_MV;
            m.batt_pct = SIM_BATT_4XAA_PCT;
            m.temp_alarm = (uint8_t)ROVER_TEMP_OK;
            m.fault_flags = 0U;
            (void)rover_g4_health_pack(raw, &m, ROVER_CAN_DLC);
            sim_tx_append(gen, (uint16_t)ROVER_G4_HEALTH_FRAME_ID, raw, out_frames, out_count);
            break;
        }
        case 7U: {
            struct rover_esp32_joystick_t m;
            (void)rover_esp32_joystick_init(&m);
            m.joy_v_permille = (int16_t)SIM_JOY_NOMINAL_V_PERMILLE;
            m.joy_w_permille = (int16_t)0;
            m.buttons_state = 0U;
            m.joy_health = (uint8_t)ROVER_JOY_HEALTH_OK;
            (void)rover_esp32_joystick_pack(raw, &m, ROVER_CAN_DLC);
            sim_tx_append(gen, (uint16_t)ROVER_ESP32_JOYSTICK_FRAME_ID, raw, out_frames, out_count);
            break;
        }
        case 8U: {
            struct rover_g0_wheel_state_t m;
            (void)rover_g0_wheel_state_init(&m);
            m.v_right_mms = (int16_t)SIM_NOMINAL_V_MMS;
            m.v_left_mms = (int16_t)SIM_NOMINAL_V_MMS;
            m.g0_status_flags = (uint8_t)(ROVER_G0_STATUS_READY | ROVER_G0_STATUS_CMD_OK);
            m.g0_fault_flags = 0U;
            (void)rover_g0_wheel_state_pack(raw, &m, ROVER_CAN_DLC);
            sim_tx_append(gen, (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID, raw, out_frames, out_count);
            break;
        }
        case 9U: {
            struct rover_g0_imu_diag_t m;
            (void)rover_g0_imu_diag_init(&m);
            m.g0_accel_x_mg = (int16_t)0;
            m.g0_yaw_rate_mrads = (int16_t)0;
            m.g0_rail_mv = SIM_BATT_4XAA_MV;
            (void)rover_g0_imu_diag_pack(raw, &m, ROVER_CAN_DLC);
            sim_tx_append(gen, (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID, raw, out_frames, out_count);
            break;
        }
        case 10U: {
            struct rover_g0_odometry_t m;
            (void)rover_g0_odometry_init(&m);
            m.odom_x_mm = (int16_t)100;
            m.odom_y_mm = (int16_t)0;
            m.odom_theta_mrad = (int16_t)0;
            (void)rover_g0_odometry_pack(raw, &m, ROVER_CAN_DLC);
            sim_tx_append(gen, (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID, raw, out_frames, out_count);
            break;
        }
        case 11U:
        default: {
            struct rover_esp32_status_t m;
            (void)rover_esp32_status_init(&m);
            m.active_master = (uint8_t)ROVER_MASTER_H7;
            m.isolated_mask = 0U;
            m.can_err_cnt = 0U;
            m.uart_err_cnt = 0U;
            m.esp32_fault_flags = 0U;
            (void)rover_esp32_status_pack(raw, &m, ROVER_CAN_DLC);
            sim_tx_append(gen, (uint16_t)ROVER_ESP32_STATUS_FRAME_ID, raw, out_frames, out_count);
            break;
        }
    }
}

/**
 * @brief Genera un frame corrotto (CRC flip, SEQ_DUP o SEQ_OLD) su un ID senza avanzare la sua seq.
 * @param gen        Puntatore al generatore TX (in sola lettura).
 * @param id         ID CAN del canale su cui iniettare il guasto.
 * @param packed     Payload da 8 byte pre-impacchettato.
 * @param fault_kind Indice guasto (modulo 3: 0=CRC, 1=SEQ_DUP, 2=SEQ_OLD).
 * @param out_frames Buffer di destinazione dei frame del ciclo.
 * @param out_count  Contatore di frame nel ciclo.
 */
static void sim_tx_add_fault_raw(const sim_tx_gen_t *gen,
                                 uint16_t id,
                                 const uint8_t packed[ROVER_CAN_DLC],
                                 uint32_t fault_kind,
                                 rover_can_frame_t out_frames[SIM_MAX_CYCLE_FRAMES],
                                 uint8_t *out_count)
{
    uint8_t ch_idx = 0U;

    if ((*out_count < SIM_MAX_CYCLE_FRAMES) &&
        sim_rx_id_to_index(id, &ch_idx) &&
        (!sim_tx_is_board_excluded(gen, s_chan_table[ch_idx].board))) {
        rover_can_frame_t *dst = &out_frames[*out_count];
        uint8_t cur_seq = gen->seq[ch_idx];
        uint8_t mode = (uint8_t)(fault_kind % 3U);

        dst->id = id;
        dst->dlc = ROVER_CAN_DLC;
        for (uint8_t i = 0U; i < ROVER_CAN_DLC; i++) {
            dst->data[i] = packed[i];
        }

        if (mode == 0U) {
            uint8_t tmp_seq = cur_seq;
            (void)rover_msg_tx_finalize(dst->data, &tmp_seq);
            dst->data[ROVER_MSG_CRC_INDEX] ^= SIM_CRC_FLIP_MASK;
        } else if (mode == 1U) {
            uint8_t dup_seq = (uint8_t)(cur_seq - 1U);
            (void)rover_msg_tx_finalize(dst->data, &dup_seq);
        } else {
            uint8_t old_seq = (uint8_t)(cur_seq - 2U);
            (void)rover_msg_tx_finalize(dst->data, &old_seq);
        }
        (*out_count)++;
    }
}

/**
 * @brief Genera un frame CMD_H7 (0x20) corrotto per testare il filtro RX di G4 ed ESP32.
 * @param gen        Puntatore al generatore TX (in sola lettura).
 * @param fault_kind Indice guasto (modulo 3: 0=CRC, 1=SEQ_DUP, 2=SEQ_OLD).
 * @param out_frames Buffer di destinazione dei frame del ciclo.
 * @param out_count  Contatore di frame nel ciclo.
 */
static void sim_tx_add_fault_cmd_h7(const sim_tx_gen_t *gen,
                                    uint32_t fault_kind,
                                    rover_can_frame_t out_frames[SIM_MAX_CYCLE_FRAMES],
                                    uint8_t *out_count)
{
    struct rover_cmd_h7_t m;
    uint8_t raw[ROVER_CAN_DLC] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};

    (void)rover_cmd_h7_init(&m);
    m.v_cmd_mms = (int16_t)0;
    m.brake_mode = (uint8_t)ROVER_BRAKE_EMERGENCY;
    m.op_mode = (uint8_t)ROVER_MODE_STOP;
    m.fsm_state = 4U;
    (void)rover_cmd_h7_pack(raw, &m, ROVER_CAN_DLC);
    sim_tx_add_fault_raw(gen, (uint16_t)ROVER_CMD_H7_FRAME_ID, raw, fault_kind, out_frames, out_count);
}

/**
 * @brief Genera un frame G4_SONAR_DIST (0x38) corrotto per testare il filtro RX di H7.
 * @param gen        Puntatore al generatore TX (in sola lettura).
 * @param fault_kind Indice guasto (modulo 3: 0=CRC, 1=SEQ_DUP, 2=SEQ_OLD).
 * @param out_frames Buffer di destinazione dei frame del ciclo.
 * @param out_count  Contatore di frame nel ciclo.
 */
static void sim_tx_add_fault_g4_sonar(const sim_tx_gen_t *gen,
                                      uint32_t fault_kind,
                                      rover_can_frame_t out_frames[SIM_MAX_CYCLE_FRAMES],
                                      uint8_t *out_count)
{
    struct rover_g4_sonar_dist_t m;
    uint8_t raw[ROVER_CAN_DLC] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};

    (void)rover_g4_sonar_dist_init(&m);
    m.sonar_front_mm = SIM_SONAR_CLEAR_MM;
    m.sonar_left_mm = SIM_SONAR_CLEAR_MM;
    m.sonar_right_mm = SIM_SONAR_CLEAR_MM;
    (void)rover_g4_sonar_dist_pack(raw, &m, ROVER_CAN_DLC);
    sim_tx_add_fault_raw(gen, (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID, raw, fault_kind, out_frames, out_count);
}

bool sim_rx_id_to_index(uint16_t id, uint8_t *out_idx)
{
    bool found = false;

    for (uint8_t i = 0U; i < SIM_CHAN_COUNT; i++) {
        if (s_chan_table[i].id == id) {
            if (out_idx != NULL) {
                *out_idx = i;
            }
            found = true;
            break;
        }
    }

    return found;
}

uint16_t sim_rx_channel_id(uint8_t idx)
{
    uint16_t id = 0U;

    if (idx < SIM_CHAN_COUNT) {
        id = s_chan_table[idx].id;
    }

    return id;
}

const char *sim_rx_channel_name(uint8_t idx)
{
    const char *name = "UNKNOWN";

    if (idx < SIM_CHAN_COUNT) {
        name = s_chan_table[idx].name;
    }

    return name;
}

const char *sim_scenario_name(sim_scenario_t scen)
{
    const char *name = "UNKNOWN";

    switch (scen) {
        case SIM_SCEN_NOMINAL:
            name = "NOMINAL (19 ID, H7+G4 180 mm/s, 4xAA 6000 mV)";
            break;
        case SIM_SCEN_H7_FAIL:
            name = "H7_FAIL (solo G4 degradata 120 mm/s + ISOLATE_G4)";
            break;
        case SIM_SCEN_G4_FAIL:
            name = "G4_FAIL (solo H7 degradata 120 mm/s + ISOLATE_H7)";
            break;
        case SIM_SCEN_DISAGREE:
            name = "DISAGREE (H7 180 mm/s vs G4 100 mm/s, |dv|=80 > 30)";
            break;
        case SIM_SCEN_DUAL_FAIL:
            name = "DUAL_FAIL (silenzio totale H7 + G4)";
            break;
        case SIM_SCEN_FAULT_INJ:
            name = "FAULT_INJ (ESTOP H7/G4/ESP32 + CRC/SEQ_DUP/SEQ_OLD)";
            break;
        default:
            name = "UNKNOWN";
            break;
    }

    return name;
}

void sim_rx_init(sim_rx_monitor_t *mon)
{
    if (mon != NULL) {
        for (uint8_t i = 0U; i < SIM_CHAN_COUNT; i++) {
            rover_seq_rx_init(&mon->channels[i].seq_ctx);
            mon->channels[i].seq_old_consec = 0U;
            mon->channels[i].rx_ok = 0U;
            mon->channels[i].crc_err = 0U;
            mon->channels[i].seq_dup = 0U;
            mon->channels[i].seq_old = 0U;
            mon->channels[i].seq_gaps = 0U;
            mon->channels[i].last_rx_ms = 0U;
            mon->channels[i].seen = false;
        }
        mon->total_ok = 0U;
        mon->total_crc_err = 0U;
        mon->total_seq_dup = 0U;
        mon->total_seq_old = 0U;
        mon->total_seq_gaps = 0U;
        mon->total_seq_resyncs = 0U;
        mon->total_unknown_id = 0U;
        mon->total_dlc_err = 0U;
        mon->last_h7_v_mms = (int16_t)0;
        mon->last_g4_v_mms = (int16_t)0;
        mon->last_h7_mode = 0U;
        mon->last_g4_mode = 0U;
        mon->last_esp32_master = 0U;
        mon->last_esp32_isolated = 0U;
        mon->last_h7_batt_mv = 0U;
        mon->last_g4_batt_mv = 0U;
        mon->last_g0_v_right_mms = (int16_t)0;
        mon->last_g0_v_left_mms = (int16_t)0;
        mon->disagree_active = false;
    }
}

sim_rx_status_t sim_rx_process_frame(sim_rx_monitor_t *mon,
                                     const rover_can_frame_t *frame,
                                     uint32_t now_ms)
{
    sim_rx_status_t res = SIM_RX_ERR_DLC;

    if ((mon != NULL) && (frame != NULL)) {
        if (frame->dlc != ROVER_CAN_DLC) {
            mon->total_dlc_err++;
            res = SIM_RX_ERR_DLC;
        } else {
            uint8_t ch_idx = 0U;

            if (!sim_rx_id_to_index(frame->id, &ch_idx)) {
                mon->total_unknown_id++;
                res = SIM_RX_ERR_UNKNOWN_ID;
            } else {
                sim_channel_stat_t *ch = &mon->channels[ch_idx];
                bool had_seq = ch->seq_ctx.initialized;
                uint8_t prev_seq = ch->seq_ctx.last_seq;
                bool was_resync = false;
                rover_msg_status_t st = rover_msg_rx_validate(frame->data, &ch->seq_ctx);

                if (st == ROVER_MSG_ERR_SEQ_OLD) {
                    ch->seq_old++;
                    mon->total_seq_old++;
                    ch->seq_old_consec++;
                    if (ch->seq_old_consec >= SIM_SEQ_OLD_RESYNC_LIMIT) {
                        rover_seq_rx_init(&ch->seq_ctx);
                        st = rover_msg_rx_validate(frame->data, &ch->seq_ctx);
                        ch->seq_old_consec = 0U;
                        mon->total_seq_resyncs++;
                        was_resync = true;
                    }
                }

                if (st == ROVER_MSG_OK) {
                    if (had_seq && (!was_resync)) {
                        uint8_t rx_seq = frame->data[ROVER_MSG_SEQ_INDEX];
                        uint8_t delta = (uint8_t)(rx_seq - prev_seq);
                        if (delta > 1U) {
                            uint32_t missed = (uint32_t)delta - 1U;
                            ch->seq_gaps += missed;
                            mon->total_seq_gaps += missed;
                        }
                    }
                    ch->seq_old_consec = 0U;
                    ch->rx_ok++;
                    ch->last_rx_ms = now_ms;
                    ch->seen = true;
                    mon->total_ok++;
                    sim_rx_decode_snapshot(mon, frame, now_ms);
                    res = SIM_RX_OK;
                } else if (st == ROVER_MSG_ERR_CRC) {
                    ch->crc_err++;
                    mon->total_crc_err++;
                    res = SIM_RX_ERR_CRC;
                } else if (st == ROVER_MSG_ERR_SEQ_DUP) {
                    ch->seq_old_consec = 0U;
                    ch->seq_dup++;
                    mon->total_seq_dup++;
                    res = SIM_RX_ERR_SEQ_DUP;
                } else {
                    res = SIM_RX_ERR_SEQ_OLD;
                }
            }
        }
    }

    return res;
}

void sim_rx_refresh_disagree(sim_rx_monitor_t *mon, uint32_t now_ms)
{
    if (mon != NULL) {
        if (sim_rx_is_board_alive(mon, ROVER_BOARD_H7, now_ms, ROVER_TIMEOUT_BOARD_MS) &&
            sim_rx_is_board_alive(mon, ROVER_BOARD_G4, now_ms, ROVER_TIMEOUT_BOARD_MS)) {
            int32_t dv = sim_abs_diff_i16(mon->last_h7_v_mms, mon->last_g4_v_mms);
            mon->disagree_active = (dv > (int32_t)ROVER_CONSENSUS_DV_MMS);
        } else {
            mon->disagree_active = false;
        }
    }
}

bool sim_rx_is_board_alive(const sim_rx_monitor_t *mon,
                           rover_board_id_t board,
                           uint32_t now_ms,
                           uint32_t timeout_ms)
{
    bool alive = false;

    if ((mon != NULL) && (board != ROVER_BOARD_NONE)) {
        for (uint8_t i = 0U; i < SIM_CHAN_COUNT; i++) {
            if ((s_chan_table[i].board == board) && mon->channels[i].seen) {
                uint32_t age_ms = (uint32_t)(now_ms - mon->channels[i].last_rx_ms);

                if (age_ms < timeout_ms) {
                    alive = true;
                    break;
                }
            }
        }
    }

    return alive;
}

void sim_tx_init(sim_tx_gen_t *gen)
{
    if (gen != NULL) {
        for (uint8_t i = 0U; i < SIM_CHAN_COUNT; i++) {
            gen->seq[i] = 0U;
        }
        gen->exclude_boards_mask = SIM_EXCLUDE_NONE_MASK;
    }
}

void sim_tx_set_exclude_mask(sim_tx_gen_t *gen, uint8_t mask)
{
    if (gen != NULL) {
        gen->exclude_boards_mask = mask;
    }
}

bool sim_tx_build_cycle(sim_tx_gen_t *gen,
                        sim_scenario_t scen,
                        uint32_t cycle_idx,
                        rover_can_frame_t out_frames[SIM_MAX_CYCLE_FRAMES],
                        uint8_t *out_count)
{
    bool ok = false;

    if ((gen != NULL) && (out_frames != NULL) && (out_count != NULL)) {
        *out_count = 0U;

        switch (scen) {
            case SIM_SCEN_NOMINAL: {
                /* Rotazione 12 cicli (240 ms): 0x39 (3U) e 0x38 (1U) ogni 80 ms (< 100 ms H7),
                 * tutti gli altri 6 ID (0x32, 0x33, 0x3B, 0x41, 0x50, 0x58) ogni 240 ms. */
                static const uint32_t s_slow_aux[12] = {
                    3U, 1U, 4U, 5U, 3U, 1U, 6U, 9U, 3U, 1U, 10U, 11U
                };
                /* Slot 0 & 1 (20 ms): CMD_H7 (0x20) + G0_WHEEL_STATE (0x40, G4 timeout 25 ms) */
                sim_tx_add_cmd_h7(gen, (int16_t)SIM_NOMINAL_V_MMS,
                                  (uint8_t)ROVER_MODE_NORMAL, 1U, out_frames, out_count);
                sim_tx_add_nominal_aux(gen, 8U, out_frames, out_count);
                /* Slot 2 & 3 (40 ms, < ROVER_TIMEOUT_BOARD_MS = 100 ms):
                 * pari: CMD_G4 (0x21) + H7_TOF_DIST (0x30)
                 * dispari: ESP32_JOYSTICK (0x3A) + H7_ATTITUDE_TOF (0x31, imu_status=0) */
                if ((cycle_idx % 2U) == 0U) {
                    sim_tx_add_cmd_g4(gen, (int16_t)SIM_NOMINAL_V_MMS,
                                      (uint8_t)ROVER_MODE_NORMAL, 1U, out_frames, out_count);
                    sim_tx_add_nominal_aux(gen, 0U, out_frames, out_count);
                } else {
                    sim_tx_add_nominal_aux(gen, 7U, out_frames, out_count);
                    sim_tx_add_nominal_aux(gen, 2U, out_frames, out_count);
                }
                /* Slot 4: rotazione 12 cicli con 0x38/0x39 a 80 ms per liveness H7 */
                sim_tx_add_nominal_aux(gen, s_slow_aux[cycle_idx % 12U], out_frames, out_count);
                ok = true;
                break;
            }

            case SIM_SCEN_H7_FAIL: {
                if (cycle_idx == 0U) {
                    struct rover_isolate_g4_t iso;
                    uint8_t raw[ROVER_CAN_DLC] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
                    (void)rover_isolate_g4_init(&iso);
                    iso.target_board = (uint8_t)ROVER_BOARD_H7;
                    iso.reason = 1U;
                    iso.fault_code = 0x0001U;
                    (void)rover_isolate_g4_pack(raw, &iso, ROVER_CAN_DLC);
                    sim_tx_append(gen, (uint16_t)ROVER_ISOLATE_G4_FRAME_ID, raw, out_frames, out_count);
                }
                sim_tx_add_cmd_g4(gen, (int16_t)SIM_DEGRADED_V_MMS,
                                  (uint8_t)ROVER_MODE_DEGRADED_L1, 2U, out_frames, out_count);
                /* Mantieni vivi G0 (0x40 ogni 20 ms) ed ESP32 (0x3A ogni 40 ms) */
                sim_tx_add_nominal_aux(gen, 8U, out_frames, out_count);
                if ((cycle_idx % 2U) == 0U) {
                    sim_tx_add_nominal_aux(gen, 7U, out_frames, out_count);
                    sim_tx_add_nominal_aux(gen, 1U, out_frames, out_count);
                } else {
                    sim_tx_add_nominal_aux(gen, 3U, out_frames, out_count);
                    sim_tx_add_nominal_aux(gen, 6U, out_frames, out_count);
                }
                ok = true;
                break;
            }

            case SIM_SCEN_G4_FAIL: {
                if (cycle_idx == 0U) {
                    struct rover_isolate_h7_t iso;
                    uint8_t raw[ROVER_CAN_DLC] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
                    (void)rover_isolate_h7_init(&iso);
                    iso.target_board = (uint8_t)ROVER_BOARD_G4;
                    iso.reason = 1U;
                    iso.fault_code = 0x0002U;
                    (void)rover_isolate_h7_pack(raw, &iso, ROVER_CAN_DLC);
                    sim_tx_append(gen, (uint16_t)ROVER_ISOLATE_H7_FRAME_ID, raw, out_frames, out_count);
                }
                sim_tx_add_cmd_h7(gen, (int16_t)SIM_DEGRADED_V_MMS,
                                  (uint8_t)ROVER_MODE_DEGRADED_L1, 2U, out_frames, out_count);
                /* Mantieni vivi G0 (0x40 ogni 20 ms) ed ESP32 (0x3A ogni 40 ms) -> H7 resta DEGRADED */
                sim_tx_add_nominal_aux(gen, 8U, out_frames, out_count);
                if ((cycle_idx % 2U) == 0U) {
                    sim_tx_add_nominal_aux(gen, 7U, out_frames, out_count);
                    sim_tx_add_nominal_aux(gen, 0U, out_frames, out_count);
                } else {
                    sim_tx_add_nominal_aux(gen, 2U, out_frames, out_count);
                    sim_tx_add_nominal_aux(gen, 5U, out_frames, out_count);
                }
                ok = true;
                break;
            }

            case SIM_SCEN_DISAGREE:
                sim_tx_add_cmd_h7(gen, (int16_t)SIM_NOMINAL_V_MMS,
                                  (uint8_t)ROVER_MODE_NORMAL, 1U, out_frames, out_count);
                sim_tx_add_cmd_g4(gen, (int16_t)SIM_DISAGREE_G4_V_MMS,
                                  (uint8_t)ROVER_MODE_NORMAL, 1U, out_frames, out_count);
                sim_tx_add_nominal_aux(gen, 8U, out_frames, out_count);
                if ((cycle_idx % 2U) == 0U) {
                    sim_tx_add_nominal_aux(gen, 7U, out_frames, out_count);
                    sim_tx_add_nominal_aux(gen, 1U, out_frames, out_count);
                } else {
                    sim_tx_add_nominal_aux(gen, 3U, out_frames, out_count);
                    sim_tx_add_nominal_aux(gen, 0U, out_frames, out_count);
                }
                ok = true;
                break;

            case SIM_SCEN_DUAL_FAIL:
                /* Silenzio intenzionale di H7 e G4 sul bus CAN */
                ok = true;
                break;

            case SIM_SCEN_FAULT_INJ: {
                if (cycle_idx == 0U) {
                    struct rover_estop_h7_t e_h7;
                    struct rover_estop_g4_t e_g4;
                    struct rover_estop_esp32_t e_esp;
                    uint8_t raw[ROVER_CAN_DLC] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};

                    (void)rover_estop_h7_init(&e_h7);
                    e_h7.reason = 1U;
                    e_h7.source_board = (uint8_t)ROVER_BOARD_H7;
                    (void)rover_estop_h7_pack(raw, &e_h7, ROVER_CAN_DLC);
                    sim_tx_append(gen, (uint16_t)ROVER_ESTOP_H7_FRAME_ID, raw, out_frames, out_count);

                    (void)rover_estop_g4_init(&e_g4);
                    e_g4.reason = 1U;
                    e_g4.source_board = (uint8_t)ROVER_BOARD_G4;
                    (void)rover_estop_g4_pack(raw, &e_g4, ROVER_CAN_DLC);
                    sim_tx_append(gen, (uint16_t)ROVER_ESTOP_G4_FRAME_ID, raw, out_frames, out_count);

                    (void)rover_estop_esp32_init(&e_esp);
                    e_esp.reason = 1U;
                    e_esp.source_board = (uint8_t)ROVER_BOARD_ESP32;
                    (void)rover_estop_esp32_pack(raw, &e_esp, ROVER_CAN_DLC);
                    sim_tx_append(gen, (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID, raw, out_frames, out_count);
                } else {
                    struct rover_estop_h7_t e_h7;
                    uint8_t raw[ROVER_CAN_DLC] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};

                    (void)rover_estop_h7_init(&e_h7);
                    e_h7.reason = 1U;
                    e_h7.source_board = (uint8_t)ROVER_BOARD_H7;
                    (void)rover_estop_h7_pack(raw, &e_h7, ROVER_CAN_DLC);
                    sim_tx_append(gen, (uint16_t)ROVER_ESTOP_H7_FRAME_ID, raw, out_frames, out_count);

                    sim_tx_add_fault_cmd_h7(gen, cycle_idx - 1U, out_frames, out_count);
                    sim_tx_add_fault_g4_sonar(gen, cycle_idx - 1U, out_frames, out_count);
                }
                ok = true;
                break;
            }

            default:
                ok = false;
                break;
        }
    }

    return ok;
}
