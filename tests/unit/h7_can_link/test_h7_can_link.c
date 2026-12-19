/**
 * @file    test_h7_can_link.c
 * @author  Edmondo (P1 - STM32H7)
 * @brief   Unit test su PC del protocollo CAN della H7.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "h7_can_link.h"
#include "rover.h"

static int g_pass = 0;
static int g_fail = 0;

static void check(bool cond, const char *label)
{
    if (cond) {
        g_pass++;
    } else {
        g_fail++;
        (void)fprintf(stderr, "[FAIL] %s\n", label);
    }
}

/* ---------- Nodi simulati: ogni ID ha la sua sequenza ---------- */

static uint8_t g_seq[0x80];

static rover_can_frame_t seal(uint16_t id, const uint8_t *payload)
{
    rover_can_frame_t f = {0};

    f.id = id;
    f.dlc = ROVER_CAN_DLC;
    (void)memcpy(f.data, payload, ROVER_CAN_DLC);
    (void)rover_msg_tx_finalize(f.data, &g_seq[id]);
    return f;
}

static rover_can_frame_t f_sonar(uint8_t health, int16_t temp_dc)
{
    struct rover_g4_sonar_temp_t m = {0};
    uint8_t d[8] = {0};

    m.sonar_health = health;
    m.temp_deci_c = temp_dc;
    (void)rover_g4_sonar_temp_pack(d, &m, sizeof(d));
    return seal(ROVER_G4_SONAR_TEMP_FRAME_ID, d);
}

static rover_can_frame_t f_dist(uint16_t f, uint16_t l, uint16_t r)
{
    struct rover_g4_sonar_dist_t m = {0};
    uint8_t d[8] = {0};

    m.sonar_front_mm = f;
    m.sonar_left_mm = l;
    m.sonar_right_mm = r;
    (void)rover_g4_sonar_dist_pack(d, &m, sizeof(d));
    return seal(ROVER_G4_SONAR_DIST_FRAME_ID, d);
}

static rover_can_frame_t f_joy(uint8_t health, uint8_t buttons, int16_t v, int16_t w)
{
    struct rover_esp32_joystick_t m = {0};
    uint8_t d[8] = {0};

    m.joy_health = health;
    m.buttons_state = buttons;
    m.joy_v_permille = v;
    m.joy_w_permille = w;
    (void)rover_esp32_joystick_pack(d, &m, sizeof(d));
    return seal(ROVER_ESP32_JOYSTICK_FRAME_ID, d);
}

static rover_can_frame_t f_wheel(uint8_t faults, int16_t left, int16_t right)
{
    struct rover_g0_wheel_state_t m = {0};
    uint8_t d[8] = {0};

    m.g0_fault_flags = faults;
    m.v_left_mms = left;
    m.v_right_mms = right;
    (void)rover_g0_wheel_state_pack(d, &m, sizeof(d));
    return seal(ROVER_G0_WHEEL_STATE_FRAME_ID, d);
}

static rover_can_frame_t f_empty(uint16_t id)
{
    uint8_t d[8] = {0};

    return seal(id, d);
}

static h7_can_rx_status_t rx(h7_can_link_t *c, rover_can_frame_t f, uint32_t now)
{
    return h7_can_link_on_rx(c, &f, now);
}

static h7_can_inputs_t inputs(h7_can_link_t *c, uint32_t now)
{
    h7_can_inputs_t in;

    h7_can_link_get_inputs(c, now, &in);
    return in;
}

static h7_can_outputs_t out_mode(h7_can_mode_t mode, uint8_t level)
{
    h7_can_outputs_t o = {0};

    o.mode = mode;
    o.speed_level = level;
    return o;
}

/* Invia tutto cio' che e' pronto a ogni ms in [from, to); registra istante e ID. */
typedef struct {
    uint32_t          ms[64];
    rover_can_frame_t f[64];
    bool              urgent[64];
    int               n;
} sent_t;

static void run_tx(h7_can_link_t *c, uint32_t from, uint32_t to, sent_t *s)
{
    for (uint32_t t = from; t != to; t++) {
        rover_can_frame_t f;
        bool urgent = false;

        if (h7_can_link_tx_peek(c, t, &f, &urgent) && (s->n < 64)) {
            s->ms[s->n] = t;
            s->f[s->n] = f;
            s->urgent[s->n] = urgent;
            s->n++;
            h7_can_link_tx_commit(c, f.id, t);
        }
    }
}

static int count_id(const sent_t *s, uint16_t id)
{
    int n = 0;

    for (int i = 0; i < s->n; i++) {
        n += (s->f[i].id == id) ? 1 : 0;
    }
    return n;
}

static struct rover_cmd_h7_t sent_cmd(h7_can_mode_t mode, uint8_t level, int16_t v, int16_t w)
{
    h7_can_link_t c;
    h7_can_outputs_t o = out_mode(mode, level);
    struct rover_cmd_h7_t m = {0};
    sent_t s = {0};

    o.v_cmd_mms = v;
    o.omega_cmd_mrads = w;
    o.brake_mode = ROVER_BRAKE_SMOOTH;
    h7_can_link_init(&c, 0U);
    h7_can_link_set_outputs(&c, &o, 0U);
    run_tx(&c, 0U, 20U, &s);
    for (int i = 0; i < s.n; i++) {
        if (s.f[i].id == ROVER_CMD_H7_FRAME_ID) {
            (void)rover_cmd_h7_unpack(&m, s.f[i].data, 8U);
        }
    }
    return m;
}

/* ---------- Ricezione ---------- */

static void test_args_and_defaults(void)
{
    h7_can_link_t c;
    h7_can_inputs_t in;
    rover_can_frame_t f = f_sonar(7U, 250);
    bool urgent = false;

    h7_can_link_init(NULL, 0U);
    h7_can_link_get_inputs(NULL, 0U, &in);
    h7_can_link_set_outputs(NULL, NULL, 0U);
    h7_can_link_tx_commit(NULL, 0U, 0U);
    h7_can_link_init(&c, 0U);
    check(h7_can_link_on_rx(NULL, &f, 0U) == H7_CAN_RX_ERR_ARG, "rx ctx nullo");
    check(h7_can_link_on_rx(&c, NULL, 0U) == H7_CAN_RX_ERR_ARG, "rx frame nullo");
    check(!h7_can_link_tx_peek(&c, 0U, NULL, &urgent), "tx frame nullo");
    check(!h7_can_link_tx_peek(&c, 0U, &f, &urgent), "niente da inviare prima del primo ciclo");

    in = inputs(&c, 0U);
    check(!in.g4_msg_valid && !in.esp_msg_valid && !in.g4_sonar_ok, "all'avvio nessuna scheda viva");
    check(!in.joypad_ok && !in.double_click, "all'avvio joypad assente");
    check(!in.enc_fault && !in.motor_fault && !in.driver_fault, "all'avvio nessun guasto G0");
    check((in.temp_c > 24.9F) && (in.temp_c < 25.1F), "all'avvio 25 gradi");
}

static void test_rx_checks(void)
{
    h7_can_link_t c;
    rover_can_frame_t f;
    static const uint16_t accepted[12] = { 0x11U, 0x12U, 0x19U, 0x21U, 0x38U, 0x39U,
                                           0x3AU, 0x3BU, 0x40U, 0x41U, 0x50U, 0x58U };

    h7_can_link_init(&c, 0U);
    for (uint16_t id = 0U; id < 0x80U; id++) {
        bool expected = false;

        for (int i = 0; i < 12; i++) {
            expected = expected || (accepted[i] == id);
        }
        check((rx(&c, f_empty(id), 1U) == H7_CAN_RX_OK) == expected, "ID accettati");
    }
    check(c.stats.rx_ok == 12U, "12 messaggi accettati");
    check(c.stats.rx_ignored == 116U, "gli altri ignorati");
    check(c.stats.rx_events == 3U, "3 eventi registrati");

    f = f_sonar(7U, 250);
    f.dlc = 7U;
    check(rx(&c, f, 2U) == H7_CAN_RX_ERR_LEN, "lunghezza 7");
    f.dlc = 15U;
    check(rx(&c, f, 2U) == H7_CAN_RX_ERR_LEN, "lunghezza 15");
    f.dlc = 8U;
    for (int bit = 0; bit < 64; bit++) {
        rover_can_frame_t bad = f;

        bad.data[bit / 8] ^= (uint8_t)(1U << (bit % 8));
        check(rx(&c, bad, 2U) == H7_CAN_RX_ERR_CRC, "un bit rovinato");
    }
    (void)inputs(&c, 2U);
    check(!inputs(&c, 3U).g4_msg_valid, "i messaggi scartati non tengono viva la G4");
    check(rx(&c, f, 3U) == H7_CAN_RX_OK, "messaggio buono dopo gli scarti");
    check(rx(&c, f, 4U) == H7_CAN_RX_ERR_SEQ, "stesso messaggio ripetuto");
}

static void test_seq_restart(void)
{
    h7_can_link_t c;

    h7_can_link_init(&c, 0U);
    g_seq[ROVER_G4_SONAR_TEMP_FRAME_ID] = 60U;
    check(rx(&c, f_sonar(7U, 250), 0U) == H7_CAN_RX_OK, "seq 60");
    g_seq[ROVER_G4_SONAR_TEMP_FRAME_ID] = 0U;
    check(rx(&c, f_sonar(7U, 250), 100U) == H7_CAN_RX_ERR_SEQ, "seq tornata indietro: scartato");
    check(rx(&c, f_sonar(7U, 250), 499U) == H7_CAN_RX_ERR_SEQ, "a 499 ms ancora scartato");
    check(rx(&c, f_sonar(7U, 250), 500U) == H7_CAN_RX_OK, "dopo 500 ms di silenzio si riparte");
    g_seq[ROVER_G4_SONAR_TEMP_FRAME_ID] = 255U;
    h7_can_link_init(&c, 0U);
    check(rx(&c, f_sonar(7U, 250), 0U) == H7_CAN_RX_OK, "seq 255");
    check(rx(&c, f_sonar(7U, 250), 20U) == H7_CAN_RX_OK, "seq 0 dopo 255");
}

static void test_g4(void)
{
    h7_can_link_t c;
    h7_can_inputs_t in;

    h7_can_link_init(&c, 0U);
    (void)rx(&c, f_empty(ROVER_CMD_G4_FRAME_ID), 1U);
    (void)rx(&c, f_dist(1000U, 2000U, 3000U), 5U);
    in = inputs(&c, 20U);
    check(!in.g4_msg_valid, "G4 non viva prima del primo 0x39");
    check(in.sonar_dist_valid && (in.sonar_front_mm == 1000U) && (in.sonar_left_mm == 2000U) &&
          (in.sonar_right_mm == 3000U), "distanze lette");

    (void)rx(&c, f_sonar(7U, 473), 21U);
    in = inputs(&c, 40U);
    check(in.g4_msg_valid && in.g4_sonar_ok, "G4 viva dal primo 0x39");
    check((in.temp_c > 47.29F) && (in.temp_c < 47.31F), "temperatura 47,3");
    check(!inputs(&c, 60U).g4_msg_valid, "un messaggio vale per un solo passo");

    for (uint8_t h = 0U; h < 8U; h++) {
        (void)rx(&c, f_sonar(h, -105), 61U);
        in = inputs(&c, 62U);
        check(in.g4_sonar_ok == (h == 7U), "sonar ok solo con tutti e tre");
    }
    check((in.temp_c > -10.51F) && (in.temp_c < -10.49F), "temperatura negativa");

    (void)rx(&c, f_empty(ROVER_G4_HEALTH_FRAME_ID), 150U);
    check(inputs(&c, 160U).g4_sonar_ok, "0x39 vecchio di 99 ms ancora buono");
    (void)rx(&c, f_empty(ROVER_G4_HEALTH_FRAME_ID), 160U);
    in = inputs(&c, 161U);
    check(in.g4_msg_valid && (!in.g4_sonar_ok), "G4 viva ma 0x39 fermo da 100 ms: sonar non ok");
    check(!in.sonar_dist_valid, "distanze vecchie non valide");
    check((in.temp_c > -10.51F) && (in.temp_c < -10.49F), "si tiene l'ultima temperatura");
}

static void test_joypad(void)
{
    h7_can_link_t c;
    h7_can_inputs_t in;

    h7_can_link_init(&c, 0U);
    (void)rx(&c, f_joy(1U, 0x08U, 500, -300), 0U);
    in = inputs(&c, 1U);
    check(in.esp_msg_valid && in.joypad_ok && in.double_click && (!in.click_180), "doppio click");
    check((in.joy_v_permille == 500) && (in.joy_w_permille == -300), "levetta");
    check(!inputs(&c, 2U).esp_msg_valid, "ESP32: un messaggio vale per un solo passo");
    (void)rx(&c, f_joy(1U, 0x04U, 0, 0), 2U);
    in = inputs(&c, 3U);
    check(in.click_180 && (!in.double_click), "click 180");
    (void)rx(&c, f_joy(0U, 0x08U, 900, 900), 4U);
    in = inputs(&c, 5U);
    check(in.esp_msg_valid && (!in.joypad_ok), "joypad scollegato ma ESP32 viva");
    check((!in.double_click) && (in.joy_v_permille == 0), "comandi a zero se scollegato");
    (void)rx(&c, f_joy(2U, 0U, 0, 0), 6U);
    check(!inputs(&c, 7U).joypad_ok, "joypad guasto");
    (void)rx(&c, f_joy(1U, 0U, 700, 0), 10U);
    check(inputs(&c, 109U).joypad_ok, "0x3A a 99 ms buono");
    (void)rx(&c, f_empty(ROVER_ESP32_STATUS_FRAME_ID), 109U);
    in = inputs(&c, 110U);
    check(in.esp_msg_valid && (!in.joypad_ok) && (in.joy_v_permille == 0), "0x3A fermo da 100 ms");
}

static void test_g0(void)
{
    h7_can_link_t c;
    h7_can_inputs_t in;

    for (unsigned flags = 0U; flags < 256U; flags++) {
        bool enc_l = (flags & 0x04U) != 0U;
        bool enc_r = (flags & 0x08U) != 0U;

        h7_can_link_init(&c, 0U);
        (void)rx(&c, f_wheel((uint8_t)flags, 100, -50), 0U);
        in = inputs(&c, 1U);
        check(in.driver_fault == ((flags & 0x83U) != 0U), "driver o 6 V");
        check(in.enc_fault == (enc_l || enc_r), "encoder");
        check(in.motor_fault == (((flags & 0x30U) != 0U) || (enc_l && enc_r)), "stallo o due encoder");
    }
    check(in.wheel_valid && (in.wheel_left_mms == 100) && (in.wheel_right_mms == -50), "velocita' ruote");

    h7_can_link_init(&c, 1000U);
    check(!inputs(&c, 2999U).motor_fault, "G0 mai visto: 1999 ms ancora buono");
    check(inputs(&c, 3000U).motor_fault, "G0 mai visto: guasto a 2 s");

    h7_can_link_init(&c, 0U);
    (void)rx(&c, f_wheel(0U, 100, 100), 10U);
    check(!inputs(&c, 259U).motor_fault, "G0 muto da 249 ms");
    in = inputs(&c, 260U);
    check(in.motor_fault && (!in.wheel_valid) && (in.wheel_left_mms == 0), "G0 muto da 250 ms: guasto");
    h7_can_link_init(&c, 0U);
    (void)rx(&c, f_wheel(0x01U, 0, 0), 10U);
    check(inputs(&c, 900U).driver_fault, "l'ultimo guasto noto resta");
}

static void test_message_in_future(void)
{
    h7_can_link_t c;
    h7_can_inputs_t in;

    h7_can_link_init(&c, 0U);
    (void)rx(&c, f_wheel(0U, 100, 100), 1021U);
    in = inputs(&c, 1020U);
    check(!in.motor_fault && in.wheel_valid, "G0 a 1021 usata dal passo a 1020");
    check((in.wheel_left_mms == 100) && (in.wheel_right_mms == 100), "velocita' del messaggio futuro");

    h7_can_link_init(&c, 0U);
    (void)rx(&c, f_sonar(7U, 250), 1021U);
    in = inputs(&c, 1020U);
    check(in.g4_msg_valid && in.g4_sonar_ok, "G4 a 1021 usata dal passo a 1020");

    h7_can_link_init(&c, 1021U);
    in = inputs(&c, 1020U);
    check(!in.motor_fault, "avvio dopo il passo: G0 non dato per muto");
}

static void test_isolated(void)
{
    h7_can_link_t c;
    struct rover_esp32_status_t m = {0};
    uint8_t d[8] = {0};

    h7_can_link_init(&c, 0U);
    m.isolated_mask = 2U;
    (void)rover_esp32_status_pack(d, &m, sizeof(d));
    (void)rx(&c, seal(ROVER_ESP32_STATUS_FRAME_ID, d), 0U);
    check(!inputs(&c, 1U).h7_isolated, "esclusa la G4, non la H7");
    m.isolated_mask = 1U;
    (void)rover_esp32_status_pack(d, &m, sizeof(d));
    (void)rx(&c, seal(ROVER_ESP32_STATUS_FRAME_ID, d), 2U);
    check(inputs(&c, 3U).h7_isolated, "esclusa la H7");
}

/* ---------- Trasmissione ---------- */

static void test_tx_cycle(uint32_t t0)
{
    static const uint16_t order[5] = { 0x20U, 0x30U, 0x31U, 0x32U, 0x33U };
    h7_can_link_t c;
    h7_can_outputs_t o = out_mode(H7_CAN_MODE_OPERATIONAL, 0U);
    sent_t s = {0};

    h7_can_link_init(&c, t0);
    for (uint32_t k = 0U; k < 10U; k++) {
        h7_can_link_set_outputs(&c, &o, t0 + (k * 20U));
        run_tx(&c, t0 + (k * 20U), t0 + ((k + 1U) * 20U), &s);
    }
    check(s.n == 50, "5 messaggi per ciclo");
    for (int i = 0; i < s.n; i++) {
        check(s.f[i].id == order[i % 5], "ordine di invio");
        check((uint32_t)(s.ms[i] - t0) == ((uint32_t)i * 4U), "uno ogni 4 ms");
        check(s.f[i].data[6] == (uint8_t)(i / 5), "sequenza per ID");
        check(rover_crc8(s.f[i].data, 7U) == s.f[i].data[7], "CRC");
        check((s.f[i].dlc == 8U) && (!s.urgent[i]), "8 byte, non urgente");
    }
    check((c.stats.tx_ok == 50U) && (c.stats.tx_missed == 0U), "nessuno perso");
}

static void test_tx_busy(void)
{
    h7_can_link_t c;
    h7_can_outputs_t o = out_mode(H7_CAN_MODE_OPERATIONAL, 0U);
    rover_can_frame_t a;
    rover_can_frame_t b;
    bool urgent = false;
    sent_t s = {0};

    h7_can_link_init(&c, 0U);
    h7_can_link_set_outputs(&c, &o, 0U);
    check(h7_can_link_tx_peek(&c, 0U, &a, &urgent), "pronto");
    check(h7_can_link_tx_peek(&c, 1U, &b, &urgent) && (memcmp(a.data, b.data, 8U) == 0) &&
          (a.id == b.id), "controller occupato: stesso messaggio e stessa sequenza");
    h7_can_link_set_outputs(&c, &o, 20U);
    check(c.stats.tx_missed == 5U, "ciclo saltato contato");
    run_tx(&c, 20U, 40U, &s);
    check((s.n == 5) && (s.f[0].data[6] == 0U), "nessun buco di sequenza");

    /* Task fermo per 12 ms: i messaggi in ritardo non partono tutti insieme. */
    s.n = 0;
    h7_can_link_set_outputs(&c, &o, 40U);
    run_tx(&c, 52U, 60U, &s);
    for (int i = 1; i < s.n; i++) {
        check((s.ms[i] - s.ms[i - 1]) >= 3U, "almeno 3 ms tra due messaggi");
    }
    check(s.n == 3, "recupero graduale");
}

static void test_tx_cmd(void)
{
    struct rover_cmd_h7_t m;

    m = sent_cmd(H7_CAN_MODE_INIT, 3U, 200, 500);
    check((m.op_mode == 0U) && (m.fsm_state == 0U) && (m.v_cmd_mms == 0) && (m.omega_cmd_mrads == 0), "INIT fermo");
    m = sent_cmd(H7_CAN_MODE_OPERATIONAL, 0U, 200, -500);
    check((m.op_mode == 1U) && (m.fsm_state == 1U) && (m.v_cmd_mms == 200) && (m.omega_cmd_mrads == -500) &&
          (m.brake_mode == 1U), "OPERATIONAL");
    m = sent_cmd(H7_CAN_MODE_OPERATIONAL, 0U, 32767, 32767);
    check((m.v_cmd_mms == 250) && (m.omega_cmd_mrads == 2000), "limite 0,25 m/s e 2 rad/s");
    m = sent_cmd(H7_CAN_MODE_OPERATIONAL, 0U, -32768, -32768);
    check((m.v_cmd_mms == -250) && (m.omega_cmd_mrads == -2000), "limiti negativi");
    m = sent_cmd(H7_CAN_MODE_DEGRADED, 1U, 200, 0);
    check((m.op_mode == 2U) && (m.fsm_state == 2U) && (m.v_cmd_mms == 120), "DEGRADED livello 1");
    m = sent_cmd(H7_CAN_MODE_DEGRADED, 2U, 200, 0);
    check((m.op_mode == 3U) && (m.fsm_state == 2U) && (m.v_cmd_mms == 100), "DEGRADED livello 2");
    m = sent_cmd(H7_CAN_MODE_DEGRADED, 0U, 200, 0);
    check(m.v_cmd_mms == 100, "DEGRADED con livello incoerente: il piu' lento");
    m = sent_cmd(H7_CAN_MODE_FAULT_STOP, 3U, 200, 500);
    check((m.op_mode == 4U) && (m.fsm_state == 3U) && (m.brake_mode == 2U) && (m.v_cmd_mms == 0) &&
          (m.omega_cmd_mrads == 0), "FAULT_STOP fermo");
    m = sent_cmd((h7_can_mode_t)9, 0U, 200, 500);
    check((m.op_mode == 4U) && (m.fsm_state == 3U) && (m.v_cmd_mms == 0), "modo sconosciuto = stop");
}

static void test_tx_payload(void)
{
    h7_can_link_t c;
    h7_can_outputs_t o = out_mode(H7_CAN_MODE_OPERATIONAL, 0U);
    struct rover_h7_tof_dist_t d = {0};
    struct rover_h7_attitude_tof_t a = {0};
    struct rover_h7_heading_imu_t i = {0};
    struct rover_h7_health_t h = {0};
    sent_t s = {0};

    o.tof_front_mm = 65535U;
    o.tof_left_mm = 150U;
    o.tof_right_mm = 4000U;
    o.tof_flags = H7_TOF_FLAG_OK | H7_TOF_FLAG_CLIFF;
    o.imu_status = 3U;
    o.pitch_cdeg = -2001;
    o.roll_cdeg = 150;
    o.heading_cdeg = 35999U;
    o.yaw_rate_mrads = -1234;
    o.accel_x_mg = 980;
    o.batt_mv = 7400U;
    o.batt_pct = 55U;
    o.fault_flags = 0xA55AU;
    h7_can_link_init(&c, 0U);
    h7_can_link_set_outputs(&c, &o, 0U);
    run_tx(&c, 0U, 20U, &s);
    (void)rover_h7_tof_dist_unpack(&d, s.f[1].data, 8U);
    (void)rover_h7_attitude_tof_unpack(&a, s.f[2].data, 8U);
    (void)rover_h7_heading_imu_unpack(&i, s.f[3].data, 8U);
    (void)rover_h7_health_unpack(&h, s.f[4].data, 8U);
    check((d.tof_front_mm == 4000U) && (d.tof_left_mm == 150U) && (d.tof_right_mm == 4000U), "0x30");
    check((a.pitch_cdeg == -2001) && (a.roll_cdeg == 150) && (a.tof_flags == 9U) && (a.imu_status == 3U), "0x31");
    check((i.heading_cdeg == 35999U) && (i.yaw_rate_mrads == -1234) && (i.accel_x_mg == 980), "0x32");
    check((h.batt_mv == 7400U) && (h.batt_pct == 55U) && (h.fault_flags == 0xA55AU), "0x33");

    /* ToF guasto confermato: il bit 5 arriva alla G4 cosi' come lo da' il modello T24. */
    o.tof_flags = H7_TOF_FLAG_SENSOR_FAULT | H7_TOF_FLAG_CLIFF;
    (void)memset(&s, 0, sizeof(s));
    h7_can_link_set_outputs(&c, &o, 100U);
    run_tx(&c, 100U, 120U, &s);
    (void)rover_h7_attitude_tof_unpack(&a, s.f[2].data, 8U);
    check((a.tof_flags == 0x28U) && ((a.tof_flags & H7_TOF_FLAG_SENSOR_FAULT) != 0U), "0x31 con ToF guasto");
}

static void test_stop_and_isolate(void)
{
    h7_can_link_t c;
    h7_can_outputs_t o = out_mode(H7_CAN_MODE_OPERATIONAL, 0U);
    struct rover_estop_h7_t e = {0};
    struct rover_isolate_h7_t iso = {0};
    sent_t s = {0};
    int stops = 0;

    h7_can_link_init(&c, 0U);
    h7_can_link_set_outputs(&c, &o, 0U);
    run_tx(&c, 0U, 10U, &s);
    check(count_id(&s, 0x10U) == 0, "nessuno stop in marcia");

    /* FAULT_STOP a 20 ms, per 200 ms. */
    s.n = 0;
    o.mode = H7_CAN_MODE_FAULT_STOP;
    o.speed_level = 3U;
    o.stop_reason = 42U;
    o.fault_flags = 0x0102U;
    for (uint32_t t = 20U; t < 220U; t += 20U) {
        h7_can_link_set_outputs(&c, &o, t);
        run_tx(&c, t, t + 20U, &s);
    }
    check((s.f[0].id == 0x10U) && (s.ms[0] == 20U) && s.urgent[0], "stop subito e urgente");
    (void)rover_estop_h7_unpack(&e, s.f[0].data, 8U);
    check((e.reason == 42U) && (e.source_board == 1U) && (e.fault_mask == 0x0102U), "contenuto dello stop");
    for (int i = 0; i < s.n; i++) {
        if (s.f[i].id == 0x10U) {
            check(s.ms[i] == (20U + ((uint32_t)stops * 50U)), "stop ogni 50 ms");
            stops++;
        }
    }
    check(stops == 4, "4 stop in 200 ms");
    check(count_id(&s, 0x20U) == 10, "0x20 continua in FAULT_STOP");

    /* G4 persa: 3 richieste di esclusione, una sola volta. */
    s.n = 0;
    o = out_mode(H7_CAN_MODE_DEGRADED, 1U);
    o.g4_lost = true;
    h7_can_link_init(&c, 0U);
    for (uint32_t t = 0U; t < 240U; t += 20U) {
        h7_can_link_set_outputs(&c, &o, t);
        run_tx(&c, t, t + 20U, &s);
    }
    check(count_id(&s, 0x18U) == 3, "3 esclusioni della G4");
    check(s.f[0].id == 0x18U, "esclusione subito");
    (void)rover_isolate_h7_unpack(&iso, s.f[0].data, 8U);
    check(iso.target_board == 2U, "bersaglio G4");
}

/* ---------- Bus disturbato ---------- */

static void test_noisy_bus(void)
{
    h7_can_link_t c;
    uint32_t rng = 12345U;
    uint32_t t;
    uint32_t gap = 0U;
    uint32_t gap_max = 0U;
    uint32_t wrong = 0U;

    h7_can_link_init(&c, 0U);
    for (t = 0U; t < 200000U; t += 20U) {
        rover_can_frame_t f = f_sonar(7U, 300);
        h7_can_inputs_t in;

        rng = (rng * 1103515245U) + 12345U;
        if (((rng >> 16U) % 10U) == 0U) {
            f.data[(rng >> 20U) % 8U] ^= 0x10U;   /* 10 % rovinati */
        }
        if (((rng >> 8U) % 20U) != 0U) {          /* 5 % persi */
            (void)rx(&c, f, t);
        }
        in = inputs(&c, t + 10U);
        gap = in.g4_msg_valid ? 0U : (gap + 1U);
        gap_max = (gap > gap_max) ? gap : gap_max;
        if (c.rx[1].seen && ((in.temp_c < 29.9F) || (in.temp_c > 30.1F))) {
            wrong++;
        }
    }
    check(wrong == 0U, "nessun dato rovinato passa");
    check(c.stats.rx_err_crc > 500U, "rovinati contati");
    check(c.stats.rx_err_seq == 0U, "i messaggi persi non bloccano la sequenza");
    (void)printf("bus disturbato: %u scartati per CRC, massimo %u passi di silenzio\n",
                 (unsigned)c.stats.rx_err_crc, (unsigned)gap_max);
}

int main(void)
{
    test_args_and_defaults();
    test_rx_checks();
    test_seq_restart();
    test_g4();
    test_joypad();
    test_g0();
    test_message_in_future();
    test_isolated();
    test_tx_cycle(0U);
    test_tx_cycle(0xFFFFFFD0U); /* il contatore dei ms ricomincia da zero durante la prova */
    test_tx_busy();
    test_tx_cmd();
    test_tx_payload();
    test_stop_and_isolate();
    test_noisy_bus();

    (void)printf("H7 CAN link: %d PASS, %d FAIL\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
