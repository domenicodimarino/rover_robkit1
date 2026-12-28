/**
 * @file test_sim_protocol.c
 * @brief Unit test host per sim_protocol (19 ID rover.dbc, 6 scenari T38, monitor T30).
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

#include "sim_protocol.h"

static uint32_t g_pass = 0U;
static uint32_t g_fail = 0U;

static void check(bool cond, const char *name)
{
    if (cond) {
        g_pass++;
        printf("[PASS] %s\n", name);
    } else {
        g_fail++;
        printf("[FAIL] %s\n", name);
    }
}

static void feed_batch(sim_rx_monitor_t *mon,
                       const rover_can_frame_t batch[SIM_MAX_CYCLE_FRAMES],
                       uint8_t count,
                       uint32_t now_ms,
                       uint32_t *ok_cnt,
                       uint32_t *err_cnt)
{
    for (uint8_t i = 0U; i < count; i++) {
        sim_rx_status_t st = sim_rx_process_frame(mon, &batch[i], now_ms);
        if (st == SIM_RX_OK) {
            if (ok_cnt != NULL) {
                (*ok_cnt)++;
            }
        } else {
            if (err_cnt != NULL) {
                (*err_cnt)++;
            }
        }
    }
}

static void test_null_and_channel_table(void)
{
    sim_rx_monitor_t mon;
    sim_tx_gen_t gen;
    rover_can_frame_t f = {0};
    rover_can_frame_t batch[SIM_MAX_CYCLE_FRAMES];
    uint8_t idx = 0U;
    uint8_t count = 0U;

    sim_rx_init(NULL);
    sim_tx_init(NULL);
    sim_rx_init(&mon);
    sim_tx_init(&gen);

    check(sim_rx_process_frame(NULL, &f, 0U) == SIM_RX_ERR_DLC, "null mon safe");
    check(sim_rx_process_frame(&mon, NULL, 0U) == SIM_RX_ERR_DLC, "null frame safe");
    check(!sim_tx_build_cycle(NULL, SIM_SCEN_NOMINAL, 0U, batch, &count), "null gen safe");
    check(!sim_tx_build_cycle(&gen, (sim_scenario_t)99, 0U, batch, &count), "invalid scen rejected");

    /* DLC != 8 e ID sconosciuto */
    f.id = (uint16_t)ROVER_CMD_H7_FRAME_ID;
    f.dlc = 4U;
    check(sim_rx_process_frame(&mon, &f, 10U) == SIM_RX_ERR_DLC, "reject dlc != 8");
    check(mon.total_dlc_err == 1U, "dlc_err counter incremented");

    f.id = 0x777U;
    f.dlc = ROVER_CAN_DLC;
    check(sim_rx_process_frame(&mon, &f, 20U) == SIM_RX_ERR_UNKNOWN_ID, "reject unknown ID");
    check(mon.total_unknown_id == 1U, "unknown_id counter incremented");

    /* Tutti i 19 canali devono mappare in modo biunivoco */
    bool all_mapped = true;
    for (uint8_t i = 0U; i < SIM_CHAN_COUNT; i++) {
        uint16_t cid = sim_rx_channel_id(i);
        if ((cid == 0U) || (!sim_rx_id_to_index(cid, &idx)) || (idx != i)) {
            all_mapped = false;
        }
    }
    check(all_mapped, "all 19 rover.dbc channels map bijectively");
    check(sim_rx_channel_id(SIM_CHAN_COUNT) == 0U, "out-of-range channel id returns 0");
    check(strcmp(sim_rx_channel_name(SIM_CHAN_COUNT), "UNKNOWN") == 0, "out-of-range channel name");
}

static void test_all_six_scenarios_and_19_ids(void)
{
    sim_rx_monitor_t mon;
    sim_tx_gen_t gen;
    rover_can_frame_t batch[SIM_MAX_CYCLE_FRAMES];
    uint8_t count = 0U;
    uint32_t ok_cnt = 0U;
    uint32_t err_cnt = 0U;
    uint32_t t_ms = 1000U;

    sim_rx_init(&mon);
    sim_tx_init(&gen);

    /* 1. NOMINAL: 12 cicli -> copre tutti i 14 ID nominali (20 ms: 0x20/0x40, 40 ms: 0x21/0x30/0x31/0x3A,
     * 80 ms: 0x38/0x39 per H7, 240 ms: altri 6 aux) */
    uint32_t last_seen_30 = 0U;
    uint32_t last_seen_31 = 0U;
    uint32_t last_seen_38 = 0U;
    uint32_t last_seen_39 = 0U;
    uint32_t last_seen_3a = 0U;
    uint32_t max_gap_30 = 0U;
    uint32_t max_gap_31 = 0U;
    uint32_t max_gap_38 = 0U;
    uint32_t max_gap_39 = 0U;
    uint32_t max_gap_3a = 0U;
    bool imu_status_ok = true;
    bool sonar_health_ok = true;
    for (uint32_t c = 0U; c < 12U; c++) {
        check(sim_tx_build_cycle(&gen, SIM_SCEN_NOMINAL, c, batch, &count), "nominal build");
        for (uint8_t i = 0U; i < count; i++) {
            if (batch[i].id == (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID) {
                if ((last_seen_30 > 0U) && ((t_ms - last_seen_30) > max_gap_30)) {
                    max_gap_30 = t_ms - last_seen_30;
                }
                last_seen_30 = t_ms;
            } else if (batch[i].id == (uint16_t)ROVER_H7_ATTITUDE_TOF_FRAME_ID) {
                struct rover_h7_attitude_tof_t att;
                if ((rover_h7_attitude_tof_unpack(&att, batch[i].data, ROVER_CAN_DLC) != 0) ||
                    (att.imu_status != 0U)) {
                    imu_status_ok = false;
                }
                if ((last_seen_31 > 0U) && ((t_ms - last_seen_31) > max_gap_31)) {
                    max_gap_31 = t_ms - last_seen_31;
                }
                last_seen_31 = t_ms;
            } else if (batch[i].id == (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID) {
                if ((last_seen_38 > 0U) && ((t_ms - last_seen_38) > max_gap_38)) {
                    max_gap_38 = t_ms - last_seen_38;
                }
                last_seen_38 = t_ms;
            } else if (batch[i].id == (uint16_t)ROVER_G4_SONAR_TEMP_FRAME_ID) {
                struct rover_g4_sonar_temp_t st;
                if ((rover_g4_sonar_temp_unpack(&st, batch[i].data, ROVER_CAN_DLC) != 0) ||
                    (st.sonar_health != 0x07U)) {
                    sonar_health_ok = false;
                }
                if ((last_seen_39 > 0U) && ((t_ms - last_seen_39) > max_gap_39)) {
                    max_gap_39 = t_ms - last_seen_39;
                }
                last_seen_39 = t_ms;
            } else if (batch[i].id == (uint16_t)ROVER_ESP32_JOYSTICK_FRAME_ID) {
                if ((last_seen_3a > 0U) && ((t_ms - last_seen_3a) > max_gap_3a)) {
                    max_gap_3a = t_ms - last_seen_3a;
                }
                last_seen_3a = t_ms;
            } else {
                /* altri ID */
            }
        }
        feed_batch(&mon, batch, count, t_ms, &ok_cnt, &err_cnt);
        t_ms += ROVER_PERIOD_SUPERVISOR_MS;
    }
    check(imu_status_ok, "0x31 imu_status == 0 (OK per G4)");
    check(sonar_health_ok, "0x39 sonar_health == 0x07 (all 3 sonars healthy)");
    check((max_gap_30 > 0U) && (max_gap_30 <= 80U), "0x30 H7_TOF_DIST period <= 80 ms");
    check((max_gap_31 > 0U) && (max_gap_31 <= 80U), "0x31 H7_ATTITUDE_TOF period <= 80 ms");
    check((max_gap_38 > 0U) && (max_gap_38 <= 80U), "0x38 G4_SONAR_DIST period <= 80 ms");
    check((max_gap_39 > 0U) && (max_gap_39 <= 80U), "0x39 G4_SONAR_TEMP period <= 80 ms");
    check((max_gap_3a > 0U) && (max_gap_3a <= 80U), "0x3A ESP32_JOYSTICK period <= 80 ms");
    check(err_cnt == 0U, "nominal zero errors");
    check(mon.total_seq_gaps == 0U, "nominal zero seq gaps");
    check(mon.last_h7_v_mms == SIM_NOMINAL_V_MMS, "nominal H7 velocity 180 mm/s");
    check(mon.last_g4_v_mms == SIM_NOMINAL_V_MMS, "nominal G4 velocity 180 mm/s");
    check(mon.last_h7_batt_mv == SIM_BATT_4XAA_MV, "nominal H7 batt 6000 mV (4xAA)");
    check(mon.last_g4_batt_mv == SIM_BATT_4XAA_MV, "nominal G4 batt 6000 mV (4xAA)");
    check(mon.last_esp32_master == (uint8_t)ROVER_MASTER_H7, "nominal ESP32 master H7");
    check(!mon.disagree_active, "nominal no disagreement");
    check(sim_rx_is_board_alive(&mon, ROVER_BOARD_H7, t_ms, 260U), "H7 alive");
    check(sim_rx_is_board_alive(&mon, ROVER_BOARD_G4, t_ms, 260U), "G4 alive");
    check(sim_rx_is_board_alive(&mon, ROVER_BOARD_ESP32, t_ms, 260U), "ESP32 alive");
    check(sim_rx_is_board_alive(&mon, ROVER_BOARD_G0, t_ms, 260U), "G0 alive");

    /* 2. H7_FAIL: cycle 0 emette ISOLATE_G4 + CMD_G4 degradata + G0 (0x40) + ESP32 (0x3A) + 0x38 */
    check(sim_tx_build_cycle(&gen, SIM_SCEN_H7_FAIL, 0U, batch, &count), "h7_fail build");
    check(count == 5U, "h7_fail cycle 0 emits 5 frames (incl. ISOLATE_G4 + G0 + ESP32)");
    feed_batch(&mon, batch, count, t_ms, &ok_cnt, &err_cnt);
    check(mon.last_g4_v_mms == SIM_DEGRADED_V_MMS, "h7_fail G4 velocity 120 mm/s");
    t_ms += ROVER_PERIOD_SUPERVISOR_MS;

    /* 3. G4_FAIL: cycle 0 emette ISOLATE_H7 + CMD_H7 degradata + G0 (0x40) + ESP32 (0x3A) + 0x30 */
    check(sim_tx_build_cycle(&gen, SIM_SCEN_G4_FAIL, 0U, batch, &count), "g4_fail build");
    check(count == 5U, "g4_fail cycle 0 emits 5 frames (incl. ISOLATE_H7 + G0 + ESP32)");
    feed_batch(&mon, batch, count, t_ms, &ok_cnt, &err_cnt);
    check(mon.last_h7_v_mms == SIM_DEGRADED_V_MMS, "g4_fail H7 velocity 120 mm/s");
    t_ms += ROVER_PERIOD_SUPERVISOR_MS;

    /* 4. DISAGREE: |180 - 100| = 80 > 30 mm/s + 0x40 e 0x3A attivi */
    bool disagree_has_40 = false;
    bool disagree_has_3a = false;
    check(sim_tx_build_cycle(&gen, SIM_SCEN_DISAGREE, 0U, batch, &count), "disagree build");
    for (uint8_t i = 0U; i < count; i++) {
        if (batch[i].id == (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID) {
            disagree_has_40 = true;
        } else if (batch[i].id == (uint16_t)ROVER_ESP32_JOYSTICK_FRAME_ID) {
            disagree_has_3a = true;
        } else {
            /* altri ID */
        }
    }
    check(disagree_has_40 && disagree_has_3a, "disagree keeps 0x40 (G0) and 0x3A (ESP32) alive");
    feed_batch(&mon, batch, count, t_ms, &ok_cnt, &err_cnt);
    check(mon.disagree_active, "disagree detected (|180 - 100| > 30 mm/s)");
    t_ms += ROVER_PERIOD_SUPERVISOR_MS;

    /* 5. DUAL_FAIL: silenzio -> dis si azzera su sim_rx_refresh_disagree */
    check(sim_tx_build_cycle(&gen, SIM_SCEN_DUAL_FAIL, 0U, batch, &count), "dual_fail build");
    check(count == 0U, "dual_fail emits 0 frames");
    t_ms += 300U;
    sim_rx_refresh_disagree(&mon, t_ms);
    check(!mon.disagree_active, "dis cleared on H7+G4 silence");
    check(!sim_rx_is_board_alive(&mon, ROVER_BOARD_H7, t_ms, ROVER_TIMEOUT_ESP32_FAILOVER_MS),
          "H7 dead after 300 ms silence");
    check(!sim_rx_is_board_alive(&mon, ROVER_BOARD_G4, t_ms, ROVER_TIMEOUT_ESP32_STOP_MS),
          "G4 dead after 300 ms silence");

    /* 6. FAULT_INJ: cycle 0 = ESTOP H7/G4/ESP32 validi; cycles 1..3 = CRC, SEQ_DUP, SEQ_OLD su 0x20 e 0x38 */
    check(sim_tx_build_cycle(&gen, SIM_SCEN_FAULT_INJ, 0U, batch, &count), "fault_inj c0 build");
    check(count == 3U, "fault_inj c0 emits 3 ESTOP frames");
    feed_batch(&mon, batch, count, t_ms, &ok_cnt, &err_cnt);
    check(err_cnt == 0U, "all 3 ESTOP frames valid");

    for (uint32_t c = 1U; c <= 3U; c++) {
        check(sim_tx_build_cycle(&gen, SIM_SCEN_FAULT_INJ, c, batch, &count), "fault_inj corrupt build");
        check(count == 3U, "fault_inj c>=1 emits ESTOP_H7 + corrupted 0x20 + corrupted 0x38");
        feed_batch(&mon, batch, count, t_ms, &ok_cnt, &err_cnt);
        t_ms += ROVER_PERIOD_SUPERVISOR_MS;
    }
    check(mon.total_crc_err == 2U, "exactly 2 CRC errors injected (0x20 + 0x38)");
    check(mon.total_seq_dup == 2U, "exactly 2 SEQ_DUP errors injected (0x20 + 0x38)");
    check(mon.total_seq_old == 2U, "exactly 2 SEQ_OLD errors injected (0x20 + 0x38)");

    /* Verifica che dopo FAULT_INJ il ritorno a NOMINAL riprenda con seq integra (0 errori extra) */
    uint32_t err_before = mon.total_crc_err + mon.total_seq_dup + mon.total_seq_old;
    check(sim_tx_build_cycle(&gen, SIM_SCEN_NOMINAL, 0U, batch, &count), "post-fault nominal build");
    feed_batch(&mon, batch, count, t_ms, &ok_cnt, &err_cnt);
    uint32_t err_after = mon.total_crc_err + mon.total_seq_dup + mon.total_seq_old;
    check(err_after == err_before, "clean recovery to NOMINAL without seq glitches");

    /* Verifica copertura 19/19 ID rover.dbc */
    uint8_t seen_ids = 0U;
    for (uint8_t i = 0U; i < SIM_CHAN_COUNT; i++) {
        if (mon.channels[i].seen) {
            seen_ids++;
        }
    }
    check(seen_ids == SIM_CHAN_COUNT, "all 19/19 rover.dbc CAN IDs exercised and validated");
}

static void test_liveness_wraparound(void)
{
    sim_rx_monitor_t mon;
    sim_tx_gen_t gen;
    rover_can_frame_t batch[SIM_MAX_CYCLE_FRAMES];
    uint8_t count = 0U;

    sim_rx_init(&mon);
    sim_tx_init(&gen);
    (void)sim_tx_build_cycle(&gen, SIM_SCEN_NOMINAL, 0U, batch, &count);
    (void)sim_rx_process_frame(&mon, &batch[0], 0xFFFFFFA0U);

    check(sim_rx_is_board_alive(&mon, ROVER_BOARD_H7, 0x00000010U, 150U),
          "liveness wraparound alive (112 ms < 150 ms)");
    check(!sim_rx_is_board_alive(&mon, ROVER_BOARD_H7, 0x00000040U, 150U),
          "liveness wraparound expired (160 ms >= 150 ms)");
}

static void test_fast_reboot_seq_resync(void)
{
    sim_rx_monitor_t mon;
    sim_tx_gen_t gen;
    rover_can_frame_t batch[SIM_MAX_CYCLE_FRAMES];
    uint8_t count = 0U;

    sim_rx_init(&mon);
    sim_tx_init(&gen);
    for (uint32_t c = 0U; c < 30U; c++) {
        (void)sim_tx_build_cycle(&gen, SIM_SCEN_NOMINAL, c, batch, &count);
        (void)sim_rx_process_frame(&mon, &batch[0], 100U + (c * 20U));
    }

    /* Simula riavvio scheda: seq riparte da 0 -> 1o e 2o SEQ_OLD, 3o attiva resync */
    sim_tx_init(&gen);
    (void)sim_tx_build_cycle(&gen, SIM_SCEN_NOMINAL, 0U, batch, &count);
    check(sim_rx_process_frame(&mon, &batch[0], 1000U) == SIM_RX_ERR_SEQ_OLD, "reboot seq=0 -> SEQ_OLD 1/3");
    (void)sim_tx_build_cycle(&gen, SIM_SCEN_NOMINAL, 1U, batch, &count);
    check(sim_rx_process_frame(&mon, &batch[0], 1020U) == SIM_RX_ERR_SEQ_OLD, "reboot seq=1 -> SEQ_OLD 2/3");
    (void)sim_tx_build_cycle(&gen, SIM_SCEN_NOMINAL, 2U, batch, &count);
    check(sim_rx_process_frame(&mon, &batch[0], 1040U) == SIM_RX_OK, "reboot seq=2 -> resync 3/3 OK");
    check(mon.total_seq_resyncs == 1U, "total_seq_resyncs == 1");
    (void)sim_tx_build_cycle(&gen, SIM_SCEN_NOMINAL, 3U, batch, &count);
    check(sim_rx_process_frame(&mon, &batch[0], 1060U) == SIM_RX_OK, "post-resync seq=3 OK");
    check(mon.total_seq_gaps == 0U, "resync does not count as seq gap");
}

static bool id_belongs_to_mask(uint16_t id, uint8_t mask)
{
    bool match = false;

    if ((mask & SIM_EXCLUDE_H7_BIT) != 0U) {
        if ((id == (uint16_t)ROVER_ESTOP_H7_FRAME_ID) ||
            (id == (uint16_t)ROVER_ISOLATE_H7_FRAME_ID) ||
            (id == (uint16_t)ROVER_CMD_H7_FRAME_ID) ||
            (id == (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID) ||
            (id == (uint16_t)ROVER_H7_ATTITUDE_TOF_FRAME_ID) ||
            (id == (uint16_t)ROVER_H7_HEADING_IMU_FRAME_ID) ||
            (id == (uint16_t)ROVER_H7_HEALTH_FRAME_ID)) {
            match = true;
        }
    }
    if ((mask & SIM_EXCLUDE_G4_BIT) != 0U) {
        if ((id == (uint16_t)ROVER_ESTOP_G4_FRAME_ID) ||
            (id == (uint16_t)ROVER_ISOLATE_G4_FRAME_ID) ||
            (id == (uint16_t)ROVER_CMD_G4_FRAME_ID) ||
            (id == (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID) ||
            (id == (uint16_t)ROVER_G4_SONAR_TEMP_FRAME_ID) ||
            (id == (uint16_t)ROVER_G4_HEALTH_FRAME_ID)) {
            match = true;
        }
    }
    if ((mask & SIM_EXCLUDE_ESP32_BIT) != 0U) {
        if ((id == (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID) ||
            (id == (uint16_t)ROVER_ESP32_JOYSTICK_FRAME_ID) ||
            (id == (uint16_t)ROVER_ESP32_STATUS_FRAME_ID)) {
            match = true;
        }
    }
    if ((mask & SIM_EXCLUDE_G0_BIT) != 0U) {
        if ((id == (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID) ||
            (id == (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID) ||
            (id == (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID)) {
            match = true;
        }
    }

    return match;
}

static void verify_board_exclusion(uint8_t mask, const char *label)
{
    sim_tx_gen_t gen;
    rover_can_frame_t batch[SIM_MAX_CYCLE_FRAMES];
    uint8_t count = 0U;
    bool leaked = false;
    bool other_emitted = false;
    const sim_scenario_t scens[5] = {
        SIM_SCEN_NOMINAL,
        SIM_SCEN_H7_FAIL,
        SIM_SCEN_G4_FAIL,
        SIM_SCEN_DISAGREE,
        SIM_SCEN_FAULT_INJ
    };

    sim_tx_init(&gen);
    sim_tx_set_exclude_mask(&gen, mask);
    for (uint8_t s = 0U; s < 5U; s++) {
        uint32_t n_cycles = (scens[s] == SIM_SCEN_NOMINAL) ? 12U : 4U;
        for (uint32_t c = 0U; c < n_cycles; c++) {
            (void)sim_tx_build_cycle(&gen, scens[s], c, batch, &count);
            for (uint8_t i = 0U; i < count; i++) {
                if (id_belongs_to_mask(batch[i].id, mask)) {
                    leaked = true;
                } else {
                    other_emitted = true;
                }
            }
        }
    }
    check(!leaked && other_emitted, label);
}

static void test_exclude_real_board_and_seq_gaps(void)
{
    sim_rx_monitor_t mon;
    sim_tx_gen_t gen;
    rover_can_frame_t batch[SIM_MAX_CYCLE_FRAMES];
    uint8_t count = 0U;

    /* 1. Esclusione selettiva di ciascuna delle 4 board su tutti gli scenari */
    verify_board_exclusion(SIM_EXCLUDE_H7_BIT, "SIM_EXCLUDE_H7_BIT suppresses all H7 IDs across all scenarios");
    verify_board_exclusion(SIM_EXCLUDE_G4_BIT, "SIM_EXCLUDE_G4_BIT suppresses all G4 IDs across all scenarios");
    verify_board_exclusion(SIM_EXCLUDE_ESP32_BIT, "SIM_EXCLUDE_ESP32_BIT suppresses all ESP32 IDs across all scenarios");
    verify_board_exclusion(SIM_EXCLUDE_G0_BIT, "SIM_EXCLUDE_G0_BIT suppresses all G0 IDs across all scenarios");

    /* 2. Rilevamento salti di sequenza (T30): droppa 1 frame su 2 -> seq_gaps == 3 */
    sim_rx_init(&mon);
    sim_tx_init(&gen);
    for (uint32_t c = 0U; c < 7U; c++) {
        (void)sim_tx_build_cycle(&gen, SIM_SCEN_NOMINAL, c, batch, &count);
        if ((c % 2U) == 0U) {
            /* Consegnati seq 0, 2, 4, 6 -> 3 frame persi (1, 3, 5) */
            check(sim_rx_process_frame(&mon, &batch[0], 100U + (c * 20U)) == SIM_RX_OK,
                  "seq gap frame accepted");
        }
    }
    uint8_t idx_cmd_h7 = 0U;
    (void)sim_rx_id_to_index((uint16_t)ROVER_CMD_H7_FRAME_ID, &idx_cmd_h7);
    check(mon.channels[idx_cmd_h7].seq_gaps == 3U, "channel seq_gaps == 3 on 50% packet loss");
    check(mon.total_seq_gaps == 3U, "total_seq_gaps == 3");

    /* 3. Perdita multipla consecutiva (3 frame di fila persi: seq 0 -> seq 4) -> seq_gaps == 3, non 1 */
    sim_rx_init(&mon);
    sim_tx_init(&gen);
    for (uint32_t c = 0U; c < 5U; c++) {
        (void)sim_tx_build_cycle(&gen, SIM_SCEN_NOMINAL, c, batch, &count);
        if ((c == 0U) || (c == 4U)) {
            check(sim_rx_process_frame(&mon, &batch[0], 100U + (c * 20U)) == SIM_RX_OK,
                  "burst gap frame accepted");
        }
    }
    check(mon.channels[idx_cmd_h7].seq_gaps == 3U, "channel seq_gaps == 3 on 3-frame burst loss");
    check(mon.total_seq_gaps == 3U, "total_seq_gaps == 3 on 3-frame burst loss");
}

int main(void)
{
    test_null_and_channel_table();
    test_all_six_scenarios_and_19_ids();
    test_liveness_wraparound();
    test_fast_reboot_seq_resync();
    test_exclude_real_board_and_seq_gaps();

    printf("\nRisultato unit test esp32_sim: %lu/%lu PASS, %lu FAIL\n",
           (unsigned long)g_pass,
           (unsigned long)(g_pass + g_fail),
           (unsigned long)g_fail);
    return (g_fail == 0U) ? 0 : 1;
}
