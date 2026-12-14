/**
 * @file    test_g4_host.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Suite di unit test su host PC per parametri e moduli puri STM32G4 (T06).
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>

#include "rover_params.h"
#include "g4_hw_params.h"
#include "g4_sensors_math.h"
#include "g4_mode.h"
#include "g4_timing.h"
#include "g4_can_link.h"
#include "g4_sonar_sched.h"
#include "g4_env_monitor.h"
#include "g4_safety_demo.h"

static int g_tests_run = 0;
static int g_tests_failed = 0;

#define ASSERT_TRUE(expr) do { \
    g_tests_run++; \
    if (!(expr)) { \
        fprintf(stderr, "[FAIL] %s:%d: condizione falsa: %s\n", __FILE__, __LINE__, #expr); \
        g_tests_failed++; \
    } \
} while (0)

#define ASSERT_EQ_INT(expected, actual) do { \
    int32_t _e = (int32_t)(expected); \
    int32_t _a = (int32_t)(actual); \
    g_tests_run++; \
    if (_e != _a) { \
        fprintf(stderr, "[FAIL] %s:%d: atteso %ld, ottenuto %ld\n", \
                __FILE__, __LINE__, (long)_e, (long)_a); \
        g_tests_failed++; \
    } \
} while (0)

#define ASSERT_NEAR_INT(expected, actual, tol) do { \
    int32_t _e = (int32_t)(expected); \
    int32_t _a = (int32_t)(actual); \
    int32_t _diff = (_a >= _e) ? (_a - _e) : (_e - _a); \
    g_tests_run++; \
    if (_diff > (int32_t)(tol)) { \
        fprintf(stderr, "[FAIL] %s:%d: atteso %ld +/- %ld, ottenuto %ld\n", \
                __FILE__, __LINE__, (long)_e, (long)(tol), (long)_a); \
        g_tests_failed++; \
    } \
} while (0)

static void test_rover_params_invariants(void)
{
    ASSERT_TRUE(ROVER_SONAR_SUDDEN_MM < ROVER_SONAR_EMERG_STOP_MM);
    ASSERT_TRUE(ROVER_SONAR_EMERG_STOP_MM < G4_SONAR_BRAKE_TARGET_MM);
    ASSERT_TRUE(G4_SONAR_BRAKE_TARGET_MM < ROVER_SONAR_SMOOTH_STOP_MM);
    ASSERT_TRUE(ROVER_SONAR_MOVING_MIN_MM < ROVER_SONAR_MOVING_MAX_MM);
    ASSERT_TRUE(ROVER_SONAR_MAX_RANGE_MM >= 3000U);
    ASSERT_TRUE(ROVER_V_DEGRADED_L2_MMS < ROVER_V_DEGRADED_L1_MMS);
    ASSERT_TRUE(ROVER_V_DEGRADED_L1_MMS < ROVER_V_MAX_MMS);
    ASSERT_TRUE(ROVER_TEMP_WARN_DECI_C < ROVER_TEMP_CRIT_DECI_C);
    ASSERT_TRUE(G4_TEMP_HYST_DECI_C > 0);
    ASSERT_TRUE(G4_BATT_CRIT_MV < G4_BATT_WARN_MV);
    ASSERT_TRUE(ROVER_BATT_CRIT_PCT < ROVER_BATT_WARN_PCT);
    ASSERT_TRUE(ROVER_TIMEOUT_BOARD_MS < ROVER_TIMEOUT_ESP32_FAILOVER_MS);
    ASSERT_TRUE(ROVER_TIMEOUT_ESP32_FAILOVER_MS < ROVER_TIMEOUT_ESP32_STOP_MS);
    ASSERT_TRUE(ROVER_TIMEOUT_ESP32_STOP_MS < ROVER_TIMEOUT_G0_WATCHDOG_MS);
    ASSERT_TRUE(ROVER_TIMEOUT_G0_WATCHDOG_MS <= 250U);
}

static void test_battery_conversion(void)
{
    /* 0 V -> 0 mV */
    ASSERT_EQ_INT(0, g4_adc_to_batt_mv(0U));

    /* Pacco 6x AA a 9,0 V: con partitore 33k/10k (1:4,3), V_pin = 2093 mV -> ADC ~ 2597 */
    ASSERT_NEAR_INT(9000, g4_adc_to_batt_mv(2597U), 20);

    /* Pre-allarme 7,2 V -> V_pin = 1674 mV -> ADC ~ 2077 */
    ASSERT_NEAR_INT(G4_BATT_WARN_MV, g4_adc_to_batt_mv(2077U), 20);

    /* Saturazione oltre 12 bit (4095) */
    ASSERT_EQ_INT(g4_adc_to_batt_mv(4095U), g4_adc_to_batt_mv(5000U));

    /* Stima percentuale su 6x AA (6000..9000 mV) */
    ASSERT_EQ_INT(0, g4_batt_mv_to_pct(6000U));
    ASSERT_EQ_INT(100, g4_batt_mv_to_pct(9000U));
    ASSERT_EQ_INT(100, g4_batt_mv_to_pct(9600U));
    ASSERT_NEAR_INT(50, g4_batt_mv_to_pct(7500U), 1);
}

static void test_tmp36_conversion(void)
{
    /* 0,0 C -> 500 mV -> ADC ~ 620 */
    ASSERT_NEAR_INT(0, g4_adc_to_temp_dc(620U), 5);

    /* 25,0 C -> 750 mV -> ADC ~ 931 */
    ASSERT_NEAR_INT(250, g4_adc_to_temp_dc(931U), 5);

    /* Pre-allarme 45,0 C -> 950 mV -> ADC ~ 1179 */
    ASSERT_NEAR_INT(ROVER_TEMP_WARN_DECI_C, g4_adc_to_temp_dc(1179U), 5);

    /* Stop critico 55,0 C -> 1050 mV -> ADC ~ 1303 */
    ASSERT_NEAR_INT(ROVER_TEMP_CRIT_DECI_C, g4_adc_to_temp_dc(1303U), 5);

    /* Temperatura negativa: -10,0 C -> 400 mV -> ADC ~ 496 */
    ASSERT_NEAR_INT(-100, g4_adc_to_temp_dc(496U), 5);
}

static void test_joystick_deadzone_and_scaling(void)
{
    ASSERT_EQ_INT(0, g4_joy_raw_to_pct10(G4_JOY_ADC_CENTER));
    ASSERT_EQ_INT(0, g4_joy_raw_to_pct10((uint16_t)(G4_JOY_ADC_CENTER + G4_JOY_DEADZONE_RAW - 1U)));
    ASSERT_EQ_INT(0, g4_joy_raw_to_pct10((uint16_t)(G4_JOY_ADC_CENTER - G4_JOY_DEADZONE_RAW + 1U)));

    ASSERT_EQ_INT(1000, g4_joy_raw_to_pct10(G4_ADC_RAW_MAX));
    ASSERT_EQ_INT(-1000, g4_joy_raw_to_pct10(G4_ADC_RAW_MIN));
    ASSERT_EQ_INT(1000, g4_joy_raw_to_pct10(6000U));
}

static void test_sonar_distance_conversion(void)
{
    /* 1000 us -> ~171 mm */
    ASSERT_NEAR_INT(171, g4_sonar_us_to_mm(1000U, 0), 2);

    /* 3,0 m -> eco ~17493 us */
    ASSERT_NEAR_INT(3000, g4_sonar_us_to_mm(17493U, 0), 5);

    /* Offset negativo grande: nessun underflow uint16 */
    ASSERT_EQ_INT(0, g4_sonar_us_to_mm(100U, -50));

    /* Timeout eco oltre G4_SONAR_ECHO_TIMEOUT_US -> satura a G4_SONAR_MAX_VALID_MM */
    ASSERT_EQ_INT(G4_SONAR_MAX_VALID_MM, g4_sonar_us_to_mm(30000U, 0));
}

static void test_embedded_coder_safety_demo(void)
{
    g4_safety_demo_initialize();

    /* Condizioni nominali: NORMAL (1), 250 mm/s */
    g4_safety_demo_U.dist_front_mm = 2000U;
    g4_safety_demo_U.temp_dc       = 250;
    g4_safety_demo_U.batt_mv       = 8400U;
    g4_safety_demo_U.estop_btn     = 0U;
    g4_safety_demo_step();
    ASSERT_EQ_INT(1, g4_safety_demo_Y.sys_mode);
    ASSERT_EQ_INT(ROVER_V_MAX_MMS, g4_safety_demo_Y.vel_limit_mms);

    /* Pre-allarme termico >= 45,0 C -> DEGRADED L1 (2), 120 mm/s */
    g4_safety_demo_U.temp_dc = ROVER_TEMP_WARN_DECI_C;
    g4_safety_demo_step();
    ASSERT_EQ_INT(2, g4_safety_demo_Y.sys_mode);
    ASSERT_EQ_INT(ROVER_V_DEGRADED_L1_MMS, g4_safety_demo_Y.vel_limit_mms);

    /* Isteresi termica: a 43,0 C resta DEGRADED */
    g4_safety_demo_U.temp_dc = 430;
    g4_safety_demo_step();
    ASSERT_EQ_INT(2, g4_safety_demo_Y.sys_mode);

    /* Rientro sotto 42,0 C con batteria >= 7,5 V -> NORMAL */
    g4_safety_demo_U.temp_dc = ROVER_TEMP_WARN_DECI_C - G4_TEMP_HYST_DECI_C;
    g4_safety_demo_step();
    ASSERT_EQ_INT(1, g4_safety_demo_Y.sys_mode);

    /* Temperatura critica >= 55,0 C -> ESTOP (3), 0 mm/s */
    g4_safety_demo_U.temp_dc = ROVER_TEMP_CRIT_DECI_C;
    g4_safety_demo_step();
    ASSERT_EQ_INT(3, g4_safety_demo_Y.sys_mode);
    ASSERT_EQ_INT(0, g4_safety_demo_Y.vel_limit_mms);

    /* Rientro da 55 C a 46 C -> scende in DEGRADED (non NORMAL) */
    g4_safety_demo_U.temp_dc = 460;
    g4_safety_demo_step();
    ASSERT_EQ_INT(2, g4_safety_demo_Y.sys_mode);
    ASSERT_EQ_INT(ROVER_V_DEGRADED_L1_MMS, g4_safety_demo_Y.vel_limit_mms);

    /* Rientro completo a 25 C -> NORMAL */
    g4_safety_demo_U.temp_dc = 250;
    g4_safety_demo_step();
    ASSERT_EQ_INT(1, g4_safety_demo_Y.sys_mode);

    /* Ostacolo < 750 mm -> ESTOP (3), 0 mm/s */
    g4_safety_demo_U.dist_front_mm = (uint16_t)(ROVER_SONAR_EMERG_STOP_MM - 10U);
    g4_safety_demo_step();
    ASSERT_EQ_INT(3, g4_safety_demo_Y.sys_mode);
    ASSERT_EQ_INT(0, g4_safety_demo_Y.vel_limit_mms);

    /* Isteresi ostacolo: a 800 mm (< 850 mm) resta ESTOP */
    g4_safety_demo_U.dist_front_mm = 800U;
    g4_safety_demo_step();
    ASSERT_EQ_INT(3, g4_safety_demo_Y.sys_mode);

    /* Ostacolo allontanato >= 850 mm -> torna NORMAL */
    g4_safety_demo_U.dist_front_mm = G4_SONAR_BRAKE_TARGET_MM;
    g4_safety_demo_step();
    ASSERT_EQ_INT(1, g4_safety_demo_Y.sys_mode);
    ASSERT_EQ_INT(ROVER_V_MAX_MMS, g4_safety_demo_Y.vel_limit_mms);

    /* Pulsante E-Stop ha priorita assoluta */
    g4_safety_demo_U.estop_btn = 1U;
    g4_safety_demo_step();
    ASSERT_EQ_INT(3, g4_safety_demo_Y.sys_mode);
    ASSERT_EQ_INT(0, g4_safety_demo_Y.vel_limit_mms);
}

static void test_g4_mode_state_machine(void)
{
    g4_mode_state_t st;

    g4_mode_init(&st);
    ASSERT_EQ_INT(ROVER_MODE_INIT, st.mode);
    ASSERT_EQ_INT(G4_STOP_NONE, st.stop_reason);
    ASSERT_TRUE(!st.h7_isolated);
    ASSERT_TRUE(!st.tx_inhibited);

    /* INIT -> NORMAL */
    ASSERT_TRUE(g4_mode_start_normal(&st));
    ASSERT_EQ_INT(ROVER_MODE_NORMAL, st.mode);
    ASSERT_TRUE(!g4_mode_start_normal(&st));

    /* NORMAL -> DEGRADED_L1 senza isolare H7, poi ripresa a NORMAL */
    ASSERT_TRUE(g4_mode_enter_degraded(&st, ROVER_MODE_DEGRADED_L1, false));
    ASSERT_EQ_INT(ROVER_MODE_DEGRADED_L1, st.mode);
    ASSERT_TRUE(g4_mode_is_degraded(st.mode));
    ASSERT_TRUE(!g4_mode_request_resume(&st, false, true)); /* non fermo -> rifiutato */
    ASSERT_EQ_INT(1, st.recovery_denied_count);
    ASSERT_TRUE(g4_mode_request_resume(&st, true, true));
    ASSERT_EQ_INT(ROVER_MODE_NORMAL, st.mode);

    /* Isolamento permanente H7: anche dopo STOP e recovery deve restare in DEGRADED_L1 */
    ASSERT_TRUE(g4_mode_enter_degraded(&st, ROVER_MODE_DEGRADED_L1, true));
    ASSERT_TRUE(st.h7_isolated);
    ASSERT_TRUE(g4_mode_enter_degraded(&st, ROVER_MODE_DEGRADED_L2, false));
    ASSERT_EQ_INT(ROVER_MODE_DEGRADED_L2, st.mode);
    g4_mode_enter_stop(&st, G4_STOP_BTN_STOP);
    ASSERT_EQ_INT(ROVER_MODE_STOP, st.mode);
    ASSERT_EQ_INT(G4_STOP_BTN_STOP, st.stop_reason);
    /* Da STOP non si puo passare direttamente a DEGRADED senza recovery */
    ASSERT_TRUE(!g4_mode_enter_degraded(&st, ROVER_MODE_DEGRADED_L1, false));
    /* Recovery con operatore da fermo: torna DEGRADED_L1, non NORMAL */
    ASSERT_TRUE(g4_mode_request_resume(&st, true, true));
    ASSERT_EQ_INT(ROVER_MODE_DEGRADED_L1, st.mode);
    ASSERT_TRUE(st.h7_isolated);

    /* 3 deadline miss -> STOP + tx_inhibited permanente (recovery sempre negato) */
    g4_mode_enter_stop(&st, G4_STOP_DEADLINE_MISS);
    ASSERT_EQ_INT(ROVER_MODE_STOP, st.mode);
    ASSERT_TRUE(st.tx_inhibited);
    ASSERT_TRUE(!g4_mode_request_resume(&st, true, true));
    ASSERT_EQ_INT(ROVER_MODE_STOP, st.mode);
}

static void test_g4_timing_deadlines_precedence_and_csv(void)
{
    g4_timing_ctx_t ctx;
    g4_rtsa_sample_t sample;
    char line[128];
    size_t len;

    g4_timing_ctx_init(&ctx);
    ASSERT_TRUE(g4_timing_get_spec(G4_TASK_STOP) != NULL);
    ASSERT_TRUE(g4_timing_get_spec(G4_TASK_COUNT) == NULL);

    /* 2 miss consecutivi seguiti da 1 job in tempo azzerano il contatore */
    ASSERT_TRUE(!g4_timing_record_job(&ctx, G4_TASK_JOY_TEMP, 100U, 1000U, 1010U, 11500U, &sample));
    ASSERT_EQ_INT(1, sample.missed);
    ASSERT_TRUE(!g4_timing_record_job(&ctx, G4_TASK_JOY_TEMP, 110U, 11000U, 11010U, 21500U, &sample));
    ASSERT_TRUE(!g4_timing_record_job(&ctx, G4_TASK_JOY_TEMP, 120U, 21000U, 21010U, 21400U, &sample));
    ASSERT_EQ_INT(0, sample.missed);
    ASSERT_EQ_INT(0, ctx.stats[G4_TASK_JOY_TEMP].consecutive_misses);

    /* 3 miss consecutivi su task critico attivano il fault */
    ASSERT_TRUE(!g4_timing_record_job(&ctx, G4_TASK_JOY_TEMP, 130U, 31000U, 31010U, 42000U, NULL));
    ASSERT_TRUE(!g4_timing_record_job(&ctx, G4_TASK_JOY_TEMP, 140U, 41000U, 41010U, 52000U, NULL));
    ASSERT_TRUE(g4_timing_record_job(&ctx, G4_TASK_JOY_TEMP, 150U, 51000U, 51010U, 62000U, &sample));
    ASSERT_EQ_INT(3, ctx.stats[G4_TASK_JOY_TEMP].consecutive_misses);

    /* Task non critico (DIAG) non attiva fault nemmeno con 3 miss */
    ASSERT_TRUE(!g4_timing_record_job(&ctx, G4_TASK_DIAG, 200U, 0U, 10U, 110000U, NULL));
    ASSERT_TRUE(!g4_timing_record_job(&ctx, G4_TASK_DIAG, 300U, 0U, 10U, 110000U, NULL));
    ASSERT_TRUE(!g4_timing_record_job(&ctx, G4_TASK_DIAG, 400U, 0U, 10U, 110000U, NULL));

    /* Verifica precedenza Supervision/Degraded -> TX */
    ASSERT_TRUE(!g4_timing_check_tx_precedence(&ctx));
    ASSERT_EQ_INT(1, ctx.precedence_violations);
    ASSERT_EQ_INT(1, g4_timing_mark_producer_done(&ctx));
    ASSERT_TRUE(g4_timing_check_tx_precedence(&ctx));
    ASSERT_TRUE(!g4_timing_check_tx_precedence(&ctx));
    ASSERT_EQ_INT(2, ctx.precedence_violations);

    /* Verifica formato CSV rtsa (log_format.md Sez. 3.5) */
    len = g4_timing_format_csv_line(&sample, line, sizeof(line));
    ASSERT_TRUE(len > 0U);
    ASSERT_EQ_INT(0, strcmp(line, "150,2,1,51000,51010,62000,10990,11000,10000,1\n"));
}

/* =========================================================================
 * 9. Driver CAN G4 puro: g4_can_link (T33)
 * ========================================================================= */
static void test_g4_can_link(void)
{
    g4_can_link_t link;
    g4_can_stats_t st;
    rover_can_frame_t frame;
    uint8_t ext_seq = 254U;

    g4_can_link_init(&link, G4_CAN_MODE_NORMAL);

    /* NULL safety e matrice ID NORMAL */
    ASSERT_EQ_INT(G4_CAN_TX_ERR_NULL, g4_can_link_prepare_tx(NULL, &frame, 100U));
    ASSERT_EQ_INT(G4_CAN_TX_ERR_NULL, g4_can_link_prepare_tx(&link, NULL, 100U));
    ASSERT_EQ_INT(G4_CAN_RX_ERR_NULL, g4_can_link_process_rx(&link, NULL, 100U));
    ASSERT_TRUE(g4_can_link_is_tx_allowed(G4_CAN_MODE_NORMAL, ROVER_G4_SONAR_DIST_FRAME_ID));
    ASSERT_TRUE(g4_can_link_is_tx_allowed(G4_CAN_MODE_NORMAL, ROVER_ESTOP_G4_FRAME_ID));
    ASSERT_TRUE(!g4_can_link_is_tx_allowed(G4_CAN_MODE_NORMAL, ROVER_CMD_H7_FRAME_ID));
    ASSERT_TRUE(g4_can_link_is_rx_allowed(G4_CAN_MODE_NORMAL, ROVER_CMD_H7_FRAME_ID));
    ASSERT_TRUE(g4_can_link_is_rx_allowed(G4_CAN_MODE_NORMAL, ROVER_H7_TOF_DIST_FRAME_ID));
    ASSERT_TRUE(g4_can_link_is_rx_allowed(G4_CAN_MODE_NORMAL, ROVER_G0_WHEEL_STATE_FRAME_ID));
    ASSERT_TRUE(!g4_can_link_is_rx_allowed(G4_CAN_MODE_NORMAL, ROVER_G4_SONAR_DIST_FRAME_ID));
    ASSERT_TRUE(g4_can_link_is_rx_allowed(G4_CAN_MODE_LOOPBACK, ROVER_G4_SONAR_DIST_FRAME_ID));

    /* Pacing 4 ms + bypass immediato ESTOP_G4 (0x11) */
    memset(&frame, 0, sizeof(frame));
    frame.id = ROVER_G4_SONAR_DIST_FRAME_ID;
    frame.dlc = ROVER_CAN_DLC;
    ASSERT_EQ_INT(ROVER_MSG_OK, g4_can_link_finalize_tx(&link, &frame));
    ASSERT_EQ_INT(G4_CAN_TX_OK, g4_can_link_prepare_tx(&link, &frame, 100U));
    g4_can_link_record_tx(&link, 100U);
    ASSERT_EQ_INT(G4_CAN_TX_PACING_WAIT, g4_can_link_prepare_tx(&link, &frame, 101U));
    ASSERT_EQ_INT(G4_CAN_TX_PACING_WAIT, g4_can_link_prepare_tx(&link, &frame, 103U));

    frame.id = ROVER_ESTOP_G4_FRAME_ID;
    ASSERT_EQ_INT(G4_CAN_TX_OK, g4_can_link_prepare_tx(&link, &frame, 103U));
    frame.id = ROVER_G4_SONAR_DIST_FRAME_ID;
    ASSERT_EQ_INT(G4_CAN_TX_OK, g4_can_link_prepare_tx(&link, &frame, 104U));

    /* RX valido da H7 con wrap seq 254..1, errori CRC/dup/old e watchdog 100 ms */
    ASSERT_TRUE(!g4_can_link_is_board_alive(&link, ROVER_BOARD_H7, 200U, ROVER_TIMEOUT_BOARD_MS));
    memset(&frame, 0, sizeof(frame));
    frame.id = ROVER_CMD_H7_FRAME_ID;
    frame.dlc = ROVER_CAN_DLC;
    for (int i = 0; i < 4; i++) {
        ASSERT_EQ_INT(ROVER_MSG_OK, rover_msg_tx_finalize(frame.data, &ext_seq));
        ASSERT_EQ_INT(G4_CAN_RX_OK, g4_can_link_process_rx(&link, &frame, (uint32_t)(200 + i * 20)));
    }
    /* Duplicato (ultimo seq era 1) */
    ASSERT_EQ_INT(G4_CAN_RX_ERR_SEQ_DUP, g4_can_link_process_rx(&link, &frame, 270U));
    /* CRC corrotto */
    frame.data[ROVER_MSG_CRC_INDEX] ^= 0xFFU;
    ASSERT_EQ_INT(G4_CAN_RX_ERR_CRC, g4_can_link_process_rx(&link, &frame, 275U));
    /* Heartbeat H7 ultimo valido a 260 ms: vivo a 359 ms, scaduto a 360 ms */
    ASSERT_TRUE(g4_can_link_is_board_alive(&link, ROVER_BOARD_H7, 359U, ROVER_TIMEOUT_BOARD_MS));
    ASSERT_TRUE(!g4_can_link_is_board_alive(&link, ROVER_BOARD_H7, 360U, ROVER_TIMEOUT_BOARD_MS));

    g4_can_link_get_stats(&link, &st);
    ASSERT_EQ_INT(4, st.rx_frames_ok);
    ASSERT_EQ_INT(1, st.rx_err_seq_dup);
    ASSERT_EQ_INT(1, st.rx_err_crc);
    ASSERT_EQ_INT(2, st.tx_pacing_deferred);
}

/* =========================================================================
 * 10. Scheduler 3 Sonar F-L-F-R e diagnostica: g4_sonar_sched (T33)
 * ========================================================================= */
static void test_g4_sonar_sched(void)
{
    g4_sonar_sched_t s;

    g4_sonar_sched_init(&s);
    /* Verifica sequenza anti-crosstalk F-L-F-R ciclica */
    ASSERT_EQ_INT(G4_SONAR_ID_FRONT, g4_sonar_sched_next_sensor(&s));
    ASSERT_EQ_INT(G4_SONAR_ID_LEFT,  g4_sonar_sched_next_sensor(&s));
    ASSERT_EQ_INT(G4_SONAR_ID_FRONT, g4_sonar_sched_next_sensor(&s));
    ASSERT_EQ_INT(G4_SONAR_ID_RIGHT, g4_sonar_sched_next_sensor(&s));
    ASSERT_EQ_INT(G4_SONAR_ID_FRONT, g4_sonar_sched_next_sensor(&s));

    /* Misura normale frontale (1200 mm) -> nessun sudden_obs */
    g4_sonar_sched_record(&s, G4_SONAR_ID_FRONT, true, 1200U, false, 100U);
    ASSERT_EQ_INT(1200, g4_sonar_sched_get_can_mm(&s, G4_SONAR_ID_FRONT));
    ASSERT_EQ_INT(0, s.sudden_obs_flags);
    ASSERT_EQ_INT(20, g4_sonar_sched_front_age_ms(&s, 120U));

    /* Calo improvviso sotto 700 mm (1200 -> 500 mm) -> sudden_obs attivo */
    g4_sonar_sched_record(&s, G4_SONAR_ID_FRONT, true, 500U, false, 180U);
    ASSERT_TRUE((s.sudden_obs_flags & G4_SUDDEN_FRONT_BIT) != 0U);

    /* Durante rotazione sul posto sudden_obs viene sospeso (Spec. Sez. 4.3) */
    g4_sonar_sched_record(&s, G4_SONAR_ID_LEFT, true, 400U, true, 220U);
    ASSERT_EQ_INT(0, s.sudden_obs_flags & G4_SUDDEN_LEFT_BIT);

    /* 5 timeout consecutivi su RIGHT -> bit health RIGHT = 0 (fault), poi recovery */
    for (uint8_t i = 0U; i < G4_SONAR_FAULT_CONSEC_TO; i++) {
        g4_sonar_sched_record(&s, G4_SONAR_ID_RIGHT, false, G4_SONAR_TIMEOUT_MM, false, 300U + i * 40U);
    }
    ASSERT_EQ_INT(0, s.sonar_health & G4_SONAR_HEALTH_RIGHT_BIT);
    ASSERT_EQ_INT(G4_SONAR_MAX_VALID_MM, g4_sonar_sched_get_can_mm(&s, G4_SONAR_ID_RIGHT));
    g4_sonar_sched_record(&s, G4_SONAR_ID_RIGHT, true, 1500U, false, 600U);
    ASSERT_TRUE((s.sonar_health & G4_SONAR_HEALTH_RIGHT_BIT) != 0U);
    ASSERT_EQ_INT(255, g4_sonar_sched_front_age_ms(&s, 1000U));
}

/* =========================================================================
 * 11. Monitor analogico TMP36 / batteria / joystick: g4_env_monitor (T33)
 * ========================================================================= */
static void test_g4_env_monitor(void)
{
    g4_env_monitor_t m;
    /* ADC grezzi nominali: joy centro 2048, temp 25 C (~931), batt 9.0V (~2599) */
    const uint16_t raw_joy_ok  = 2048U;
    const uint16_t raw_t_25c   = 931U;
    const uint16_t raw_t_46c   = 1191U;  /* ~960 mV -> 46.0 C */
    const uint16_t raw_t_43c   = 1154U;  /* ~930 mV -> 43.0 C (in isteresi) */
    const uint16_t raw_t_41c   = 1129U;  /* ~910 mV -> 41.0 C (sotto isteresi) */
    const uint16_t raw_t_56c   = 1316U;  /* ~1060 mV -> 56.0 C */
    const uint16_t raw_b_full  = 2599U;  /* ~9000 mV -> 100% */
    const uint16_t raw_b_20pct = 1906U;  /* ~6600 mV -> 20% */
    const uint16_t raw_b_5pct  = 1776U;  /* ~6150 mV -> 5% */

    g4_env_monitor_init(&m);
    g4_env_monitor_update(&m, raw_joy_ok, raw_joy_ok, raw_t_25c, raw_b_full, 10U);
    ASSERT_EQ_INT(ROVER_TEMP_OK, m.temp_alarm);
    ASSERT_EQ_INT(G4_BATT_OK, m.batt_alarm);
    ASSERT_TRUE(!g4_env_monitor_requires_degraded(&m));
    ASSERT_TRUE(!g4_env_monitor_requires_stop(&m));

    /* Temp >= 45 C per 2990 ms -> ancora OK; a 3000 ms -> WARN */
    g4_env_monitor_update(&m, raw_joy_ok, raw_joy_ok, raw_t_46c, raw_b_full, 2990U);
    ASSERT_EQ_INT(ROVER_TEMP_OK, m.temp_alarm);
    g4_env_monitor_update(&m, raw_joy_ok, raw_joy_ok, raw_t_46c, raw_b_full, 10U);
    ASSERT_EQ_INT(ROVER_TEMP_WARN, m.temp_alarm);
    ASSERT_TRUE(g4_env_monitor_requires_degraded(&m));

    /* Isteresi 3 C: a 43 C resta WARN, a 41 C torna OK */
    g4_env_monitor_update(&m, raw_joy_ok, raw_joy_ok, raw_t_43c, raw_b_full, 100U);
    ASSERT_EQ_INT(ROVER_TEMP_WARN, m.temp_alarm);
    g4_env_monitor_update(&m, raw_joy_ok, raw_joy_ok, raw_t_41c, raw_b_full, 100U);
    ASSERT_EQ_INT(ROVER_TEMP_OK, m.temp_alarm);

    /* Temp >= 55 C per 5000 ms -> CRIT latched -> requires_stop */
    g4_env_monitor_update(&m, raw_joy_ok, raw_joy_ok, raw_t_56c, raw_b_full, 5000U);
    ASSERT_EQ_INT(ROVER_TEMP_CRIT, m.temp_alarm);
    ASSERT_TRUE(g4_env_monitor_requires_stop(&m));
    g4_env_monitor_update(&m, raw_joy_ok, raw_joy_ok, raw_t_25c, raw_b_full, 1000U);
    ASSERT_EQ_INT(ROVER_TEMP_CRIT, m.temp_alarm);

    /* Batteria <= 25% per 2 s -> WARN; <= 10% per 2 s -> CRIT latched */
    g4_env_monitor_init(&m);
    g4_env_monitor_update(&m, raw_joy_ok, raw_joy_ok, raw_t_25c, raw_b_20pct, 1990U);
    ASSERT_EQ_INT(G4_BATT_OK, m.batt_alarm);
    g4_env_monitor_update(&m, raw_joy_ok, raw_joy_ok, raw_t_25c, raw_b_20pct, 10U);
    ASSERT_EQ_INT(G4_BATT_WARN, m.batt_alarm);
    g4_env_monitor_update(&m, raw_joy_ok, raw_joy_ok, raw_t_25c, raw_b_5pct, 2000U);
    ASSERT_EQ_INT(G4_BATT_CRIT, m.batt_alarm);
    ASSERT_TRUE(g4_env_monitor_requires_stop(&m));

    /* Guasto joystick (raw < 100) per 90 ms OK, a 100 ms -> joy_fault + STOP */
    g4_env_monitor_init(&m);
    g4_env_monitor_update(&m, 20U, raw_joy_ok, raw_t_25c, raw_b_full, 90U);
    ASSERT_TRUE(!m.joy_fault);
    g4_env_monitor_update(&m, 20U, raw_joy_ok, raw_t_25c, raw_b_full, 10U);
    ASSERT_TRUE(m.joy_fault);
    ASSERT_TRUE(g4_env_monitor_requires_stop(&m));
    ASSERT_TRUE((m.fault_flags & G4_ENV_FAULT_JOYSTICK) != 0U);
}

int main(void)
{
    test_rover_params_invariants();
    test_battery_conversion();
    test_tmp36_conversion();
    test_joystick_deadzone_and_scaling();
    test_sonar_distance_conversion();
    test_embedded_coder_safety_demo();
    test_g4_mode_state_machine();
    test_g4_timing_deadlines_precedence_and_csv();
    test_g4_can_link();
    test_g4_sonar_sched();
    test_g4_env_monitor();

    printf("Unit test G4 host: %d asserzioni eseguite, %d fallite.\n",
           g_tests_run, g_tests_failed);
    return (g_tests_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}
