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
    ASSERT_TRUE(ROVER_TIMEOUT_ESP32_STOP_MS < ROVER_TIMEOUT_G0_CMD_MS);
    ASSERT_TRUE(ROVER_TIMEOUT_G0_CMD_MS <= 250U);
}

static void test_battery_conversion(void)
{
    /* 0 V -> 0 mV */
    ASSERT_EQ_INT(0, g4_adc_to_batt_mv(0U));

    /* Pacco 4x AA a 6,0 V: con partitore 33k/10k (1:4,3), V_pin = 1395 mV -> ADC ~ 1732 */
    ASSERT_NEAR_INT(6000, g4_adc_to_batt_mv(1732U), 20);

    /* Pre-allarme 25% (4,5 V su 4x AA) -> V_pin = 1047 mV -> ADC ~ 1299 */
    ASSERT_NEAR_INT(G4_BATT_WARN_MV, g4_adc_to_batt_mv(1299U), 20);
    ASSERT_EQ_INT(25, g4_batt_mv_to_pct(G4_BATT_WARN_MV));
    ASSERT_EQ_INT(10, g4_batt_mv_to_pct(G4_BATT_CRIT_MV));
    ASSERT_EQ_INT(30, g4_batt_mv_to_pct((uint16_t)(G4_BATT_WARN_MV + G4_BATT_HYST_MV)));

    /* Saturazione oltre 12 bit (4095) */
    ASSERT_EQ_INT(g4_adc_to_batt_mv(4095U), g4_adc_to_batt_mv(5000U));

    /* Stima percentuale su 4x AA (4000..6000 mV) */
    ASSERT_EQ_INT(0, g4_batt_mv_to_pct(4000U));
    ASSERT_EQ_INT(100, g4_batt_mv_to_pct(6000U));
    ASSERT_EQ_INT(100, g4_batt_mv_to_pct(6400U));
    ASSERT_NEAR_INT(50, g4_batt_mv_to_pct(5000U), 1);
}

static void test_mcu_temp_conversion(void)
{
    /* Calibrazione tipica STM32G474 (TS_CAL1=1038 @ 30 C, TS_CAL2=1379 @ 130 C, VREF=3,3 V) */
    g4_sensors_set_temp_cal(G4_MCU_TEMP_CAL1_TYP_RAW, G4_MCU_TEMP_CAL2_TYP_RAW);

    /* 0,0 C -> raw_3v ~ 936 -> raw_3v3 ~ 851 */
    ASSERT_NEAR_INT(0, g4_adc_to_temp_dc(851U), 5);

    /* 25,0 C -> raw_3v ~ 1021 -> raw_3v3 ~ 928 */
    ASSERT_NEAR_INT(250, g4_adc_to_temp_dc(928U), 5);

    /* 30,0 C (TS_CAL1) -> raw_3v = 1038 -> raw_3v3 = 944 */
    ASSERT_NEAR_INT(300, g4_adc_to_temp_dc(944U), 5);

    /* Pre-allarme 45,0 C -> raw_3v ~ 1089 -> raw_3v3 ~ 990 */
    ASSERT_NEAR_INT(ROVER_TEMP_WARN_DECI_C, g4_adc_to_temp_dc(990U), 5);

    /* Stop critico 55,0 C -> raw_3v ~ 1123 -> raw_3v3 ~ 1021 */
    ASSERT_NEAR_INT(ROVER_TEMP_CRIT_DECI_C, g4_adc_to_temp_dc(1021U), 5);

    /* 130,0 C (TS_CAL2) -> raw_3v = 1379 -> raw_3v3 = 1254 */
    ASSERT_NEAR_INT(1300, g4_adc_to_temp_dc(1254U), 5);

    /* Calibrazione custom esplicita e fallback su parametri non validi */
    ASSERT_NEAR_INT(300, g4_adc_to_mcu_temp_dc(909U, 1000U, 1300U), 5);
    ASSERT_NEAR_INT(1300, g4_adc_to_mcu_temp_dc(1182U, 1000U, 1300U), 5);
    ASSERT_NEAR_INT(300, g4_adc_to_mcu_temp_dc(944U, 1200U, 1000U), 5);

    /* Verifica che g4_sensors_set_temp_cal applichi davvero i valori ROM caricati */
    g4_sensors_set_temp_cal(1000U, 1300U);
    ASSERT_NEAR_INT(300, g4_adc_to_temp_dc(909U), 5);
    ASSERT_NEAR_INT(1300, g4_adc_to_temp_dc(1182U), 5);

    /* Valori invertiti o nulli ripristinano i tipici da datasheet */
    g4_sensors_set_temp_cal(1300U, 1000U);
    ASSERT_NEAR_INT(300, g4_adc_to_temp_dc(944U), 5);
    g4_sensors_set_temp_cal(0U, 0U);
    ASSERT_NEAR_INT(300, g4_adc_to_temp_dc(944U), 5);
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
    ASSERT_TRUE(!g4_timing_record_job(&ctx, G4_TASK_TEMP, 100U, 1000U, 1010U, 11500U, &sample));
    ASSERT_EQ_INT(1, sample.missed);
    ASSERT_TRUE(!g4_timing_record_job(&ctx, G4_TASK_TEMP, 110U, 11000U, 11010U, 21500U, &sample));
    ASSERT_TRUE(!g4_timing_record_job(&ctx, G4_TASK_TEMP, 120U, 21000U, 21010U, 21400U, &sample));
    ASSERT_EQ_INT(0, sample.missed);
    ASSERT_EQ_INT(0, ctx.stats[G4_TASK_TEMP].consecutive_misses);

    /* 3 miss consecutivi su task critico attivano il fault */
    ASSERT_TRUE(!g4_timing_record_job(&ctx, G4_TASK_TEMP, 130U, 31000U, 31010U, 42000U, NULL));
    ASSERT_TRUE(!g4_timing_record_job(&ctx, G4_TASK_TEMP, 140U, 41000U, 41010U, 52000U, NULL));
    ASSERT_TRUE(g4_timing_record_job(&ctx, G4_TASK_TEMP, 150U, 51000U, 51010U, 62000U, &sample));
    ASSERT_EQ_INT(3, ctx.stats[G4_TASK_TEMP].consecutive_misses);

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
 * 9. Scheduler 3 Sonar F-L-F-R e diagnostica: g4_sonar_sched (T33)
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
    /* 10 letture consecutive in spazio aperto (OPEN_SPACE) su FRONT -> sensore SANO (no DEGRADED!) */
    for (uint8_t i = 0U; i < 10U; i++) {
        g4_sonar_sched_record_status(&s, G4_SONAR_ID_FRONT, G4_SONAR_READ_OPEN_SPACE,
                                     0U, false, 650U + (uint32_t)i * 40U);
    }
    ASSERT_TRUE((s.sonar_health & G4_SONAR_HEALTH_FRONT_BIT) != 0U);
    ASSERT_EQ_INT(0, s.consec_timeout[G4_SONAR_ID_FRONT]);
    ASSERT_EQ_INT(G4_SONAR_MAX_VALID_MM, g4_sonar_sched_get_can_mm(&s, G4_SONAR_ID_FRONT));
    ASSERT_EQ_INT(0, s.sudden_obs_flags & G4_SUDDEN_FRONT_BIT);
    ASSERT_EQ_INT(10, g4_sonar_sched_front_age_ms(&s, 1020U));

    /* 5 guasti HW consecutivi su RIGHT -> fault, poi recupero anche tramite OPEN_SPACE */
    for (uint8_t i = 0U; i < G4_SONAR_FAULT_CONSEC_TO; i++) {
        g4_sonar_sched_record_status(&s, G4_SONAR_ID_RIGHT, G4_SONAR_READ_HW_FAULT,
                                     G4_SONAR_TIMEOUT_MM, false, 1100U + (uint32_t)i * 40U);
    }
    ASSERT_EQ_INT(0, s.sonar_health & G4_SONAR_HEALTH_RIGHT_BIT);
    g4_sonar_sched_record_status(&s, G4_SONAR_ID_RIGHT, G4_SONAR_READ_OPEN_SPACE, 0U, false, 1400U);
    ASSERT_TRUE((s.sonar_health & G4_SONAR_HEALTH_RIGHT_BIT) != 0U);
    ASSERT_EQ_INT(0, s.consec_timeout[G4_SONAR_ID_RIGHT]);
    ASSERT_EQ_INT(G4_SONAR_MAX_VALID_MM, g4_sonar_sched_get_can_mm(&s, G4_SONAR_ID_RIGHT));
}

/* =========================================================================
 * 11. Monitor analogico temperatura MCU / batteria / joystick: g4_env_monitor (T33)
 * ========================================================================= */
static void test_g4_env_monitor(void)
{
    g4_env_monitor_t m;
    /* ADC grezzi nominali: joy centro 2048, temp MCU interna (TS_CAL tipici), batt 4x AA 6.0 V (~1733) */
    const uint16_t raw_joy_ok  = 2048U;
    const uint16_t raw_t_25c   = 928U;   /* ~25.1 C */
    const uint16_t raw_t_46c   = 994U;   /* ~46.1 C (>= 45 C WARN) */
    const uint16_t raw_t_43c   = 984U;   /* ~42.9 C (in isteresi) */
    const uint16_t raw_t_41c   = 978U;   /* ~41.1 C (sotto isteresi <= 42 C) */
    const uint16_t raw_t_56c   = 1025U;  /* ~56.3 C (>= 55 C CRIT) */
    const uint16_t raw_b_full  = 1733U;  /* ~6002 mV -> 100% */
    const uint16_t raw_b_clear = 1335U;  /* ~4622 mV -> 31% (>= 30% rientro) */
    const uint16_t raw_b_hyst  = 1315U;  /* ~4553 mV -> 27% (in banda isteresi 25..30%) */
    const uint16_t raw_b_20pct = 1270U;  /* ~4398 mV -> 19% (<= 25% WARN) */
    const uint16_t raw_b_5pct  = 1183U;  /* ~4097 mV -> 4%  (<= 10% CRIT) */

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

    /* Batteria <= 25% per 2 s -> WARN; isteresi 25..30% resta WARN; >= 30% torna OK; <= 10% per 2 s -> CRIT latched */
    g4_env_monitor_init(&m);
    g4_env_monitor_update(&m, raw_joy_ok, raw_joy_ok, raw_t_25c, raw_b_20pct, 1990U);
    ASSERT_EQ_INT(G4_BATT_OK, m.batt_alarm);
    g4_env_monitor_update(&m, raw_joy_ok, raw_joy_ok, raw_t_25c, raw_b_20pct, 10U);
    ASSERT_EQ_INT(G4_BATT_WARN, m.batt_alarm);
    g4_env_monitor_update(&m, raw_joy_ok, raw_joy_ok, raw_t_25c, raw_b_hyst, 500U);
    ASSERT_EQ_INT(G4_BATT_WARN, m.batt_alarm);
    g4_env_monitor_update(&m, raw_joy_ok, raw_joy_ok, raw_t_25c, raw_b_clear, 100U);
    ASSERT_EQ_INT(G4_BATT_OK, m.batt_alarm);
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
    ASSERT_TRUE(!g4_env_monitor_requires_degraded(&m));
    ASSERT_TRUE((m.fault_flags & G4_ENV_FAULT_JOYSTICK) != 0U);

    /* Combinazione WARN (temp) + CRIT (batt): requires_stop = true, requires_degraded = false */
    g4_env_monitor_init(&m);
    g4_env_monitor_update(&m, raw_joy_ok, raw_joy_ok, raw_t_46c, raw_b_5pct, 3000U);
    ASSERT_EQ_INT(ROVER_TEMP_WARN, m.temp_alarm);
    ASSERT_EQ_INT(G4_BATT_CRIT, m.batt_alarm);
    ASSERT_TRUE(g4_env_monitor_requires_stop(&m));
    ASSERT_TRUE(!g4_env_monitor_requires_degraded(&m));
}

int main(void)
{
    test_rover_params_invariants();
    test_battery_conversion();
    test_mcu_temp_conversion();
    test_joystick_deadzone_and_scaling();
    test_sonar_distance_conversion();
    test_embedded_coder_safety_demo();
    test_g4_mode_state_machine();
    test_g4_timing_deadlines_precedence_and_csv();
    test_g4_sonar_sched();
    test_g4_env_monitor();

    printf("Unit test G4 host: %d asserzioni eseguite, %d fallite.\n",
           g_tests_run, g_tests_failed);
    return (g_tests_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}
