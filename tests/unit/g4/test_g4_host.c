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

#include "rover_params.h"
#include "g4_sensors_math.h"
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
    ASSERT_TRUE(OBSTACLE_SUDDEN_MM < OBSTACLE_STOP_EMERG_MM);
    ASSERT_TRUE(OBSTACLE_STOP_EMERG_MM < OBSTACLE_BRAKE_TARGET_MM);
    ASSERT_TRUE(OBSTACLE_BRAKE_TARGET_MM < OBSTACLE_BRAKE_START_MM);
    ASSERT_TRUE(OBSTACLE_MOVING_MIN_MM < OBSTACLE_MOVING_MAX_MM);
    ASSERT_TRUE(OBSTACLE_DETECT_MAX_MM >= 3000U);
    ASSERT_TRUE(VEL_MAX_DEGRADED_MMS < VEL_MAX_NOMINAL_MMS);
    ASSERT_TRUE(VEL_MAX_DEGRADED_MMS >= VEL_MIN_CTRL_MMS);
    ASSERT_TRUE(TEMP_ALARM_HYST_DC > 0);
    ASSERT_TRUE(TEMP_ALARM_HYST_DC < TEMP_ALARM_THRESHOLD_DC);
    ASSERT_TRUE(E2E_MAX_LATENCY_MS <= 250U);
}

static void test_battery_conversion(void)
{
    /* 0 V -> 0 mV */
    ASSERT_EQ_INT(0, g4_adc_to_batt_mv(0U));

    /* Pacco 6x AA a 9,0 V: con partitore 33k/10k (1:4,3), V_pin = 2093 mV -> ADC ~ 2597 */
    ASSERT_NEAR_INT(9000, g4_adc_to_batt_mv(2597U), 20);

    /* Soglia batteria scarica 6,9 V -> V_pin = 1605 mV -> ADC ~ 1991 */
    ASSERT_NEAR_INT(BATT_LOW_THRESHOLD_MV, g4_adc_to_batt_mv(1991U), 20);

    /* Saturazione oltre 12 bit (4095): non deve andare in overflow */
    ASSERT_EQ_INT(g4_adc_to_batt_mv(4095U), g4_adc_to_batt_mv(5000U));
}

static void test_tmp36_conversion(void)
{
    /* 0,0 C -> 500 mV -> ADC ~ 620 */
    ASSERT_NEAR_INT(0, g4_adc_to_temp_dc(620U), 5);

    /* 25,0 C -> 750 mV -> ADC ~ 931 */
    ASSERT_NEAR_INT(250, g4_adc_to_temp_dc(931U), 5);

    /* Soglia allarme 50,0 C -> 1000 mV -> ADC ~ 1241 */
    ASSERT_NEAR_INT(TEMP_ALARM_THRESHOLD_DC, g4_adc_to_temp_dc(1241U), 5);

    /* Temperatura negativa: -10,0 C -> 400 mV -> ADC ~ 496 */
    ASSERT_NEAR_INT(-100, g4_adc_to_temp_dc(496U), 5);
}

static void test_joystick_deadzone_and_scaling(void)
{
    ASSERT_EQ_INT(0, g4_joy_raw_to_pct10(JOY_ADC_CENTER));
    ASSERT_EQ_INT(0, g4_joy_raw_to_pct10(JOY_ADC_CENTER + JOY_DEADZONE_RAW - 1U));
    ASSERT_EQ_INT(0, g4_joy_raw_to_pct10(JOY_ADC_CENTER - JOY_DEADZONE_RAW + 1U));

    ASSERT_EQ_INT(1000, g4_joy_raw_to_pct10(JOY_ADC_MAX));
    ASSERT_EQ_INT(-1000, g4_joy_raw_to_pct10(JOY_ADC_MIN));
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

    /* Timeout eco oltre SONAR_ECHO_TIMEOUT_US -> satura a SONAR_MAX_VALID_MM */
    ASSERT_EQ_INT(SONAR_MAX_VALID_MM, g4_sonar_us_to_mm(30000U, 0));
}

static void test_embedded_coder_safety_demo(void)
{
    g4_safety_demo_initialize();

    /* Condizioni nominali: NORMAL (1), 500 mm/s */
    g4_safety_demo_U.dist_front_mm = 2000U;
    g4_safety_demo_U.temp_dc       = 250;
    g4_safety_demo_U.batt_mv       = 8400U;
    g4_safety_demo_U.estop_btn     = 0U;
    g4_safety_demo_step();
    ASSERT_EQ_INT(1, g4_safety_demo_Y.sys_mode);
    ASSERT_EQ_INT(VEL_MAX_NOMINAL_MMS, g4_safety_demo_Y.vel_limit_mms);

    /* Allarme termico >= 50,0 C -> DEGRADED (2), 250 mm/s */
    g4_safety_demo_U.temp_dc = TEMP_ALARM_THRESHOLD_DC;
    g4_safety_demo_step();
    ASSERT_EQ_INT(2, g4_safety_demo_Y.sys_mode);
    ASSERT_EQ_INT(VEL_MAX_DEGRADED_MMS, g4_safety_demo_Y.vel_limit_mms);

    /* Isteresi termica: a 48,0 C resta DEGRADED */
    g4_safety_demo_U.temp_dc = 480;
    g4_safety_demo_step();
    ASSERT_EQ_INT(2, g4_safety_demo_Y.sys_mode);

    /* Rientro sotto 47,0 C con batteria >= 7,2 V -> NORMAL */
    g4_safety_demo_U.temp_dc = TEMP_ALARM_THRESHOLD_DC - TEMP_ALARM_HYST_DC;
    g4_safety_demo_step();
    ASSERT_EQ_INT(1, g4_safety_demo_Y.sys_mode);

    /* Ostacolo < 750 mm -> ESTOP (3), 0 mm/s */
    g4_safety_demo_U.dist_front_mm = OBSTACLE_STOP_EMERG_MM - 10U;
    g4_safety_demo_step();
    ASSERT_EQ_INT(3, g4_safety_demo_Y.sys_mode);
    ASSERT_EQ_INT(0, g4_safety_demo_Y.vel_limit_mms);

    /* Isteresi ostacolo: a 800 mm (< 850 mm) resta ESTOP */
    g4_safety_demo_U.dist_front_mm = 800U;
    g4_safety_demo_step();
    ASSERT_EQ_INT(3, g4_safety_demo_Y.sys_mode);

    /* Ostacolo allontanato >= 850 mm -> torna NORMAL */
    g4_safety_demo_U.dist_front_mm = OBSTACLE_BRAKE_TARGET_MM;
    g4_safety_demo_step();
    ASSERT_EQ_INT(1, g4_safety_demo_Y.sys_mode);
    ASSERT_EQ_INT(VEL_MAX_NOMINAL_MMS, g4_safety_demo_Y.vel_limit_mms);

    /* Pulsante E-Stop ha priorita assoluta */
    g4_safety_demo_U.estop_btn = 1U;
    g4_safety_demo_step();
    ASSERT_EQ_INT(3, g4_safety_demo_Y.sys_mode);
    ASSERT_EQ_INT(0, g4_safety_demo_Y.vel_limit_mms);
}

int main(void)
{
    test_rover_params_invariants();
    test_battery_conversion();
    test_tmp36_conversion();
    test_joystick_deadzone_and_scaling();
    test_sonar_distance_conversion();
    test_embedded_coder_safety_demo();

    printf("Unit test G4 host: %d asserzioni eseguite, %d fallite.\n",
           g_tests_run, g_tests_failed);
    return (g_tests_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}
