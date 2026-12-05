/**
 * @file    g4_sensors_math.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Implementazione conversioni sensori STM32G4 in aritmetica intera (int16/int32).
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g4_sensors_math.h"
#include "rover_params.h"

#define JOY_PCT10_MAX   (1000)

uint16_t g4_adc_to_batt_mv(uint16_t adc_raw)
{
    uint32_t clamped = (adc_raw > JOY_ADC_MAX) ? JOY_ADC_MAX : (uint32_t)adc_raw;
    uint32_t pin_mv = (clamped * ADC_VREF_MV) / JOY_ADC_MAX;
    uint32_t num = pin_mv * (BATT_DIVIDER_R1_OHM + BATT_DIVIDER_R2_OHM);
    uint32_t batt_mv = num / BATT_DIVIDER_R2_OHM;
    return (uint16_t)batt_mv;
}

int16_t g4_adc_to_temp_dc(uint16_t adc_raw)
{
    uint32_t clamped = (adc_raw > JOY_ADC_MAX) ? JOY_ADC_MAX : (uint32_t)adc_raw;
    int32_t pin_mv = (int32_t)((clamped * ADC_VREF_MV) / JOY_ADC_MAX);
    /* TMP36: 500 mV a 0 C, pendenza 10 mV/C => 1 mV corrisponde a 0,1 C (1 dC). */
    return (int16_t)(pin_mv - TMP36_OFFSET_MV);
}

int16_t g4_joy_raw_to_pct10(uint16_t adc_raw)
{
    int32_t clamped = (adc_raw > JOY_ADC_MAX) ? (int32_t)JOY_ADC_MAX : (int32_t)adc_raw;
    int32_t delta = clamped - (int32_t)JOY_ADC_CENTER;
    int32_t deadzone = (int32_t)JOY_DEADZONE_RAW;

    if ((delta > -deadzone) && (delta < deadzone)) {
        return 0;
    }

    int32_t span;
    int32_t eff;
    if (delta > 0) {
        span = (int32_t)(JOY_ADC_MAX - JOY_ADC_CENTER) - deadzone;
        eff = delta - deadzone;
    } else {
        span = (int32_t)JOY_ADC_CENTER - deadzone;
        eff = delta + deadzone;
    }

    if (span <= 0) {
        return 0;
    }

    int32_t pct10 = (eff * JOY_PCT10_MAX) / span;
    if (pct10 > JOY_PCT10_MAX) {
        pct10 = JOY_PCT10_MAX;
    } else if (pct10 < -JOY_PCT10_MAX) {
        pct10 = -JOY_PCT10_MAX;
    }
    return (int16_t)pct10;
}

uint16_t g4_sonar_us_to_mm(uint32_t echo_us, int32_t offset_mm)
{
    if (echo_us > SONAR_ECHO_TIMEOUT_US) {
        return (uint16_t)SONAR_MAX_VALID_MM;
    }

    uint32_t raw_mm = (echo_us * SONAR_SOUND_SPEED_MS) / 2000U;
    int32_t corrected = (int32_t)raw_mm + offset_mm;

    if (corrected <= 0) {
        return 0U;
    }
    if (corrected > (int32_t)SONAR_MAX_VALID_MM) {
        return (uint16_t)SONAR_MAX_VALID_MM;
    }
    return (uint16_t)corrected;
}
