/**
 * @file    g4_sensors_math.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Implementazione conversioni sensori STM32G4 in aritmetica intera (int16/int32).
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g4_sensors_math.h"
#include "g4_hw_params.h"

#define G4_JOY_PERMILLE_MAX     (1000)

uint16_t g4_adc_to_batt_mv(uint16_t adc_raw)
{
    uint32_t clamped = (adc_raw > G4_ADC_RAW_MAX) ? G4_ADC_RAW_MAX : (uint32_t)adc_raw;
    uint32_t pin_mv = (clamped * G4_ADC_VREF_MV) / G4_ADC_RAW_MAX;
    uint32_t num = pin_mv * (G4_BATT_DIVIDER_R1_OHM + G4_BATT_DIVIDER_R2_OHM);
    uint32_t batt_mv = num / G4_BATT_DIVIDER_R2_OHM;
    return (uint16_t)batt_mv;
}

uint8_t g4_batt_mv_to_pct(uint16_t batt_mv)
{
    uint32_t empty_mv = (uint32_t)G4_BATT_CELL_COUNT * G4_BATT_CELL_EMPTY_MV;
    uint32_t full_mv  = (uint32_t)G4_BATT_CELL_COUNT * G4_BATT_CELL_FULL_MV;

    if ((uint32_t)batt_mv <= empty_mv) {
        return 0U;
    }
    if ((uint32_t)batt_mv >= full_mv) {
        return 100U;
    }
    uint32_t pct = (((uint32_t)batt_mv - empty_mv) * 100U) / (full_mv - empty_mv);
    return (uint8_t)pct;
}

int16_t g4_adc_to_temp_dc(uint16_t adc_raw)
{
    uint32_t clamped = (adc_raw > G4_ADC_RAW_MAX) ? G4_ADC_RAW_MAX : (uint32_t)adc_raw;
    int32_t pin_mv = (int32_t)((clamped * G4_ADC_VREF_MV) / G4_ADC_RAW_MAX);
    /* TMP36: 500 mV a 0 C, pendenza 10 mV/C => 1 mV corrisponde a 0,1 C (1 dC). */
    return (int16_t)(pin_mv - G4_TMP36_OFFSET_MV);
}

int16_t g4_joy_raw_to_pct10(uint16_t adc_raw)
{
    int32_t clamped = (adc_raw > G4_ADC_RAW_MAX) ? (int32_t)G4_ADC_RAW_MAX : (int32_t)adc_raw;
    int32_t delta = clamped - (int32_t)G4_JOY_ADC_CENTER;
    int32_t deadzone = (int32_t)G4_JOY_DEADZONE_RAW;

    if ((delta > -deadzone) && (delta < deadzone)) {
        return 0;
    }

    int32_t span;
    int32_t eff;
    if (delta > 0) {
        span = (int32_t)(G4_ADC_RAW_MAX - G4_JOY_ADC_CENTER) - deadzone;
        eff = delta - deadzone;
    } else {
        span = (int32_t)G4_JOY_ADC_CENTER - deadzone;
        eff = delta + deadzone;
    }

    if (span <= 0) {
        return 0;
    }

    int32_t permille = (eff * G4_JOY_PERMILLE_MAX) / span;
    if (permille > G4_JOY_PERMILLE_MAX) {
        permille = G4_JOY_PERMILLE_MAX;
    } else if (permille < -G4_JOY_PERMILLE_MAX) {
        permille = -G4_JOY_PERMILLE_MAX;
    }
    return (int16_t)permille;
}

uint16_t g4_sonar_us_to_mm(uint32_t echo_us, int32_t offset_mm)
{
    if (echo_us > G4_SONAR_ECHO_TIMEOUT_US) {
        return (uint16_t)G4_SONAR_MAX_VALID_MM;
    }

    uint32_t raw_mm = (echo_us * G4_SONAR_SOUND_SPEED_MS) / 2000U;
    int32_t corrected = (int32_t)raw_mm + offset_mm;

    if (corrected <= 0) {
        return 0U;
    }
    if (corrected > (int32_t)G4_SONAR_MAX_VALID_MM) {
        return (uint16_t)G4_SONAR_MAX_VALID_MM;
    }
    return (uint16_t)corrected;
}
