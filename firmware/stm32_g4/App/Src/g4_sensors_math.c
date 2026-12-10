/**
 * @file    g4_sensors_math.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Implementazione conversioni sensori STM32G4 in aritmetica intera (int16/int32).
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g4_sensors_math.h"
#include "g4_hw_params.h"

#define G4_JOY_PERMILLE_MAX     (1000)   /**< Fondo scala comando joystick in decimi di % */
#define G4_BATT_PCT_MAX         (100U)   /**< Percentuale massima carica batteria [%] */
#define G4_SONAR_ROUNDTRIP_DIV  (2000U)  /**< Fattore andata/ritorno us*m/s -> mm */

uint16_t g4_adc_to_batt_mv(uint16_t adc_raw)
{
    uint32_t raw_u = (uint32_t)adc_raw;
    uint32_t clamped = (raw_u > G4_ADC_RAW_MAX) ? G4_ADC_RAW_MAX : raw_u;
    uint32_t pin_mv = (clamped * G4_ADC_VREF_MV) / G4_ADC_RAW_MAX;
    uint32_t num = pin_mv * (G4_BATT_DIVIDER_R1_OHM + G4_BATT_DIVIDER_R2_OHM);
    uint32_t batt_mv = num / G4_BATT_DIVIDER_R2_OHM;
    return (uint16_t)batt_mv;
}

uint8_t g4_batt_mv_to_pct(uint16_t batt_mv)
{
    uint32_t mv = (uint32_t)batt_mv;
    uint32_t empty_mv = G4_BATT_CELL_COUNT * G4_BATT_CELL_EMPTY_MV;
    uint32_t full_mv  = G4_BATT_CELL_COUNT * G4_BATT_CELL_FULL_MV;
    uint8_t result = 0U;

    if (mv <= empty_mv) {
        result = 0U;
    } else if (mv >= full_mv) {
        result = (uint8_t)G4_BATT_PCT_MAX;
    } else {
        uint32_t pct = ((mv - empty_mv) * G4_BATT_PCT_MAX) / (full_mv - empty_mv);
        result = (uint8_t)pct;
    }

    return result;
}

int16_t g4_adc_to_temp_dc(uint16_t adc_raw)
{
    uint32_t raw_u = (uint32_t)adc_raw;
    uint32_t clamped = (raw_u > G4_ADC_RAW_MAX) ? G4_ADC_RAW_MAX : raw_u;
    uint32_t pin_mv_u = (clamped * G4_ADC_VREF_MV) / G4_ADC_RAW_MAX;
    int32_t pin_mv = (int32_t)pin_mv_u;
    /* TMP36: 500 mV a 0 C, pendenza 10 mV/C => 1 mV corrisponde a 0,1 C (1 dC). */
    int32_t temp_dc = pin_mv - (int32_t)G4_TMP36_OFFSET_MV;
    return (int16_t)temp_dc;
}

int16_t g4_joy_raw_to_pct10(uint16_t adc_raw)
{
    uint32_t raw_u = (uint32_t)adc_raw;
    uint32_t clamped_u = (raw_u > G4_ADC_RAW_MAX) ? G4_ADC_RAW_MAX : raw_u;
    uint32_t deadzone_u = G4_JOY_DEADZONE_RAW;
    int32_t clamped = (int32_t)clamped_u;
    int32_t delta = clamped - (int32_t)G4_JOY_ADC_CENTER;
    int32_t deadzone = (int32_t)deadzone_u;
    int32_t permille = 0;

    if ((delta <= -deadzone) || (delta >= deadzone)) {
        int32_t span = 0;
        int32_t eff = 0;

        if (delta > 0) {
            uint32_t pos_range_u = G4_ADC_RAW_MAX - G4_JOY_ADC_CENTER;
            span = (int32_t)pos_range_u - deadzone;
            eff = delta - deadzone;
        } else {
            span = (int32_t)G4_JOY_ADC_CENTER - deadzone;
            eff = delta + deadzone;
        }

        if (span > 0) {
            permille = (eff * G4_JOY_PERMILLE_MAX) / span;
            if (permille > G4_JOY_PERMILLE_MAX) {
                permille = G4_JOY_PERMILLE_MAX;
            } else if (permille < -G4_JOY_PERMILLE_MAX) {
                permille = -G4_JOY_PERMILLE_MAX;
            } else {
                /* Valore gia compreso nell'intervallo [-G4_JOY_PERMILLE_MAX, +G4_JOY_PERMILLE_MAX]. */
            }
        }
    }

    return (int16_t)permille;
}

uint16_t g4_sonar_us_to_mm(uint32_t echo_us, int32_t offset_mm)
{
    uint16_t result = 0U;

    if (echo_us > G4_SONAR_ECHO_TIMEOUT_US) {
        result = (uint16_t)G4_SONAR_MAX_VALID_MM;
    } else {
        uint32_t raw_mm = (echo_us * G4_SONAR_SOUND_SPEED_MS) / G4_SONAR_ROUNDTRIP_DIV;
        int32_t corrected = (int32_t)raw_mm + offset_mm;

        if (corrected <= 0) {
            result = 0U;
        } else if (corrected > (int32_t)G4_SONAR_MAX_VALID_MM) {
            result = (uint16_t)G4_SONAR_MAX_VALID_MM;
        } else {
            result = (uint16_t)corrected;
        }
    }

    return result;
}
