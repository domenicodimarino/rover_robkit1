/**
 * @file    g4_sensors_math.h
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Funzioni pure in aritmetica intera per conversione sensori STM32G4.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G4_SENSORS_MATH_H
#define G4_SENSORS_MATH_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/**
 * @brief Converte una lettura grezza ADC (12 bit) in tensione batteria [mV].
 * @param adc_raw Valore ADC grezzo (0..4095).
 * @return Tensione pacco batteria stimata in millivolt.
 */
uint16_t g4_adc_to_batt_mv(uint16_t adc_raw);

/**
 * @brief Stima la percentuale di carica residua della batteria [0..100] in interi.
 * @param batt_mv Tensione batteria in millivolt.
 * @return Percentuale di carica compresa tra 0 e 100.
 */
uint8_t g4_batt_mv_to_pct(uint16_t batt_mv);

/**
 * @brief Imposta i punti di calibrazione ST di fabbrica (TS_CAL1 a 30 C, TS_CAL2 a 130 C).
 * @param ts_cal1 Valore ADC 12 bit TS_CAL1 letto dalla ROM STM32G4 (a 3,0 V).
 * @param ts_cal2 Valore ADC 12 bit TS_CAL2 letto dalla ROM STM32G4 (a 3,0 V).
 */
void g4_sensors_set_temp_cal(uint16_t ts_cal1, uint16_t ts_cal2);

/**
 * @brief Converte una lettura grezza ADC del sensore interno STM32G4 con calibrazione esplicita.
 * @param adc_raw Valore ADC grezzo (0..4095) sul canale ADC_CHANNEL_TEMPSENSOR_ADC1.
 * @param ts_cal1 Punto di calibrazione TS_CAL1 (30 C @ 3,0 V).
 * @param ts_cal2 Punto di calibrazione TS_CAL2 (130 C @ 3,0 V).
 * @return Temperatura in decimi di grado Celsius (es. 250 = 25,0 C).
 */
int16_t g4_adc_to_mcu_temp_dc(uint16_t adc_raw, uint16_t ts_cal1, uint16_t ts_cal2);

/**
 * @brief Converte una lettura grezza ADC del sensore temperatura interno STM32G4 in 0,1 C.
 * @param adc_raw Valore ADC grezzo (0..4095).
 * @return Temperatura in decimi di grado Celsius (es. 250 = 25,0 C).
 */
int16_t g4_adc_to_temp_dc(uint16_t adc_raw);

/**
 * @brief Converte un asse analogico del joystick con zona morta in decimi di percentuale.
 * @param adc_raw Valore ADC grezzo (0..4095).
 * @return Comando normalizzato nell'intervallo [-1000, +1000].
 */
int16_t g4_joy_raw_to_pct10(uint16_t adc_raw);

/**
 * @brief Converte la durata dell'eco sonar [us] in distanza [mm] con saturazione sicura.
 * @param echo_us   Durata impulso eco in microsecondi.
 * @param offset_mm Offset di calibrazione con segno [mm].
 * @return Distanza in millimetri compresa tra 0 e G4_SONAR_MAX_VALID_MM.
 */
uint16_t g4_sonar_us_to_mm(uint32_t echo_us, int32_t offset_mm);

#ifdef __cplusplus
}
#endif

#endif /* G4_SENSORS_MATH_H */
