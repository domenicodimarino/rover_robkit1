/**
 * @file    sr04.h
 * @author  Mini Rover Team (P2 - STM32G4 / P4)
 * @brief   Driver per sensore ad ultrasuoni SR04 tramite Timer Input Capture.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Mini Rover Team
 */

#ifndef SR04_H
#define SR04_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "stm32g4xx_hal.h"
#include "g4_hw_params.h"

/** @brief Portata massima valida del sensore in millimetri (da g4_hw_params.h). */
#define SR04_MAX_RANGE_MM       G4_SONAR_MAX_VALID_MM

/** @brief Offset di calibrazione di default in millimetri (con segno). */
#define SR04_DEFAULT_OFFSET_MM  (0)

/**
 * @brief Descrittore di un sensore ad ultrasuoni.
 *
 * Richiede un timer configurato a 1 MHz (1 us/tick, periodo >= 65535).
 */
typedef struct {
    GPIO_TypeDef      *trig_port;      /**< Porta GPIO del pin TRIG. */
    uint16_t           trig_pin;       /**< Numero pin GPIO del pin TRIG. */
    TIM_HandleTypeDef *echo_htim;      /**< Handle del timer configurato a 1 MHz. */
    uint32_t           echo_channel;   /**< Canale Input Capture (es. TIM_CHANNEL_1). */
    int32_t            offset_mm;      /**< Offset di calibrazione in mm (con segno). */

    volatile uint8_t   capture_flag;   /**< 0: attesa fronte salita, 1: attesa discesa. */
    volatile uint32_t  start_counter;  /**< Valore CCR al fronte di salita (us). */
    volatile uint32_t  distance;       /**< Ultima distanza valida in mm. */
    volatile uint32_t  last_distance;  /**< Distanza precedente in mm. */
} sr04_t;

/**
 * @brief Inizializza il sensore, abilita il contatore DWT senza azzerarlo e avvia Input Capture.
 * @param dev Puntatore alla struttura del sensore.
 */
void sr04_init(sr04_t *dev);

/**
 * @brief Invia un impulso di trigger di durata G4_SONAR_TRIG_PULSE_US senza usare HAL_Delay().
 * @param dev Puntatore alla struttura del sensore.
 */
void sr04_trigger(sr04_t *dev);

/**
 * @brief Da chiamare dentro HAL_TIM_IC_CaptureCallback() sul canale ECHO del sensore.
 * @param dev Puntatore alla struttura del sensore.
 */
void sr04_read_distance(sr04_t *dev);

#ifdef __cplusplus
}
#endif

#endif /* SR04_H */
