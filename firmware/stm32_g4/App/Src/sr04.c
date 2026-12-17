/**
 * @file    sr04.c
 * @author  Mini Rover Team (P2 - STM32G4 / P4)
 * @brief   Implementazione driver per sensore ad ultrasuoni SR04.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Mini Rover Team
 */

#include "sr04.h"

#include <stddef.h>

#define SR04_US_PER_SEC         (1000000U) /**< Microsecondi per secondo */
#define SR04_ROUNDTRIP_DIV      (2000U)    /**< Fattore andata/ritorno us*m/s -> mm */
#define SR04_TIM16_MAX_PERIOD   (0xFFFFU)  /**< Soglia per timer a 16 bit */

/**
 * @brief Attesa attiva breve in microsecondi basata su DWT->CYCCNT.
 * @param us Durata dell'attesa in microsecondi.
 */
static void sr04_delay_us(uint32_t us)
{
    uint32_t cycles_per_us = SystemCoreClock / SR04_US_PER_SEC;
    uint32_t start = DWT->CYCCNT;
    uint32_t unit_cycles = (cycles_per_us > 0U) ? cycles_per_us : 1U;
    uint32_t wait_cycles = us * unit_cycles;

    while ((DWT->CYCCNT - start) < wait_cycles) {
        /* Attesa attiva di pochi microsecondi per impulso trigger. */
    }
}

/**
 * @brief Converte un canale HAL TIM nel relativo flag di cattura CCx.
 * @param channel Canale HAL (TIM_CHANNEL_1..4).
 * @return Flag HAL TIM_FLAG_CCx oppure 0U se non valido.
 */
static uint32_t sr04_channel_to_flag(uint32_t channel)
{
    uint32_t flag = 0U;

    switch (channel) {
        case TIM_CHANNEL_1:
            flag = TIM_FLAG_CC1;
            break;
        case TIM_CHANNEL_2:
            flag = TIM_FLAG_CC2;
            break;
        case TIM_CHANNEL_3:
            flag = TIM_FLAG_CC3;
            break;
        case TIM_CHANNEL_4:
            flag = TIM_FLAG_CC4;
            break;
        default:
            flag = 0U;
            break;
    }

    return flag;
}

void sr04_init(sr04_t *dev)
{
    if (dev != NULL) {
        /* Abilita il contatore cicli DWT senza azzerarlo per non interferire con altri sonar o misure WCET. */
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

        HAL_GPIO_WritePin(dev->trig_port, dev->trig_pin, GPIO_PIN_RESET);
        dev->capture_flag     = 0U;
        dev->echo_rising_seen = 0U;
        dev->echo_complete    = 0U;
        dev->start_counter    = 0U;
        dev->distance         = G4_SONAR_MAX_VALID_MM;
        dev->last_distance    = G4_SONAR_MAX_VALID_MM;

        __HAL_TIM_SET_CAPTUREPOLARITY(dev->echo_htim, dev->echo_channel,
                                      TIM_INPUTCHANNELPOLARITY_RISING);
        __HAL_TIM_CLEAR_FLAG(dev->echo_htim, sr04_channel_to_flag(dev->echo_channel));
        (void)HAL_TIM_IC_Start_IT(dev->echo_htim, dev->echo_channel);
    }
}

void sr04_trigger(sr04_t *dev)
{
    if (dev != NULL) {
        dev->capture_flag     = 0U;
        dev->echo_rising_seen = 0U;
        dev->echo_complete    = 0U;
        __HAL_TIM_SET_CAPTUREPOLARITY(dev->echo_htim, dev->echo_channel,
                                      TIM_INPUTCHANNELPOLARITY_RISING);
        __HAL_TIM_CLEAR_FLAG(dev->echo_htim, sr04_channel_to_flag(dev->echo_channel));

        HAL_GPIO_WritePin(dev->trig_port, dev->trig_pin, GPIO_PIN_SET);
        sr04_delay_us(G4_SONAR_TRIG_PULSE_US);
        HAL_GPIO_WritePin(dev->trig_port, dev->trig_pin, GPIO_PIN_RESET);
    }
}

void sr04_read_distance(sr04_t *dev)
{
    if (dev != NULL) {
        uint32_t captured = HAL_TIM_ReadCapturedValue(dev->echo_htim, dev->echo_channel);

        if (dev->capture_flag == 0U) {
            dev->start_counter    = captured;
            dev->capture_flag     = 1U;
            dev->echo_rising_seen = 1U;
            __HAL_TIM_SET_CAPTUREPOLARITY(dev->echo_htim, dev->echo_channel,
                                          TIM_INPUTCHANNELPOLARITY_FALLING);
        } else {
            uint32_t delta = captured - dev->start_counter;
            uint32_t diff_us = 0U;

            if (dev->echo_htim->Init.Period <= SR04_TIM16_MAX_PERIOD) {
                uint16_t delta16 = (uint16_t)delta;
                diff_us = (uint32_t)delta16;
            } else {
                diff_us = delta;
            }

            dev->capture_flag = 0U;
            __HAL_TIM_SET_CAPTUREPOLARITY(dev->echo_htim, dev->echo_channel,
                                          TIM_INPUTCHANNELPOLARITY_RISING);

            uint32_t raw_mm = (diff_us * G4_SONAR_SOUND_SPEED_MS) / SR04_ROUNDTRIP_DIV;
            int32_t corrected_mm = (int32_t)raw_mm + dev->offset_mm;
            uint32_t dist_mm = 0U;

            if (corrected_mm > 0) {
                dist_mm = (uint32_t)corrected_mm;
            }

            if (dist_mm > G4_SONAR_MAX_VALID_MM) {
                /* In zona cieca (< 2-3 cm) l'eco viene perso: mantieni l'ultima distanza vicina. */
                if (dev->last_distance < G4_SONAR_BLIND_ZONE_MM) {
                    dist_mm = dev->last_distance;
                } else {
                    dist_mm = G4_SONAR_MAX_VALID_MM;
                }
            }

            dev->distance      = dist_mm;
            dev->last_distance = dist_mm;
            dev->echo_complete = 1U;
        }
    }
}

sr04_status_t sr04_get_slot_status(const sr04_t *dev)
{
    sr04_status_t st = SR04_STATUS_HW_FAULT;

    if (dev != NULL) {
        if (dev->echo_complete != 0U) {
            if (dev->distance >= G4_SONAR_MAX_VALID_MM) {
                st = SR04_STATUS_OPEN_SPACE;
            } else {
                st = SR04_STATUS_VALID;
            }
        } else if (dev->echo_rising_seen != 0U) {
            /* Fronte ECHO visto ma impulso oltre lo slot: in zona cieca (< 80 mm)
             * mantiene VALID con l'ultima distanza vicina, altrimenti spazio aperto. */
            st = (dev->last_distance < G4_SONAR_BLIND_ZONE_MM)
                     ? SR04_STATUS_VALID
                     : SR04_STATUS_OPEN_SPACE;
        } else {
            st = SR04_STATUS_HW_FAULT;
        }
    }

    return st;
}
