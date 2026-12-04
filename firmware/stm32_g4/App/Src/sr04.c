/**
 * @file    sr04.c
 * @brief   Implementazione driver per sensore ad ultrasuoni SR04.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Mini Rover Team
 */

#include "sr04.h"

#define SR04_SPEED_OF_SOUND_M_S  343U
#define SR04_TRIGGER_PULSE_US    10U
#define SR04_BLIND_ZONE_MM       80U

static void sr04_delay_us(uint32_t us)
{
    uint32_t cycles_per_us = SystemCoreClock / 1000000U;
    uint32_t start = DWT->CYCCNT;
    uint32_t wait_cycles = us * ((cycles_per_us > 0U) ? cycles_per_us : 1U);

    while ((uint32_t)(DWT->CYCCNT - start) < wait_cycles) {
    }
}

static uint32_t sr04_channel_to_flag(uint32_t channel)
{
    switch (channel) {
        case TIM_CHANNEL_1: return TIM_FLAG_CC1;
        case TIM_CHANNEL_2: return TIM_FLAG_CC2;
        case TIM_CHANNEL_3: return TIM_FLAG_CC3;
        case TIM_CHANNEL_4: return TIM_FLAG_CC4;
        default:            return 0U;
    }
}

void sr04_init(sr04_t *dev)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    HAL_GPIO_WritePin(dev->trig_port, dev->trig_pin, GPIO_PIN_RESET);
    dev->capture_flag  = 0U;
    dev->start_counter = 0U;
    dev->distance      = SR04_MAX_RANGE_MM;
    dev->last_distance = SR04_MAX_RANGE_MM;

    __HAL_TIM_SET_CAPTUREPOLARITY(dev->echo_htim, dev->echo_channel,
                                  TIM_INPUTCHANNELPOLARITY_RISING);
    __HAL_TIM_CLEAR_FLAG(dev->echo_htim, sr04_channel_to_flag(dev->echo_channel));
    HAL_TIM_IC_Start_IT(dev->echo_htim, dev->echo_channel);
}

void sr04_trigger(sr04_t *dev)
{
    dev->capture_flag = 0U;
    __HAL_TIM_SET_CAPTUREPOLARITY(dev->echo_htim, dev->echo_channel,
                                  TIM_INPUTCHANNELPOLARITY_RISING);
    __HAL_TIM_CLEAR_FLAG(dev->echo_htim, sr04_channel_to_flag(dev->echo_channel));

    HAL_GPIO_WritePin(dev->trig_port, dev->trig_pin, GPIO_PIN_SET);
    sr04_delay_us(SR04_TRIGGER_PULSE_US);
    HAL_GPIO_WritePin(dev->trig_port, dev->trig_pin, GPIO_PIN_RESET);
}

void sr04_read_distance(sr04_t *dev)
{
    uint32_t captured = HAL_TIM_ReadCapturedValue(dev->echo_htim, dev->echo_channel);

    if (dev->capture_flag == 0U) {
        dev->start_counter = captured;
        dev->capture_flag  = 1U;
        __HAL_TIM_SET_CAPTUREPOLARITY(dev->echo_htim, dev->echo_channel,
                                      TIM_INPUTCHANNELPOLARITY_FALLING);
    } else {
        uint32_t diff_us;
        if (dev->echo_htim->Init.Period <= 0xFFFFU) {
            diff_us = (uint32_t)(uint16_t)(captured - dev->start_counter);
        } else {
            diff_us = (uint32_t)(captured - dev->start_counter);
        }

        dev->capture_flag = 0U;
        __HAL_TIM_SET_CAPTUREPOLARITY(dev->echo_htim, dev->echo_channel,
                                      TIM_INPUTCHANNELPOLARITY_RISING);

        uint32_t raw_mm = (diff_us * SR04_SPEED_OF_SOUND_M_S) / 2000U;
        int32_t corrected_mm = (int32_t)raw_mm + dev->offset_mm;
        uint32_t dist_mm = (corrected_mm > 0) ? (uint32_t)corrected_mm : 0U;

        if (dist_mm > SR04_MAX_RANGE_MM) {
            /* In zona cieca (< 2-3 cm) l'eco viene perso: mantieni l'ultima distanza vicina */
            dist_mm = (dev->last_distance < SR04_BLIND_ZONE_MM)
                          ? dev->last_distance
                          : SR04_MAX_RANGE_MM;
        }

        dev->distance      = dist_mm;
        dev->last_distance = dist_mm;
    }
}
