/**
 * @file    stm32g4xx_hal.h
 * @brief   Stub minimale HAL STM32G4 per unit test host di sr04.c.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Mini Rover Team
 */

#ifndef G4_SR04_HOST_HAL_STUB_H
#define G4_SR04_HOST_HAL_STUB_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t dummy;
} GPIO_TypeDef;

typedef enum {
    GPIO_PIN_RESET = 0U,
    GPIO_PIN_SET   = 1U
} GPIO_PinState;

typedef struct {
    uint32_t Period;
} TIM_Base_InitTypeDef;

typedef struct {
    TIM_Base_InitTypeDef Init;
    uint32_t captured_value;
    uint32_t last_polarity;
    uint32_t cleared_flags;
    uint32_t ic_started;
} TIM_HandleTypeDef;

typedef struct {
    volatile uint32_t DEMCR;
} stub_coredebug_t;

typedef struct {
    volatile uint32_t CTRL;
    volatile uint32_t CYCCNT;
} stub_dwt_t;

#define CoreDebug_DEMCR_TRCENA_Msk       (1UL << 24U)
#define DWT_CTRL_CYCCNTENA_Msk           (1UL << 0U)

#define TIM_CHANNEL_1                    (0x00000000U)
#define TIM_CHANNEL_2                    (0x00000004U)
#define TIM_CHANNEL_3                    (0x00000008U)
#define TIM_CHANNEL_4                    (0x0000000CU)

#define TIM_FLAG_CC1                     (0x00000002U)
#define TIM_FLAG_CC2                     (0x00000004U)
#define TIM_FLAG_CC3                     (0x00000008U)
#define TIM_FLAG_CC4                     (0x00000010U)

#define TIM_INPUTCHANNELPOLARITY_RISING  (0U)
#define TIM_INPUTCHANNELPOLARITY_FALLING (1U)

extern uint32_t SystemCoreClock;
extern stub_coredebug_t g_stub_coredebug;
extern stub_dwt_t g_stub_dwt;
extern uint32_t g_stub_trig_high_cnt;
extern uint32_t g_stub_trig_low_cnt;

static inline stub_dwt_t *stub_dwt_access(void)
{
    g_stub_dwt.CYCCNT++;
    return &g_stub_dwt;
}

#define CoreDebug (&g_stub_coredebug)
#define DWT       (stub_dwt_access())

static inline void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    (void)port;
    (void)pin;
    if (state == GPIO_PIN_SET) {
        g_stub_trig_high_cnt++;
    } else {
        g_stub_trig_low_cnt++;
    }
}

static inline void stub_tim_set_polarity(TIM_HandleTypeDef *htim, uint32_t ch, uint32_t pol)
{
    (void)ch;
    if (htim != NULL) {
        htim->last_polarity = pol;
    }
}

static inline void stub_tim_clear_flag(TIM_HandleTypeDef *htim, uint32_t flag)
{
    if (htim != NULL) {
        htim->cleared_flags |= flag;
    }
}

static inline int HAL_TIM_IC_Start_IT(TIM_HandleTypeDef *htim, uint32_t ch)
{
    (void)ch;
    if (htim != NULL) {
        htim->ic_started++;
    }
    return 0;
}

static inline uint32_t HAL_TIM_ReadCapturedValue(const TIM_HandleTypeDef *htim, uint32_t ch)
{
    (void)ch;
    return (htim != NULL) ? htim->captured_value : 0U;
}

#define __HAL_TIM_SET_CAPTUREPOLARITY(htim, ch, pol) stub_tim_set_polarity((htim), (ch), (pol))
#define __HAL_TIM_CLEAR_FLAG(htim, flag)             stub_tim_clear_flag((htim), (flag))

#endif /* G4_SR04_HOST_HAL_STUB_H */
