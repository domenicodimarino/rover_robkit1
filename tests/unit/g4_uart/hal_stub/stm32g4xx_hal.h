/**
 * @file    stm32g4xx_hal.h
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Stub minimale HAL/CMSIS per unit test host e analisi MISRA di g4_uart_backup.c.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef TEST_STUB_STM32G4XX_HAL_H
#define TEST_STUB_STM32G4XX_HAL_H

#include <stdint.h>

typedef enum {
    HAL_OK = 0U,
    HAL_ERROR = 1U,
    HAL_BUSY = 2U,
    HAL_TIMEOUT = 3U
} HAL_StatusTypeDef;

#define HAL_UART_STATE_READY    (0x20U)
#define HAL_UART_STATE_BUSY_TX  (0x21U)

typedef struct {
    uint32_t gState;
} UART_HandleTypeDef;

uint32_t stub_get_primask(void);
void stub_disable_irq(void);
void stub_set_primask(uint32_t pm);
void stub_clear_uart_flag(UART_HandleTypeDef *huart, uint32_t flag);

#define __get_PRIMASK()             stub_get_primask()
#define __disable_irq()             stub_disable_irq()
#define __set_PRIMASK(pm)           stub_set_primask((pm))
#define __HAL_UART_CLEAR_OREFLAG(h) stub_clear_uart_flag((h), 1U)
#define __HAL_UART_CLEAR_NEFLAG(h)  stub_clear_uart_flag((h), 2U)
#define __HAL_UART_CLEAR_FEFLAG(h)  stub_clear_uart_flag((h), 4U)

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size);

#endif /* TEST_STUB_STM32G4XX_HAL_H */
