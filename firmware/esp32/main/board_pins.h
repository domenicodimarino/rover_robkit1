/**
 * @file board_pins.h
 * @author Gruppo ROBKIT
 * @brief Header per assegnazione pin ESP32
 * @version 0.1
 * @date 2026-12-07
 * 
 * @copyright Copyright (c) 2026
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include "driver/gpio.h"
#include "driver/uart.h"
#include "sdkconfig.h"

#ifdef CONFIG_IDF_TARGET_ESP32S3
    #define BOARD_PIN_CAN_TX        (GPIO_NUM_4)
    #define BOARD_PIN_CAN_RX        (GPIO_NUM_5)
    #define BOARD_PIN_UART_G0_TX    (GPIO_NUM_6)
    #define BOARD_PIN_UART_G0_RX    (GPIO_NUM_7)
    #define BOARD_PIN_WCET_PROBE    (GPIO_NUM_8)
    #define BOARD_PIN_LED_R         (GPIO_NUM_9)
    #define BOARD_PIN_LED_G         (GPIO_NUM_10)
    #define BOARD_PIN_LED_B         (GPIO_NUM_11)
    #define BOARD_UART_G0_PORT      (UART_NUM_1)
#else
    #define BOARD_PIN_CAN_TX        (GPIO_NUM_21)
    #define BOARD_PIN_CAN_RX        (GPIO_NUM_22)
    #define BOARD_PIN_UART_G0_TX    (GPIO_NUM_17)
    #define BOARD_PIN_UART_G0_RX    (GPIO_NUM_16)
    #define BOARD_PIN_WCET_PROBE    (GPIO_NUM_25)
    #define BOARD_PIN_LED_R         (GPIO_NUM_26)
    #define BOARD_PIN_LED_G         (GPIO_NUM_27)
    #define BOARD_PIN_LED_B         (GPIO_NUM_14)
    #define BOARD_UART_G0_PORT      (UART_NUM_2)
#endif

#define BOARD_UART_G0_BAUDRATE      (460800)
#define BOARD_UART_G0_RX_BUF_SIZE   (256)
#define BOARD_UART_G0_TX_BUF_SIZE   (256)
#define BOARD_LED_ACTIVE_HIGH       (1U)

#endif /* BOARD_PINS_H */