/**
 * @file board_pins.h
 * @author Gruppo ROBKIT
 * @brief Header per assegnazione pin ESP32-S3-N16R8 (con fallback ESP32 classico).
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
    #define BOARD_PIN_CAN_TX        (GPIO_NUM_4)  /**< Pin TWAI TX verso SN65HVD230 */
    #define BOARD_PIN_CAN_RX        (GPIO_NUM_5)  /**< Pin TWAI RX da SN65HVD230 */
    #define BOARD_PIN_UART_G0_TX    (GPIO_NUM_6)  /**< Pin UART TX verso STM32G0 PB7 (USART1_RX su J1) */
    #define BOARD_PIN_UART_G0_RX    (GPIO_NUM_7)  /**< Pin UART RX da STM32G0 PB6 (USART1_TX su J1) */
    #define BOARD_PIN_WCET_PROBE    (GPIO_NUM_8)  /**< Pin sonda GPIO opzionale per misure WCET */
    #ifdef CONFIG_BRIDGE_LED_WS2812
        #if ((CONFIG_BRIDGE_LED_WS2812_GPIO >= 4) && (CONFIG_BRIDGE_LED_WS2812_GPIO <= 8)) || \
            ((CONFIG_BRIDGE_LED_WS2812_GPIO >= 19) && (CONFIG_BRIDGE_LED_WS2812_GPIO <= 20)) || \
            ((CONFIG_BRIDGE_LED_WS2812_GPIO >= 26) && (CONFIG_BRIDGE_LED_WS2812_GPIO <= 37))
            #error "CONFIG_BRIDGE_LED_WS2812_GPIO non puo usare GPIO 4-8 (CAN/UART/WCET), 19-20 (USB-JTAG) o 26-37 (Flash/Octal PSRAM)"
        #endif
        #define BOARD_PIN_LED_WS2812 ((gpio_num_t)CONFIG_BRIDGE_LED_WS2812_GPIO) /**< Pin LED RGB WS2812 integrato */
    #else
        #define BOARD_PIN_LED_R     (GPIO_NUM_9)  /**< Pin canale rosso LED RGB discreto */
        #define BOARD_PIN_LED_G     (GPIO_NUM_10) /**< Pin canale verde LED RGB discreto */
        #define BOARD_PIN_LED_B     (GPIO_NUM_11) /**< Pin canale blu LED RGB discreto */
    #endif
    #define BOARD_UART_G0_PORT      (UART_NUM_1)  /**< Periferica UART dedicata al collegamento G0 */
#else
    #define BOARD_PIN_CAN_TX        (GPIO_NUM_21) /**< Pin TWAI TX verso SN65HVD230 */
    #define BOARD_PIN_CAN_RX        (GPIO_NUM_22) /**< Pin TWAI RX da SN65HVD230 */
    #define BOARD_PIN_UART_G0_TX    (GPIO_NUM_17) /**< Pin UART TX verso STM32G0 USART1 RX */
    #define BOARD_PIN_UART_G0_RX    (GPIO_NUM_16) /**< Pin UART RX da STM32G0 USART1 TX */
    #define BOARD_PIN_WCET_PROBE    (GPIO_NUM_25) /**< Pin sonda GPIO opzionale per misure WCET */
    #ifdef CONFIG_BRIDGE_LED_WS2812
        #define BOARD_PIN_LED_WS2812 ((gpio_num_t)CONFIG_BRIDGE_LED_WS2812_GPIO) /**< Pin LED RGB WS2812 */
    #else
        #define BOARD_PIN_LED_R     (GPIO_NUM_26) /**< Pin canale rosso LED RGB discreto */
        #define BOARD_PIN_LED_G     (GPIO_NUM_27) /**< Pin canale verde LED RGB discreto */
        #define BOARD_PIN_LED_B     (GPIO_NUM_14) /**< Pin canale blu LED RGB discreto */
    #endif
    #define BOARD_UART_G0_PORT      (UART_NUM_2)  /**< Periferica UART dedicata al collegamento G0 */
#endif

/*
 * Cablaggio fisico link UART ESP32-S3 <-> STM32G0 (460800 baud, 8N1):
 *   - ESP32-S3 GPIO 6 (TX) -> STM32G0 PB7 (USART1_RX su connettore J1)
 *   - ESP32-S3 GPIO 7 (RX) <- STM32G0 PB6 (USART1_TX su connettore J1)
 *   - GND comune obbligatorio tra ESP32-S3 e STM32G0
 * Nota: USART1 del G0 esce su J1 (stesso connettore del cavo originale verso la
 * scheda principale STEVAL-ROBKIT1), quindi il cavo originale va scollegato
 * quando e collegato ESP32.
 */
#define BOARD_UART_G0_BAUDRATE      (460800) /**< Baudrate UART verso G0 (allineato a USART1 G0) */
#define BOARD_UART_G0_RX_BUF_SIZE   (256)    /**< Dimensione buffer ring RX driver UART [byte] */
#define BOARD_UART_G0_TX_BUF_SIZE   (256)    /**< Dimensione buffer ring TX driver UART [byte] */
#define BOARD_LED_ACTIVE_HIGH       (1U)     /**< 1U = catodo comune (attivo alto), 0U = anodo comune */

#endif /* BOARD_PINS_H */
