/**
 * @file sim_pins.h
 * @brief Mappatura pin TWAI (CAN) e modalita operativa per esp32_sim (T06).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef SIM_PINS_H
#define SIM_PINS_H

#include "driver/gpio.h"
#include "sdkconfig.h"

#ifdef CONFIG_IDF_TARGET_ESP32S3
    #define SIM_PIN_CAN_TX      (GPIO_NUM_4)  /**< Pin TWAI TX su ESP32-S3-N16R8 */
    #define SIM_PIN_CAN_RX      (GPIO_NUM_5)  /**< Pin TWAI RX su ESP32-S3-N16R8 */
#else
    #define SIM_PIN_CAN_TX      (GPIO_NUM_21) /**< Pin TWAI TX su ESP32 classico */
    #define SIM_PIN_CAN_RX      (GPIO_NUM_22) /**< Pin TWAI RX su ESP32 classico */
#endif

/**
 * @brief 1U = self-test loopback interno (funziona senza transceiver CAN),
 *        0U = modalita bus CAN fisico reale (con transceiver SN65HVD230).
 */
#define SIM_TWAI_LOOPBACK       (1U)

#endif /* SIM_PINS_H */
