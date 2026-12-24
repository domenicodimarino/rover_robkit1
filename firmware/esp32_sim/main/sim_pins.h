/**
 * @file sim_pins.h
 * @brief Mappatura pin TWAI (CAN) e modalita operativa per esp32_sim (T06/T30/T38).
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

#if defined(CONFIG_SIM_TWAI_MODE_NORMAL)
    /** @brief 1U = self-test loopback interno, 0U = bus fisico CAN. */
    #define SIM_TWAI_LOOPBACK    (0U)
    /** @brief 1U = modalita listen-only (sniffer passivo), 0U = partecipazione attiva. */
    #define SIM_TWAI_LISTEN_ONLY (0U)
#elif defined(CONFIG_SIM_TWAI_MODE_LISTEN_ONLY)
    /** @brief 1U = self-test loopback interno, 0U = bus fisico CAN. */
    #define SIM_TWAI_LOOPBACK    (0U)
    /** @brief 1U = modalita listen-only (sniffer passivo), 0U = partecipazione attiva. */
    #define SIM_TWAI_LISTEN_ONLY (1U)
#else
    /** @brief 1U = self-test loopback interno, 0U = bus fisico CAN. */
    #define SIM_TWAI_LOOPBACK    (1U)
    /** @brief 1U = modalita listen-only (sniffer passivo), 0U = partecipazione attiva. */
    #define SIM_TWAI_LISTEN_ONLY (0U)
#endif

#endif /* SIM_PINS_H */
