/**
 * @file board_io.c
 * @brief Implementazione astrazione GPIO (LED RGB e sonda WCET) per ESP32.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "board_io.h"

#include <stdint.h>

#include "board_pins.h"
#include "driver/gpio.h"

void board_io_init(void)
{
    gpio_config_t io_conf = {0};

    io_conf.pin_bit_mask = (1ULL << (uint32_t)BOARD_PIN_WCET_PROBE) |
                           (1ULL << (uint32_t)BOARD_PIN_LED_R) |
                           (1ULL << (uint32_t)BOARD_PIN_LED_G) |
                           (1ULL << (uint32_t)BOARD_PIN_LED_B);
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;

    (void)gpio_config(&io_conf);
    board_io_wcet_probe_set(false);
    board_io_led_set_rgb(false, false, false);
}

void board_io_led_set_rgb(bool red, bool green, bool blue)
{
    uint32_t on_lvl = (BOARD_LED_ACTIVE_HIGH != 0U) ? 1U : 0U;
    uint32_t off_lvl = 1U - on_lvl;

    (void)gpio_set_level(BOARD_PIN_LED_R, red ? on_lvl : off_lvl);
    (void)gpio_set_level(BOARD_PIN_LED_G, green ? on_lvl : off_lvl);
    (void)gpio_set_level(BOARD_PIN_LED_B, blue ? on_lvl : off_lvl);
}

void board_io_wcet_probe_set(bool high)
{
    uint32_t level = high ? 1U : 0U;

    (void)gpio_set_level(BOARD_PIN_WCET_PROBE, level);
}
