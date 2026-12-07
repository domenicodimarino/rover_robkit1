/**
 * @file main.c
 * @brief Entry point del firmware ESP32 (bridge UART <-> CAN verso STM32G0).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdbool.h>
#include <stdint.h>

#include "board_pins.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#define APP_HEARTBEAT_MS    (1000U) /**< Periodo di attesa del loop principale [ms] */

/** @brief Prototipo entry point richiesto dal runtime ESP-IDF (MISRA Rule 8.4). */
void app_main(void);

/**
 * @brief Configura i GPIO di uscita della scheda (LED RGB e sonda WCET).
 */
static void board_gpio_init(void)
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
    (void)gpio_set_level(BOARD_PIN_WCET_PROBE, 0U);
}

/**
 * @brief Imposta il colore del LED RGB di stato tenendo conto della polarita hardware.
 * @param red   true per accendere il canale rosso.
 * @param green true per accendere il canale verde.
 * @param blue  true per accendere il canale blu.
 */
static void board_led_set_rgb(bool red, bool green, bool blue)
{
    uint32_t on_lvl = (BOARD_LED_ACTIVE_HIGH != 0U) ? 1U : 0U;
    uint32_t off_lvl = 1U - on_lvl;

    (void)gpio_set_level(BOARD_PIN_LED_R, red ? on_lvl : off_lvl);
    (void)gpio_set_level(BOARD_PIN_LED_G, green ? on_lvl : off_lvl);
    (void)gpio_set_level(BOARD_PIN_LED_B, blue ? on_lvl : off_lvl);
}

/**
 * @brief Funzione principale dell'applicazione ESP-IDF.
 */
void app_main(void)
{
    static const char *const TAG = "ESP32_BRIDGE";

    board_gpio_init();
    board_led_set_rgb(false, false, true);

    ESP_LOGI(TAG,
             "ESP32 Bridge avviato (FreeRTOS %d Hz) | CAN TX=%d RX=%d | UART%d TX=%d RX=%d @ %d baud",
             CONFIG_FREERTOS_HZ,
             (int)BOARD_PIN_CAN_TX,
             (int)BOARD_PIN_CAN_RX,
             (int)BOARD_UART_G0_PORT,
             (int)BOARD_PIN_UART_G0_TX,
             (int)BOARD_PIN_UART_G0_RX,
             BOARD_UART_G0_BAUDRATE);

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(APP_HEARTBEAT_MS));
    }
}
