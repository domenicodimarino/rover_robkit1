/**
 * @file main.c
 * @brief Entry point del firmware ESP32 (bridge UART <-> CAN verso STM32G0).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "ESP32_BRIDGE";

/**
 * @brief Funzione principale dell'applicazione ESP-IDF.
 */
void app_main(void)
{
    ESP_LOGI(TAG, "Mini Rover ESP32 UART-CAN Bridge avviato.");

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
