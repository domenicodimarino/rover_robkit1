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

#include "board_io.h"
#include "board_pins.h"
#include "bridge_ble_gamepad.h"
#include "bridge_can.h"
#include "bridge_fault_runtime.h"
#include "bridge_mode.h"
#include "bridge_scenarios.h"
#include "bridge_tasks.h"
#include "bridge_timing.h"
#include "bridge_uart.h"
#include "esp_log.h"
#include "sdkconfig.h"

/** @brief Prototipo entry point richiesto dal runtime ESP-IDF (MISRA Rule 8.4). */
void app_main(void);

/**
 * @brief Funzione principale dell'applicazione ESP-IDF.
 */
void app_main(void)
{
    static const char *const TAG = "ESP32_BRIDGE";

    board_io_init();
    bridge_fault_runtime_init();
    board_io_led_set_rgb(false, false, true);

    ESP_LOGI(TAG,
             "ESP32 Bridge avviato (FreeRTOS %d Hz) | CAN TX=%d RX=%d | UART%d TX=%d RX=%d @ %d baud",
             CONFIG_FREERTOS_HZ,
             (int)BOARD_PIN_CAN_TX,
             (int)BOARD_PIN_CAN_RX,
             (int)BOARD_UART_G0_PORT,
             (int)BOARD_PIN_UART_G0_TX,
             (int)BOARD_PIN_UART_G0_RX,
             BOARD_UART_G0_BAUDRATE);

#if defined(CONFIG_BRIDGE_CAN_LOOPBACK_TEST)
    if ((!bridge_can_init(BRIDGE_CAN_MODE_LOOPBACK)) ||
        (!bridge_tasks_start()) ||
        (!bridge_mode_start_normal(bridge_timing_now_ms())) ||
        (!bridge_can_loopback_test_start())) {
        ESP_LOGE(TAG, "Errore critico: impossibile avviare la suite loopback CAN.");
        board_io_led_set_rgb(true, false, false);
    }
#elif defined(CONFIG_BRIDGE_UART_LOOPBACK_TEST)
    if ((!bridge_uart_init(BRIDGE_UART_MODE_LOOPBACK)) ||
        (!bridge_tasks_start()) ||
        (!bridge_mode_start_normal(bridge_timing_now_ms())) ||
        (!bridge_uart_loopback_test_start())) {
        ESP_LOGE(TAG, "Errore critico: impossibile avviare la suite loopback UART.");
        board_io_led_set_rgb(true, false, false);
    }
#elif defined(CONFIG_BRIDGE_RTSA_SCENARIOS_TEST)
    if ((!bridge_can_init(BRIDGE_CAN_MODE_NORMAL)) ||
        (!bridge_uart_init(BRIDGE_UART_MODE_NORMAL)) ||
        (!bridge_tasks_start()) ||
        (!bridge_scenarios_start())) {
        ESP_LOGE(TAG, "Errore critico: impossibile avviare la suite scenari RTSA.");
        board_io_led_set_rgb(true, false, false);
    }
#elif defined(CONFIG_BRIDGE_ARBITER_BENCH_TEST)
    if ((!bridge_can_init(BRIDGE_CAN_MODE_LOOPBACK)) ||
        (!bridge_uart_init(BRIDGE_UART_MODE_NORMAL)) ||
        (!bridge_tasks_start()) ||
        (!bridge_tasks_arbiter_start_normal(bridge_timing_now_ms())) ||
        (!bridge_arbiter_bench_start())) {
        ESP_LOGE(TAG, "Errore critico: impossibile avviare il bench arbitro T32-esp.");
        board_io_led_set_rgb(true, false, false);
    }
#elif defined(CONFIG_BRIDGE_FAULT_INJ_BENCH_TEST)
    if ((!bridge_can_init(BRIDGE_CAN_MODE_LOOPBACK)) ||
        (!bridge_uart_init(BRIDGE_UART_MODE_NORMAL)) ||
        (!bridge_tasks_start()) ||
        (!bridge_tasks_arbiter_start_normal(bridge_timing_now_ms())) ||
        (!bridge_fault_inj_bench_start())) {
        ESP_LOGE(TAG, "Errore critico: impossibile avviare il bench fault injection T36.");
        board_io_led_set_rgb(true, false, false);
    }
#elif defined(CONFIG_BRIDGE_FAULT_INJ_G0_LIVE_TEST)
    if ((!bridge_can_init(BRIDGE_CAN_MODE_LOOPBACK)) ||
        (!bridge_uart_init(BRIDGE_UART_MODE_NORMAL)) ||
        (!bridge_tasks_start()) ||
        (!bridge_tasks_arbiter_start_normal(bridge_timing_now_ms())) ||
        (!bridge_fault_inj_g0_live_start())) {
        ESP_LOGE(TAG, "Errore critico: impossibile avviare il bench fault injection live ESP32 <-> G0.");
        board_io_led_set_rgb(true, false, false);
    }
#else
    if ((!bridge_can_init(BRIDGE_CAN_MODE_NORMAL)) ||
        (!bridge_uart_init(BRIDGE_UART_MODE_NORMAL)) ||
        (!bridge_tasks_start()) ||
        (!bridge_tasks_arbiter_start_normal(bridge_timing_now_ms())) ||
        (!bridge_ble_gamepad_start())) {
        ESP_LOGE(TAG, "Errore critico: impossibile avviare il bridge arbitro ESP32 o Bluepad32.");
        board_io_led_set_rgb(true, false, false);
    }
#endif
}
