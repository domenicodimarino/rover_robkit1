/**
 * @file board_io.c
 * @brief Implementazione astrazione I/O hardware (LED RGB WS2812/GPIO e sonda WCET) per ESP32.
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
#include "sdkconfig.h"

#ifdef CONFIG_BRIDGE_LED_WS2812
#include "driver/rmt_tx.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define BOARD_WS2812_RESOLUTION_HZ  (10000000U) /**< Clock RMT 10 MHz (1 tick = 100 ns) */
#define BOARD_WS2812_T0H_TICKS      (4U)        /**< Durata livello alto bit 0 (400 ns) */
#define BOARD_WS2812_T0L_TICKS      (9U)        /**< Durata livello basso bit 0 (900 ns) */
#define BOARD_WS2812_T1H_TICKS      (8U)        /**< Durata livello alto bit 1 (800 ns) */
#define BOARD_WS2812_T1L_TICKS      (5U)        /**< Durata livello basso bit 1 (500 ns) */
#define BOARD_WS2812_MEM_SYMBOLS    (64U)       /**< Simboli RMT allocati al canale TX */
#define BOARD_WS2812_QUEUE_DEPTH    (4U)        /**< Profondita coda transazioni RMT */
#define BOARD_WS2812_BRIGHTNESS     (24U)       /**< Intensita canale [0..255] per uso da banco */
#define BOARD_WS2812_FRAME_US       (32LL)      /**< Durata frame 24 bit (31,2 us arrotondati) [us] */
#define BOARD_WS2812_RESET_US       (300LL)     /**< Tempo minimo di reset WS2812B tra frame [us] */
#define BOARD_LED_MASK_UNSET        (0xFFU)     /**< Valore sentinella cache colore iniziale */

static rmt_channel_handle_t s_ws2812_chan = NULL;
static rmt_encoder_handle_t s_ws2812_enc = NULL;
static SemaphoreHandle_t s_led_mutex = NULL;
static uint8_t s_last_rgb_mask = BOARD_LED_MASK_UNSET;
static bool s_ws2812_ready = false;

/**
 * @brief Inizializza la periferica RMT per il LED WS2812 integrato.
 */
static void board_ws2812_init(void)
{
    static StaticSemaphore_t led_mutex_buf;
    rmt_tx_channel_config_t tx_cfg = {0};
    rmt_bytes_encoder_config_t enc_cfg = {0};

    s_led_mutex = xSemaphoreCreateMutexStatic(&led_mutex_buf);
    if (s_led_mutex == NULL) {
        ESP_LOGE("BOARD_IO", "Creazione mutex LED WS2812 fallita");
    } else {
        esp_err_t err;

        tx_cfg.gpio_num = BOARD_PIN_LED_WS2812;
        tx_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
        tx_cfg.resolution_hz = BOARD_WS2812_RESOLUTION_HZ;
        tx_cfg.mem_block_symbols = BOARD_WS2812_MEM_SYMBOLS;
        tx_cfg.trans_queue_depth = BOARD_WS2812_QUEUE_DEPTH;

        err = rmt_new_tx_channel(&tx_cfg, &s_ws2812_chan);
        if (err != ESP_OK) {
            ESP_LOGE("BOARD_IO", "rmt_new_tx_channel fallita (%d)", (int)err);
        } else {
            enc_cfg.bit0.level0 = 1U;
            enc_cfg.bit0.duration0 = BOARD_WS2812_T0H_TICKS;
            enc_cfg.bit0.level1 = 0U;
            enc_cfg.bit0.duration1 = BOARD_WS2812_T0L_TICKS;
            enc_cfg.bit1.level0 = 1U;
            enc_cfg.bit1.duration0 = BOARD_WS2812_T1H_TICKS;
            enc_cfg.bit1.level1 = 0U;
            enc_cfg.bit1.duration1 = BOARD_WS2812_T1L_TICKS;
            enc_cfg.flags.msb_first = 1U;

            err = rmt_new_bytes_encoder(&enc_cfg, &s_ws2812_enc);
            if (err != ESP_OK) {
                ESP_LOGE("BOARD_IO", "rmt_new_bytes_encoder fallita (%d)", (int)err);
            } else {
                err = rmt_enable(s_ws2812_chan);
                if (err != ESP_OK) {
                    ESP_LOGE("BOARD_IO", "rmt_enable fallita (%d)", (int)err);
                } else {
                    s_last_rgb_mask = BOARD_LED_MASK_UNSET;
                    s_ws2812_ready = true;
                }
            }
        }
    }
}
#endif /* CONFIG_BRIDGE_LED_WS2812 */

void board_io_init(void)
{
    gpio_config_t io_conf = {0};

    io_conf.pin_bit_mask = (1ULL << (uint32_t)BOARD_PIN_WCET_PROBE);
#ifndef CONFIG_BRIDGE_LED_WS2812
    io_conf.pin_bit_mask |= (1ULL << (uint32_t)BOARD_PIN_LED_R) |
                            (1ULL << (uint32_t)BOARD_PIN_LED_G) |
                            (1ULL << (uint32_t)BOARD_PIN_LED_B);
#endif
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;

    (void)gpio_config(&io_conf);
    board_io_wcet_probe_set(false);

#ifdef CONFIG_BRIDGE_LED_WS2812
    board_ws2812_init();
    board_io_led_set_rgb(false, false, false);
    if (s_ws2812_ready) {
        int64_t init_wait_us = BOARD_WS2812_FRAME_US + BOARD_WS2812_RESET_US;
        esp_rom_delay_us((uint32_t)init_wait_us);
    }
#else
    board_io_led_set_rgb(false, false, false);
#endif
}

void board_io_led_set_rgb(bool red, bool green, bool blue)
{
#ifdef CONFIG_BRIDGE_LED_WS2812
    if (s_ws2812_ready && (s_led_mutex != NULL)) {
        uint8_t rgb_mask = (uint8_t)((red ? 1U : 0U) |
                                     (green ? 2U : 0U) |
                                     (blue ? 4U : 0U));

        if (xSemaphoreTake(s_led_mutex, (TickType_t)0) == pdTRUE) {
            if (rgb_mask != s_last_rgb_mask) {
                static int64_t last_tx_end_us = -BOARD_WS2812_RESET_US;
                int64_t now_us = esp_timer_get_time();
                int64_t elapsed_us = now_us - last_tx_end_us;

                if ((elapsed_us >= BOARD_WS2812_RESET_US) &&
                    (rmt_tx_wait_all_done(s_ws2812_chan, 0) == ESP_OK)) {
                    static uint8_t ws2812_grb[3] = {0U, 0U, 0U};
                    rmt_transmit_config_t tx_cfg = {0};

                    ws2812_grb[0] = green ? BOARD_WS2812_BRIGHTNESS : 0U;
                    ws2812_grb[1] = red ? BOARD_WS2812_BRIGHTNESS : 0U;
                    ws2812_grb[2] = blue ? BOARD_WS2812_BRIGHTNESS : 0U;
                    tx_cfg.loop_count = 0;
                    tx_cfg.flags.eot_level = 0U;
                    tx_cfg.flags.queue_nonblocking = 1U;
                    if (rmt_transmit(s_ws2812_chan,
                                     s_ws2812_enc,
                                     ws2812_grb,
                                     sizeof(ws2812_grb),
                                     &tx_cfg) == ESP_OK) {
                        s_last_rgb_mask = rgb_mask;
                        last_tx_end_us = esp_timer_get_time() + BOARD_WS2812_FRAME_US;
                    }
                }
            }

            (void)xSemaphoreGive(s_led_mutex);
        }
    }
#else
    uint32_t on_lvl = (BOARD_LED_ACTIVE_HIGH != 0U) ? 1U : 0U;
    uint32_t off_lvl = 1U - on_lvl;

    (void)gpio_set_level(BOARD_PIN_LED_R, red ? on_lvl : off_lvl);
    (void)gpio_set_level(BOARD_PIN_LED_G, green ? on_lvl : off_lvl);
    (void)gpio_set_level(BOARD_PIN_LED_B, blue ? on_lvl : off_lvl);
#endif
}

void board_io_wcet_probe_set(bool high)
{
    uint32_t level = high ? 1U : 0U;

    (void)gpio_set_level(BOARD_PIN_WCET_PROBE, level);
}
