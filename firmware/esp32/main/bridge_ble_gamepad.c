/**
 * @file bridge_ble_gamepad.c
 * @brief Integrazione Bluepad32 + BTstack su Core 0 per ESP32-S3 con 8BitDo Ultimate 2C BLE.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "bridge_ble_gamepad.h"

#include <stddef.h>
#include <stdint.h>

#include <btstack_port_esp32.h>
#include <btstack_run_loop.h>
#include <uni.h>

#include "bridge_can.h"
#include "bridge_timing.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rover.h"
#include "rover_params.h"
#include "sdkconfig.h"

#ifndef CONFIG_BLUEPAD32_PLATFORM_CUSTOM
#error "Richiede CONFIG_BLUEPAD32_PLATFORM_CUSTOM=y"
#endif

static const char *const TAG = "BRIDGE_BLE_GP"; /**< Tag log seriale ESP-IDF. */

static portMUX_TYPE s_cmd_mux = portMUX_INITIALIZER_UNLOCKED; /**< Spinlock per snapshot comando. */
static bridge_gamepad_cmd_t s_latest_cmd = {
    .joy_v_permille = 0,
    .joy_w_permille = 0,
    .buttons_state = 0U,
    .joy_health = (uint8_t)ROVER_JOY_HEALTH_DISCONNECTED,
    .disconnect_event = false
}; /**< Ultimo comando normalizzato disponibile per TX CAN a 20 ms. */

static bridge_gamepad_state_t s_gp_state = {0};     /**< Stato FSM pulsanti e fault assi. */
static bridge_gamepad_raw_t s_raw_state = {0};      /**< Ultimo campione grezzo Bluepad32. */
static bridge_gamepad_cmd_t s_prev_logged = {
    .joy_v_permille = 0,
    .joy_w_permille = 0,
    .buttons_state = 0U,
    .joy_health = (uint8_t)ROVER_JOY_HEALTH_DISCONNECTED,
    .disconnect_event = false
}; /**< Ultimo stato loggato su seriale per filtro stampe. */
static bool s_has_logged = false;                   /**< True dopo il primo log di stato. */
static bool s_pad_ready = false;                    /**< True quando il pad BLE e pronto. */
static uint8_t s_can_tx_seq = 0U;                   /**< Sequence counter 0x3A aggiornato solo a TX CAN OK. */
static btstack_timer_source_t s_gp_timer;           /**< Timer periodico BTstack a 20 ms. */
static btstack_timer_source_t s_gp_tx_retry_timer;  /**< Timer one-shot retry TX 0x3A dopo pacing 4 ms. */

/**
 * @brief Elabora lo stato corrente del pad e aggiorna lo snapshot condiviso.
 *
 * Non avvia arresti locali del rover: in caso di disconnessione o fault la
 * supervisione su H7/G4 riceve joy_health != ROVER_JOY_HEALTH_OK via 0x3A.
 */
static void ble_gp_process_and_publish(void)
{
    bridge_gamepad_cmd_t cmd;

    bridge_gamepad_step(&s_gp_state, &s_raw_state, bridge_timing_now_ms(), &cmd);

    portENTER_CRITICAL(&s_cmd_mux);
    s_latest_cmd = cmd;
    portEXIT_CRITICAL(&s_cmd_mux);

    if (cmd.disconnect_event) {
        ESP_LOGW(TAG, "Gamepad BLE disconnesso -> 0x3A continua ogni 20 ms con joy_health=DISCONNECTED");
    }

    if ((!s_has_logged) ||
        (cmd.joy_v_permille != s_prev_logged.joy_v_permille) ||
        (cmd.joy_w_permille != s_prev_logged.joy_w_permille) ||
        (cmd.buttons_state != s_prev_logged.buttons_state) ||
        (cmd.joy_health != s_prev_logged.joy_health)) {
        ESP_LOGI(TAG,
                 "CMD 0x%02X: v=%d permille, w=%d permille, btn=0x%02X, health=%u",
                 (unsigned)ROVER_ESP32_JOYSTICK_FRAME_ID,
                 (int)cmd.joy_v_permille,
                 (int)cmd.joy_w_permille,
                 (unsigned)cmd.buttons_state,
                 (unsigned)cmd.joy_health);
        s_prev_logged = cmd;
        s_has_logged = true;
    }
}

/**
 * @brief Impacchetta e trasmette ESP32_JOYSTICK (0x3A) su bus CAN.
 * @return Esito della trasmissione CAN (BRIDGE_CAN_TX_OK o stato pacing/errore).
 * @note  Incrementa s_can_tx_seq solo quando bridge_can_send_frame() accetta il frame.
 */
static bridge_can_tx_status_t ble_gp_send_can_frame(void)
{
    bridge_gamepad_cmd_t cmd = {0};
    rover_can_frame_t frame = {0};
    bridge_can_tx_status_t tx_st = BRIDGE_CAN_TX_ERR_NULL;
    uint8_t next_seq = s_can_tx_seq;

    if (bridge_ble_gamepad_get_cmd(&cmd)) {
        frame.id = (uint16_t)ROVER_ESP32_JOYSTICK_FRAME_ID;
        frame.dlc = ROVER_CAN_DLC;
        if (bridge_gamepad_pack_frame(&cmd, &next_seq, frame.data)) {
            tx_st = bridge_can_send_frame(&frame, bridge_timing_now_ms());
            if (tx_st == BRIDGE_CAN_TX_OK) {
                s_can_tx_seq = next_seq;
            }
        }
    }

    return tx_st;
}

/**
 * @brief Timer one-shot BTstack per ritentare la TX di 0x3A dopo un rinvio da pacing 4 ms.
 * @param ts Handle del timer BTstack.
 */
static void ble_gp_tx_retry_handler(btstack_timer_source_t *ts)
{
    (void)ts;
    (void)ble_gp_send_can_frame();
}

/**
 * @brief Timer BTstack a 20 ms per FSM click/combo/fault e TX CAN continua di 0x3A.
 * @param ts Handle del timer BTstack.
 */
static void ble_gp_timer_handler(btstack_timer_source_t *ts)
{
    ble_gp_process_and_publish();
    if (ble_gp_send_can_frame() == BRIDGE_CAN_TX_PACING_WAIT) {
        (void)btstack_run_loop_remove_timer(&s_gp_tx_retry_timer);
        btstack_run_loop_set_timer(&s_gp_tx_retry_timer, ROVER_CAN_PACING_MS);
        btstack_run_loop_add_timer(&s_gp_tx_retry_timer);
    }
    btstack_run_loop_set_timer(ts, ROVER_PERIOD_SUPERVISOR_MS);
    btstack_run_loop_add_timer(ts);
}

static void gp_platform_init(int argc, const char **argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);
    bridge_gamepad_init(&s_gp_state);
    ESP_LOGI(TAG, "Bluepad32 custom platform inizializzata (Core 0)");
}

static void gp_platform_on_init_complete(void)
{
    ESP_LOGI(TAG, "Bluepad32 init completato: avvio scan BLE e autoconnect (chiavi preservate)");
    uni_bt_start_scanning_and_autoconnect_unsafe();
    uni_bt_allow_incoming_connections(true);

    btstack_run_loop_set_timer_handler(&s_gp_tx_retry_timer, &ble_gp_tx_retry_handler);
    btstack_run_loop_set_timer_handler(&s_gp_timer, &ble_gp_timer_handler);
    btstack_run_loop_set_timer(&s_gp_timer, ROVER_PERIOD_SUPERVISOR_MS);
    btstack_run_loop_add_timer(&s_gp_timer);
}

static uni_error_t gp_platform_on_device_discovered(bd_addr_t addr, const char *name, uint16_t cod, uint8_t rssi)
{
    ARG_UNUSED(addr);
    ARG_UNUSED(cod);
    ESP_LOGI(TAG, "Dispositivo BLE rilevato: '%s' (RSSI=%u)",
             (name != NULL) ? name : "<senza nome>", (unsigned)rssi);
    return UNI_ERROR_SUCCESS;
}

static void gp_platform_on_device_connected(uni_hid_device_t *d)
{
    ARG_UNUSED(d);
    ESP_LOGI(TAG, "Gamepad BLE connesso, configurazione HID in corso...");
}

static void gp_platform_on_device_disconnected(uni_hid_device_t *d)
{
    ARG_UNUSED(d);
    s_pad_ready = false;
    s_raw_state.connected = false;
    s_raw_state.axis_x = 0;
    s_raw_state.axis_y = 0;
    s_raw_state.buttons = 0U;

    ble_gp_process_and_publish();
    uni_bt_start_scanning_and_autoconnect_safe();
}

static uni_error_t gp_platform_on_device_ready(uni_hid_device_t *d)
{
    s_pad_ready = true;
    s_raw_state.connected = true;
    uni_bt_stop_scanning_safe();

    ESP_LOGI(TAG, "Gamepad BLE pronto (VID=0x%04X PID=0x%04X): scansione fermata",
             (unsigned)d->vendor_id, (unsigned)d->product_id);

    if (d->report_parser.play_dual_rumble != NULL) {
        d->report_parser.play_dual_rumble(d, 0U, 150U, 128U, 40U);
    }

    ble_gp_process_and_publish();
    return UNI_ERROR_SUCCESS;
}

static void gp_platform_on_controller_data(uni_hid_device_t *d, uni_controller_t *ctl)
{
    ARG_UNUSED(d);
    if ((ctl != NULL) && (ctl->klass == UNI_CONTROLLER_CLASS_GAMEPAD)) {
        s_raw_state.axis_x = ctl->gamepad.axis_x;
        s_raw_state.axis_y = ctl->gamepad.axis_y;
        s_raw_state.buttons = ctl->gamepad.buttons;
        s_raw_state.connected = s_pad_ready;
        ble_gp_process_and_publish();
    }
}

static const uni_property_t *gp_platform_get_property(uni_property_idx_t idx)
{
    ARG_UNUSED(idx);
    return NULL;
}

static void gp_platform_on_oob_event(uni_platform_oob_event_t event, void *data)
{
    if (event == UNI_PLATFORM_OOB_BLUETOOTH_ENABLED) {
        ESP_LOGI(TAG, "Bluetooth %s", ((bool)(data)) ? "abilitato" : "disabilitato");
    }
}

/**
 * @brief Restituisce il descrittore della piattaforma custom Bluepad32.
 * @return Puntatore statico a struct uni_platform.
 */
static struct uni_platform *gp_get_platform(void)
{
    static struct uni_platform plat = {
        .name = "robkit_esp32s3",
        .init = gp_platform_init,
        .on_init_complete = gp_platform_on_init_complete,
        .on_device_discovered = gp_platform_on_device_discovered,
        .on_device_connected = gp_platform_on_device_connected,
        .on_device_disconnected = gp_platform_on_device_disconnected,
        .on_device_ready = gp_platform_on_device_ready,
        .on_oob_event = gp_platform_on_oob_event,
        .on_controller_data = gp_platform_on_controller_data,
        .get_property = gp_platform_get_property,
    };

    return &plat;
}

/**
 * @brief Task FreeRTOS su Core 0 che esegue BTstack + Bluepad32 run loop.
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_ble_gamepad_fn(void *arg)
{
    (void)arg;

    btstack_init();
    uni_platform_set_custom(gp_get_platform());
    uni_init(0, NULL);
    btstack_run_loop_execute();
}

bool bridge_ble_gamepad_start(void)
{
    static StackType_t s_stack_ble[BRIDGE_STACK_BLE_BYTES];
    static StaticTask_t s_tcb_ble;
    TaskHandle_t handle_ble;

    bridge_gamepad_init(&s_gp_state);

    handle_ble = xTaskCreateStaticPinnedToCore(
        task_ble_gamepad_fn,
        "ble_gamepad",
        BRIDGE_STACK_BLE_BYTES,
        NULL,
        BRIDGE_PRIO_BLE_GAMEPAD,
        s_stack_ble,
        &s_tcb_ble,
        BRIDGE_CORE_BLE);

    return (handle_ble != NULL);
}

bool bridge_ble_gamepad_get_cmd(bridge_gamepad_cmd_t *out_cmd)
{
    bool ok = false;

    if (out_cmd != NULL) {
        portENTER_CRITICAL(&s_cmd_mux);
        *out_cmd = s_latest_cmd;
        portEXIT_CRITICAL(&s_cmd_mux);
        ok = true;
    }

    return ok;
}
