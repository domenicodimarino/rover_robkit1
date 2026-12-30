/**
 * @file bridge_can.c
 * @brief Implementazione driver CAN TWAI ESP-IDF v6.1.1 (500 kbit/s) per ESP32-S3.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "bridge_can.h"

#include <inttypes.h>
#include <stddef.h>
#include <string.h>

#include "board_pins.h"
#include "bridge_fault_runtime.h"
#include "bridge_timing.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#ifdef CONFIG_BRIDGE_CAN_LOOPBACK_TEST
#include "bridge_scenarios.h"
#endif

static twai_node_handle_t s_twai_node = NULL;     /**< Handle del controller TWAI ESP-IDF. */
static SemaphoreHandle_t s_tx_mutex = NULL;       /**< Mutex per serializzazione TX CAN e pacing. */
static SemaphoreHandle_t s_link_mutex = NULL;     /**< Mutex a protezione del contesto bridge_can_link. */
static QueueHandle_t s_raw_rx_queue = NULL;       /**< Coda statica RX grezza riempita dalla ISR TWAI. */
static QueueHandle_t s_valid_rx_queue = NULL;     /**< Coda statica RX validata (CRC-8 e seq OK). */
static bridge_can_link_t s_link;                  /**< Stato puro del link CAN (filtro, pacing, seq). */
static uint8_t s_tx_pool[BRIDGE_CAN_TX_POOL_SLOTS][ROVER_CAN_DLC]; /**< Pool statico payload TX TWAI. */
static twai_frame_t s_tx_desc_pool[BRIDGE_CAN_TX_POOL_SLOTS];      /**< Pool statico descrittori TX TWAI (richiesto da twai_node_transmit asincrono). */
static uint8_t s_tx_pool_idx = 0U;                /**< Indice circolare corrente nel pool TX. */
static uint8_t s_estop_tx_seq = 0U;               /**< Contatore seq per TX ESTOP_ESP32 (0x12). */
static bool s_initialized = false;                /**< Flag di avvenuta inizializzazione del driver. */

static portMUX_TYPE s_isr_mux = portMUX_INITIALIZER_UNLOCKED; /**< Spinlock per statistiche condivise con ISR. */
static uint32_t s_isr_rx_dropped = 0U;            /**< Frame persi in ISR per coda RX grezza piena. */
static uint32_t s_isr_bus_off_count = 0U;         /**< Contatore eventi bus-off rilevati in ISR. */
static bool s_bus_off_pending = false;            /**< Flag pendente di richiesta recovery bus-off. */

/**
 * @brief Callback ISR TWAI su ricezione frame CAN completata.
 * @param handle   Handle nodo TWAI sorgente.
 * @param edata    Dati evento RX (non usati).
 * @param user_ctx Contesto utente (non usato).
 * @return true se un task a priorita piu alta e stato risvegliato, false altrimenti.
 */
static bool IRAM_ATTR bridge_can_rx_isr_cb(twai_node_handle_t handle,
                                           const twai_rx_done_event_data_t *edata,
                                           void *user_ctx)
{
    uint8_t rx_buf[ROVER_CAN_DLC] = {0};
    twai_frame_t rx_frame = {0};
    BaseType_t high_prio_woken = pdFALSE;

    (void)edata;
    (void)user_ctx;

    rx_frame.buffer = rx_buf;
    rx_frame.buffer_len = ROVER_CAN_DLC;

    if (twai_node_receive_from_isr(handle, &rx_frame) == ESP_OK) {
        if ((rx_frame.header.ide == 0U) && (rx_frame.header.rtr == 0U) &&
            (s_raw_rx_queue != NULL)) {
            rover_can_frame_t msg = {0};
            uint8_t dlc_u8 = (uint8_t)rx_frame.header.dlc;
            uint8_t copy_len = (dlc_u8 <= ROVER_CAN_DLC) ? dlc_u8 : ROVER_CAN_DLC;

            msg.id = (uint16_t)(rx_frame.header.id & TWAI_STD_ID_MASK);
            msg.dlc = dlc_u8;
            for (uint8_t i = 0U; i < copy_len; i++) {
                msg.data[i] = rx_buf[i];
            }

            if (xQueueSendFromISR(s_raw_rx_queue, &msg, &high_prio_woken) != pdTRUE) {
                portENTER_CRITICAL_ISR(&s_isr_mux);
                s_isr_rx_dropped++;
                portEXIT_CRITICAL_ISR(&s_isr_mux);
            }
        }
    }

    return (high_prio_woken == pdTRUE);
}

/**
 * @brief Callback ISR TWAI su cambio stato errori del controller (bus-off).
 * @param handle   Handle nodo TWAI sorgente.
 * @param edata    Stato precedente e nuovo stato errori.
 * @param user_ctx Contesto utente (non usato).
 * @return Sempre false (nessun task sbloccato direttamente).
 */
static bool IRAM_ATTR bridge_can_state_isr_cb(twai_node_handle_t handle,
                                              const twai_state_change_event_data_t *edata,
                                              void *user_ctx)
{
    (void)handle;
    (void)user_ctx;

    if ((edata != NULL) && (edata->new_sta == TWAI_ERROR_BUS_OFF)) {
        portENTER_CRITICAL_ISR(&s_isr_mux);
        s_bus_off_pending = true;
        s_isr_bus_off_count++;
        portEXIT_CRITICAL_ISR(&s_isr_mux);
    }

    return false;
}

bool bridge_can_init(bridge_can_mode_t mode)
{
    static const char *const TAG_CAN = "BRIDGE_CAN";
    static StaticSemaphore_t s_tx_mutex_buf;
    static StaticSemaphore_t s_link_mutex_buf;
    static StaticQueue_t s_raw_rx_queue_buf;
    static StaticQueue_t s_valid_rx_queue_buf;
    bool ok = false;

    if (s_initialized) {
        ok = true;
    } else {
        static uint8_t s_raw_rx_storage[BRIDGE_CAN_RAW_RX_QUEUE_LEN * sizeof(rover_can_frame_t)];
        static uint8_t s_valid_rx_storage[BRIDGE_CAN_VALID_RX_QUEUE_LEN * sizeof(rover_can_frame_t)];

        s_tx_mutex = xSemaphoreCreateMutexStatic(&s_tx_mutex_buf);
        s_link_mutex = xSemaphoreCreateMutexStatic(&s_link_mutex_buf);
        s_raw_rx_queue = xQueueCreateStatic(BRIDGE_CAN_RAW_RX_QUEUE_LEN,
                                            (UBaseType_t)sizeof(rover_can_frame_t),
                                            s_raw_rx_storage,
                                            &s_raw_rx_queue_buf);
        s_valid_rx_queue = xQueueCreateStatic(BRIDGE_CAN_VALID_RX_QUEUE_LEN,
                                              (UBaseType_t)sizeof(rover_can_frame_t),
                                              s_valid_rx_storage,
                                              &s_valid_rx_queue_buf);

        if ((s_tx_mutex != NULL) && (s_link_mutex != NULL) &&
            (s_raw_rx_queue != NULL) && (s_valid_rx_queue != NULL)) {
            twai_onchip_node_config_t cfg = {0};
            twai_event_callbacks_t cbs = {0};
            bool is_loopback = (mode == BRIDGE_CAN_MODE_LOOPBACK);
            esp_err_t err = ESP_FAIL;

            cfg.io_cfg.tx = BOARD_PIN_CAN_TX;
            /* In loopback senza transceiver, RX usa TX via GPIO matrix per evitare bus-off */
            cfg.io_cfg.rx = is_loopback ? BOARD_PIN_CAN_TX : BOARD_PIN_CAN_RX;
            cfg.io_cfg.quanta_clk_out = GPIO_NUM_NC;
            cfg.io_cfg.bus_off_indicator = GPIO_NUM_NC;
            cfg.bit_timing.bitrate = ROVER_CAN_BITRATE_BPS;
            cfg.tx_queue_depth = BRIDGE_CAN_TX_QUEUE_DEPTH;
            /* In NORMAL abilita retry hardware su arbitraggio/errori (descrittori in pool statico). */
            cfg.fail_retry_cnt = is_loopback ? 0 : -1;
            cfg.flags.enable_self_test = is_loopback ? 1U : 0U;
            cfg.flags.enable_loopback = is_loopback ? 1U : 0U;

            cbs.on_rx_done = bridge_can_rx_isr_cb;
            cbs.on_state_change = bridge_can_state_isr_cb;

            err = twai_new_node_onchip(&cfg, &s_twai_node);
            if (err == ESP_OK) {
                err = twai_node_register_event_callbacks(s_twai_node, &cbs, NULL);
            }
            if (err == ESP_OK) {
                err = twai_node_enable(s_twai_node);
            }

            if (err == ESP_OK) {
                (void)memset(s_tx_pool, 0, sizeof(s_tx_pool));
                (void)memset(s_tx_desc_pool, 0, sizeof(s_tx_desc_pool));
                s_tx_pool_idx = 0U;
                s_estop_tx_seq = 0U;

                portENTER_CRITICAL(&s_isr_mux);
                s_isr_rx_dropped = 0U;
                s_isr_bus_off_count = 0U;
                s_bus_off_pending = false;
                portEXIT_CRITICAL(&s_isr_mux);

                bridge_can_link_init(&s_link, mode);
                s_initialized = true;
                ok = true;
                ESP_LOGI(TAG_CAN,
                         "TWAI inizializzato @ %u bps (TX=%d RX=%d, mode=%s)",
                         (unsigned int)ROVER_CAN_BITRATE_BPS,
                         (int)cfg.io_cfg.tx,
                         (int)cfg.io_cfg.rx,
                         is_loopback ? "LOOPBACK" : "NORMAL");
            } else {
                ESP_LOGE(TAG_CAN, "Errore init TWAI: %d", (int)err);
            }
        }
    }

    return ok;
}

bridge_can_tx_status_t bridge_can_send_frame(const rover_can_frame_t *frame,
                                             uint32_t now_ms)
{
    bridge_can_tx_status_t status = BRIDGE_CAN_TX_ERR_NULL;

    if (s_initialized && (frame != NULL) && (s_twai_node != NULL) &&
        (s_link_mutex != NULL) && (s_tx_mutex != NULL)) {
        status = BRIDGE_CAN_TX_PACING_WAIT;

        if (xSemaphoreTake(s_tx_mutex, pdMS_TO_TICKS(BRIDGE_CAN_TX_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            if (xSemaphoreTake(s_link_mutex, pdMS_TO_TICKS(BRIDGE_CAN_LOCK_TIMEOUT_MS)) == pdTRUE) {
                status = bridge_can_link_prepare_tx(&s_link, frame, now_ms);
                (void)xSemaphoreGive(s_link_mutex);
            }

            if (status == BRIDGE_CAN_TX_OK) {
                rover_can_frame_t tx_frame = *frame;
                bridge_fi_outcome_t fi_out =
                    bridge_fault_runtime_apply_can_frame(BRIDGE_FI_POINT_CAN_TX,
                                                         &tx_frame,
                                                         now_ms);

                if (fi_out != BRIDGE_FI_OUTCOME_DROPPED) {
                    uint8_t slot = s_tx_pool_idx;
                    uint32_t next_slot = ((uint32_t)slot + 1U) % BRIDGE_CAN_TX_POOL_SLOTS;
                    twai_frame_t *twai_f = &s_tx_desc_pool[slot];
                    esp_err_t tx_err = ESP_FAIL;

                    (void)memset(twai_f, 0, sizeof(*twai_f));
                    (void)memcpy(s_tx_pool[slot], tx_frame.data, ROVER_CAN_DLC);

                    twai_f->header.id = tx_frame.id;
                    twai_f->header.dlc = ROVER_CAN_DLC;
                    twai_f->buffer = s_tx_pool[slot];
                    twai_f->buffer_len = ROVER_CAN_DLC;

                    tx_err = twai_node_transmit(s_twai_node, twai_f, 0);
                    if (tx_err == ESP_OK) {
                        /* Avanza lo slot solo se il driver ha accettato il descrittore in coda. */
                        s_tx_pool_idx = (uint8_t)next_slot;
                        if (xSemaphoreTake(s_link_mutex, pdMS_TO_TICKS(BRIDGE_CAN_LOCK_TIMEOUT_MS)) == pdTRUE) {
                            bridge_can_link_record_tx(&s_link, now_ms);
                            (void)xSemaphoreGive(s_link_mutex);
                        }
                    } else {
                        status = BRIDGE_CAN_TX_PACING_WAIT;
                    }
                }
            }

            (void)xSemaphoreGive(s_tx_mutex);
        }
    }

    return status;
}

bool bridge_can_send_estop_esp32(uint8_t reason_code, uint32_t now_ms)
{
    bool sent = false;

    if (s_initialized && (s_link_mutex != NULL)) {
        struct rover_estop_esp32_t msg = {0};
        rover_can_frame_t frame = {0};
        int packed_len = -1;

        msg.reason = reason_code;
        msg.source_board = (uint8_t)ROVER_BOARD_ESP32;
        msg.fault_mask = 0U;
        msg.reserved = 0U;
        msg.seq = 0U;
        msg.crc = 0U;

        frame.id = (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID;
        frame.dlc = ROVER_CAN_DLC;
        packed_len = rover_estop_esp32_pack(frame.data, &msg, ROVER_CAN_DLC);

        if (packed_len == (int)ROVER_CAN_DLC) {
            rover_msg_status_t fin_st = ROVER_MSG_ERR_NULL;

            if (xSemaphoreTake(s_link_mutex, pdMS_TO_TICKS(BRIDGE_CAN_LOCK_TIMEOUT_MS)) == pdTRUE) {
                fin_st = rover_msg_tx_finalize(frame.data, &s_estop_tx_seq);
                (void)xSemaphoreGive(s_link_mutex);
            }

            if (fin_st == ROVER_MSG_OK) {
                if (bridge_can_send_frame(&frame, now_ms) == BRIDGE_CAN_TX_OK) {
                    sent = true;
                }
            }
        }
    }

    return sent;
}

uint32_t bridge_can_poll_rx(uint32_t now_ms)
{
    uint32_t accepted = 0U;

    if (s_initialized && (s_twai_node != NULL) && (s_link_mutex != NULL) &&
        (s_raw_rx_queue != NULL) && (s_valid_rx_queue != NULL)) {
        bool do_recover = false;
        uint32_t isr_drops = 0U;
        uint32_t isr_bus_offs = 0U;

        portENTER_CRITICAL(&s_isr_mux);
        if (s_bus_off_pending) {
            do_recover = true;
            s_bus_off_pending = false;
        }
        isr_drops = s_isr_rx_dropped;
        s_isr_rx_dropped = 0U;
        isr_bus_offs = s_isr_bus_off_count;
        s_isr_bus_off_count = 0U;
        portEXIT_CRITICAL(&s_isr_mux);

        if (do_recover) {
            (void)twai_node_recover(s_twai_node);
        }

        if (xSemaphoreTake(s_link_mutex, pdMS_TO_TICKS(BRIDGE_CAN_LOCK_TIMEOUT_MS)) == pdTRUE) {
            uint32_t processed = 0U;
            bool queue_empty = false;

            s_link.stats.rx_queue_dropped += isr_drops;
            s_link.stats.bus_off_count += isr_bus_offs;

            while ((processed < BRIDGE_CAN_POLL_MAX_FRAMES) && (!queue_empty)) {
                rover_can_frame_t raw_frame = {0};

                if (xQueueReceive(s_raw_rx_queue, &raw_frame, 0U) == pdTRUE) {
                    bridge_fi_outcome_t fi_out =
                        bridge_fault_runtime_apply_can_frame(BRIDGE_FI_POINT_CAN_RX,
                                                             &raw_frame,
                                                             now_ms);

                    if (fi_out != BRIDGE_FI_OUTCOME_DROPPED) {
                        bridge_can_rx_status_t st =
                            bridge_can_link_process_rx(&s_link, &raw_frame, now_ms);

                        if (st == BRIDGE_CAN_RX_OK) {
                            if (xQueueSend(s_valid_rx_queue, &raw_frame, 0U) == pdTRUE) {
                                accepted++;
                            } else {
                                s_link.stats.rx_queue_dropped++;
                            }
                        }
                    }
                    processed++;
                } else {
                    queue_empty = true;
                }
            }

            (void)xSemaphoreGive(s_link_mutex);
        }
    }

    return accepted;
}

bool bridge_can_pop_rx_frame(rover_can_frame_t *out_frame, uint32_t timeout_ms)
{
    bool popped = false;

    if (s_initialized && (out_frame != NULL) && (s_valid_rx_queue != NULL)) {
        TickType_t ticks = (timeout_ms > 0U) ? pdMS_TO_TICKS(timeout_ms) : (TickType_t)0U;
        if (xQueueReceive(s_valid_rx_queue, out_frame, ticks) == pdTRUE) {
            popped = true;
        }
    }

    return popped;
}

bool bridge_can_get_stats(bridge_can_stats_t *out_stats)
{
    bool ok = false;

    if (s_initialized && (out_stats != NULL) && (s_link_mutex != NULL)) {
        if (xSemaphoreTake(s_link_mutex, pdMS_TO_TICKS(BRIDGE_CAN_LOCK_TIMEOUT_MS)) == pdTRUE) {
            bridge_can_link_get_stats(&s_link, out_stats);
            (void)xSemaphoreGive(s_link_mutex);
            ok = true;
        }
    }

    return ok;
}

bool bridge_can_is_board_alive(rover_board_id_t board,
                               uint32_t now_ms,
                               uint32_t timeout_ms)
{
    bool alive = false;

    if (s_initialized && (s_link_mutex != NULL)) {
        if (xSemaphoreTake(s_link_mutex, pdMS_TO_TICKS(BRIDGE_CAN_LOCK_TIMEOUT_MS)) == pdTRUE) {
            alive = bridge_can_link_is_board_alive(&s_link, board, now_ms, timeout_ms);
            (void)xSemaphoreGive(s_link_mutex);
        }
    }

    return alive;
}

#ifdef CONFIG_BRIDGE_CAN_LOOPBACK_TEST

/** @brief Durata stress test loopback CAN [ms]. */
#define BRIDGE_CAN_LB_STRESS_MS          (10000U)
/** @brief Passo sub-tick tra frame durante lo stress (4 frame per ciclo 20 ms) [ms]. */
#define BRIDGE_CAN_LB_SUBTICK_MS         (5U)
/** @brief Numero totale di frame trasmessi nei 10 s di stress (2000 frame = 200 frame/s). */
#define BRIDGE_CAN_LB_STRESS_FRAMES      (BRIDGE_CAN_LB_STRESS_MS / BRIDGE_CAN_LB_SUBTICK_MS)
/** @brief Timeout attesa ricezione di un singolo frame TWAI [us]. */
#define BRIDGE_CAN_LB_FRAME_TIMEOUT_US   (20000U)
/** @brief Pausa drenaggio bus prima di una fase [ms]. */
#define BRIDGE_CAN_LB_DRAIN_MS           (20U)
/** @brief Intervallo idle finale del task loopback [ms]. */
#define BRIDGE_CAN_LB_IDLE_MS            (10000U)
/** @brief Numero di ID coperti nella Fase 1 round-trip. */
#define BRIDGE_CAN_LB_NUM_IDS            (12U)

/**
 * @brief Resetta in sicurezza code RX, statistiche link e contatori ISR prima di una fase.
 */
static void bridge_can_lb_reset_link(void)
{
    rover_can_frame_t dump = {0};

    (void)twai_node_transmit_wait_all_done(s_twai_node, (int)BRIDGE_CAN_LB_DRAIN_MS);
    vTaskDelay(pdMS_TO_TICKS(BRIDGE_CAN_LB_DRAIN_MS));
    (void)bridge_can_poll_rx(bridge_timing_now_ms());

    while (bridge_can_pop_rx_frame(&dump, 0U)) {
        /* Svuota eventuali frame residui nella coda validata. */
    }

    portENTER_CRITICAL(&s_isr_mux);
    s_isr_rx_dropped = 0U;
    s_isr_bus_off_count = 0U;
    s_bus_off_pending = false;
    portEXIT_CRITICAL(&s_isr_mux);

    if (xSemaphoreTake(s_link_mutex, pdMS_TO_TICKS(BRIDGE_CAN_LOCK_TIMEOUT_MS)) == pdTRUE) {
        bridge_can_link_init(&s_link, BRIDGE_CAN_MODE_LOOPBACK);
        (void)xSemaphoreGive(s_link_mutex);
    }
}

/**
 * @brief Prepara un frame CAN valido (cantools + seq + CRC-8) per uno dei 12 ID ESP32.
 * @param frame_id  Identificativo CAN target.
 * @param seq_ptr   Puntatore al contatore sequenza del canale.
 * @param step_idx  Indice progressivo per variare il payload di test.
 * @param out_frame Frame pronto per la trasmissione TWAI.
 * @return true se il frame e stato impacchettato e finalizzato, false altrimenti.
 */
static bool bridge_can_lb_build_frame(uint16_t frame_id,
                                      uint8_t *seq_ptr,
                                      uint16_t step_idx,
                                      rover_can_frame_t *out_frame)
{
    bool ok = false;

    if ((seq_ptr != NULL) && (out_frame != NULL)) {
        int packed = -1;

        (void)memset(out_frame, 0, sizeof(*out_frame));
        out_frame->id = frame_id;
        out_frame->dlc = ROVER_CAN_DLC;

        switch (frame_id) {
            case (uint16_t)ROVER_ESTOP_H7_FRAME_ID: {
                struct rover_estop_h7_t m = {0};
                m.reason = 1U;
                m.source_board = (uint8_t)ROVER_BOARD_H7;
                m.fault_mask = step_idx;
                packed = rover_estop_h7_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_ESTOP_G4_FRAME_ID: {
                struct rover_estop_g4_t m = {0};
                m.reason = 2U;
                m.source_board = (uint8_t)ROVER_BOARD_G4;
                m.fault_mask = step_idx;
                packed = rover_estop_g4_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID: {
                struct rover_estop_esp32_t m = {0};
                m.reason = 3U;
                m.source_board = (uint8_t)ROVER_BOARD_ESP32;
                m.fault_mask = step_idx;
                packed = rover_estop_esp32_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_ISOLATE_H7_FRAME_ID: {
                struct rover_isolate_h7_t m = {0};
                m.target_board = (uint8_t)ROVER_BOARD_G4;
                m.reason = 1U;
                m.fault_code = step_idx;
                packed = rover_isolate_h7_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_ISOLATE_G4_FRAME_ID: {
                struct rover_isolate_g4_t m = {0};
                m.target_board = (uint8_t)ROVER_BOARD_H7;
                m.reason = 2U;
                m.fault_code = step_idx;
                packed = rover_isolate_g4_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_CMD_H7_FRAME_ID: {
                struct rover_cmd_h7_t m = {0};
                uint16_t v_val = (uint16_t)120U + (uint16_t)(step_idx % 50U);
                m.v_cmd_mms = (int16_t)v_val;
                m.omega_cmd_mrads = (int16_t)(-150);
                m.brake_mode = (uint8_t)ROVER_BRAKE_NONE;
                m.op_mode = (uint8_t)ROVER_MODE_NORMAL;
                m.fsm_state = (uint8_t)(step_idx & 0xFFU);
                packed = rover_cmd_h7_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_CMD_G4_FRAME_ID: {
                struct rover_cmd_g4_t m = {0};
                m.v_cmd_mms = (int16_t)100;
                m.omega_cmd_mrads = (int16_t)200;
                m.brake_mode = (uint8_t)ROVER_BRAKE_SMOOTH;
                m.op_mode = (uint8_t)ROVER_MODE_DEGRADED_L1;
                m.fsm_state = (uint8_t)(step_idx & 0xFFU);
                packed = rover_cmd_g4_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case BRIDGE_CAN_JOYSTICK_FRAME_ID: {
                struct rover_esp32_joystick_t m = {0};
                m.joy_v_permille = (int16_t)500;
                m.joy_w_permille = (int16_t)(-250);
                m.buttons_state = 1U;
                m.joy_health = 0U;
                packed = rover_esp32_joystick_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID: {
                struct rover_g0_wheel_state_t m = {0};
                uint16_t vr_val = (uint16_t)110U + (uint16_t)(step_idx % 40U);
                uint16_t vl_val = (uint16_t)115U + (uint16_t)(step_idx % 40U);
                m.v_right_mms = (int16_t)vr_val;
                m.v_left_mms = (int16_t)vl_val;
                m.g0_status_flags = 1U;
                m.g0_fault_flags = 0U;
                packed = rover_g0_wheel_state_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID: {
                struct rover_g0_imu_diag_t m = {0};
                m.g0_accel_x_mg = (int16_t)45;
                m.g0_yaw_rate_mrads = (int16_t)(-20);
                m.g0_rail_mv = (uint16_t)(6000U + (step_idx % 100U));
                packed = rover_g0_imu_diag_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID: {
                struct rover_g0_odometry_t m = {0};
                m.odom_x_mm = (int16_t)step_idx;
                m.odom_y_mm = (int16_t)(-((int32_t)step_idx));
                m.odom_theta_mrad = (int16_t)500;
                packed = rover_g0_odometry_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            case (uint16_t)ROVER_ESP32_STATUS_FRAME_ID: {
                struct rover_esp32_status_t m = {0};
                m.active_master = (uint8_t)ROVER_MASTER_H7;
                m.isolated_mask = 0U;
                m.can_err_cnt = 0U;
                m.uart_err_cnt = 0U;
                m.esp32_fault_flags = 0U;
                packed = rover_esp32_status_pack(out_frame->data, &m, ROVER_CAN_DLC);
                break;
            }
            default:
                packed = -1;
                break;
        }

        if (packed == (int)ROVER_CAN_DLC) {
            if (rover_msg_tx_finalize(out_frame->data, seq_ptr) == ROVER_MSG_OK) {
                ok = true;
            }
        }
    }

    return ok;
}

/**
 * @brief Attende la ricezione di un singolo frame via TWAI ISR e misura RTT [us].
 * @param expected   Frame atteso in ricezione.
 * @param tx_us      Timestamp di avvio trasmissione [us].
 * @param out_rtt_us Puntatore al tempo round-trip misurato [us].
 * @return true se ricevuto identico a expected entro il timeout, false altrimenti.
 */
static bool bridge_can_lb_wait_match(const rover_can_frame_t *expected,
                                     uint64_t tx_us,
                                     uint32_t *out_rtt_us)
{
    bool matched = false;
    rover_can_frame_t rx = {0};

    if ((expected != NULL) && (out_rtt_us != NULL)) {
        while ((bridge_timing_now_us() - tx_us) < BRIDGE_CAN_LB_FRAME_TIMEOUT_US) {
            (void)bridge_can_poll_rx(bridge_timing_now_ms());
            if (bridge_can_pop_rx_frame(&rx, 0U)) {
                uint64_t rx_us = bridge_timing_now_us();
                *out_rtt_us = (uint32_t)(rx_us - tx_us);
                if ((rx.id == expected->id) &&
                    (rx.dlc == expected->dlc) &&
                    (memcmp(rx.data, expected->data, ROVER_CAN_DLC) == 0)) {
                    matched = true;
                }
                break;
            }
        }
    }

    return matched;
}

/**
 * @brief Invia un frame grezzo su TWAI saltando prepare_tx (solo per test fault injection).
 * @param frame Frame da trasmettere sul bus loopback.
 * @return true se accettato dal driver TWAI, false altrimenti.
 */
static bool bridge_can_lb_send_raw(const rover_can_frame_t *frame)
{
    bool ok = false;

    if ((frame != NULL) && (s_twai_node != NULL) && (s_tx_mutex != NULL)) {
        if (xSemaphoreTake(s_tx_mutex, pdMS_TO_TICKS(BRIDGE_CAN_TX_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            uint8_t slot = s_tx_pool_idx;
            uint32_t next_slot = ((uint32_t)slot + 1U) % BRIDGE_CAN_TX_POOL_SLOTS;
            twai_frame_t *twai_f = &s_tx_desc_pool[slot];

            (void)memset(twai_f, 0, sizeof(*twai_f));
            (void)memcpy(s_tx_pool[slot], frame->data, ROVER_CAN_DLC);

            twai_f->header.id = frame->id;
            twai_f->header.dlc = ROVER_CAN_DLC;
            twai_f->buffer = s_tx_pool[slot];
            twai_f->buffer_len = ROVER_CAN_DLC;

            if (twai_node_transmit(s_twai_node, twai_f, 0) == ESP_OK) {
                s_tx_pool_idx = (uint8_t)next_slot;
                ok = true;
            }
            (void)xSemaphoreGive(s_tx_mutex);
        }
    }

    return ok;
}

/**
 * @brief Fase 1 loopback: round-trip singolo dei 12 ID ESP32 a 500 kbit/s.
 * @return true se tutti i 12 ID passano con integrita payload/CRC/seq.
 */
static bool bridge_can_lb_phase1_roundtrip(void)
{
    static const char *const TAG_LB = "BRIDGE_CAN_LB";
    static const uint16_t k_ids[BRIDGE_CAN_LB_NUM_IDS] = {
        (uint16_t)ROVER_ESTOP_H7_FRAME_ID,
        (uint16_t)ROVER_ESTOP_G4_FRAME_ID,
        (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID,
        (uint16_t)ROVER_ISOLATE_H7_FRAME_ID,
        (uint16_t)ROVER_ISOLATE_G4_FRAME_ID,
        (uint16_t)ROVER_CMD_H7_FRAME_ID,
        (uint16_t)ROVER_CMD_G4_FRAME_ID,
        BRIDGE_CAN_JOYSTICK_FRAME_ID,
        (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID,
        (uint16_t)ROVER_G0_IMU_DIAG_FRAME_ID,
        (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID,
        (uint16_t)ROVER_ESP32_STATUS_FRAME_ID
    };
    uint8_t seqs[BRIDGE_CAN_LB_NUM_IDS] = {0};
    bool all_ok = true;

    bridge_can_lb_reset_link();
    ESP_LOGI(TAG_LB, "[FASE 1/3] Round-trip TWAI 12 ID @ 500 kbit/s (self-test loopback)");

    for (uint8_t idx = 0U; idx < BRIDGE_CAN_LB_NUM_IDS; idx++) {
        rover_can_frame_t tx_frame = {0};
        uint32_t rtt_us = 0U;
        uint16_t step_num = (uint16_t)idx;
        bool step_ok = false;

        step_num = (uint16_t)(step_num + 1U);
        if (bridge_can_lb_build_frame(k_ids[idx], &seqs[idx], step_num, &tx_frame)) {
            uint64_t tx_us = bridge_timing_now_us();
            if (bridge_can_send_frame(&tx_frame, bridge_timing_now_ms()) == BRIDGE_CAN_TX_OK) {
                step_ok = bridge_can_lb_wait_match(&tx_frame, tx_us, &rtt_us);
            }
        }

        ESP_LOGI(TAG_LB,
                 "  ID 0x%02X -> %s (RTT = %" PRIu32 " us, seq=%u)",
                 (unsigned int)k_ids[idx],
                 step_ok ? "OK" : "FAIL",
                 rtt_us,
                 (unsigned int)tx_frame.data[ROVER_MSG_SEQ_INDEX]);

        if (!step_ok) {
            all_ok = false;
        }

        vTaskDelay(pdMS_TO_TICKS(BRIDGE_CAN_LB_SUBTICK_MS));
    }

    return all_ok;
}

/**
 * @brief Fase 2 loopback: stress 10 s a 200 frame/s (4 frame ogni 20 ms con pacing 5 ms).
 * @return true se 2000/2000 frame ricevuti con 0 errori, 0 drop e 0 bus-off.
 */
static bool bridge_can_lb_phase2_stress(void)
{
    static const char *const TAG_LB = "BRIDGE_CAN_LB";
    static const uint16_t k_cycle_ids[4] = {
        (uint16_t)ROVER_CMD_H7_FRAME_ID,
        (uint16_t)ROVER_CMD_G4_FRAME_ID,
        (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID,
        (uint16_t)ROVER_ESP32_STATUS_FRAME_ID
    };
    uint8_t seqs[4] = {0};
    bool ok = false;
    uint32_t tx_total = 0U;
    uint32_t rx_matched = 0U;
    uint32_t rtt_min_us = UINT32_MAX;
    uint32_t rtt_max_us = 0U;
    uint64_t rtt_sum_us = 0ULL;
    TickType_t last_wake = 0U;
    bridge_can_stats_t stats = {0};

    bridge_can_lb_reset_link();
    ESP_LOGI(TAG_LB,
             "[FASE 2/3] Stress 10 s @ 500 kbit/s (200 frame/s, 4 frame/ciclo da 20 ms)");

    last_wake = xTaskGetTickCount();

    for (uint32_t tick = 0U; tick < BRIDGE_CAN_LB_STRESS_FRAMES; tick++) {
        uint8_t ch = (uint8_t)(tick % 4U);
        rover_can_frame_t tx_frame = {0};
        uint32_t rtt_us = 0U;

        if (bridge_can_lb_build_frame(k_cycle_ids[ch], &seqs[ch], (uint16_t)tick, &tx_frame)) {
            uint64_t tx_us = bridge_timing_now_us();
            if (bridge_can_send_frame(&tx_frame, bridge_timing_now_ms()) == BRIDGE_CAN_TX_OK) {
                tx_total++;
                if (bridge_can_lb_wait_match(&tx_frame, tx_us, &rtt_us)) {
                    rx_matched++;
                    if (rtt_us < rtt_min_us) {
                        rtt_min_us = rtt_us;
                    }
                    if (rtt_us > rtt_max_us) {
                        rtt_max_us = rtt_us;
                    }
                    rtt_sum_us += (uint64_t)rtt_us;
                }
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BRIDGE_CAN_LB_SUBTICK_MS));
    }

    if (bridge_can_get_stats(&stats)) {
        uint32_t rtt_avg_us = (rx_matched > 0U) ? (uint32_t)(rtt_sum_us / (uint64_t)rx_matched) : 0U;
        uint32_t min_print = (rx_matched > 0U) ? rtt_min_us : 0U;

        ESP_LOGI(TAG_LB,
                 "  Stress TX=%" PRIu32 " RX_ok=%" PRIu32 " matched=%" PRIu32 " | RTT min/avg/max = %" PRIu32 "/%" PRIu32 "/%" PRIu32 " us",
                 stats.tx_frames,
                 stats.rx_frames_ok,
                 rx_matched,
                 min_print,
                 rtt_avg_us,
                 rtt_max_us);
        ESP_LOGI(TAG_LB,
                 "  Errori/Pacing: defer=%" PRIu32 " crc=%" PRIu32 " dup=%" PRIu32 " old=%" PRIu32 " drop=%" PRIu32 " bus_off=%" PRIu32,
                 stats.tx_pacing_deferred,
                 stats.rx_err_crc,
                 stats.rx_err_seq_dup,
                 stats.rx_err_seq_old,
                 stats.rx_queue_dropped,
                 stats.bus_off_count);

        if ((tx_total == 2000U) &&
            (stats.tx_frames == 2000U) &&
            (stats.rx_frames_ok == 2000U) &&
            (rx_matched == 2000U) &&
            (stats.tx_pacing_deferred == 0U) &&
            (stats.rx_err_crc == 0U) &&
            (stats.rx_err_seq_dup == 0U) &&
            (stats.rx_err_seq_old == 0U) &&
            (stats.rx_queue_dropped == 0U) &&
            (stats.bus_off_count == 0U)) {
            ok = true;
        }
    }

    bridge_timing_print_report("CAN LOOPBACK STRESS 10s (Core 1 RT intact)");
    return ok;
}

/**
 * @brief Fase 3 loopback: pacing 4 ms, bypass E-Stop 0x12 e fault injection CRC/seq su TWAI.
 * @return true se tutte le verifiche di pacing, bypass, errore e recovery coincidono.
 */
static bool bridge_can_lb_phase3_fault_injection(void)
{
    static const char *const TAG_LB = "BRIDGE_CAN_LB";
    bool ok = false;
    uint8_t seq_wheel = 1U;
    uint8_t seq_status = 1U;
    uint8_t seq_estop = 1U;
    uint8_t seq_cmd = 10U;
    uint8_t seq_bad_crc = 11U;
    uint8_t seq_dup = 10U;
    uint8_t seq_old = 9U;
    uint8_t seq_next = 11U;
    rover_can_frame_t frame = {0};
    rover_can_frame_t estop_frame = {0};
    uint32_t dummy_rtt = 0U;
    bridge_can_stats_t stats = {0};
    bool pacing_deferred_ok = false;
    bool estop_bypass_ok = false;
    bool baseline_ok = false;
    bool recovery_ok = false;
    uint32_t t0_ms = 0U;

    /* 3a. Verifica pacing 4 ms + bypass immediato E-Stop 0x12 nello stesso ms */
    bridge_can_lb_reset_link();
    ESP_LOGI(TAG_LB, "[FASE 3/3] Pacing 4 ms, bypass E-Stop 0x12 e fault injection CRC/seq su TWAI");

    t0_ms = bridge_timing_now_ms();
    if (bridge_can_lb_build_frame((uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID, &seq_wheel, 1U, &frame)) {
        uint64_t tx_us = bridge_timing_now_us();
        if (bridge_can_send_frame(&frame, t0_ms) == BRIDGE_CAN_TX_OK) {
            (void)bridge_can_lb_wait_match(&frame, tx_us, &dummy_rtt);
        }
    }

    if (bridge_can_lb_build_frame((uint16_t)ROVER_ESP32_STATUS_FRAME_ID, &seq_status, 2U, &frame)) {
        uint32_t t1_ms = t0_ms + 1U;
        if (bridge_can_send_frame(&frame, t1_ms) == BRIDGE_CAN_TX_PACING_WAIT) {
            pacing_deferred_ok = true;
        }
    }

    if (bridge_can_lb_build_frame((uint16_t)ROVER_ESTOP_ESP32_FRAME_ID, &seq_estop, 3U, &estop_frame)) {
        uint64_t tx_us = bridge_timing_now_us();
        if (bridge_can_send_frame(&estop_frame, t0_ms) == BRIDGE_CAN_TX_OK) {
            estop_bypass_ok = bridge_can_lb_wait_match(&estop_frame, tx_us, &dummy_rtt);
        }
    }

    /* 3b. Fault injection CRC-8, seq duplicato, seq vecchio e recovery su CMD_H7 */
    vTaskDelay(pdMS_TO_TICKS(BRIDGE_CAN_LB_SUBTICK_MS));
    if (bridge_can_lb_build_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq_cmd, 4U, &frame)) {
        uint64_t tx_us = bridge_timing_now_us();
        if (bridge_can_send_frame(&frame, bridge_timing_now_ms()) == BRIDGE_CAN_TX_OK) {
            baseline_ok = bridge_can_lb_wait_match(&frame, tx_us, &dummy_rtt);
        }
    }

    vTaskDelay(pdMS_TO_TICKS(BRIDGE_CAN_LB_SUBTICK_MS));
    if (bridge_can_lb_build_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq_bad_crc, 5U, &frame)) {
        frame.data[ROVER_MSG_CRC_INDEX] = (uint8_t)(frame.data[ROVER_MSG_CRC_INDEX] ^ 0x01U);
        (void)bridge_can_lb_send_raw(&frame);
        vTaskDelay(pdMS_TO_TICKS(BRIDGE_CAN_LB_SUBTICK_MS));
        (void)bridge_can_poll_rx(bridge_timing_now_ms());
    }

    if (bridge_can_lb_build_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq_dup, 6U, &frame)) {
        (void)bridge_can_lb_send_raw(&frame);
        vTaskDelay(pdMS_TO_TICKS(BRIDGE_CAN_LB_SUBTICK_MS));
        (void)bridge_can_poll_rx(bridge_timing_now_ms());
    }

    if (bridge_can_lb_build_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq_old, 7U, &frame)) {
        (void)bridge_can_lb_send_raw(&frame);
        vTaskDelay(pdMS_TO_TICKS(BRIDGE_CAN_LB_SUBTICK_MS));
        (void)bridge_can_poll_rx(bridge_timing_now_ms());
    }

    if (bridge_can_lb_build_frame((uint16_t)ROVER_CMD_H7_FRAME_ID, &seq_next, 8U, &frame)) {
        uint64_t tx_us = bridge_timing_now_us();
        if (bridge_can_send_frame(&frame, bridge_timing_now_ms()) == BRIDGE_CAN_TX_OK) {
            recovery_ok = bridge_can_lb_wait_match(&frame, tx_us, &dummy_rtt);
        }
    }

    if (bridge_can_get_stats(&stats)) {
        ESP_LOGI(TAG_LB,
                 "  Pacing defer=%s | Estop bypass=%s | baseline=%s | recovery=%s | err(crc=%" PRIu32 " dup=%" PRIu32 " old=%" PRIu32 ")",
                 pacing_deferred_ok ? "OK" : "FAIL",
                 estop_bypass_ok ? "OK" : "FAIL",
                 baseline_ok ? "OK" : "FAIL",
                 recovery_ok ? "OK" : "FAIL",
                 stats.rx_err_crc,
                 stats.rx_err_seq_dup,
                 stats.rx_err_seq_old);

        if (pacing_deferred_ok &&
            estop_bypass_ok &&
            baseline_ok &&
            recovery_ok &&
            (stats.tx_pacing_deferred == 1U) &&
            (stats.rx_frames_ok == 4U) &&
            (stats.rx_err_crc == 1U) &&
            (stats.rx_err_seq_dup == 1U) &&
            (stats.rx_err_seq_old == 1U)) {
            ok = true;
        }
    }

    return ok;
}

/**
 * @brief Task monitor su Core 0 che esegue le 3 fasi di validazione loopback TWAI.
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_can_loopback_fn(void *arg)
{
    static const char *const TAG_LB = "BRIDGE_CAN_LB";
    bool p1_ok = false;
    bool p2_ok = false;
    bool p3_ok = false;

    (void)arg;

    ESP_LOGI(TAG_LB, "=== AVVIO SUITE LOOPBACK HARDWARE CAN TWAI ESP32-S3 (500 kbit/s) ===");
    p1_ok = bridge_can_lb_phase1_roundtrip();
    p2_ok = bridge_can_lb_phase2_stress();
    p3_ok = bridge_can_lb_phase3_fault_injection();

    ESP_LOGI(TAG_LB,
             "=== RIEPILOGO LOOPBACK CAN: F1=%s | F2=%s | F3=%s | ESITO=%s ===",
             p1_ok ? "PASS" : "FAIL",
             p2_ok ? "PASS" : "FAIL",
             p3_ok ? "PASS" : "FAIL",
             (p1_ok && p2_ok && p3_ok) ? "PASS" : "FAIL");

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(BRIDGE_CAN_LB_IDLE_MS));
    }
}

bool bridge_can_loopback_test_start(void)
{
    static StackType_t s_stack_lb[BRIDGE_STACK_MONITOR_BYTES];
    static StaticTask_t s_tcb_lb;
    TaskHandle_t handle = xTaskCreateStaticPinnedToCore(
        task_can_loopback_fn,
        "can_loopback",
        BRIDGE_STACK_MONITOR_BYTES,
        NULL,
        BRIDGE_PRIO_MONITOR,
        s_stack_lb,
        &s_tcb_lb,
        BRIDGE_CORE_MONITOR);

    return (handle != NULL);
}

#endif /* CONFIG_BRIDGE_CAN_LOOPBACK_TEST */
