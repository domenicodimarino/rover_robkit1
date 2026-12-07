/**
 * @file main.c
 * @brief Simulatore di traffico CAN (rover.dbc) per test al banco (T06).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdbool.h>
#include <stdint.h>

#include "esp_attr.h"
#include "esp_log.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "rover.h"
#include "rover_msg.h"
#include "rover_params.h"
#include "sim_pins.h"

#define SIM_TX_QUEUE_DEPTH      (16U)   /**< Profondita coda hardware TX TWAI */
#define SIM_RX_QUEUE_LEN        (32U)   /**< Numero massimo frame in coda RX FreeRTOS */
#define SIM_TX_TIMEOUT_MS       (10)    /**< Timeout trasmissione singolo frame CAN [ms] */
#define SIM_RX_POLL_MS          (100U)  /**< Timeout attesa coda RX per stampa periodica [ms] */
#define SIM_SCENARIO_PERIOD_MS  (3000U) /**< Durata di ciascuno scenario di simulazione [ms] */
#define SIM_SCENARIO_COUNT      (5U)    /**< Numero totale di scenari ciclici */
#define SIM_LOG_PERIOD_MS       (1000U) /**< Periodo di stampa delle statistiche RX [ms] */
#define SIM_TASK_STACK_BYTES    (4096U) /**< Dimensione stack dei task FreeRTOS [byte] */
#define SIM_RX_TASK_PRIO        (6U)    /**< Priorita task RX (piu alta di TX) */
#define SIM_TX_TASK_PRIO        (5U)    /**< Priorita task TX periodico a 20 ms */

/* Valori nominali simulati per i 5 scenari */
#define SIM_NOMINAL_V_MMS       (200)   /**< Velocita nominale simulata [mm/s] */
#define SIM_DEGRADED_V_MMS      (120)   /**< Velocita degradata livello 1 simulata [mm/s] */
#define SIM_SONAR_CLEAR_MM      (2500U) /**< Distanza sonar libera simulata [mm] */
#define SIM_TOF_CLEAR_MM        (1500U) /**< Distanza ToF libera simulata [mm] */
#define SIM_CRC_FLIP_MASK       (0x01U) /**< Maschera bit flip per fault injection CRC-8 */

/** @brief Scenari ciclici emessi dal simulatore CAN. */
typedef enum {
    SIM_SCEN_NOMINAL   = 0, /**< H7 e G4 attive e concordi + sensori */
    SIM_SCEN_H7_FAIL   = 1, /**< Failure H7: trasmette solo G4 degradata */
    SIM_SCEN_G4_FAIL   = 2, /**< Failure G4: trasmette solo H7 degradata */
    SIM_SCEN_DUAL_FAIL = 3, /**< Doppia avaria: silenzio totale sul bus */
    SIM_SCEN_ESTOP_CRC = 4  /**< ESTOP H7 valido + CMD H7 con CRC corrotto */
} sim_scenario_t;

static const char *TAG = "ESP32_SIM";       /**< Tag log ESP-IDF del simulatore */
static twai_node_handle_t g_twai_node = NULL; /**< Handle del nodo TWAI hardware */
static QueueHandle_t g_rx_queue = NULL;     /**< Coda RX tra ISR TWAI e sim_rx_task */

/** @brief Prototipo entry point richiesto dal runtime ESP-IDF (MISRA Rule 8.4). */
void app_main(void);

/**
 * @brief Callback ISR chiamata dal controller TWAI alla ricezione di un frame CAN.
 * @param handle   Handle del nodo TWAI sorgente.
 * @param edata    Dati evento RX (non usati).
 * @param user_ctx Contesto utente (non usato).
 * @return true se e stato risvegliato un task a priorita piu alta, false altrimenti.
 */
static bool IRAM_ATTR sim_twai_rx_cb(twai_node_handle_t handle,
                                     const twai_rx_done_event_data_t *edata,
                                     void *user_ctx)
{
    uint8_t rx_buf[ROVER_CAN_DLC] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    twai_frame_t rx_frame = {0};
    BaseType_t high_prio_woken = pdFALSE;

    (void)edata;
    (void)user_ctx;

    rx_frame.buffer = rx_buf;
    rx_frame.buffer_len = ROVER_CAN_DLC;

    if (twai_node_receive_from_isr(handle, &rx_frame) == ESP_OK) {
        if ((g_rx_queue != NULL) && (rx_frame.header.dlc == ROVER_CAN_DLC)) {
            rover_can_frame_t msg;

            msg.id = (uint16_t)(rx_frame.header.id & TWAI_STD_ID_MASK);
            msg.dlc = (uint8_t)rx_frame.header.dlc;
            for (uint8_t i = 0U; i < ROVER_CAN_DLC; i++) {
                msg.data[i] = rx_buf[i];
            }
            (void)xQueueSendFromISR(g_rx_queue, &msg, &high_prio_woken);
        }
    }

    return (high_prio_woken == pdTRUE);
}

/**
 * @brief Trasmette un frame CAN da 8 byte in modo sincrono sul controller TWAI.
 * @param id   Identificativo standard CAN a 11 bit.
 * @param data Buffer payload da 8 byte (gia protetto da seq e CRC-8).
 * @return ESP_OK se trasmesso correttamente, codice di errore ESP-IDF altrimenti.
 */
static esp_err_t sim_twai_send(uint16_t id, const uint8_t data[ROVER_CAN_DLC])
{
    uint8_t tx_buf[ROVER_CAN_DLC] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    twai_frame_t frame = {0};
    esp_err_t err = ESP_ERR_INVALID_STATE;

    if ((g_twai_node != NULL) && (data != NULL)) {
        for (uint8_t i = 0U; i < ROVER_CAN_DLC; i++) {
            tx_buf[i] = data[i];
        }

        frame.header.id = id;
        frame.header.dlc = ROVER_CAN_DLC;
        frame.buffer = tx_buf;
        frame.buffer_len = ROVER_CAN_DLC;

        err = twai_node_transmit(g_twai_node, &frame, SIM_TX_TIMEOUT_MS);
        if (err == ESP_OK) {
            err = twai_node_transmit_wait_all_done(g_twai_node, SIM_TX_TIMEOUT_MS);
        }
    }

    return err;
}

/**
 * @brief Inizializza e abilita il controller TWAI a 500 kbit/s.
 * @return ESP_OK se l'inizializzazione riesce, codice di errore ESP-IDF altrimenti.
 */
static esp_err_t sim_twai_init(void)
{
    twai_onchip_node_config_t cfg = {0};
    twai_event_callbacks_t cbs = {0};
    esp_err_t err;

    cfg.io_cfg.tx = SIM_PIN_CAN_TX;
    /* In loopback senza transceiver, RX usa lo stesso pin di TX via GPIO matrix */
    cfg.io_cfg.rx = (SIM_TWAI_LOOPBACK != 0U) ? SIM_PIN_CAN_TX : SIM_PIN_CAN_RX;
    cfg.io_cfg.quanta_clk_out = GPIO_NUM_NC;
    cfg.io_cfg.bus_off_indicator = GPIO_NUM_NC;
    cfg.bit_timing.bitrate = ROVER_CAN_BITRATE_BPS;
    cfg.tx_queue_depth = SIM_TX_QUEUE_DEPTH;
    cfg.flags.enable_self_test = (SIM_TWAI_LOOPBACK != 0U) ? 1U : 0U;
    cfg.flags.enable_loopback = (SIM_TWAI_LOOPBACK != 0U) ? 1U : 0U;

    cbs.on_rx_done = sim_twai_rx_cb;

    err = twai_new_node_onchip(&cfg, &g_twai_node);
    if (err == ESP_OK) {
        err = twai_node_register_event_callbacks(g_twai_node, &cbs, NULL);
    }
    if (err == ESP_OK) {
        err = twai_node_enable(g_twai_node);
    }

    return err;
}

/**
 * @brief Task di ricezione e validazione CRC/seq dei frame sul bus CAN.
 * @param arg Parametro FreeRTOS del task (non usato).
 */
static void sim_rx_task(void *arg)
{
    rover_can_frame_t msg;
    rover_seq_rx_t seq_cmd_h7;
    rover_seq_rx_t seq_cmd_g4;
    rover_seq_rx_t seq_estop_h7;
    rover_seq_rx_t seq_tof;
    rover_seq_rx_t seq_sonar;
    uint32_t rx_ok = 0U;
    uint32_t rx_crc_err = 0U;
    uint32_t rx_seq_err = 0U;
    int16_t last_h7_v = 0;
    int16_t last_g4_v = 0;
    TickType_t last_log = xTaskGetTickCount();

    (void)arg;

    rover_seq_rx_init(&seq_cmd_h7);
    rover_seq_rx_init(&seq_cmd_g4);
    rover_seq_rx_init(&seq_estop_h7);
    rover_seq_rx_init(&seq_tof);
    rover_seq_rx_init(&seq_sonar);

    while (true) {
        if (xQueueReceive(g_rx_queue, &msg, pdMS_TO_TICKS(SIM_RX_POLL_MS)) == pdTRUE) {
            rover_seq_rx_t *ctx = NULL;

            switch (msg.id) {
                case ROVER_CMD_H7_FRAME_ID:
                    ctx = &seq_cmd_h7;
                    break;
                case ROVER_CMD_G4_FRAME_ID:
                    ctx = &seq_cmd_g4;
                    break;
                case ROVER_ESTOP_H7_FRAME_ID:
                    ctx = &seq_estop_h7;
                    break;
                case ROVER_H7_TOF_DIST_FRAME_ID:
                    ctx = &seq_tof;
                    break;
                case ROVER_G4_SONAR_DIST_FRAME_ID:
                    ctx = &seq_sonar;
                    break;
                default:
                    ctx = NULL;
                    break;
            }

            if (ctx != NULL) {
                rover_msg_status_t st = rover_msg_rx_validate(msg.data, ctx);

                if (st == ROVER_MSG_OK) {
                    rx_ok++;
                    if (msg.id == ROVER_CMD_H7_FRAME_ID) {
                        struct rover_cmd_h7_t cmd;

                        if (rover_cmd_h7_unpack(&cmd, msg.data, ROVER_CAN_DLC) == 0) {
                            last_h7_v = cmd.v_cmd_mms;
                        }
                    } else if (msg.id == ROVER_CMD_G4_FRAME_ID) {
                        struct rover_cmd_g4_t cmd;

                        if (rover_cmd_g4_unpack(&cmd, msg.data, ROVER_CAN_DLC) == 0) {
                            last_g4_v = cmd.v_cmd_mms;
                        }
                    } else {
                        /* Altri ID validati senza decodifica aggiuntiva */
                    }
                } else if (st == ROVER_MSG_ERR_CRC) {
                    rx_crc_err++;
                } else {
                    rx_seq_err++;
                }
            }
        }

        if ((xTaskGetTickCount() - last_log) >= pdMS_TO_TICKS(SIM_LOG_PERIOD_MS)) {
            last_log = xTaskGetTickCount();
            ESP_LOGI(TAG,
                     "RX stats: ok=%lu, crc_err=%lu, seq_err=%lu | last H7_v=%d mm/s, G4_v=%d mm/s",
                     (unsigned long)rx_ok,
                     (unsigned long)rx_crc_err,
                     (unsigned long)rx_seq_err,
                     (int)last_h7_v,
                     (int)last_g4_v);
        }
    }
}

/**
 * @brief Task periodico TX (20 ms, pacing 4 ms) che cicla sui 5 scenari di test.
 * @param arg Parametro FreeRTOS del task (non usato).
 */
static void sim_tx_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t scen_start = last_wake;
    uint32_t scen_idx = 0U;
    uint8_t seq_h7 = 0U;
    uint8_t seq_g4 = 0U;
    uint8_t seq_estop = 0U;
    uint8_t seq_tof = 0U;
    uint8_t seq_sonar = 0U;
    uint8_t raw[ROVER_CAN_DLC];

    (void)arg;

    ESP_LOGI(TAG, "--- Scenario 0: NOMINALE (H7 + G4 + sensori, pacing 4 ms) ---");

    while (true) {
        if ((xTaskGetTickCount() - scen_start) >= pdMS_TO_TICKS(SIM_SCENARIO_PERIOD_MS)) {
            scen_start = xTaskGetTickCount();
            scen_idx = (scen_idx + 1U) % SIM_SCENARIO_COUNT;

            switch ((sim_scenario_t)scen_idx) {
                case SIM_SCEN_NOMINAL:
                    ESP_LOGI(TAG, "--- Scenario 0: NOMINALE (H7 + G4 + sensori) ---");
                    break;
                case SIM_SCEN_H7_FAIL:
                    ESP_LOGI(TAG, "--- Scenario 1: FAILURE H7 (solo G4 degradata 120 mm/s) ---");
                    break;
                case SIM_SCEN_G4_FAIL:
                    ESP_LOGI(TAG, "--- Scenario 2: FAILURE G4 (solo H7 degradata 120 mm/s) ---");
                    break;
                case SIM_SCEN_DUAL_FAIL:
                    ESP_LOGI(TAG, "--- Scenario 3: DOPPIA AVARIA (silenzio bus) ---");
                    break;
                case SIM_SCEN_ESTOP_CRC:
                    ESP_LOGI(TAG, "--- Scenario 4: ESTOP H7 + FAULT INJECTION CRC ---");
                    break;
                default:
                    break;
            }
        }

        switch ((sim_scenario_t)scen_idx) {
            case SIM_SCEN_NOMINAL: {
                struct rover_cmd_h7_t cmd_h7;
                struct rover_cmd_g4_t cmd_g4;
                struct rover_h7_tof_dist_t tof;
                struct rover_g4_sonar_dist_t sonar;

                (void)rover_cmd_h7_init(&cmd_h7);
                cmd_h7.v_cmd_mms = SIM_NOMINAL_V_MMS;
                cmd_h7.brake_mode = (uint8_t)ROVER_BRAKE_NONE;
                cmd_h7.op_mode = (uint8_t)ROVER_MODE_NORMAL;
                cmd_h7.fsm_state = 1U;
                (void)rover_cmd_h7_pack(raw, &cmd_h7, ROVER_CAN_DLC);
                (void)rover_msg_tx_finalize(raw, &seq_h7);
                (void)sim_twai_send(ROVER_CMD_H7_FRAME_ID, raw);

                vTaskDelay(pdMS_TO_TICKS(ROVER_CAN_PACING_MS));

                (void)rover_cmd_g4_init(&cmd_g4);
                cmd_g4.v_cmd_mms = SIM_NOMINAL_V_MMS;
                cmd_g4.brake_mode = (uint8_t)ROVER_BRAKE_NONE;
                cmd_g4.op_mode = (uint8_t)ROVER_MODE_NORMAL;
                cmd_g4.fsm_state = 1U;
                (void)rover_cmd_g4_pack(raw, &cmd_g4, ROVER_CAN_DLC);
                (void)rover_msg_tx_finalize(raw, &seq_g4);
                (void)sim_twai_send(ROVER_CMD_G4_FRAME_ID, raw);

                vTaskDelay(pdMS_TO_TICKS(ROVER_CAN_PACING_MS));

                (void)rover_h7_tof_dist_init(&tof);
                tof.tof_front_mm = SIM_TOF_CLEAR_MM;
                tof.tof_left_mm = SIM_TOF_CLEAR_MM;
                tof.tof_right_mm = SIM_TOF_CLEAR_MM;
                (void)rover_h7_tof_dist_pack(raw, &tof, ROVER_CAN_DLC);
                (void)rover_msg_tx_finalize(raw, &seq_tof);
                (void)sim_twai_send(ROVER_H7_TOF_DIST_FRAME_ID, raw);

                vTaskDelay(pdMS_TO_TICKS(ROVER_CAN_PACING_MS));

                (void)rover_g4_sonar_dist_init(&sonar);
                sonar.sonar_front_mm = SIM_SONAR_CLEAR_MM;
                sonar.sonar_left_mm = SIM_SONAR_CLEAR_MM;
                sonar.sonar_right_mm = SIM_SONAR_CLEAR_MM;
                (void)rover_g4_sonar_dist_pack(raw, &sonar, ROVER_CAN_DLC);
                (void)rover_msg_tx_finalize(raw, &seq_sonar);
                (void)sim_twai_send(ROVER_G4_SONAR_DIST_FRAME_ID, raw);
                break;
            }

            case SIM_SCEN_H7_FAIL: {
                struct rover_cmd_g4_t cmd_g4;
                struct rover_g4_sonar_dist_t sonar;

                (void)rover_cmd_g4_init(&cmd_g4);
                cmd_g4.v_cmd_mms = SIM_DEGRADED_V_MMS;
                cmd_g4.brake_mode = (uint8_t)ROVER_BRAKE_NONE;
                cmd_g4.op_mode = (uint8_t)ROVER_MODE_DEGRADED_L1;
                cmd_g4.fsm_state = 2U;
                (void)rover_cmd_g4_pack(raw, &cmd_g4, ROVER_CAN_DLC);
                (void)rover_msg_tx_finalize(raw, &seq_g4);
                (void)sim_twai_send(ROVER_CMD_G4_FRAME_ID, raw);

                vTaskDelay(pdMS_TO_TICKS(ROVER_CAN_PACING_MS));

                (void)rover_g4_sonar_dist_init(&sonar);
                sonar.sonar_front_mm = SIM_SONAR_CLEAR_MM;
                sonar.sonar_left_mm = SIM_SONAR_CLEAR_MM;
                sonar.sonar_right_mm = SIM_SONAR_CLEAR_MM;
                (void)rover_g4_sonar_dist_pack(raw, &sonar, ROVER_CAN_DLC);
                (void)rover_msg_tx_finalize(raw, &seq_sonar);
                (void)sim_twai_send(ROVER_G4_SONAR_DIST_FRAME_ID, raw);
                break;
            }

            case SIM_SCEN_G4_FAIL: {
                struct rover_cmd_h7_t cmd_h7;
                struct rover_h7_tof_dist_t tof;

                (void)rover_cmd_h7_init(&cmd_h7);
                cmd_h7.v_cmd_mms = SIM_DEGRADED_V_MMS;
                cmd_h7.brake_mode = (uint8_t)ROVER_BRAKE_NONE;
                cmd_h7.op_mode = (uint8_t)ROVER_MODE_DEGRADED_L1;
                cmd_h7.fsm_state = 2U;
                (void)rover_cmd_h7_pack(raw, &cmd_h7, ROVER_CAN_DLC);
                (void)rover_msg_tx_finalize(raw, &seq_h7);
                (void)sim_twai_send(ROVER_CMD_H7_FRAME_ID, raw);

                vTaskDelay(pdMS_TO_TICKS(ROVER_CAN_PACING_MS));

                (void)rover_h7_tof_dist_init(&tof);
                tof.tof_front_mm = SIM_TOF_CLEAR_MM;
                tof.tof_left_mm = SIM_TOF_CLEAR_MM;
                tof.tof_right_mm = SIM_TOF_CLEAR_MM;
                (void)rover_h7_tof_dist_pack(raw, &tof, ROVER_CAN_DLC);
                (void)rover_msg_tx_finalize(raw, &seq_tof);
                (void)sim_twai_send(ROVER_H7_TOF_DIST_FRAME_ID, raw);
                break;
            }

            case SIM_SCEN_DUAL_FAIL:
                /* Nessun frame trasmesso per simulare morte di entrambe le board */
                break;

            case SIM_SCEN_ESTOP_CRC: {
                struct rover_estop_h7_t estop;
                struct rover_cmd_h7_t bad_cmd;
                uint8_t bad_seq = seq_h7;

                (void)rover_estop_h7_init(&estop);
                estop.reason = 1U;
                estop.source_board = (uint8_t)ROVER_BOARD_H7;
                (void)rover_estop_h7_pack(raw, &estop, ROVER_CAN_DLC);
                (void)rover_msg_tx_finalize(raw, &seq_estop);
                (void)sim_twai_send(ROVER_ESTOP_H7_FRAME_ID, raw);

                vTaskDelay(pdMS_TO_TICKS(ROVER_CAN_PACING_MS));

                /* Inietta 1 bit flip sul CRC-8 senza alterare il contatore seq_h7 */
                (void)rover_cmd_h7_init(&bad_cmd);
                bad_cmd.v_cmd_mms = 0;
                bad_cmd.brake_mode = (uint8_t)ROVER_BRAKE_EMERGENCY;
                bad_cmd.op_mode = (uint8_t)ROVER_MODE_STOP;
                (void)rover_cmd_h7_pack(raw, &bad_cmd, ROVER_CAN_DLC);
                (void)rover_msg_tx_finalize(raw, &bad_seq);
                raw[ROVER_MSG_CRC_INDEX] ^= SIM_CRC_FLIP_MASK;
                (void)sim_twai_send(ROVER_CMD_H7_FRAME_ID, raw);
                break;
            }

            default:
                break;
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(ROVER_PERIOD_SUPERVISOR_MS));
    }
}

/**
 * @brief Entry point del simulatore CAN ESP32 (T06).
 */
void app_main(void)
{
    g_rx_queue = xQueueCreate(SIM_RX_QUEUE_LEN, sizeof(rover_can_frame_t));
    if (g_rx_queue == NULL) {
        ESP_LOGE(TAG, "Errore creazione coda RX CAN");
    } else {
        esp_err_t err = sim_twai_init();

        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Errore init TWAI: %d", (int)err);
        } else {
            ESP_LOGI(TAG,
                     "ESP32 CAN Simulator avviato | %u bps | TX=%d RX=%d | mode=%s",
                     (unsigned int)ROVER_CAN_BITRATE_BPS,
                     (int)SIM_PIN_CAN_TX,
                     (int)SIM_PIN_CAN_RX,
                     (SIM_TWAI_LOOPBACK != 0U) ? "LOOPBACK" : "NORMAL");

            (void)xTaskCreate(sim_rx_task,
                              "sim_rx",
                              SIM_TASK_STACK_BYTES,
                              NULL,
                              SIM_RX_TASK_PRIO,
                              NULL);
            (void)xTaskCreate(sim_tx_task,
                              "sim_tx",
                              SIM_TASK_STACK_BYTES,
                              NULL,
                              SIM_TX_TASK_PRIO,
                              NULL);
        }
    }
}
