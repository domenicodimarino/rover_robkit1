/**
 * @file main.c
 * @brief Simulatore di traffico CAN e monitor passivo (rover.dbc 19 ID) per T06, T30 e T38.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>

#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "rover.h"
#include "rover_msg.h"
#include "rover_params.h"
#include "sim_pins.h"
#include "sim_protocol.h"

#define SIM_TX_QUEUE_DEPTH      (16U)   /**< Profondita coda hardware TX TWAI. */
#define SIM_RX_QUEUE_LEN        (64U)   /**< Numero massimo frame in coda RX FreeRTOS. */
#define SIM_TX_TIMEOUT_MS       (10)    /**< Timeout trasmissione singolo frame CAN [ms]. */
#define SIM_RX_POLL_MS          (100U)  /**< Timeout attesa coda RX per stampa periodica [ms]. */
#define SIM_LOG_PERIOD_MS       (1000U) /**< Periodo di stampa delle statistiche RX [ms]. */
#define SIM_TASK_STACK_BYTES    (4096U) /**< Dimensione stack statico dei task FreeRTOS [byte]. */
#define SIM_RX_TASK_PRIO        (6U)    /**< Priorita task RX (piu alta di TX). */
#define SIM_TX_TASK_PRIO        (5U)    /**< Priorita task TX periodico a 20 ms. */

#ifdef CONFIG_SIM_SCENARIO_PERIOD_MS
/** @brief Durata di ciascuno scenario ciclico [ms]. */
#define SIM_SCENARIO_PERIOD_MS  ((uint32_t)CONFIG_SIM_SCENARIO_PERIOD_MS)
#else
/** @brief Durata di ciascuno scenario ciclico [ms]. */
#define SIM_SCENARIO_PERIOD_MS  (3000U)
#endif

#ifdef CONFIG_SIM_MONITOR_REPORT_S
/** @brief Finestra temporale di stampa del report monitor T30 [ms]. */
#define SIM_MONITOR_REPORT_MS   ((uint32_t)CONFIG_SIM_MONITOR_REPORT_S * 1000U)
#else
/** @brief Finestra temporale di stampa del report monitor T30 [ms]. */
#define SIM_MONITOR_REPORT_MS   (600000U)
#endif

static const char *const TAG = "ESP32_SIM";       /**< Tag log ESP-IDF del simulatore. */
static twai_node_handle_t g_twai_node = NULL;     /**< Handle del nodo TWAI hardware. */
static QueueHandle_t g_rx_queue = NULL;           /**< Coda statica RX ISR -> sim_rx_task. */

static portMUX_TYPE g_isr_mux = portMUX_INITIALIZER_UNLOCKED; /**< Spinlock per contatori condivisi con ISR TWAI. */
static uint32_t g_isr_rx_dropped = 0U;            /**< Frame persi in ISR per coda RX piena. */
static uint32_t g_isr_bus_off_cnt = 0U;           /**< Eventi bus-off TWAI rilevati in ISR. */
static uint32_t g_isr_err_passive_cnt = 0U;       /**< Eventi error-passive rilevati in ISR. */
static bool g_bus_off_pending = false;            /**< Richiesta recovery bus-off pendente. */

/** @brief Prototipo entry point richiesto dal runtime ESP-IDF (MISRA Rule 8.4). */
void app_main(void);

/**
 * @brief Restituisce il tempo monotono in millisecondi.
 * @return Timestamp monotono corrente [ms].
 */
static uint32_t sim_now_ms(void)
{
    int64_t us = esp_timer_get_time();
    return (us > 0) ? (uint32_t)((uint64_t)us / 1000U) : 0U;
}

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
        if ((rx_frame.header.ide == 0U) && (rx_frame.header.rtr == 0U) && (g_rx_queue != NULL)) {
            rover_can_frame_t msg = {0};
            uint8_t dlc_u8 = (uint8_t)rx_frame.header.dlc;
            uint8_t copy_len = (dlc_u8 <= ROVER_CAN_DLC) ? dlc_u8 : ROVER_CAN_DLC;

            msg.id = (uint16_t)(rx_frame.header.id & TWAI_STD_ID_MASK);
            msg.dlc = dlc_u8;
            for (uint8_t i = 0U; i < copy_len; i++) {
                msg.data[i] = rx_buf[i];
            }
            if (xQueueSendFromISR(g_rx_queue, &msg, &high_prio_woken) != pdTRUE) {
                portENTER_CRITICAL_ISR(&g_isr_mux);
                g_isr_rx_dropped++;
                portEXIT_CRITICAL_ISR(&g_isr_mux);
            }
        }
    }

    return (high_prio_woken == pdTRUE);
}

/**
 * @brief Callback ISR TWAI su cambio stato errori (error-passive / bus-off).
 * @param handle   Handle nodo TWAI sorgente.
 * @param edata    Nuovo stato errori del controller.
 * @param user_ctx Contesto utente (non usato).
 * @return Sempre false.
 */
static bool IRAM_ATTR sim_twai_state_cb(twai_node_handle_t handle,
                                        const twai_state_change_event_data_t *edata,
                                        void *user_ctx)
{
    (void)handle;
    (void)user_ctx;

    if (edata != NULL) {
        if (edata->new_sta == TWAI_ERROR_BUS_OFF) {
            portENTER_CRITICAL_ISR(&g_isr_mux);
            g_isr_bus_off_cnt++;
            g_bus_off_pending = true;
            portEXIT_CRITICAL_ISR(&g_isr_mux);
        } else if (edata->new_sta == TWAI_ERROR_PASSIVE) {
            portENTER_CRITICAL_ISR(&g_isr_mux);
            g_isr_err_passive_cnt++;
            portEXIT_CRITICAL_ISR(&g_isr_mux);
        } else {
            /* Altri cambi stato (es. ritorno ERROR_ACTIVE). */
        }
    }

    return false;
}

#ifndef CONFIG_SIM_PROFILE_MONITOR
/**
 * @brief Costruisce la bitmask Kconfig delle board reali escluse dalla TX scenari.
 * @return Combinazione di bit SIM_EXCLUDE_*_BIT.
 */
static uint8_t sim_kconfig_exclude_mask(void)
{
    uint8_t mask = SIM_EXCLUDE_NONE_MASK;

#ifdef CONFIG_SIM_EXCLUDE_REAL_H7
    mask |= SIM_EXCLUDE_H7_BIT;
#endif
#ifdef CONFIG_SIM_EXCLUDE_REAL_G4
    mask |= SIM_EXCLUDE_G4_BIT;
#endif
#ifdef CONFIG_SIM_EXCLUDE_REAL_ESP32
    mask |= SIM_EXCLUDE_ESP32_BIT;
#endif
#ifdef CONFIG_SIM_EXCLUDE_REAL_G0
    mask |= SIM_EXCLUDE_G0_BIT;
#endif

    return mask;
}

#ifdef CONFIG_SIM_SCEN_SELECT_NOMINAL
/** @brief Indice dello scenario fisso selezionato via Kconfig. */
#define SIM_FIXED_SCENARIO_IDX  ((uint32_t)SIM_SCEN_NOMINAL)
#elif defined(CONFIG_SIM_SCEN_SELECT_H7_FAIL)
/** @brief Indice dello scenario fisso selezionato via Kconfig. */
#define SIM_FIXED_SCENARIO_IDX  ((uint32_t)SIM_SCEN_H7_FAIL)
#elif defined(CONFIG_SIM_SCEN_SELECT_G4_FAIL)
/** @brief Indice dello scenario fisso selezionato via Kconfig. */
#define SIM_FIXED_SCENARIO_IDX  ((uint32_t)SIM_SCEN_G4_FAIL)
#elif defined(CONFIG_SIM_SCEN_SELECT_DISAGREE)
/** @brief Indice dello scenario fisso selezionato via Kconfig. */
#define SIM_FIXED_SCENARIO_IDX  ((uint32_t)SIM_SCEN_DISAGREE)
#elif defined(CONFIG_SIM_SCEN_SELECT_DUAL_FAIL)
/** @brief Indice dello scenario fisso selezionato via Kconfig. */
#define SIM_FIXED_SCENARIO_IDX  ((uint32_t)SIM_SCEN_DUAL_FAIL)
#elif defined(CONFIG_SIM_SCEN_SELECT_FAULT_INJ)
/** @brief Indice dello scenario fisso selezionato via Kconfig. */
#define SIM_FIXED_SCENARIO_IDX  ((uint32_t)SIM_SCEN_FAULT_INJ)
#endif

/**
 * @brief Verifica se il controller TWAI non ha trasmissioni pendenti in coda.
 * @return true se nessuna cornice e in volo, false altrimenti.
 */
static bool sim_twai_tx_idle(void)
{
    return (g_twai_node != NULL) && (twai_node_transmit_wait_all_done(g_twai_node, 0) == ESP_OK);
}

/**
 * @brief Trasmette un frame CAN da 8 byte in modo sincrono sul controller TWAI.
 * @note  Buffer e descrittore sono statici e vengono riscritti solo a coda TX vuota
 *        (sim_twai_tx_idle) per evitare copie o corruzioni con fail_retry_cnt = -1.
 * @param frame Frame CAN sorgente (DLC = 8, payload gia finalizzato).
 * @return ESP_OK se trasmesso correttamente, codice di errore ESP-IDF altrimenti.
 */
static esp_err_t sim_twai_send(const rover_can_frame_t *frame)
{
    static uint8_t s_tx_buf[ROVER_CAN_DLC];
    static twai_frame_t s_twai_f;
    esp_err_t err = ESP_ERR_INVALID_STATE;

    if (sim_twai_tx_idle() && (frame != NULL) && (frame->dlc == ROVER_CAN_DLC)) {
        for (uint8_t i = 0U; i < ROVER_CAN_DLC; i++) {
            s_tx_buf[i] = frame->data[i];
        }

        s_twai_f = (twai_frame_t){0};
        s_twai_f.header.id = frame->id;
        s_twai_f.header.dlc = ROVER_CAN_DLC;
        s_twai_f.buffer = s_tx_buf;
        s_twai_f.buffer_len = ROVER_CAN_DLC;

        err = twai_node_transmit(g_twai_node, &s_twai_f, SIM_TX_TIMEOUT_MS);
        if (err == ESP_OK) {
            err = twai_node_transmit_wait_all_done(g_twai_node, SIM_TX_TIMEOUT_MS);
        }
    }

    return err;
}
#endif

/**
 * @brief Inizializza e abilita il controller TWAI a 500 kbit/s secondo Kconfig.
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
    cfg.fail_retry_cnt = (SIM_TWAI_LOOPBACK != 0U) ? 0 : -1;
    cfg.flags.enable_self_test = (SIM_TWAI_LOOPBACK != 0U) ? 1U : 0U;
    cfg.flags.enable_loopback = (SIM_TWAI_LOOPBACK != 0U) ? 1U : 0U;
    cfg.flags.enable_listen_only = (SIM_TWAI_LISTEN_ONLY != 0U) ? 1U : 0U;

    cbs.on_rx_done = sim_twai_rx_cb;
    cbs.on_state_change = sim_twai_state_cb;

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
 * @brief Stampa la tabella completa per canale dei 19 ID rover.dbc (report T30/T38).
 * @param mon         Puntatore al contesto monitor RX.
 * @param elapsed_ms  Tempo trascorso dall'avvio [ms].
 * @param rx_drop     Contatore frame RX persi in ISR per coda piena.
 * @param bus_off     Contatore eventi TWAI bus-off.
 * @param err_passive Contatore eventi TWAI error-passive.
 */
static void sim_print_channel_report(const sim_rx_monitor_t *mon,
                                     uint32_t elapsed_ms,
                                     uint32_t rx_drop,
                                     uint32_t bus_off,
                                     uint32_t err_passive)
{
    uint8_t active_ids = 0U;

    ESP_LOGI(TAG, "==================== CAN REPORT (t=%" PRIu32 " ms) ====================", elapsed_ms);
    for (uint8_t i = 0U; i < SIM_CHAN_COUNT; i++) {
        const sim_channel_stat_t *ch = &mon->channels[i];
        if (ch->seen || (ch->crc_err > 0U) || (ch->seq_dup > 0U) || (ch->seq_old > 0U)) {
            if (ch->seen) {
                active_ids++;
            }
            ESP_LOGI(TAG,
                     "  0x%02X %-14s | ok=%5" PRIu32 " crc=%3" PRIu32 " dup=%3" PRIu32 " old=%3" PRIu32 " gap=%3" PRIu32,
                     (unsigned int)sim_rx_channel_id(i),
                     sim_rx_channel_name(i),
                     ch->rx_ok,
                     ch->crc_err,
                     ch->seq_dup,
                     ch->seq_old,
                     ch->seq_gaps);
        }
    }
    ESP_LOGI(TAG,
             "TOTALS: ids=%u/%u ok=%" PRIu32 " crc=%" PRIu32 " dup=%" PRIu32 " old=%" PRIu32
             " gap=%" PRIu32 " resync=%" PRIu32 " unk=%" PRIu32 " dlc=%" PRIu32 " drop=%" PRIu32 " boff=%" PRIu32
             " epas=%" PRIu32 " | batt H7=%" PRIu16 "mV G4=%" PRIu16 "mV",
             (unsigned int)active_ids,
             (unsigned int)SIM_CHAN_COUNT,
             mon->total_ok,
             mon->total_crc_err,
             mon->total_seq_dup,
             mon->total_seq_old,
             mon->total_seq_gaps,
             mon->total_seq_resyncs,
             mon->total_unknown_id,
             mon->total_dlc_err,
             rx_drop,
             bus_off,
             err_passive,
             mon->last_h7_batt_mv,
             mon->last_g4_batt_mv);
}

/**
 * @brief Task di ricezione, validazione su tutti e 19 gli ID rover.dbc e logging T30/T38.
 * @param arg Parametro FreeRTOS del task (non usato).
 */
static void sim_rx_task(void *arg)
{
    static sim_rx_monitor_t s_mon;
    rover_can_frame_t msg = {0};
    uint32_t start_ms = sim_now_ms();
    uint32_t last_log_ms = start_ms;
    uint32_t last_report_ms = start_ms;
#ifdef CONFIG_SIM_PROFILE_MONITOR
    const uint32_t report_period_ms = SIM_MONITOR_REPORT_MS;
#else
    const uint32_t report_period_ms = SIM_SCENARIO_PERIOD_MS * SIM_SCENARIO_COUNT;
#endif

    (void)arg;

    sim_rx_init(&s_mon);

    while (true) {
        if (xQueueReceive(g_rx_queue, &msg, pdMS_TO_TICKS(SIM_RX_POLL_MS)) == pdTRUE) {
            (void)sim_rx_process_frame(&s_mon, &msg, sim_now_ms());
        }

        uint32_t now_ms = sim_now_ms();
        bool need_recover = false;
        uint32_t rx_drop = 0U;
        uint32_t bus_off = 0U;
        uint32_t err_passive = 0U;

        portENTER_CRITICAL(&g_isr_mux);
        need_recover = g_bus_off_pending;
        g_bus_off_pending = false;
        rx_drop = g_isr_rx_dropped;
        bus_off = g_isr_bus_off_cnt;
        err_passive = g_isr_err_passive_cnt;
        portEXIT_CRITICAL(&g_isr_mux);

        if (need_recover && (SIM_TWAI_LISTEN_ONLY == 0U) && (g_twai_node != NULL)) {
            ESP_LOGW(TAG, "TWAI bus-off rilevato (cnt=%" PRIu32 "): avvio recovery", bus_off);
            (void)twai_node_recover(g_twai_node);
        }

        if ((uint32_t)(now_ms - last_log_ms) >= SIM_LOG_PERIOD_MS) {
            last_log_ms = now_ms;
            sim_rx_refresh_disagree(&s_mon, now_ms);
            bool h7_up = sim_rx_is_board_alive(&s_mon, ROVER_BOARD_H7, now_ms, ROVER_TIMEOUT_ESP32_FAILOVER_MS);
            bool g4_up = sim_rx_is_board_alive(&s_mon, ROVER_BOARD_G4, now_ms, ROVER_TIMEOUT_ESP32_STOP_MS);
            bool esp_up = sim_rx_is_board_alive(&s_mon, ROVER_BOARD_ESP32, now_ms, ROVER_TIMEOUT_G0_ALIVE_MS);
            bool g0_up = sim_rx_is_board_alive(&s_mon, ROVER_BOARD_G0, now_ms, ROVER_TIMEOUT_G0_ALIVE_MS);

            ESP_LOGI(TAG,
                     "RX ok=%" PRIu32 " crc=%" PRIu32 " dup=%" PRIu32 " old=%" PRIu32 " gap=%" PRIu32 " unk=%" PRIu32
                     " drop=%" PRIu32 " boff=%" PRIu32 " | alive[H7=%u G4=%u ESP=%u G0=%u]"
                     " | H7_v=%d G4_v=%d dis=%u",
                     s_mon.total_ok,
                     s_mon.total_crc_err,
                     s_mon.total_seq_dup,
                     s_mon.total_seq_old,
                     s_mon.total_seq_gaps,
                     s_mon.total_unknown_id,
                     rx_drop,
                     bus_off,
                     h7_up ? 1U : 0U,
                     g4_up ? 1U : 0U,
                     esp_up ? 1U : 0U,
                     g0_up ? 1U : 0U,
                     (int)s_mon.last_h7_v_mms,
                     (int)s_mon.last_g4_v_mms,
                     s_mon.disagree_active ? 1U : 0U);
        }

        if ((uint32_t)(now_ms - last_report_ms) >= report_period_ms) {
            last_report_ms = now_ms;
            sim_print_channel_report(&s_mon, (uint32_t)(now_ms - start_ms), rx_drop, bus_off, err_passive);
        }
    }
}

#ifndef CONFIG_SIM_PROFILE_MONITOR
/**
 * @brief Task periodico TX (20 ms, pacing 4 ms) che cicla sui 6 scenari T38.
 * @param arg Parametro FreeRTOS del task (non usato).
 */
static void sim_tx_task(void *arg)
{
    static sim_tx_gen_t s_gen;
    TickType_t last_wake = xTaskGetTickCount();
#ifdef SIM_FIXED_SCENARIO_IDX
    const uint32_t scen_idx = SIM_FIXED_SCENARIO_IDX;
#else
    uint32_t scen_start_ms = sim_now_ms();
    uint32_t scen_idx = 0U;
#endif
    uint32_t cycle_idx = 0U;
    rover_can_frame_t batch[SIM_MAX_CYCLE_FRAMES];

    (void)arg;

    sim_tx_init(&s_gen);
    sim_tx_set_exclude_mask(&s_gen, sim_kconfig_exclude_mask());
    ESP_LOGI(TAG, "--- Scenario %" PRIu32 ": %s (excl=0x%02X) ---",
             scen_idx,
             sim_scenario_name((sim_scenario_t)scen_idx),
             (unsigned int)s_gen.exclude_boards_mask);

    while (true) {
#ifndef SIM_FIXED_SCENARIO_IDX
        uint32_t now_ms = sim_now_ms();
        if ((uint32_t)(now_ms - scen_start_ms) >= SIM_SCENARIO_PERIOD_MS) {
            scen_start_ms = now_ms;
            scen_idx = (scen_idx + 1U) % SIM_SCENARIO_COUNT;
            cycle_idx = 0U;
            ESP_LOGI(TAG, "--- Scenario %" PRIu32 ": %s ---",
                     scen_idx,
                     sim_scenario_name((sim_scenario_t)scen_idx));
        }
#endif

        uint8_t count = 0U;
        if (sim_twai_tx_idle() &&
            sim_tx_build_cycle(&s_gen, (sim_scenario_t)scen_idx, cycle_idx, batch, &count)) {
            for (uint8_t i = 0U; i < count; i++) {
                if (sim_twai_send(&batch[i]) != ESP_OK) {
                    break;
                }
                if ((uint8_t)(i + 1U) < count) {
                    vTaskDelay(pdMS_TO_TICKS(ROVER_CAN_PACING_MS));
                }
            }
            cycle_idx++;
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(ROVER_PERIOD_SUPERVISOR_MS));
    }
}
#endif

/**
 * @brief Entry point del simulatore/monitor CAN ESP32 (T06 / T30 / T38).
 */
void app_main(void)
{
    static StaticQueue_t s_rx_queue_buf;
    static uint8_t s_rx_queue_storage[SIM_RX_QUEUE_LEN * sizeof(rover_can_frame_t)];
    static StackType_t s_rx_stack[SIM_TASK_STACK_BYTES];
    static StaticTask_t s_rx_tcb;
#ifndef CONFIG_SIM_PROFILE_MONITOR
    static StackType_t s_tx_stack[SIM_TASK_STACK_BYTES];
    static StaticTask_t s_tx_tcb;
#endif
    const char *mode_str = (SIM_TWAI_LOOPBACK != 0U)
                               ? "LOOPBACK"
                               : ((SIM_TWAI_LISTEN_ONLY != 0U) ? "LISTEN_ONLY" : "NORMAL");
#ifdef CONFIG_SIM_PROFILE_MONITOR
    const char *prof_str = "MONITOR";
#else
    const char *prof_str = "SCENARIOS";
#endif

    g_rx_queue = xQueueCreateStatic(SIM_RX_QUEUE_LEN,
                                    (UBaseType_t)sizeof(rover_can_frame_t),
                                    s_rx_queue_storage,
                                    &s_rx_queue_buf);
    if (g_rx_queue == NULL) {
        ESP_LOGE(TAG, "Errore creazione coda statica RX CAN");
    } else {
        esp_err_t err = sim_twai_init();

        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Errore init TWAI: %d", (int)err);
        } else {
            ESP_LOGI(TAG,
                     "ESP32 CAN Simulator avviato | %u bps | TX=%d RX=%d | twai=%s | profile=%s | IDs=%u",
                     (unsigned int)ROVER_CAN_BITRATE_BPS,
                     (int)SIM_PIN_CAN_TX,
                     (int)SIM_PIN_CAN_RX,
                     mode_str,
                     prof_str,
                     (unsigned int)SIM_CHAN_COUNT);

            (void)xTaskCreateStatic(sim_rx_task,
                                    "sim_rx",
                                    SIM_TASK_STACK_BYTES,
                                    NULL,
                                    SIM_RX_TASK_PRIO,
                                    s_rx_stack,
                                    &s_rx_tcb);
#ifndef CONFIG_SIM_PROFILE_MONITOR
            (void)xTaskCreateStatic(sim_tx_task,
                                    "sim_tx",
                                    SIM_TASK_STACK_BYTES,
                                    NULL,
                                    SIM_TX_TASK_PRIO,
                                    s_tx_stack,
                                    &s_tx_tcb);
#endif
        }
    }
}
