/**
 * @file    g4_rtsa_tasks.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Task set FreeRTOS statico STM32G474RE (integrazione reale + modalita stub RTSA T10).
 *
 * Implementa i 7 task RT statici della board STM32G4 (Spec. Sez. 4.8) con priorita
 * Rate Monotonic, precedenze tramite Task Notification, cambi di modo cooperativi
 * tramite EventGroup e misure WCET/WCRT su DWT->CYCCNT:
 *   - G4_RTSA_STUB_MODE == 0U (default): esecuzione reale integrata con g4_app_bridge,
 *     g4_supervisor (Embedded Coder), FDCAN1 (g4_can), USART3 backup (g4_uart_backup),
 *     3 sonar HC-SR04 (sr04 + g4_sonar_sched) e ADC1+DMA circolare senza IRQ DMA;
 *   - G4_RTSA_STUB_MODE == 1U: suite di validazione RTSA T10 a stub CPU calibrati.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g4_rtsa_tasks.h"

#include <stddef.h>

#include "FreeRTOS.h"
#include "adc.h"
#include "event_groups.h"
#include "fdcan.h"
#include "main.h"
#include "semphr.h"
#include "task.h"
#include "tim.h"
#include "usart.h"

#if (G4_RTSA_STUB_MODE == 0U)
#include "g4_app_bridge.h"
#include "g4_can.h"
#include "g4_sensors_math.h"
#include "g4_supervisor.h"
#include "g4_uart_backup.h"
#include "sr04.h"
#endif

/** @brief Bit EventGroup attivo per task_supervision (NORMAL; in real mode anche INIT/STOP). */
#define G4_EVT_NORMAL_BIT               ((EventBits_t)0x01UL)
/** @brief Bit EventGroup attivo esclusivamente in ROVER_MODE_DEGRADED_L1 / L2. */
#define G4_EVT_DEGRADED_BIT             ((EventBits_t)0x02UL)
/** @brief Bit EventGroup attivo in NORMAL o DEGRADED (in real mode anche INIT; 0 in STOP). */
#define G4_EVT_NON_STOP_BIT             ((EventBits_t)0x04UL)
/** @brief Bit EventGroup attivo esclusivamente in ROVER_MODE_STOP. */
#define G4_EVT_STOP_BIT                 ((EventBits_t)0x08UL)
/** @brief Bit EventGroup attivo per sensori locali (sonar, temp MCU/VBAT) tranne fail-silent. */
#define G4_EVT_SENSORS_BIT              ((EventBits_t)0x10UL)
/** @brief Maschera completa di tutti i bit dell'EventGroup di modo. */
#define G4_EVT_ALL_MASK                 ((EventBits_t)0x1FUL)

/** @brief Bitmask cause di stop pendenti (priorita: DEADLINE_MISS > BTN_ESTOP > BTN_STOP > CAN_ESTOP). */
#define G4_STOP_MASK_DEADLINE_MISS      (0x01U)
#define G4_STOP_MASK_BTN_ESTOP          (0x02U)
#define G4_STOP_MASK_BTN_STOP           (0x04U)
#define G4_STOP_MASK_CAN_ESTOP          (0x08U)

/** @brief Timeout attesa mutex di stato/bridge [ms]. */
#define G4_MODE_MUTEX_TIMEOUT_MS        (5U)
/** @brief Timeout trasmissione UART di debug [ms]. */
#define G4_UART_TX_TIMEOUT_MS           (50U)
/** @brief Microsecondi in un secondo per conversione cicli DWT. */
#define G4_US_PER_SEC                   (1000000U)
/** @brief Numero di slot nella sequenza sonar F-L-F-R. */
#define G4_SONAR_SLOTS_PER_CYCLE        (4U)
/** @brief Dimensione buffer di formattazione riga CSV rtsa [byte]. */
#define G4_CSV_LINE_BUF_SIZE            (128U)
/** @brief Massimo numero di cifre decimali per uint32_t. */
#define G4_UART_U32_BUF_SIZE            (12U)
/** @brief Base decimale per conversione numeri UART. */
#define G4_UART_DEC_RADIX               (10U)

#if (G4_RTSA_STUB_MODE == 0U)
/** @brief Numero di canali ADC1 acquisiti in DMA circolare (IN1, IN2, IN16=TEMP_MCU, IN7=VBAT). */
#define G4_ADC_DMA_CHANNELS             (4U)
/** @brief Valore centrale nominale joystick locale inutilizzato (joystick arriva da 0x3A BLE). */
#define G4_JOY_CENTER_RAW               (2048U)
/** @brief Massimo numero di frame CAN drenati per ciclo da 20 ms. */
#define G4_CAN_RX_DRAIN_MAX             (16U)
/** @brief Massimo numero di frame UART backup drenati per ciclo da 20 ms. */
#define G4_UART_RX_DRAIN_MAX            (8U)
/** @brief Divisore stampa diagnostica LPUART1 (10 x 100 ms = 1 s). */
#define G4_DIAG_PRINT_DIV               (10U)
/** @brief Divisore servizio Bus-Off CAN nel ciclo supervisore (5 x 20 ms = 100 ms). */
#define G4_CAN_SERVICE_DIV              (5U)
/** @brief Valore fsm_state del supervisore in FAULT_STOP (allineato a H7Mode::FAULT_STOP). */
#define G4_SUP_FSM_FAULT_STOP           (3U)
/** @brief Codice guasto E-Stop hardware/remoto nel supervisore G4. */
#define G4_SUP_FAULT_CODE_ESTOP         (1U)
/** @brief Soglia velocita angolare per considerare il rover in rotazione sul posto [mrad/s]. */
#define G4_ROTATING_W_THRESH_MRADS      (200)
#else
/** @brief Numero di iterazioni di calibrazione dello stub CPU. */
#define G4_STUB_CALIB_ITERS             (50000U)
/** @brief Durata osservazione Scenario 1 (NORMAL) [ms]. */
#define G4_SCEN_NORMAL_MS               (3000U)
/** @brief Durata osservazione Scenario 2 (DEGRADED_L1, H7 isolata) [ms]. */
#define G4_SCEN_DEGRADED_MS             (3000U)
/** @brief Durata osservazione Scenario 3 (STOP + test recovery) [ms]. */
#define G4_SCEN_STOP_WAIT_MS            (1000U)
/** @brief Durata osservazione post-recovery [ms]. */
#define G4_SCEN_POST_RESUME_MS          (1000U)
/** @brief Durata attesa post E-Stop diretto [ms]. */
#define G4_SCEN_ESTOP_WAIT_MS           (500U)
/** @brief Carico extra iniettato su task_temp (D = 10 ms) nello Scenario 5 [us]. */
#define G4_SCEN_FAULT_EXTRA_US          (12000U)
/** @brief Attesa rilevamento 3 deadline miss consecutivi nello Scenario 5 [ms]. */
#define G4_SCEN_FAULT_WAIT_MS           (500U)
#endif

static SemaphoreHandle_t  s_mode_mutex  = NULL;
static EventGroupHandle_t s_mode_evt    = NULL;
static TaskHandle_t       s_handle_stop = NULL;
static TaskHandle_t       s_handle_tx   = NULL;

static g4_mode_state_t s_mode_state;
static g4_timing_ctx_t s_timing_ctx;

static uint32_t s_dwt_last_cyc = 0U;
static uint64_t s_dwt_acc_cyc  = 0ULL;

static volatile uint32_t         s_pending_stop_mask   = 0U;
static volatile uint32_t         s_stop_trigger_us     = 0U;
static volatile uint32_t         s_tx_release_us       = 0U;
static volatile uint32_t         s_sonar_slot_count    = 0U;

#if (G4_RTSA_STUB_MODE == 0U)
static g4_app_bridge_t   s_bridge;
static sr04_t            s_sonars[G4_SONAR_COUNT];
static volatile uint16_t s_adc_dma_buf[G4_ADC_DMA_CHANNELS];
static uint32_t          s_can_service_div = 0U;
static rover_can_frame_t s_can_estop_frame;
static bool              s_can_estop_pending = false;
static rover_can_frame_t s_uart_estop_frame;
static bool              s_uart_estop_pending = false;
#else
static g4_rtsa_sample_t  s_last_samples[G4_TASK_COUNT];
static bool              s_sample_valid[G4_TASK_COUNT];
static uint32_t          s_loops_per_us = 20U;
#endif

/**
 * @brief Converte una causa g4_stop_reason_t nel corrispondente bit di s_pending_stop_mask.
 */
static uint32_t g4_stop_reason_to_mask(g4_stop_reason_t reason)
{
    uint32_t bit = G4_STOP_MASK_BTN_ESTOP;

    switch (reason) {
        case G4_STOP_DEADLINE_MISS:
            bit = G4_STOP_MASK_DEADLINE_MISS;
            break;
        case G4_STOP_BTN_STOP:
            bit = G4_STOP_MASK_BTN_STOP;
            break;
        case G4_STOP_CAN_ESTOP:
            bit = G4_STOP_MASK_CAN_ESTOP;
            break;
        case G4_STOP_BTN_ESTOP:
        default:
            bit = G4_STOP_MASK_BTN_ESTOP;
            break;
    }

    return bit;
}

/**
 * @brief Abilita il contatore cicli hardware DWT senza azzerare DWT->CYCCNT.
 */
static void g4_dwt_enable(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    s_dwt_last_cyc = DWT->CYCCNT;
    s_dwt_acc_cyc = 0ULL;
}

/**
 * @brief Restituisce un timestamp monotono in microsecondi (uint32_t) immune al wrap a 25 s di DWT.
 * @return Tempo monotono in microsecondi.
 */
static uint32_t g4_now_us(void)
{
    uint32_t cycles_per_us = SystemCoreClock / G4_US_PER_SEC;
    uint32_t denom = (cycles_per_us > 0U) ? cycles_per_us : 1U;
    uint64_t total_cyc = 0ULL;
    uint64_t us_64 = 0ULL;

    taskENTER_CRITICAL();
    {
        uint32_t cur_cyc = DWT->CYCCNT;
        uint32_t delta = cur_cyc - s_dwt_last_cyc;
        s_dwt_last_cyc = cur_cyc;
        s_dwt_acc_cyc += (uint64_t)delta;
        total_cyc = s_dwt_acc_cyc;
    }
    taskEXIT_CRITICAL();

    us_64 = total_cyc / (uint64_t)denom;
    return (uint32_t)us_64;
}

/**
 * @brief Restituisce il tempo corrente in millisecondi dal tick FreeRTOS.
 * @return Millisecondi monotoni dall'avvio dello scheduler.
 */
static uint32_t g4_now_ms(void)
{
    TickType_t ticks = xTaskGetTickCount();
    uint32_t ms = (uint32_t)ticks;
    return ms;
}

/**
 * @brief Limita release_us affinche non superi mai start_us (gestione sicura del wrap uint32).
 * @param expected_us Istante nominale atteso di rilascio [us].
 * @param start_us    Istante effettivo di inizio esecuzione [us].
 * @return Istante di rilascio coerente con start_us [us].
 */
static uint32_t g4_clamp_release_us(uint32_t expected_us, uint32_t start_us)
{
    uint32_t diff_u = start_us - expected_us;
    int32_t diff_s = (int32_t)diff_u;
    uint32_t result = (diff_s >= 0) ? expected_us : start_us;
    return result;
}

/**
 * @brief Aggiorna i bit dell'EventGroup di modo in coerenza con rover_op_mode_t.
 * @param mode Modalita operativa target.
 */
static void g4_apply_event_bits(rover_op_mode_t mode)
{
    if (s_mode_evt != NULL) {
        (void)xEventGroupClearBits(s_mode_evt, G4_EVT_ALL_MASK);
        switch (mode) {
            case ROVER_MODE_NORMAL:
                (void)xEventGroupSetBits(s_mode_evt,
                    G4_EVT_NORMAL_BIT | G4_EVT_NON_STOP_BIT | G4_EVT_SENSORS_BIT);
                break;
            case ROVER_MODE_DEGRADED_L1:
            case ROVER_MODE_DEGRADED_L2:
                (void)xEventGroupSetBits(s_mode_evt,
                    G4_EVT_DEGRADED_BIT | G4_EVT_NON_STOP_BIT | G4_EVT_SENSORS_BIT);
                break;
            case ROVER_MODE_STOP:
#if (G4_RTSA_STUB_MODE == 0U)
                if (s_mode_state.tx_inhibited) {
                    /* Fail-silent totale dopo 3 deadline miss: ferma supervisione e sensori */
                    (void)xEventGroupSetBits(s_mode_evt, G4_EVT_STOP_BIT);
                } else {
                    /* STOP con bus attivo: mantiene 0x21 v=0, Bus-Off recovery e sensori freschi */
                    (void)xEventGroupSetBits(s_mode_evt,
                        G4_EVT_NORMAL_BIT | G4_EVT_STOP_BIT | G4_EVT_SENSORS_BIT);
                }
#else
                (void)xEventGroupSetBits(s_mode_evt, G4_EVT_STOP_BIT);
#endif
                break;
            case ROVER_MODE_INIT:
            default:
#if (G4_RTSA_STUB_MODE == 0U)
                (void)xEventGroupSetBits(s_mode_evt,
                    G4_EVT_NORMAL_BIT | G4_EVT_NON_STOP_BIT | G4_EVT_SENSORS_BIT);
#endif
                break;
        }
    }
}

/**
 * @brief Registra un job nel contesto temporale protetto da sezione critica.
 */
static bool g4_record_job_locked(g4_task_id_t id,
                                 uint32_t release_us,
                                 uint32_t start_us,
                                 uint32_t finish_us)
{
    bool fault = false;
    uint32_t t_ms = g4_now_ms();
    g4_rtsa_sample_t sample;

    taskENTER_CRITICAL();
    fault = g4_timing_record_job(&s_timing_ctx, id, t_ms,
                                 release_us, start_us, finish_us, &sample);
#if (G4_RTSA_STUB_MODE != 0U)
    {
        uint32_t idx = (uint32_t)id;
        if (idx < (uint32_t)G4_TASK_COUNT) {
            s_last_samples[idx] = sample;
            s_sample_valid[idx] = true;
        }
    }
#endif
    taskEXIT_CRITICAL();

    return fault;
}

/**
 * @brief Attende i bit dell'EventGroup di modo senza mai usare vTaskSuspend().
 */
static EventBits_t g4_wait_mode_bits(EventBits_t bits, TickType_t timeout_ticks)
{
    EventBits_t active = 0U;

    if (s_mode_evt != NULL) {
        active = xEventGroupWaitBits(s_mode_evt, bits, pdFALSE, pdFALSE, timeout_ticks);
    }

    return active;
}

/**
 * @brief Trasmette una stringa ASCII terminata da NUL su LPUART1 senza usare stdio.h.
 */
static void g4_uart_puts(const char *str)
{
    if (str != NULL) {
        uint16_t len = 0U;

        while (str[len] != '\0') {
            len += 1U;
        }
        if (len > 0U) {
            (void)HAL_UART_Transmit(&hlpuart1, (const uint8_t *)str, len, G4_UART_TX_TIMEOUT_MS);
        }
    }
}

/**
 * @brief Trasmette un uint32_t in decimale ASCII su LPUART1 senza usare stdio.h.
 */
static void g4_uart_put_u32(uint32_t value)
{
    char digits[G4_UART_U32_BUF_SIZE];
    char out[G4_UART_U32_BUF_SIZE];
    size_t count = 0U;
    size_t out_idx = 0U;
    uint32_t rem = value;

    if (rem == 0U) {
        digits[0] = '0';
        count = 1U;
    } else {
        while ((rem > 0U) && (count < (G4_UART_U32_BUF_SIZE - 1U))) {
            uint32_t d = rem % G4_UART_DEC_RADIX;
            uint32_t ch_u = (uint32_t)'0' + d;
            digits[count] = (char)ch_u;
            count += 1U;
            rem /= G4_UART_DEC_RADIX;
        }
    }

    while (count > 0U) {
        count -= 1U;
        out[out_idx] = digits[count];
        out_idx += 1U;
    }
    out[out_idx] = '\0';
    g4_uart_puts(out);
}

#if (G4_RTSA_STUB_MODE == 0U)

/**
 * @brief Trasmette un int32_t con segno in decimale ASCII su LPUART1.
 */
static void g4_uart_put_i32(int32_t value)
{
    if (value < 0) {
        uint32_t mag = (uint32_t)(-(int64_t)value);
        g4_uart_puts("-");
        g4_uart_put_u32(mag);
    } else {
        g4_uart_put_u32((uint32_t)value);
    }
}

/**
 * @brief Callback ISR FDCAN1: sveglia immediatamente task_stop su RX frame ESTOP (0x10/0x12).
 */
static void g4_can_rx_isr_cb(uint16_t frame_id)
{
    if (g4_can_link_is_estop_id(frame_id) &&
        (s_handle_stop != NULL) &&
        (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)) {
        BaseType_t higher_prio_woken = pdFALSE;
        UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();

        s_pending_stop_mask |= G4_STOP_MASK_CAN_ESTOP;
        s_stop_trigger_us = 0U;
        taskEXIT_CRITICAL_FROM_ISR(saved);

        vTaskNotifyGiveFromISR(s_handle_stop, &higher_prio_woken);
        /* Macro FreeRTOS portYIELD_FROM_ISR (portmacro.h): 7.2 su 0xe000ed04 senza suffisso U;
         * 17.3 falso positivo cppcheck su __asm volatile (non e una deroga). */
        /* cppcheck-suppress [misra-c2012-7.2,misra-c2012-17.3] */
        portYIELD_FROM_ISR(higher_prio_woken);
    }
}

/**
 * @brief Avvia ADC1 in DMA circolare disabilitando gli interrupt DMA TC/HT e ADC OVR inutilizzati.
 */
static bool g4_adc_start_dma_quiet(void)
{
    bool ok = false;

    /* Firma ST HAL richiede uint32_t* anche con trasferimento DMA a 16 bit (halfword). */
    /* cppcheck-suppress misra-c2012-11.4 */
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)(uintptr_t)s_adc_dma_buf, G4_ADC_DMA_CHANNELS) == HAL_OK) {
        __HAL_ADC_DISABLE_IT(&hadc1, ADC_IT_OVR);
        if (hadc1.DMA_Handle != NULL) {
            __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_TC | DMA_IT_HT);
        }
        ok = true;
    }

    return ok;
}

/**
 * @brief Converte l'esito fisico del driver SR04 nel tipo atteso da g4_sonar_sched.
 */
static g4_sonar_read_status_t g4_map_sr04_status(sr04_status_t st)
{
    g4_sonar_read_status_t mapped = G4_SONAR_READ_HW_FAULT;

    if (st == SR04_STATUS_VALID) {
        mapped = G4_SONAR_READ_VALID;
    } else if (st == SR04_STATUS_OPEN_SPACE) {
        mapped = G4_SONAR_READ_OPEN_SPACE;
    } else {
        mapped = G4_SONAR_READ_HW_FAULT;
    }

    return mapped;
}

/**
 * @brief Esegue un passo di trasmissione CAN + UART backup serializzato dentro s_mode_mutex.
 *
 * Ritenta sia la TX CAN sia la copia UART di 0x11 ESTOP_G4 qualora FDCAN1 o USART3 fossero
 * risultati occupati o temporaneamente in errore al momento dell'invio immediato in task_stop.
 */
static void g4_transmit_one_step(uint32_t now_ms)
{
    rover_can_frame_t tx_can;

    if (s_mode_mutex != NULL) {
        if (xSemaphoreTake(s_mode_mutex, pdMS_TO_TICKS(G4_MODE_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            if (s_bridge.mode.tx_inhibited) {
                s_can_estop_pending = false;
                s_uart_estop_pending = false;
            } else {
                if (s_can_estop_pending) {
                    if (g4_can_send_frame(&s_can_estop_frame, now_ms) == G4_CAN_TX_OK) {
                        s_can_estop_pending = false;
                    }
                }
                if (s_uart_estop_pending) {
                    if (g4_uart_backup_send_frame(&s_uart_estop_frame)) {
                        s_uart_estop_pending = false;
                    }
                }
                if (g4_app_bridge_next_tx(&s_bridge, now_ms, &tx_can, NULL)) {
                    if ((g4_can_send_frame(&tx_can, now_ms) != G4_CAN_TX_OK) &&
                        (tx_can.id == ROVER_ESTOP_G4_FRAME_ID)) {
                        s_can_estop_frame = tx_can;
                        s_can_estop_pending = true;
                    }
                    if ((!g4_uart_backup_send_frame(&tx_can)) &&
                        (tx_can.id == ROVER_ESTOP_G4_FRAME_ID)) {
                        s_uart_estop_frame = tx_can;
                        s_uart_estop_pending = true;
                    }
                }
            }
            (void)xSemaphoreGive(s_mode_mutex);
        }
    }
}

/**
 * @brief Esegue un ciclo completo da 20 ms: drain RX CAN/UART -> g4_supervisor_step -> Bus-Off -> sync modo.
 *
 * Nota RTSA: questo ciclo e l'eventuale recovery Bus-Off (ogni 100 ms) girano sotto s_mode_mutex,
 * contribuendo al termine di blocco B di task_stop nell'analisi dei tempi di risposta.
 */
static void g4_run_supervisor_cycle(uint32_t now_ms)
{
    rover_can_frame_t rx_frame;
    g4_can_rx_status_t rx_st = G4_CAN_RX_OK;
    rover_can_frame_t uart_frames[G4_UART_RX_DRAIN_MAX];

    if (s_mode_mutex != NULL) {
        if (xSemaphoreTake(s_mode_mutex, pdMS_TO_TICKS(G4_MODE_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            rover_op_mode_t prev_mode = s_mode_state.mode;
            uint32_t can_drained = 0U;
            uint32_t uart_cnt = 0U;
            uint32_t i = 0U;

            while ((can_drained < G4_CAN_RX_DRAIN_MAX) &&
                   g4_can_poll_rx(&rx_frame, now_ms, &rx_st)) {
                if (rx_st == G4_CAN_RX_OK) {
                    (void)g4_app_bridge_on_can_rx(&s_bridge, &rx_frame, now_ms);
                }
                can_drained++;
            }

            uart_cnt = g4_uart_backup_poll_rx(now_ms, uart_frames, G4_UART_RX_DRAIN_MAX);
            for (i = 0U; i < uart_cnt; i++) {
                (void)g4_app_bridge_on_uart_frame(&s_bridge, &uart_frames[i], now_ms);
            }

            if (g4_app_bridge_build_supervisor_in(&s_bridge, now_ms, &g4_supervisor_U)) {
                g4_supervisor_step();
                (void)g4_app_bridge_apply_supervisor_out(&s_bridge, &g4_supervisor_Y);
                s_mode_state = s_bridge.mode;
                if (s_mode_state.mode != prev_mode) {
                    g4_apply_event_bits(s_mode_state.mode);
                }
            }

            /* Recovery Bus-Off FDCAN ogni 100 ms anche in STOP (serializzato con TX CAN) */
            s_can_service_div += 1U;
            if (s_can_service_div >= G4_CAN_SERVICE_DIV) {
                s_can_service_div = 0U;
                (void)g4_can_service();
            }

            (void)xSemaphoreGive(s_mode_mutex);
        }
    }
}

/**
 * @brief Forza in sicurezza le uscite cache di s_bridge per arresto immediato senza step fuori periodo.
 */
static void g4_force_safe_stop_outputs(uint8_t estop_req_flag)
{
    s_bridge.last_out.v_cmd_mms = 0;
    s_bridge.last_out.w_cmd_mrads = 0;
    s_bridge.last_out.brake_mode = (uint8_t)ROVER_BRAKE_EMERGENCY;
    s_bridge.last_out.fsm_state = G4_SUP_FSM_FAULT_STOP;
    s_bridge.last_out.op_mode = (uint8_t)ROVER_MODE_STOP;
    s_bridge.last_out.estop_req = estop_req_flag;
    s_bridge.last_out.fault_code = G4_SUP_FAULT_CODE_ESTOP;
    s_bridge.has_sup_out = true;
}

/**
 * @brief Task 1 (prio 40, sporadico): gestione immediata E-Stop HW/CAN validato e fail-silent 3x miss.
 */
static void task_stop_fn(void *arg)
{
    (void)arg;

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        {
            uint32_t start_us = g4_now_us();
            uint32_t release_us = start_us;
            uint32_t now_ms = g4_now_ms();
            uint32_t pending_mask = 0U;

            taskENTER_CRITICAL();
            pending_mask = s_pending_stop_mask;
            s_pending_stop_mask = 0U;
            if (s_stop_trigger_us != 0U) {
                release_us = s_stop_trigger_us;
                s_stop_trigger_us = 0U;
            }
            taskEXIT_CRITICAL();

            if ((pending_mask != 0U) && (s_mode_mutex != NULL)) {
                if (xSemaphoreTake(s_mode_mutex, portMAX_DELAY) == pdTRUE) {
                    bool enter_stop = false;

                    if ((pending_mask & G4_STOP_MASK_DEADLINE_MISS) != 0U) {
                        g4_app_bridge_notify_deadline_fault(&s_bridge);
                        s_can_estop_pending = false;
                        s_uart_estop_pending = false;
                        enter_stop = true;
                    } else {
                        if ((pending_mask & G4_STOP_MASK_CAN_ESTOP) != 0U) {
                            /* Drena e valida CRC/seq dei frame CAN pendenti prima di decidere lo STOP */
                            rover_can_frame_t rx_frame;
                            g4_can_rx_status_t rx_st = G4_CAN_RX_OK;
                            uint32_t drained = 0U;

                            while ((drained < G4_CAN_RX_DRAIN_MAX) &&
                                   g4_can_poll_rx(&rx_frame, now_ms, &rx_st)) {
                                if (rx_st == G4_CAN_RX_OK) {
                                    (void)g4_app_bridge_on_can_rx(&s_bridge, &rx_frame, now_ms);
                                }
                                drained++;
                            }
                        }

                        if ((pending_mask & (G4_STOP_MASK_BTN_ESTOP | G4_STOP_MASK_BTN_STOP)) != 0U) {
                            g4_stop_reason_t btn_reason =
                                ((pending_mask & G4_STOP_MASK_BTN_ESTOP) != 0U) ?
                                G4_STOP_BTN_ESTOP : G4_STOP_BTN_STOP;
                            rover_can_frame_t estop_can;

                            g4_app_bridge_set_local_estop(&s_bridge, true);
                            if (s_bridge.mode.mode != ROVER_MODE_STOP) {
                                g4_force_safe_stop_outputs(1U);
                                g4_mode_enter_stop(&s_bridge.mode, btn_reason);
                            }
                            if ((!s_bridge.estop_tx_sent) && (!s_bridge.mode.tx_inhibited)) {
                                s_bridge.pending_estop_tx = true;
                            }
                            if (s_bridge.pending_estop_tx &&
                                g4_app_bridge_next_tx(&s_bridge, now_ms, &estop_can, NULL)) {
                                if ((g4_can_send_frame(&estop_can, now_ms) != G4_CAN_TX_OK) &&
                                    (estop_can.id == ROVER_ESTOP_G4_FRAME_ID)) {
                                    s_can_estop_frame = estop_can;
                                    s_can_estop_pending = true;
                                }
                                if ((!g4_uart_backup_send_frame(&estop_can)) &&
                                    (estop_can.id == ROVER_ESTOP_G4_FRAME_ID)) {
                                    s_uart_estop_frame = estop_can;
                                    s_uart_estop_pending = true;
                                }
                            }
                            enter_stop = true;
                        } else if (((pending_mask & G4_STOP_MASK_CAN_ESTOP) != 0U) &&
                                   (s_bridge.remote_estop_h7 || s_bridge.remote_estop_esp32)) {
                            /* E-Stop remoto validato (CRC + seq OK): entra in STOP senza eco 0x11.
                             * Se la G4 e gia in STOP non sovrascrive fault_code (es. batt/temp/blind). */
                            if (s_bridge.mode.mode != ROVER_MODE_STOP) {
                                g4_force_safe_stop_outputs(0U);
                                g4_mode_enter_stop(&s_bridge.mode, G4_STOP_CAN_ESTOP);
                                enter_stop = true;
                            }
                        } else {
                            /* Frame CAN E-Stop corrotto/duplicato: scartato, nessuno STOP */
                        }
                    }

                    if (enter_stop) {
                        s_mode_state = s_bridge.mode;
                        g4_apply_event_bits(s_mode_state.mode);
                    }
                    (void)xSemaphoreGive(s_mode_mutex);
                }
            }

            {
                uint32_t finish_us = g4_now_us();
                (void)g4_record_job_locked(G4_TASK_STOP, release_us, start_us, finish_us);
            }
        }
    }
}

/**
 * @brief Task 2 (prio 35, T = 10 ms): acquisizione ADC1 DMA (temp MCU ADC1_IN16 e VBAT) via g4_env_monitor.
 *
 * Resta attivo anche in STOP (finche non scatta fail-silent tx_inhibited) per fornire
 * misure ambientali sempre fresche su 0x3B a H7.
 */
static void task_temp_fn(void *arg)
{
    const uint32_t period_us = G4_PERIOD_TEMP_MS * G4_US_PER_MS;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t expected_release_us = g4_now_us();
    bool was_blocked = true;

    (void)arg;

    for (;;) {
        EventBits_t bits = g4_wait_mode_bits(G4_EVT_SENSORS_BIT, 0U);
        if ((bits & G4_EVT_SENSORS_BIT) == 0U) {
            was_blocked = true;
            bits = g4_wait_mode_bits(G4_EVT_SENSORS_BIT, portMAX_DELAY);
        }

        if ((bits & G4_EVT_SENSORS_BIT) != 0U) {
            if (was_blocked) {
                last_wake = xTaskGetTickCount();
                expected_release_us = g4_now_us();
                was_blocked = false;
            }

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(G4_PERIOD_TEMP_MS));
            expected_release_us += period_us;

            {
                uint32_t start_us = g4_now_us();
                uint32_t release_us = g4_clamp_release_us(expected_release_us, start_us);
                uint16_t temp_raw = 0U;
                uint16_t batt_raw = 0U;

                /* Difesa overrun ADC1 DMA: in scansione continua l'OVR non ferma l'ADC, quindi
                 * riavvia sempre Stop+Start DMA per garantire il riallineamento dei 4 canali. */
                if (__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_OVR) != 0U) {
                    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_OVR);
                    (void)HAL_ADC_Stop_DMA(&hadc1);
                    (void)g4_adc_start_dma_quiet();
                }

                temp_raw = s_adc_dma_buf[2];
                batt_raw = s_adc_dma_buf[3];

                if (s_mode_mutex != NULL) {
                    if (xSemaphoreTake(s_mode_mutex, pdMS_TO_TICKS(G4_MODE_MUTEX_TIMEOUT_MS)) == pdTRUE) {
                        g4_app_bridge_update_env(&s_bridge,
                                                 G4_JOY_CENTER_RAW,
                                                 G4_JOY_CENTER_RAW,
                                                 temp_raw,
                                                 batt_raw,
                                                 G4_PERIOD_TEMP_MS);
                        (void)xSemaphoreGive(s_mode_mutex);
                    }
                }

                {
                    uint32_t finish_us = g4_now_us();
                    bool fault = g4_record_job_locked(G4_TASK_TEMP, release_us,
                                                      start_us, finish_us);
                    if (fault) {
                        g4_rtsa_trigger_stop(G4_STOP_DEADLINE_MISS);
                    }
                }
            }
        }
    }
}

/**
 * @brief Task 3 (prio 30, T = 20 ms): Supervisione (INIT / NORMAL / STOP) -> notifica task_tx.
 */
static void task_supervision_fn(void *arg)
{
    const uint32_t period_us = G4_PERIOD_SUPERVISION_MS * G4_US_PER_MS;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t expected_release_us = g4_now_us();
    bool was_blocked = true;

    (void)arg;

    for (;;) {
        EventBits_t bits = g4_wait_mode_bits(G4_EVT_NORMAL_BIT, 0U);
        if ((bits & G4_EVT_NORMAL_BIT) == 0U) {
            was_blocked = true;
            bits = g4_wait_mode_bits(G4_EVT_NORMAL_BIT, portMAX_DELAY);
        }

        if ((bits & G4_EVT_NORMAL_BIT) != 0U) {
            if (was_blocked) {
                last_wake = xTaskGetTickCount();
                expected_release_us = g4_now_us();
                was_blocked = false;
            }

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(G4_PERIOD_SUPERVISION_MS));
            expected_release_us += period_us;

            {
                g4_mode_state_t snap;
                bool snap_ok = g4_rtsa_get_mode_snapshot(&snap);

                if (snap_ok && (!g4_mode_is_degraded(snap.mode))) {
                    uint32_t start_us = g4_now_us();
                    uint32_t release_us = g4_clamp_release_us(expected_release_us, start_us);

                    g4_run_supervisor_cycle(g4_now_ms());

                    {
                        uint32_t finish_us = g4_now_us();
                        bool fault = g4_record_job_locked(G4_TASK_SUPERVISION, release_us,
                                                          start_us, finish_us);
                        if (fault) {
                            g4_rtsa_trigger_stop(G4_STOP_DEADLINE_MISS);
                        } else if (s_handle_tx != NULL) {
                            taskENTER_CRITICAL();
                            (void)g4_timing_mark_producer_done(&s_timing_ctx);
                            s_tx_release_us = finish_us;
                            taskEXIT_CRITICAL();
                            (void)xTaskNotifyGive(s_handle_tx);
                        } else {
                            /* Handle TX non inizializzato. */
                        }
                    }
                } else {
                    was_blocked = true;
                }
            }
        }
    }
}

/**
 * @brief Task 4 (prio 30, T = 20 ms): Modalita Degradata (DEGRADED_L1/L2) -> notifica task_tx.
 */
static void task_degraded_fn(void *arg)
{
    const uint32_t period_us = G4_PERIOD_DEGRADED_MS * G4_US_PER_MS;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t expected_release_us = g4_now_us();
    bool was_blocked = true;

    (void)arg;

    for (;;) {
        EventBits_t bits = g4_wait_mode_bits(G4_EVT_DEGRADED_BIT, 0U);
        if ((bits & G4_EVT_DEGRADED_BIT) == 0U) {
            was_blocked = true;
            bits = g4_wait_mode_bits(G4_EVT_DEGRADED_BIT, portMAX_DELAY);
        }

        if ((bits & G4_EVT_DEGRADED_BIT) != 0U) {
            if (was_blocked) {
                last_wake = xTaskGetTickCount();
                expected_release_us = g4_now_us();
                was_blocked = false;
            }

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(G4_PERIOD_DEGRADED_MS));
            expected_release_us += period_us;

            {
                g4_mode_state_t snap;
                bool snap_ok = g4_rtsa_get_mode_snapshot(&snap);

                if (snap_ok && g4_mode_is_degraded(snap.mode)) {
                    uint32_t start_us = g4_now_us();
                    uint32_t release_us = g4_clamp_release_us(expected_release_us, start_us);

                    g4_run_supervisor_cycle(g4_now_ms());

                    {
                        uint32_t finish_us = g4_now_us();
                        bool fault = g4_record_job_locked(G4_TASK_DEGRADED, release_us,
                                                          start_us, finish_us);
                        if (fault) {
                            g4_rtsa_trigger_stop(G4_STOP_DEADLINE_MISS);
                        } else if (s_handle_tx != NULL) {
                            taskENTER_CRITICAL();
                            (void)g4_timing_mark_producer_done(&s_timing_ctx);
                            s_tx_release_us = finish_us;
                            taskEXIT_CRITICAL();
                            (void)xTaskNotifyGive(s_handle_tx);
                        } else {
                            /* Handle TX non inizializzato. */
                        }
                    }
                } else {
                    was_blocked = true;
                }
            }
        }
    }
}

/**
 * @brief Task 5 (prio 25): trasmissione CAN + UART backup pacata ogni 4 ms (precedenza su 20 ms).
 */
static void task_tx_fn(void *arg)
{
    (void)arg;

    for (;;) {
        uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(ROVER_CAN_PACING_MS));
        g4_mode_state_t snap;
        bool snap_ok = g4_rtsa_get_mode_snapshot(&snap);

        if (snap_ok && (!snap.tx_inhibited)) {
            uint32_t now_ms = g4_now_ms();

            if (notified > 0U) {
                uint32_t start_us = g4_now_us();
                uint32_t release_us = start_us;

                taskENTER_CRITICAL();
                (void)g4_timing_check_tx_precedence(&s_timing_ctx);
                if (s_tx_release_us != 0U) {
                    release_us = s_tx_release_us;
                }
                taskEXIT_CRITICAL();

                g4_transmit_one_step(now_ms);

                {
                    uint32_t finish_us = g4_now_us();
                    bool fault = g4_record_job_locked(G4_TASK_TX, release_us,
                                                      start_us, finish_us);
                    if (fault) {
                        g4_rtsa_trigger_stop(G4_STOP_DEADLINE_MISS);
                    }
                }
            } else {
                /* Tick di pacing 4 ms: emette gli slot periodici rimanenti (0x21, 0x38, 0x3B) */
                g4_transmit_one_step(now_ms);
            }
        }
    }
}

/**
 * @brief Task 6 (prio 20, T = 40 ms): schedulazione reale 3 sonar HC-SR04 nello schema F-L-F-R.
 *
 * Resta attivo anche in STOP (finche non scatta fail-silent tx_inhibited) per mantenere
 * freschi i dati sonar inviati su 0x38 verso H7.
 */
static void task_sonar_fn(void *arg)
{
    const uint32_t period_us = G4_PERIOD_SONAR_MS * G4_US_PER_MS;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t expected_release_us = g4_now_us();
    g4_sonar_id_t active_sonar_id = G4_SONAR_ID_FRONT;
    bool has_active_sonar = false;
    bool was_blocked = true;

    (void)arg;

    for (;;) {
        EventBits_t bits = g4_wait_mode_bits(G4_EVT_SENSORS_BIT, 0U);
        if ((bits & G4_EVT_SENSORS_BIT) == 0U) {
            was_blocked = true;
            bits = g4_wait_mode_bits(G4_EVT_SENSORS_BIT, portMAX_DELAY);
        }

        if ((bits & G4_EVT_SENSORS_BIT) != 0U) {
            if (was_blocked) {
                last_wake = xTaskGetTickCount();
                expected_release_us = g4_now_us();
                was_blocked = false;
            }

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(G4_PERIOD_SONAR_MS));
            expected_release_us += period_us;

            {
                uint32_t start_us = g4_now_us();
                uint32_t release_us = g4_clamp_release_us(expected_release_us, start_us);
                uint32_t now_ms = g4_now_ms();
                g4_sonar_id_t next_id = G4_SONAR_ID_FRONT;
                bool do_trigger = false;

                if (s_mode_mutex != NULL) {
                    if (xSemaphoreTake(s_mode_mutex, pdMS_TO_TICKS(G4_MODE_MUTEX_TIMEOUT_MS)) == pdTRUE) {
                        if (has_active_sonar) {
                            const sr04_t *prev_dev = &s_sonars[active_sonar_id];
                            sr04_status_t raw_st = sr04_get_slot_status(prev_dev);
                            g4_sonar_read_status_t sched_st = g4_map_sr04_status(raw_st);
                            uint16_t dist_mm = (uint16_t)prev_dev->distance;
                            int16_t w_cmd = s_bridge.last_out.w_cmd_mrads;
                            bool is_rot = (w_cmd > G4_ROTATING_W_THRESH_MRADS) ||
                                          (w_cmd < -G4_ROTATING_W_THRESH_MRADS);

                            g4_app_bridge_record_sonar(&s_bridge,
                                                       active_sonar_id,
                                                       sched_st,
                                                       dist_mm,
                                                       is_rot,
                                                       now_ms);
                        }

                        next_id = g4_sonar_sched_next_sensor(&s_bridge.sonar);
                        active_sonar_id = next_id;
                        has_active_sonar = true;
                        s_sonar_slot_count += 1U;
                        do_trigger = true;
                        (void)xSemaphoreGive(s_mode_mutex);
                    }
                }

                if (do_trigger) {
                    sr04_trigger(&s_sonars[next_id]);
                }

                {
                    uint32_t finish_us = g4_now_us();
                    bool fault = g4_record_job_locked(G4_TASK_SONAR, release_us,
                                                      start_us, finish_us);
                    if (fault) {
                        g4_rtsa_trigger_stop(G4_STOP_DEADLINE_MISS);
                    }
                }
            }
        }
    }
}

/**
 * @brief Stampa una riga compatta di diagnostica G4 su LPUART1 (usata a 1 Hz e su ingresso STOP).
 */
static void g4_print_diag_line(void)
{
    g4_can_stats_t c_st;
    g4_uart_stats_t u_st;
    g4_mode_state_t m_st;
    bool h7_ok = false;
    uint8_t sonar_h = 0U;
    uint8_t fault_code = 0U;
    int16_t temp_dc = 0;
    uint8_t batt_pct = 0U;
    uint32_t now_ms = g4_now_ms();

    g4_mode_init(&m_st);
    g4_can_get_stats(&c_st);
    (void)g4_uart_backup_get_stats(&u_st);
    if (s_mode_mutex != NULL) {
        if (xSemaphoreTake(s_mode_mutex, pdMS_TO_TICKS(G4_MODE_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            m_st = s_mode_state;
            h7_ok = g4_app_bridge_is_h7_alive(&s_bridge, now_ms);
            sonar_h = s_bridge.sonar.sonar_health;
            fault_code = s_bridge.last_out.fault_code;
            temp_dc = s_bridge.env.temp_deci_c;
            batt_pct = s_bridge.env.batt_pct;
            (void)xSemaphoreGive(s_mode_mutex);
        }
    }

    g4_uart_puts("[G4] t=");
    g4_uart_put_u32(now_ms);
    g4_uart_puts(" mode=");
    g4_uart_puts(g4_mode_to_str(m_st.mode));
    g4_uart_puts(" fc=");
    g4_uart_put_u32((uint32_t)fault_code);
    g4_uart_puts(" h7=");
    g4_uart_put_u32(h7_ok ? 1U : 0U);
    g4_uart_puts(" iso=");
    g4_uart_put_u32(m_st.h7_isolated ? 1U : 0U);
    g4_uart_puts(" can_tx=");
    g4_uart_put_u32(c_st.tx_frames);
    g4_uart_puts(" can_rx=");
    g4_uart_put_u32(c_st.rx_frames_ok);
    g4_uart_puts(" crc_err=");
    g4_uart_put_u32(c_st.rx_err_crc);
    g4_uart_puts(" uart_rx=");
    g4_uart_put_u32(u_st.rx_frames_ok);
    g4_uart_puts(" sonar_h=");
    g4_uart_put_u32((uint32_t)sonar_h);
    g4_uart_puts(" t_dc=");
    g4_uart_put_i32((int32_t)temp_dc);
    g4_uart_puts(" batt=");
    g4_uart_put_u32((uint32_t)batt_pct);
    g4_uart_puts("\r\n");
}

/**
 * @brief Task 7 (prio 12, T = 100 ms): telemetria diagnostica LPUART1 (1 Hz + riga finale STOP).
 *
 * Il servizio Bus-Off CAN (g4_can_service) viene eseguito ogni 100 ms nel ciclo supervisore
 * sotto s_mode_mutex affinche resti attivo anche in STOP.
 */
static void task_diag_fn(void *arg)
{
    const uint32_t period_us = G4_PERIOD_DIAG_MS * G4_US_PER_MS;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t expected_release_us = g4_now_us();
    uint32_t print_div = G4_DIAG_PRINT_DIV - 1U;
    bool stop_logged = false;
    bool was_blocked = true;

    (void)arg;

    for (;;) {
        EventBits_t bits = g4_wait_mode_bits(G4_EVT_NON_STOP_BIT, 0U);
        if ((bits & G4_EVT_NON_STOP_BIT) == 0U) {
            if (((bits & G4_EVT_STOP_BIT) != 0U) && (!stop_logged)) {
                g4_print_diag_line();
                stop_logged = true;
            }
            was_blocked = true;
            bits = g4_wait_mode_bits(G4_EVT_NON_STOP_BIT, portMAX_DELAY);
        }

        if ((bits & G4_EVT_NON_STOP_BIT) != 0U) {
            stop_logged = false;
            if (was_blocked) {
                last_wake = xTaskGetTickCount();
                expected_release_us = g4_now_us();
                was_blocked = false;
            }

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(G4_PERIOD_DIAG_MS));
            expected_release_us += period_us;

            {
                uint32_t start_us = g4_now_us();
                uint32_t release_us = g4_clamp_release_us(expected_release_us, start_us);

                print_div += 1U;
                if (print_div >= G4_DIAG_PRINT_DIV) {
                    print_div = 0U;
                    g4_print_diag_line();
                }

                {
                    uint32_t finish_us = g4_now_us();
                    (void)g4_record_job_locked(G4_TASK_DIAG, release_us, start_us, finish_us);
                }
            }
        }
    }
}

void g4_rtsa_on_tim_ic_isr(const TIM_HandleTypeDef *htim)
{
    /* Macro CMSIS ST TIM1 espande l'indirizzo base intero del registro in TIM_TypeDef*. */
    /* cppcheck-suppress misra-c2012-11.4 */
    if ((htim != NULL) && (htim->Instance == TIM1)) {
        if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
            sr04_read_distance(&s_sonars[G4_SONAR_ID_FRONT]);
        } else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2) {
            sr04_read_distance(&s_sonars[G4_SONAR_ID_LEFT]);
        } else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3) {
            sr04_read_distance(&s_sonars[G4_SONAR_ID_RIGHT]);
        } else {
            /* Canale TIM1 non usato dai sonar. */
        }
    }
}

#else /* G4_RTSA_STUB_MODE == 1U (suite validazione RTSA T10 a stub CPU) */

static void g4_stub_calibrate(void)
{
    uint32_t start_cyc = DWT->CYCCNT;
    volatile uint32_t acc = 0U;
    uint32_t i = 0U;

    for (i = 0U; i < G4_STUB_CALIB_ITERS; i++) {
        acc += 1U;
    }
    (void)acc;

    {
        uint32_t elapsed_cyc = DWT->CYCCNT - start_cyc;
        uint32_t cycles_per_us = SystemCoreClock / G4_US_PER_SEC;
        uint32_t denom = (cycles_per_us > 0U) ? cycles_per_us : 1U;
        uint32_t elapsed_us = elapsed_cyc / denom;

        if (elapsed_us > 0U) {
            uint32_t loops = G4_STUB_CALIB_ITERS / elapsed_us;
            s_loops_per_us = (loops > 0U) ? loops : 1U;
        }
    }
}

static void g4_stub_burn_cpu_us(uint32_t duration_us)
{
    uint32_t total_iters = duration_us * s_loops_per_us;
    volatile uint32_t acc = 0U;
    uint32_t i = 0U;

    for (i = 0U; i < total_iters; i++) {
        acc += 1U;
    }
    (void)acc;
}

static void g4_enter_stop_safe(g4_stop_reason_t reason)
{
    bool locked = false;

    if (s_mode_mutex != NULL) {
        if (xSemaphoreTake(s_mode_mutex, portMAX_DELAY) == pdTRUE) {
            g4_mode_enter_stop(&s_mode_state, reason);
            g4_apply_event_bits(ROVER_MODE_STOP);
            locked = true;
            (void)xSemaphoreGive(s_mode_mutex);
        }
    }

    if (!locked) {
        g4_apply_event_bits(ROVER_MODE_STOP);
    }
}

static uint32_t g4_get_extra_load_locked(g4_task_id_t id)
{
    uint32_t extra = 0U;

    taskENTER_CRITICAL();
    extra = g4_timing_get_extra_load(&s_timing_ctx, id);
    taskEXIT_CRITICAL();

    return extra;
}

static void g4_set_extra_load_locked(g4_task_id_t id, uint32_t extra_us)
{
    taskENTER_CRITICAL();
    g4_timing_set_extra_load(&s_timing_ctx, id, extra_us);
    taskEXIT_CRITICAL();
}

static void g4_print_rtsa_summary(const char *label)
{
    g4_task_stats_t snap[G4_TASK_COUNT];
    g4_rtsa_sample_t samples[G4_TASK_COUNT];
    bool valid[G4_TASK_COUNT];
    uint32_t prec_viol = 0U;
    uint32_t idx = 0U;

    taskENTER_CRITICAL();
    for (idx = 0U; idx < (uint32_t)G4_TASK_COUNT; idx++) {
        snap[idx] = s_timing_ctx.stats[idx];
        samples[idx] = s_last_samples[idx];
        valid[idx] = s_sample_valid[idx];
    }
    prec_viol = s_timing_ctx.precedence_violations;
    taskEXIT_CRITICAL();

    g4_uart_puts("# --- ");
    g4_uart_puts(label);
    g4_uart_puts(" (prec_viol=");
    g4_uart_put_u32(prec_viol);
    g4_uart_puts(") ---\n");

    for (idx = 0U; idx < (uint32_t)G4_TASK_COUNT; idx++) {
        const g4_task_spec_t *spec = g4_timing_get_spec((g4_task_id_t)idx);
        uint32_t min_us = 0U;
        uint32_t avg_us = 0U;

        if (snap[idx].runs > 0U) {
            uint64_t avg_64 = snap[idx].exec_sum_us / (uint64_t)snap[idx].runs;
            min_us = snap[idx].exec_min_us;
            avg_us = (uint32_t)avg_64;
        }

        if (spec != NULL) {
            g4_uart_puts("# ");
            g4_uart_puts(spec->name);
            g4_uart_puts(" runs=");
            g4_uart_put_u32(snap[idx].runs);
            g4_uart_puts(" min=");
            g4_uart_put_u32(min_us);
            g4_uart_puts(" avg=");
            g4_uart_put_u32(avg_us);
            g4_uart_puts(" wcet=");
            g4_uart_put_u32(snap[idx].exec_max_us);
            g4_uart_puts(" wcrt=");
            g4_uart_put_u32(snap[idx].resp_max_us);
            g4_uart_puts(" miss=");
            g4_uart_put_u32(snap[idx].deadline_misses);
            g4_uart_puts(" max_cons=");
            g4_uart_put_u32(snap[idx].max_consecutive_misses);
            g4_uart_puts("\n");
        }

        if (valid[idx]) {
            char line[G4_CSV_LINE_BUF_SIZE];
            size_t n = g4_timing_format_csv_line(&samples[idx], line, sizeof(line));
            if (n > 0U) {
                g4_uart_puts(line);
            }
        }
    }
}

static void task_stop_fn(void *arg)
{
    (void)arg;

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        {
            uint32_t start_us = g4_now_us();
            uint32_t release_us = start_us;
            uint32_t pending_mask = 0U;
            g4_stop_reason_t reason = G4_STOP_BTN_ESTOP;

            taskENTER_CRITICAL();
            pending_mask = s_pending_stop_mask;
            s_pending_stop_mask = 0U;
            if (s_stop_trigger_us != 0U) {
                release_us = s_stop_trigger_us;
                s_stop_trigger_us = 0U;
            }
            taskEXIT_CRITICAL();

            if ((pending_mask & G4_STOP_MASK_DEADLINE_MISS) != 0U) {
                reason = G4_STOP_DEADLINE_MISS;
            } else if ((pending_mask & G4_STOP_MASK_BTN_ESTOP) != 0U) {
                reason = G4_STOP_BTN_ESTOP;
            } else if ((pending_mask & G4_STOP_MASK_BTN_STOP) != 0U) {
                reason = G4_STOP_BTN_STOP;
            } else {
                reason = G4_STOP_CAN_ESTOP;
            }

            g4_enter_stop_safe(reason);
            g4_stub_burn_cpu_us(G4_BUDGET_STOP_US + g4_get_extra_load_locked(G4_TASK_STOP));

            {
                uint32_t finish_us = g4_now_us();
                (void)g4_record_job_locked(G4_TASK_STOP, release_us, start_us, finish_us);
            }
        }
    }
}

static void task_temp_fn(void *arg)
{
    const uint32_t period_us = G4_PERIOD_TEMP_MS * G4_US_PER_MS;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t expected_release_us = g4_now_us();
    bool was_blocked = true;

    (void)arg;

    for (;;) {
        EventBits_t bits = g4_wait_mode_bits(G4_EVT_NON_STOP_BIT, 0U);
        if ((bits & G4_EVT_NON_STOP_BIT) == 0U) {
            was_blocked = true;
            bits = g4_wait_mode_bits(G4_EVT_NON_STOP_BIT, portMAX_DELAY);
        }

        if ((bits & G4_EVT_NON_STOP_BIT) != 0U) {
            if (was_blocked) {
                last_wake = xTaskGetTickCount();
                expected_release_us = g4_now_us();
                was_blocked = false;
            }

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(G4_PERIOD_TEMP_MS));
            expected_release_us += period_us;

            {
                g4_mode_state_t snap;
                bool snap_ok = g4_rtsa_get_mode_snapshot(&snap);

                if (snap_ok && (snap.mode != ROVER_MODE_STOP)) {
                    uint32_t start_us = g4_now_us();
                    uint32_t release_us = g4_clamp_release_us(expected_release_us, start_us);

                    g4_stub_burn_cpu_us(G4_BUDGET_TEMP_US +
                                        g4_get_extra_load_locked(G4_TASK_TEMP));

                    {
                        uint32_t finish_us = g4_now_us();
                        bool fault = g4_record_job_locked(G4_TASK_TEMP, release_us,
                                                          start_us, finish_us);
                        if (fault) {
                            g4_rtsa_trigger_stop(G4_STOP_DEADLINE_MISS);
                        }
                    }
                } else {
                    was_blocked = true;
                }
            }
        }
    }
}

static void task_supervision_fn(void *arg)
{
    const uint32_t period_us = G4_PERIOD_SUPERVISION_MS * G4_US_PER_MS;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t expected_release_us = g4_now_us();
    bool was_blocked = true;

    (void)arg;

    for (;;) {
        EventBits_t bits = g4_wait_mode_bits(G4_EVT_NORMAL_BIT, 0U);
        if ((bits & G4_EVT_NORMAL_BIT) == 0U) {
            was_blocked = true;
            bits = g4_wait_mode_bits(G4_EVT_NORMAL_BIT, portMAX_DELAY);
        }

        if ((bits & G4_EVT_NORMAL_BIT) != 0U) {
            if (was_blocked) {
                last_wake = xTaskGetTickCount();
                expected_release_us = g4_now_us();
                was_blocked = false;
            }

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(G4_PERIOD_SUPERVISION_MS));
            expected_release_us += period_us;

            {
                g4_mode_state_t snap;
                bool snap_ok = g4_rtsa_get_mode_snapshot(&snap);

                if (snap_ok && (snap.mode == ROVER_MODE_NORMAL)) {
                    uint32_t start_us = g4_now_us();
                    uint32_t release_us = g4_clamp_release_us(expected_release_us, start_us);

                    g4_stub_burn_cpu_us(G4_BUDGET_SUPERVISION_US +
                                        g4_get_extra_load_locked(G4_TASK_SUPERVISION));

                    {
                        uint32_t finish_us = g4_now_us();
                        bool fault = g4_record_job_locked(G4_TASK_SUPERVISION, release_us,
                                                          start_us, finish_us);
                        if (fault) {
                            g4_rtsa_trigger_stop(G4_STOP_DEADLINE_MISS);
                        } else if (s_handle_tx != NULL) {
                            taskENTER_CRITICAL();
                            (void)g4_timing_mark_producer_done(&s_timing_ctx);
                            s_tx_release_us = finish_us;
                            taskEXIT_CRITICAL();
                            (void)xTaskNotifyGive(s_handle_tx);
                        } else {
                            /* Handle TX non inizializzato. */
                        }
                    }
                } else {
                    was_blocked = true;
                }
            }
        }
    }
}

static void task_degraded_fn(void *arg)
{
    const uint32_t period_us = G4_PERIOD_DEGRADED_MS * G4_US_PER_MS;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t expected_release_us = g4_now_us();
    bool was_blocked = true;

    (void)arg;

    for (;;) {
        EventBits_t bits = g4_wait_mode_bits(G4_EVT_DEGRADED_BIT, 0U);
        if ((bits & G4_EVT_DEGRADED_BIT) == 0U) {
            was_blocked = true;
            bits = g4_wait_mode_bits(G4_EVT_DEGRADED_BIT, portMAX_DELAY);
        }

        if ((bits & G4_EVT_DEGRADED_BIT) != 0U) {
            if (was_blocked) {
                last_wake = xTaskGetTickCount();
                expected_release_us = g4_now_us();
                was_blocked = false;
            }

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(G4_PERIOD_DEGRADED_MS));
            expected_release_us += period_us;

            {
                g4_mode_state_t snap;
                bool snap_ok = g4_rtsa_get_mode_snapshot(&snap);
                bool is_deg = snap_ok && g4_mode_is_degraded(snap.mode);

                if (is_deg) {
                    uint32_t start_us = g4_now_us();
                    uint32_t release_us = g4_clamp_release_us(expected_release_us, start_us);

                    g4_stub_burn_cpu_us(G4_BUDGET_DEGRADED_US +
                                        g4_get_extra_load_locked(G4_TASK_DEGRADED));

                    {
                        uint32_t finish_us = g4_now_us();
                        bool fault = g4_record_job_locked(G4_TASK_DEGRADED, release_us,
                                                          start_us, finish_us);
                        if (fault) {
                            g4_rtsa_trigger_stop(G4_STOP_DEADLINE_MISS);
                        } else if (s_handle_tx != NULL) {
                            taskENTER_CRITICAL();
                            (void)g4_timing_mark_producer_done(&s_timing_ctx);
                            s_tx_release_us = finish_us;
                            taskEXIT_CRITICAL();
                            (void)xTaskNotifyGive(s_handle_tx);
                        } else {
                            /* Handle TX non inizializzato. */
                        }
                    }
                } else {
                    was_blocked = true;
                }
            }
        }
    }
}

static void task_tx_fn(void *arg)
{
    (void)arg;

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        {
            g4_mode_state_t snap;
            bool snap_ok = g4_rtsa_get_mode_snapshot(&snap);

            if (snap_ok && (!snap.tx_inhibited) && (snap.mode != ROVER_MODE_STOP)) {
                uint32_t start_us = g4_now_us();
                uint32_t release_us = start_us;

                taskENTER_CRITICAL();
                (void)g4_timing_check_tx_precedence(&s_timing_ctx);
                if (s_tx_release_us != 0U) {
                    release_us = s_tx_release_us;
                }
                taskEXIT_CRITICAL();

                g4_stub_burn_cpu_us(G4_BUDGET_TX_US + g4_get_extra_load_locked(G4_TASK_TX));

                {
                    uint32_t finish_us = g4_now_us();
                    bool fault = g4_record_job_locked(G4_TASK_TX, release_us,
                                                      start_us, finish_us);
                    if (fault) {
                        g4_rtsa_trigger_stop(G4_STOP_DEADLINE_MISS);
                    }
                }
            }
        }
    }
}

static void task_sonar_fn(void *arg)
{
    const uint32_t period_us = G4_PERIOD_SONAR_MS * G4_US_PER_MS;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t expected_release_us = g4_now_us();
    uint8_t sonar_slot_idx = 0U;
    bool was_blocked = true;

    (void)arg;

    for (;;) {
        EventBits_t bits = g4_wait_mode_bits(G4_EVT_NON_STOP_BIT, 0U);
        if ((bits & G4_EVT_NON_STOP_BIT) == 0U) {
            was_blocked = true;
            bits = g4_wait_mode_bits(G4_EVT_NON_STOP_BIT, portMAX_DELAY);
        }

        if ((bits & G4_EVT_NON_STOP_BIT) != 0U) {
            if (was_blocked) {
                last_wake = xTaskGetTickCount();
                expected_release_us = g4_now_us();
                was_blocked = false;
            }

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(G4_PERIOD_SONAR_MS));
            expected_release_us += period_us;

            {
                g4_mode_state_t snap;
                bool snap_ok = g4_rtsa_get_mode_snapshot(&snap);

                if (snap_ok && (snap.mode != ROVER_MODE_STOP)) {
                    uint32_t start_us = g4_now_us();
                    uint32_t release_us = g4_clamp_release_us(expected_release_us, start_us);
                    uint32_t next_slot = ((uint32_t)sonar_slot_idx + 1U) %
                                         G4_SONAR_SLOTS_PER_CYCLE;

                    sonar_slot_idx = (uint8_t)next_slot;
                    s_sonar_slot_count += 1U;

                    g4_stub_burn_cpu_us(G4_BUDGET_SONAR_US +
                                        g4_get_extra_load_locked(G4_TASK_SONAR));

                    {
                        uint32_t finish_us = g4_now_us();
                        bool fault = g4_record_job_locked(G4_TASK_SONAR, release_us,
                                                          start_us, finish_us);
                        if (fault) {
                            g4_rtsa_trigger_stop(G4_STOP_DEADLINE_MISS);
                        }
                    }
                } else {
                    was_blocked = true;
                }
            }
        }
    }
}

static void task_diag_fn(void *arg)
{
    const uint32_t period_us = G4_PERIOD_DIAG_MS * G4_US_PER_MS;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t expected_release_us = g4_now_us();
    bool was_blocked = true;

    (void)arg;

    for (;;) {
        EventBits_t bits = g4_wait_mode_bits(G4_EVT_NON_STOP_BIT, 0U);
        if ((bits & G4_EVT_NON_STOP_BIT) == 0U) {
            was_blocked = true;
            bits = g4_wait_mode_bits(G4_EVT_NON_STOP_BIT, portMAX_DELAY);
        }

        if ((bits & G4_EVT_NON_STOP_BIT) != 0U) {
            if (was_blocked) {
                last_wake = xTaskGetTickCount();
                expected_release_us = g4_now_us();
                was_blocked = false;
            }

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(G4_PERIOD_DIAG_MS));
            expected_release_us += period_us;

            {
                g4_mode_state_t snap;
                bool snap_ok = g4_rtsa_get_mode_snapshot(&snap);

                if (snap_ok && (snap.mode != ROVER_MODE_STOP)) {
                    uint32_t start_us = g4_now_us();
                    uint32_t release_us = g4_clamp_release_us(expected_release_us, start_us);

                    g4_stub_burn_cpu_us(G4_BUDGET_DIAG_US +
                                        g4_get_extra_load_locked(G4_TASK_DIAG));

                    {
                        uint32_t finish_us = g4_now_us();
                        (void)g4_record_job_locked(G4_TASK_DIAG, release_us, start_us, finish_us);
                    }
                } else {
                    was_blocked = true;
                }
            }
        }
    }
}

static void g4_scen_enter_degraded(rover_op_mode_t target, bool isolate_h7)
{
    if (s_mode_mutex != NULL) {
        if (xSemaphoreTake(s_mode_mutex, pdMS_TO_TICKS(G4_MODE_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            if (g4_mode_enter_degraded(&s_mode_state, target, isolate_h7)) {
                g4_apply_event_bits(s_mode_state.mode);
            }
            (void)xSemaphoreGive(s_mode_mutex);
        }
    }
}

static bool g4_scen_request_resume(bool rover_stopped, bool operator_cmd)
{
    bool accepted = false;

    if (s_mode_mutex != NULL) {
        if (xSemaphoreTake(s_mode_mutex, pdMS_TO_TICKS(G4_MODE_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            accepted = g4_mode_request_resume(&s_mode_state, rover_stopped, operator_cmd);
            if (accepted) {
                g4_apply_event_bits(s_mode_state.mode);
            }
            (void)xSemaphoreGive(s_mode_mutex);
        }
    }

    return accepted;
}

static void task_rtsa_runner_fn(void *arg)
{
    (void)arg;

    g4_uart_puts("# board=G4\n");
    g4_uart_puts("# test=t10_freertos_rtsa_stubs\n");
    g4_uart_puts("t_ms,board_id,task_id,release_us,start_us,finish_us,exec_us,resp_us,deadline_us,missed\n");

    if (s_mode_mutex != NULL) {
        if (xSemaphoreTake(s_mode_mutex, pdMS_TO_TICKS(G4_MODE_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            if (g4_mode_start_normal(&s_mode_state)) {
                g4_apply_event_bits(s_mode_state.mode);
            }
            (void)xSemaphoreGive(s_mode_mutex);
        }
    }
    vTaskDelay(pdMS_TO_TICKS(G4_SCEN_NORMAL_MS));
    g4_print_rtsa_summary("SCENARIO 1 - NORMAL (3s)");

    g4_scen_enter_degraded(ROVER_MODE_DEGRADED_L1, true);
    vTaskDelay(pdMS_TO_TICKS(G4_SCEN_DEGRADED_MS));
    g4_print_rtsa_summary("SCENARIO 2 - DEGRADED_L1 (H7 isolata, 3s)");

    g4_rtsa_trigger_stop(G4_STOP_BTN_STOP);
    vTaskDelay(pdMS_TO_TICKS(G4_SCEN_STOP_WAIT_MS));
    {
        bool denied = g4_scen_request_resume(false, true);
        bool resumed = g4_scen_request_resume(true, true);
        g4_mode_state_t snap;
        bool ok_snap = g4_rtsa_get_mode_snapshot(&snap);

        g4_uart_puts("# SCENARIO 3 recovery_non_fermo=");
        g4_uart_puts(denied ? "ACCETTATO" : "RIFIUTATO");
        g4_uart_puts(" recovery_da_fermo=");
        g4_uart_puts(resumed ? "ACCETTATO" : "RIFIUTATO");
        if (ok_snap) {
            g4_uart_puts(" mode_dopo_ripresa=");
            g4_uart_puts(g4_mode_to_str(snap.mode));
        }
        g4_uart_puts("\n");
    }
    vTaskDelay(pdMS_TO_TICKS(G4_SCEN_POST_RESUME_MS));

    g4_rtsa_trigger_stop(G4_STOP_BTN_ESTOP);
    vTaskDelay(pdMS_TO_TICKS(G4_SCEN_ESTOP_WAIT_MS));
    g4_print_rtsa_summary("SCENARI 1..4 - CUMULATIVO 0 MISS");

    (void)g4_scen_request_resume(true, true);
    g4_set_extra_load_locked(G4_TASK_TEMP, G4_SCEN_FAULT_EXTRA_US);
    vTaskDelay(pdMS_TO_TICKS(G4_SCEN_FAULT_WAIT_MS));
    g4_set_extra_load_locked(G4_TASK_TEMP, 0U);
    {
        g4_mode_state_t snap;
        bool ok_snap = g4_rtsa_get_mode_snapshot(&snap);

        g4_uart_puts("# SCENARIO 5 fault_3x_miss");
        if (ok_snap) {
            g4_uart_puts(" mode=");
            g4_uart_puts(g4_mode_to_str(snap.mode));
            g4_uart_puts(" reason=");
            g4_uart_puts(g4_stop_reason_to_str(snap.stop_reason));
            g4_uart_puts(" tx_inhibited=");
            g4_uart_put_u32(snap.tx_inhibited ? 1U : 0U);
        }
        g4_uart_puts("\n");
    }
    g4_print_rtsa_summary("REPORT FINALE CUMULATIVO (Scenari 1..5)");
    g4_uart_puts("# Suite RTSA G4 completata. Board in stato sicuro STOP.\n");

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(G4_SCEN_NORMAL_MS));
    }
}

void g4_rtsa_on_tim_ic_isr(const TIM_HandleTypeDef *htim)
{
    (void)htim;
}

#endif /* G4_RTSA_STUB_MODE */

void g4_rtsa_trigger_stop(g4_stop_reason_t reason)
{
    uint32_t trig_us = g4_now_us();
    uint32_t mask_bit = g4_stop_reason_to_mask(reason);

    taskENTER_CRITICAL();
    s_pending_stop_mask |= mask_bit;
    s_stop_trigger_us = trig_us;
    taskEXIT_CRITICAL();

    if (s_handle_stop != NULL) {
        (void)xTaskNotifyGive(s_handle_stop);
    }
}

void g4_rtsa_on_button_isr(uint16_t gpio_pin)
{
    BaseType_t higher_prio_woken = pdFALSE;
    uint32_t mask_bit = 0U;

    if (gpio_pin == BTN_ESTOP_Pin) {
        mask_bit = G4_STOP_MASK_BTN_ESTOP;
    } else if (gpio_pin == BTN_STOP_Pin) {
        mask_bit = G4_STOP_MASK_BTN_STOP;
    } else {
        /* Pin EXTI non associato ai pulsanti di sicurezza G4. */
    }

    if ((mask_bit != 0U) && (s_handle_stop != NULL) &&
        (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)) {
        UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();

        s_pending_stop_mask |= mask_bit;
        s_stop_trigger_us = 0U;
        taskEXIT_CRITICAL_FROM_ISR(saved);

        vTaskNotifyGiveFromISR(s_handle_stop, &higher_prio_woken);
        /* Macro FreeRTOS portYIELD_FROM_ISR (portmacro.h): 7.2 su 0xe000ed04 senza suffisso U;
         * 17.3 falso positivo cppcheck su __asm volatile (non e una deroga). */
        /* cppcheck-suppress [misra-c2012-7.2,misra-c2012-17.3] */
        portYIELD_FROM_ISR(higher_prio_woken);
    }
}

bool g4_rtsa_get_mode_snapshot(g4_mode_state_t *out_state)
{
    bool ok = false;

    if ((out_state != NULL) && (s_mode_mutex != NULL)) {
        if (xSemaphoreTake(s_mode_mutex, pdMS_TO_TICKS(G4_MODE_MUTEX_TIMEOUT_MS)) == pdTRUE) {
            *out_state = s_mode_state;
            (void)xSemaphoreGive(s_mode_mutex);
            ok = true;
        }
    }

    return ok;
}

uint32_t g4_rtsa_get_sonar_cycles(void)
{
    return s_sonar_slot_count;
}

bool g4_rtsa_tasks_start(void)
{
    static StaticSemaphore_t  s_mode_mutex_buf;
    static StaticEventGroup_t s_mode_evt_buf;

    static StackType_t  s_stack_stop[G4_STACK_RT_WORDS];
    static StaticTask_t s_tcb_stop;
    static StackType_t  s_stack_temp[G4_STACK_RT_WORDS];
    static StaticTask_t s_tcb_temp;
    static StackType_t  s_stack_sup[G4_STACK_SUP_WORDS];
    static StaticTask_t s_tcb_sup;
    static StackType_t  s_stack_deg[G4_STACK_SUP_WORDS];
    static StaticTask_t s_tcb_deg;
    static StackType_t  s_stack_tx[G4_STACK_RT_WORDS];
    static StaticTask_t s_tcb_tx;
    static StackType_t  s_stack_sonar[G4_STACK_RT_WORDS];
    static StaticTask_t s_tcb_sonar;
    static StackType_t  s_stack_diag[G4_STACK_RT_WORDS];
    static StaticTask_t s_tcb_diag;
#if (G4_RTSA_STUB_MODE != 0U)
    static StackType_t  s_stack_runner[G4_STACK_SCENARIO_WORDS];
    static StaticTask_t s_tcb_runner;
#endif

    bool ok = false;

    g4_dwt_enable();
    g4_timing_ctx_init(&s_timing_ctx);
    s_pending_stop_mask = 0U;
#if (G4_RTSA_STUB_MODE == 0U)
    s_can_service_div = 0U;
    s_can_estop_pending = false;
    s_uart_estop_pending = false;
#else
    {
        uint32_t idx = 0U;
        for (idx = 0U; idx < (uint32_t)G4_TASK_COUNT; idx++) {
            s_sample_valid[idx] = false;
        }
    }
#endif

#if (G4_RTSA_STUB_MODE == 0U)
    {
        bool can_ok = false;
        bool uart_ok = false;
        bool adc_ok = false;

        g4_app_bridge_init(&s_bridge, G4_CAN_MODE_NORMAL, G4_UART_MODE_NORMAL);
        g4_supervisor_initialize();
        s_mode_state = s_bridge.mode;

        /* Macro CMSIS ST GPIOA/GPIOB/GPIOC espandono gli indirizzi base interi in GPIO_TypeDef*. */
        /* cppcheck-suppress misra-c2012-11.4 */
        s_sonars[G4_SONAR_ID_FRONT].trig_port = SONAR_FRONT_TRIG_GPIO_Port;
        s_sonars[G4_SONAR_ID_FRONT].trig_pin = SONAR_FRONT_TRIG_Pin;
        s_sonars[G4_SONAR_ID_FRONT].echo_htim = &htim1;
        s_sonars[G4_SONAR_ID_FRONT].echo_channel = TIM_CHANNEL_1;
        s_sonars[G4_SONAR_ID_FRONT].offset_mm = SR04_DEFAULT_OFFSET_MM;

        /* Macro CMSIS ST GPIOx: indirizzo base registro hardware -> GPIO_TypeDef*. */
        /* cppcheck-suppress misra-c2012-11.4 */
        s_sonars[G4_SONAR_ID_LEFT].trig_port = SONAR_LEFT_TRIG_GPIO_Port;
        s_sonars[G4_SONAR_ID_LEFT].trig_pin = SONAR_LEFT_TRIG_Pin;
        s_sonars[G4_SONAR_ID_LEFT].echo_htim = &htim1;
        s_sonars[G4_SONAR_ID_LEFT].echo_channel = TIM_CHANNEL_2;
        s_sonars[G4_SONAR_ID_LEFT].offset_mm = SR04_DEFAULT_OFFSET_MM;

        /* Macro CMSIS ST GPIOx: indirizzo base registro hardware -> GPIO_TypeDef*. */
        /* cppcheck-suppress misra-c2012-11.4 */
        s_sonars[G4_SONAR_ID_RIGHT].trig_port = SONAR_RIGHT_TRIG_GPIO_Port;
        s_sonars[G4_SONAR_ID_RIGHT].trig_pin = SONAR_RIGHT_TRIG_Pin;
        s_sonars[G4_SONAR_ID_RIGHT].echo_htim = &htim1;
        s_sonars[G4_SONAR_ID_RIGHT].echo_channel = TIM_CHANNEL_3;
        s_sonars[G4_SONAR_ID_RIGHT].offset_mm = SR04_DEFAULT_OFFSET_MM;

        sr04_init(&s_sonars[G4_SONAR_ID_FRONT]);
        sr04_init(&s_sonars[G4_SONAR_ID_LEFT]);
        sr04_init(&s_sonars[G4_SONAR_ID_RIGHT]);

        /* Carica calibrazione fabbrica ST sensore temperatura interno (ROM 0x1FFF75A8 / 0x1FFF75CA)
         * ed esegue l'autocalibrazione ADC1 single-ended prima dell'avvio DMA. */
        {
            /* Macro ST TEMPSENSOR_CAL1/2_ADDR convertono indirizzi ROM in const uint16_t*. */
            /* cppcheck-suppress misra-c2012-11.4 */
            uint16_t ts_cal1 = *TEMPSENSOR_CAL1_ADDR;
            /* cppcheck-suppress misra-c2012-11.4 */
            uint16_t ts_cal2 = *TEMPSENSOR_CAL2_ADDR;

            g4_sensors_set_temp_cal(ts_cal1, ts_cal2);
        }
        if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) == HAL_OK) {
            adc_ok = g4_adc_start_dma_quiet();
        }

        can_ok = g4_can_init(&hfdcan1, G4_CAN_MODE_NORMAL, g4_can_rx_isr_cb);
        uart_ok = g4_uart_backup_init(G4_UART_MODE_NORMAL);
        g4_app_bridge_set_selftest_ok(&s_bridge, can_ok && uart_ok && adc_ok);

        g4_uart_puts("[G4] boot can=");
        g4_uart_put_u32(can_ok ? 1U : 0U);
        g4_uart_puts(" uart=");
        g4_uart_put_u32(uart_ok ? 1U : 0U);
        g4_uart_puts(" adc=");
        g4_uart_put_u32(adc_ok ? 1U : 0U);
        g4_uart_puts("\r\n");
    }
#else
    g4_stub_calibrate();
    g4_mode_init(&s_mode_state);
#endif

    s_mode_mutex = xSemaphoreCreateMutexStatic(&s_mode_mutex_buf);
    s_mode_evt = xEventGroupCreateStatic(&s_mode_evt_buf);

    if ((s_mode_mutex != NULL) && (s_mode_evt != NULL)) {
        TaskHandle_t h_temp = NULL;
        TaskHandle_t h_sup = NULL;
        TaskHandle_t h_deg = NULL;
        TaskHandle_t h_sonar = NULL;
        TaskHandle_t h_diag = NULL;
#if (G4_RTSA_STUB_MODE != 0U)
        TaskHandle_t h_runner = NULL;
#endif

        g4_apply_event_bits(ROVER_MODE_INIT);

        s_handle_stop = xTaskCreateStatic(
            task_stop_fn, "task_stop", G4_STACK_RT_WORDS, NULL,
            G4_PRIO_STOP, s_stack_stop, &s_tcb_stop);

        h_temp = xTaskCreateStatic(
            task_temp_fn, "task_temp", G4_STACK_RT_WORDS, NULL,
            G4_PRIO_TEMP, s_stack_temp, &s_tcb_temp);

        h_sup = xTaskCreateStatic(
            task_supervision_fn, "task_supervision", G4_STACK_SUP_WORDS, NULL,
            G4_PRIO_SUPERVISION, s_stack_sup, &s_tcb_sup);

        h_deg = xTaskCreateStatic(
            task_degraded_fn, "task_degraded", G4_STACK_SUP_WORDS, NULL,
            G4_PRIO_DEGRADED, s_stack_deg, &s_tcb_deg);

        s_handle_tx = xTaskCreateStatic(
            task_tx_fn, "task_tx", G4_STACK_RT_WORDS, NULL,
            G4_PRIO_TX, s_stack_tx, &s_tcb_tx);

        h_sonar = xTaskCreateStatic(
            task_sonar_fn, "task_sonar", G4_STACK_RT_WORDS, NULL,
            G4_PRIO_SONAR, s_stack_sonar, &s_tcb_sonar);

        h_diag = xTaskCreateStatic(
            task_diag_fn, "task_diag", G4_STACK_RT_WORDS, NULL,
            G4_PRIO_DIAG, s_stack_diag, &s_tcb_diag);

#if (G4_RTSA_STUB_MODE != 0U)
        h_runner = xTaskCreateStatic(
            task_rtsa_runner_fn, "task_rtsa_run", G4_STACK_SCENARIO_WORDS, NULL,
            G4_PRIO_SCENARIO, s_stack_runner, &s_tcb_runner);
#endif

        if ((s_handle_stop != NULL) && (h_temp != NULL) && (h_sup != NULL) &&
            (h_deg != NULL) && (s_handle_tx != NULL) && (h_sonar != NULL) &&
            (h_diag != NULL)
#if (G4_RTSA_STUB_MODE != 0U)
            && (h_runner != NULL)
#endif
        ) {
            ok = true;
        }
    }

    return ok;
}
