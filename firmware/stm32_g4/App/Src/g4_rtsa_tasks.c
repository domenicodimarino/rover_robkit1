/**
 * @file    g4_rtsa_tasks.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Implementazione dei 7 task FreeRTOS statici, stub DWT e scenari RTSA per STM32G4.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g4_rtsa_tasks.h"

#include <stddef.h>

#include "FreeRTOS.h"
#include "event_groups.h"
#include "main.h"
#include "semphr.h"
#include "task.h"
#include "usart.h"

/** @brief Bit EventGroup attivo esclusivamente in ROVER_MODE_NORMAL. */
#define G4_EVT_NORMAL_BIT               ((EventBits_t)(1UL << 0U))
/** @brief Bit EventGroup attivo esclusivamente in ROVER_MODE_DEGRADED_L1 / L2. */
#define G4_EVT_DEGRADED_BIT             ((EventBits_t)(1UL << 1U))
/** @brief Bit EventGroup attivo in NORMAL o DEGRADED (azzerato in INIT e STOP). */
#define G4_EVT_NON_STOP_BIT             ((EventBits_t)(1UL << 2U))
/** @brief Bit EventGroup attivo esclusivamente in ROVER_MODE_STOP. */
#define G4_EVT_STOP_BIT                 ((EventBits_t)(1UL << 3U))
/** @brief Maschera completa di tutti i bit dell'EventGroup di modo. */
#define G4_EVT_ALL_MASK                 (G4_EVT_NORMAL_BIT | G4_EVT_DEGRADED_BIT | \
                                         G4_EVT_NON_STOP_BIT | G4_EVT_STOP_BIT)

/** @brief Timeout attesa mutex di stato [ms]. */
#define G4_MODE_MUTEX_TIMEOUT_MS        (5U)
/** @brief Timeout trasmissione UART di debug [ms]. */
#define G4_UART_TX_TIMEOUT_MS           (50U)
/** @brief Microsecondi in un secondo per conversione cicli DWT. */
#define G4_US_PER_SEC                   (1000000U)
/** @brief Numero di iterazioni di calibrazione dello stub CPU. */
#define G4_STUB_CALIB_ITERS             (50000U)
/** @brief Numero di slot nella sequenza sonar F-L-F-R. */
#define G4_SONAR_SLOTS_PER_CYCLE        (4U)
/** @brief Dimensione buffer di formattazione riga CSV rtsa [byte]. */
#define G4_CSV_LINE_BUF_SIZE            (128U)
/** @brief Massimo numero di cifre decimali per uint32_t. */
#define G4_UART_U32_BUF_SIZE            (12U)
/** @brief Base decimale per conversione numeri UART. */
#define G4_UART_DEC_RADIX               (10U)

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
/** @brief Carico extra iniettato su task_joy_temp (D = 10 ms) nello Scenario 5 [us]. */
#define G4_SCEN_FAULT_EXTRA_US          (12000U)
/** @brief Attesa rilevamento 3 deadline miss consecutivi nello Scenario 5 [ms]. */
#define G4_SCEN_FAULT_WAIT_MS           (500U)

static SemaphoreHandle_t  s_mode_mutex = NULL;
static EventGroupHandle_t s_mode_evt   = NULL;
static TaskHandle_t       s_handle_stop = NULL;
static TaskHandle_t       s_handle_tx   = NULL;

static g4_mode_state_t s_mode_state;
static g4_timing_ctx_t s_timing_ctx;

static uint32_t s_dwt_last_cyc = 0U;
static uint64_t s_dwt_acc_cyc  = 0ULL;
static uint32_t s_loops_per_us = 20U;

static volatile g4_stop_reason_t s_pending_stop_reason = G4_STOP_NONE;
static volatile uint32_t         s_stop_trigger_us     = 0U;
static volatile uint32_t         s_tx_release_us       = 0U;
static volatile uint32_t         s_sonar_slot_count    = 0U;
static volatile uint8_t          s_sonar_slot_idx      = 0U;

static g4_rtsa_sample_t s_last_samples[G4_TASK_COUNT];
static bool             s_sample_valid[G4_TASK_COUNT];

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
 * @brief Calibra il numero di iterazioni CPU per microsecondo prima dell'avvio dello scheduler.
 */
static void g4_stub_calibrate(void)
{
    uint32_t cycles_per_us = SystemCoreClock / G4_US_PER_SEC;
    uint32_t start_cyc = DWT->CYCCNT;
    volatile uint32_t acc = 0U;
    uint32_t i = 0U;

    for (i = 0U; i < G4_STUB_CALIB_ITERS; i++) {
        acc += 1U;
    }
    (void)acc;

    {
        uint32_t elapsed_cyc = DWT->CYCCNT - start_cyc;
        uint32_t denom = (cycles_per_us > 0U) ? cycles_per_us : 1U;
        uint32_t elapsed_us = elapsed_cyc / denom;

        if (elapsed_us > 0U) {
            uint32_t loops = G4_STUB_CALIB_ITERS / elapsed_us;
            s_loops_per_us = (loops > 0U) ? loops : 1U;
        }
    }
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

    taskENTER_CRITICAL();
    {
        uint32_t cur_cyc = DWT->CYCCNT;
        uint32_t delta = cur_cyc - s_dwt_last_cyc;
        s_dwt_last_cyc = cur_cyc;
        s_dwt_acc_cyc += (uint64_t)delta;
        total_cyc = s_dwt_acc_cyc;
    }
    taskEXIT_CRITICAL();

    {
        uint64_t us_64 = total_cyc / (uint64_t)denom;
        return (uint32_t)us_64;
    }
}

/**
 * @brief Esegue uno stub di carico computazionale puro di durata nominale duration_us [us].
 *
 * Consumando iterazioni CPU calibrate, un'eventuale preemption da parte di un task
 * piu prioritario si riflette realisticamente nel Response Time (WCRT).
 *
 * @param duration_us Tempo di CPU simulato [us].
 */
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
                (void)xEventGroupSetBits(s_mode_evt, G4_EVT_NORMAL_BIT | G4_EVT_NON_STOP_BIT);
                break;
            case ROVER_MODE_DEGRADED_L1:
            case ROVER_MODE_DEGRADED_L2:
                (void)xEventGroupSetBits(s_mode_evt, G4_EVT_DEGRADED_BIT | G4_EVT_NON_STOP_BIT);
                break;
            case ROVER_MODE_STOP:
                (void)xEventGroupSetBits(s_mode_evt, G4_EVT_STOP_BIT);
                break;
            case ROVER_MODE_INIT:
            default:
                break;
        }
    }
}

/**
 * @brief Forza la modalita STOP in modo fail-safe (imposta sempre G4_EVT_STOP_BIT).
 * @param reason Causa dell'arresto di emergenza.
 */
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

/**
 * @brief Registra un job nel contesto temporale protetto da sezione critica.
 * @param id         Identificativo del task.
 * @param release_us Istante nominale di rilascio [us].
 * @param start_us   Istante effettivo di inizio [us].
 * @param finish_us  Istante di completamento [us].
 * @return true se il task critico ha raggiunto 3 deadline miss consecutivi.
 */
static bool g4_record_job_locked(g4_task_id_t id,
                                 uint32_t release_us,
                                 uint32_t start_us,
                                 uint32_t finish_us)
{
    bool fault = false;
    uint32_t t_ms = g4_now_ms();
    g4_rtsa_sample_t sample;
    uint32_t idx = (uint32_t)id;

    taskENTER_CRITICAL();
    fault = g4_timing_record_job(&s_timing_ctx, id, t_ms,
                                 release_us, start_us, finish_us, &sample);
    if (idx < (uint32_t)G4_TASK_COUNT) {
        s_last_samples[idx] = sample;
        s_sample_valid[idx] = true;
    }
    taskEXIT_CRITICAL();

    return fault;
}

/**
 * @brief Legge in modo sicuro il carico extra configurato per un task.
 * @param id Identificativo del task.
 * @return Carico extra in microsecondi.
 */
static uint32_t g4_get_extra_load_locked(g4_task_id_t id)
{
    uint32_t extra = 0U;

    taskENTER_CRITICAL();
    extra = g4_timing_get_extra_load(&s_timing_ctx, id);
    taskEXIT_CRITICAL();

    return extra;
}

/**
 * @brief Imposta in modo sicuro un carico extra su un task (usato nello Scenario 5).
 * @param id       Identificativo del task.
 * @param extra_us Microsecondi extra da iniettare.
 */
static void g4_set_extra_load_locked(g4_task_id_t id, uint32_t extra_us)
{
    taskENTER_CRITICAL();
    g4_timing_set_extra_load(&s_timing_ctx, id, extra_us);
    taskEXIT_CRITICAL();
}

/**
 * @brief Attende i bit dell'EventGroup di modo senza mai usare vTaskSuspend().
 * @param bits          Bit da attendere.
 * @param timeout_ticks Timeout in tick FreeRTOS.
 * @return Maschera di bit correntemente attivi.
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
 * @param str Puntatore alla stringa costante.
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
 * @param value Valore intero unsigned da stampare.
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

/**
 * @brief Stampa su LPUART1 il riepilogo WCET/WCRT/Miss e gli ultimi campioni CSV rtsa.
 * @param label Titolo descrittivo del checkpoint o dello scenario.
 */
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

/**
 * @brief Task 1 (prio 40, sporadico): gestione immediata Stop di Emergenza.
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_stop_fn(void *arg)
{
    (void)arg;

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        {
            uint32_t start_us = g4_now_us();
            uint32_t release_us = start_us;
            g4_stop_reason_t reason = G4_STOP_BTN_ESTOP;

            taskENTER_CRITICAL();
            reason = s_pending_stop_reason;
            if (s_stop_trigger_us != 0U) {
                release_us = s_stop_trigger_us;
                s_stop_trigger_us = 0U;
            }
            taskEXIT_CRITICAL();

            g4_enter_stop_safe(reason);
            g4_stub_burn_cpu_us(G4_BUDGET_STOP_US + g4_get_extra_load_locked(G4_TASK_STOP));

            {
                uint32_t finish_us = g4_now_us();
                (void)g4_record_job_locked(G4_TASK_STOP, release_us, start_us, finish_us);
            }
        }
    }
}

/**
 * @brief Task 2 (prio 35, T = 10 ms): stub acquisizione joystick, TMP36 e batteria.
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_joy_temp_fn(void *arg)
{
    const uint32_t period_us = G4_PERIOD_JOY_TEMP_MS * G4_US_PER_MS;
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

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(G4_PERIOD_JOY_TEMP_MS));
            expected_release_us += period_us;

            {
                g4_mode_state_t snap;
                bool snap_ok = g4_rtsa_get_mode_snapshot(&snap);

                if (snap_ok && (snap.mode != ROVER_MODE_STOP)) {
                    uint32_t start_us = g4_now_us();
                    uint32_t release_us = g4_clamp_release_us(expected_release_us, start_us);

                    g4_stub_burn_cpu_us(G4_BUDGET_JOY_TEMP_US +
                                        g4_get_extra_load_locked(G4_TASK_JOY_TEMP));

                    {
                        uint32_t finish_us = g4_now_us();
                        bool fault = g4_record_job_locked(G4_TASK_JOY_TEMP, release_us,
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

/**
 * @brief Task 3 (prio 30, T = 20 ms): stub Supervisione normale -> notifica task_tx.
 * @param arg Parametro FreeRTOS inutilizzato.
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

/**
 * @brief Task 4 (prio 30, T = 20 ms): stub Modalita Degradata (L1/L2) -> notifica task_tx.
 * @param arg Parametro FreeRTOS inutilizzato.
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
                bool mode_deg = g4_mode_is_degraded(snap.mode);
                bool is_deg = snap_ok && mode_deg;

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

/**
 * @brief Task 5 (prio 25, evento 20 ms): stub Trasmissione CAN/UART dopo Supervision/Degraded.
 * @param arg Parametro FreeRTOS inutilizzato.
 */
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

/**
 * @brief Task 6 (prio 20, T = 40 ms): stub schedulazione 3 sonar nello schema F-L-F-R.
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_sonar_fn(void *arg)
{
    const uint32_t period_us = G4_PERIOD_SONAR_MS * G4_US_PER_MS;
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

            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(G4_PERIOD_SONAR_MS));
            expected_release_us += period_us;

            {
                g4_mode_state_t snap;
                bool snap_ok = g4_rtsa_get_mode_snapshot(&snap);

                if (snap_ok && (snap.mode != ROVER_MODE_STOP)) {
                    uint32_t start_us = g4_now_us();
                    uint32_t release_us = g4_clamp_release_us(expected_release_us, start_us);
                    uint32_t next_slot = ((uint32_t)s_sonar_slot_idx + 1U) %
                                         G4_SONAR_SLOTS_PER_CYCLE;

                    s_sonar_slot_idx = (uint8_t)next_slot;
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

/**
 * @brief Task 7 (prio 12, T = 100 ms): stub Diagnostica (salta il lavoro in STOP).
 * @param arg Parametro FreeRTOS inutilizzato.
 */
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

/**
 * @brief Helper di transizione modo protetto da mutex per gli scenari di validazione.
 * @param target     Modalita degradata target.
 * @param isolate_h7 true per marcare H7 come isolata permanentemente.
 */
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

/**
 * @brief Helper di richiesta ripresa protetto da mutex per gli scenari di validazione.
 * @param rover_stopped true se rover fermo.
 * @param operator_cmd  true se comando operatore presente.
 * @return true se accettata, false se rifiutata.
 */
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

/**
 * @brief Task di validazione scenari RTSA (prio 5, minima): guida i 5 scenari e stampa CSV rtsa.
 * @param arg Parametro FreeRTOS inutilizzato.
 */
static void task_rtsa_runner_fn(void *arg)
{
    (void)arg;

    g4_uart_puts("# board=G4\n");
    g4_uart_puts("# test=t10_freertos_rtsa_stubs\n");
    g4_uart_puts("t_ms,board_id,task_id,release_us,start_us,finish_us,exec_us,resp_us,deadline_us,missed\n");

    /* Scenario 1: NORMAL (3 s) */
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

    /* Scenario 2: DEGRADED_L1 per isolamento H7 (3 s) */
    g4_scen_enter_degraded(ROVER_MODE_DEGRADED_L1, true);
    vTaskDelay(pdMS_TO_TICKS(G4_SCEN_DEGRADED_MS));
    g4_print_rtsa_summary("SCENARIO 2 - DEGRADED_L1 (H7 isolata, 3s)");

    /* Scenario 3: STOP + recovery negato (non fermo) + recovery accettato (resta DEGRADED_L1) */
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

    /* Scenario 4: E-Stop immediato e misura WCRT di task_stop */
    g4_rtsa_trigger_stop(G4_STOP_BTN_ESTOP);
    vTaskDelay(pdMS_TO_TICKS(G4_SCEN_ESTOP_WAIT_MS));
    g4_print_rtsa_summary("SCENARI 1..4 - CUMULATIVO 0 MISS");

    /* Ripristino per Scenario 5: fault injection 3x deadline miss su task_joy_temp */
    (void)g4_scen_request_resume(true, true);
    g4_set_extra_load_locked(G4_TASK_JOY_TEMP, G4_SCEN_FAULT_EXTRA_US);
    vTaskDelay(pdMS_TO_TICKS(G4_SCEN_FAULT_WAIT_MS));
    g4_set_extra_load_locked(G4_TASK_JOY_TEMP, 0U);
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

void g4_rtsa_trigger_stop(g4_stop_reason_t reason)
{
    uint32_t trig_us = g4_now_us();

    taskENTER_CRITICAL();
    s_pending_stop_reason = reason;
    s_stop_trigger_us = trig_us;
    taskEXIT_CRITICAL();

    if (s_handle_stop != NULL) {
        (void)xTaskNotifyGive(s_handle_stop);
    }
}

void g4_rtsa_on_button_isr(uint16_t gpio_pin)
{
    BaseType_t higher_prio_woken = pdFALSE;
    bool trigger = false;

    if (gpio_pin == BTN_ESTOP_Pin) {
        s_pending_stop_reason = G4_STOP_BTN_ESTOP;
        s_stop_trigger_us = 0U;
        trigger = true;
    } else if (gpio_pin == BTN_STOP_Pin) {
        s_pending_stop_reason = G4_STOP_BTN_STOP;
        s_stop_trigger_us = 0U;
        trigger = true;
    } else {
        /* Pin EXTI non associato ai pulsanti di sicurezza G4. */
    }

    if (trigger && (s_handle_stop != NULL)) {
        vTaskNotifyGiveFromISR(s_handle_stop, &higher_prio_woken);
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
    static StackType_t  s_stack_joy[G4_STACK_RT_WORDS];
    static StaticTask_t s_tcb_joy;
    static StackType_t  s_stack_sup[G4_STACK_RT_WORDS];
    static StaticTask_t s_tcb_sup;
    static StackType_t  s_stack_deg[G4_STACK_RT_WORDS];
    static StaticTask_t s_tcb_deg;
    static StackType_t  s_stack_tx[G4_STACK_RT_WORDS];
    static StaticTask_t s_tcb_tx;
    static StackType_t  s_stack_sonar[G4_STACK_RT_WORDS];
    static StaticTask_t s_tcb_sonar;
    static StackType_t  s_stack_diag[G4_STACK_RT_WORDS];
    static StaticTask_t s_tcb_diag;
    static StackType_t  s_stack_runner[G4_STACK_SCENARIO_WORDS];
    static StaticTask_t s_tcb_runner;

    bool ok = false;
    uint32_t idx = 0U;

    g4_dwt_enable();
    g4_stub_calibrate();
    g4_mode_init(&s_mode_state);
    g4_timing_ctx_init(&s_timing_ctx);

    for (idx = 0U; idx < (uint32_t)G4_TASK_COUNT; idx++) {
        s_sample_valid[idx] = false;
    }

    s_mode_mutex = xSemaphoreCreateMutexStatic(&s_mode_mutex_buf);
    s_mode_evt = xEventGroupCreateStatic(&s_mode_evt_buf);

    if ((s_mode_mutex != NULL) && (s_mode_evt != NULL)) {
        TaskHandle_t h_joy = NULL;
        TaskHandle_t h_sup = NULL;
        TaskHandle_t h_deg = NULL;
        TaskHandle_t h_sonar = NULL;
        TaskHandle_t h_diag = NULL;
        TaskHandle_t h_runner = NULL;

        g4_apply_event_bits(ROVER_MODE_INIT);

        s_handle_stop = xTaskCreateStatic(
            task_stop_fn, "task_stop", G4_STACK_RT_WORDS, NULL,
            G4_PRIO_STOP, s_stack_stop, &s_tcb_stop);

        h_joy = xTaskCreateStatic(
            task_joy_temp_fn, "task_joy_temp", G4_STACK_RT_WORDS, NULL,
            G4_PRIO_JOY_TEMP, s_stack_joy, &s_tcb_joy);

        h_sup = xTaskCreateStatic(
            task_supervision_fn, "task_supervision", G4_STACK_RT_WORDS, NULL,
            G4_PRIO_SUPERVISION, s_stack_sup, &s_tcb_sup);

        h_deg = xTaskCreateStatic(
            task_degraded_fn, "task_degraded", G4_STACK_RT_WORDS, NULL,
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

        h_runner = xTaskCreateStatic(
            task_rtsa_runner_fn, "task_rtsa_run", G4_STACK_SCENARIO_WORDS, NULL,
            G4_PRIO_SCENARIO, s_stack_runner, &s_tcb_runner);

        if ((s_handle_stop != NULL) && (h_joy != NULL) && (h_sup != NULL) &&
            (h_deg != NULL) && (s_handle_tx != NULL) && (h_sonar != NULL) &&
            (h_diag != NULL) && (h_runner != NULL)) {
            ok = true;
        }
    }

    return ok;
}
