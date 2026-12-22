/**
 * @file    g4_rtsa_tasks.h
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Task set FreeRTOS (7 task RT statici + runner scenari) per STM32G474RE (T10).
 *
 * Implementa la tabella task G4 definita in Specifiche di progetto Sez. 4.8 con
 * priorita Rate Monotonic, allocazione 100% statica, precedenze tramite Task
 * Notification, cambi di modo cooperativi tramite EventGroup e misure WCET/WCRT
 * basate su DWT->CYCCNT (senza azzerare il contatore hardware).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G4_RTSA_TASKS_H
#define G4_RTSA_TASKS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "g4_mode.h"
#include "g4_timing.h"
#include "tim.h"

/**
 * @brief Selettore modalita firmware G4:
 *   - 0U (default): esecuzione reale con g4_app_bridge, FDCAN1, USART3 backup, 3x SR04, ADC1+DMA e g4_supervisor;
 *   - 1U: modalita stub RTSA T10 (carichi CPU calibrati e 5 scenari CSV su LPUART1).
 */
#ifndef G4_RTSA_STUB_MODE
#define G4_RTSA_STUB_MODE           (0U)
#endif

/** @brief Priorita FreeRTOS task_stop (massima assoluta, sporadico). */
#define G4_PRIO_STOP                (40U)
/** @brief Priorita FreeRTOS task_joy_temp (Rate Monotonic: T = 10 ms). */
#define G4_PRIO_JOY_TEMP            (35U)
/** @brief Priorita FreeRTOS task_supervision (Rate Monotonic: T = 20 ms). */
#define G4_PRIO_SUPERVISION         (30U)
/** @brief Priorita FreeRTOS task_degraded (Rate Monotonic: T = 20 ms, esclusivo con supervision). */
#define G4_PRIO_DEGRADED            (30U)
/** @brief Priorita FreeRTOS task_tx (post-supervisione via Task Notification). */
#define G4_PRIO_TX                  (25U)
/** @brief Priorita FreeRTOS task_sonar (Rate Monotonic: T = 40 ms). */
#define G4_PRIO_SONAR               (20U)
/** @brief Priorita FreeRTOS task_diag (Rate Monotonic: T = 100 ms). */
#define G4_PRIO_DIAG                (12U)
/** @brief Priorita FreeRTOS task_rtsa_runner (validazione scenari e stampa UART, minima). */
#define G4_PRIO_SCENARIO            (5U)

/** @brief Dimensione stack statico per task RT base [word da 32 bit]. */
#define G4_STACK_RT_WORDS           (256U)
/** @brief Dimensione stack statico per task supervision/degraded [word da 32 bit]. */
#define G4_STACK_SUP_WORDS          (384U)
/** @brief Dimensione stack statico per task_rtsa_runner [word da 32 bit]. */
#define G4_STACK_SCENARIO_WORDS     (384U)

/**
 * @brief Inizializza DWT, sincronizzazione statica e crea tutti i task FreeRTOS della G4.
 *
 * Da chiamare dentro MX_FREERTOS_Init() prima di osKernelStart().
 *
 * @return true se tutte le risorse statiche e i task sono stati creati, false altrimenti.
 */
bool g4_rtsa_tasks_start(void);

/**
 * @brief Richiede immediatamente l'attivazione di task_stop da contesto task.
 * @param reason Causa dell'arresto di emergenza.
 */
void g4_rtsa_trigger_stop(g4_stop_reason_t reason);

/**
 * @brief Hook ISR da chiamare dentro HAL_GPIO_EXTI_Callback() per BTN_ESTOP / BTN_STOP.
 * @param gpio_pin Maschera del pin GPIO che ha generato l'interrupt EXTI.
 */
void g4_rtsa_on_button_isr(uint16_t gpio_pin);

/**
 * @brief Hook ISR da chiamare dentro HAL_TIM_IC_CaptureCallback() per i 3 sonar su TIM1.
 * @param htim Puntatore all'handle timer sorgente dell'interrupt Input Capture.
 */
void g4_rtsa_on_tim_ic_isr(const TIM_HandleTypeDef *htim);

/**
 * @brief Legge in modo atomico lo snapshot dello stato operativo corrente.
 * @param out_state Puntatore alla struttura di destinazione.
 * @return true se la lettura sotto mutex e riuscita, false altrimenti.
 */
bool g4_rtsa_get_mode_snapshot(g4_mode_state_t *out_state);

/**
 * @brief Restituisce il numero di slot sonar correntemente schedulati (schema F-L-F-R).
 * @return Contatore cumulativo degli slot sonar eseguiti.
 */
uint32_t g4_rtsa_get_sonar_cycles(void);

#ifdef __cplusplus
}
#endif

#endif /* G4_RTSA_TASKS_H */
