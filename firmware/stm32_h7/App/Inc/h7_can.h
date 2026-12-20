/**
 * @file    h7_can.h
 * @author  Edmondo (P1 - STM32H7)
 * @brief   CAN della H7: unisce SPI5, controller MCP2515 e protocollo h7_can_link.
 *
 * Un solo task (oggi il ciclo principale) deve chiamare tutte le funzioni.
 * h7_can_poll() va chiamata di continuo: l'MCP2515 tiene solo 2 messaggi ricevuti e a
 * 500 kbit/s un messaggio dura circa 0,25 ms. Con FreeRTOS servira' anche il pin INT.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef H7_CAN_H
#define H7_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "h7_can_link.h"
#include "mcp2515.h"

/** @brief Silenzio totale del bus oltre il quale si riavvia l'MCP2515 [ms]. */
#define H7_CAN_SILENCE_RESET_MS     (1000U)

/** @brief Periodo di lettura degli errori dell'MCP2515 [ms]. */
#define H7_CAN_ERROR_POLL_MS        (100U)

/** @brief Stato del CAN per diagnostica. */
typedef struct {
    bool           chip_ok;     /**< L'MCP2515 risponde ed e' configurato. */
    bool           bus_off;     /**< L'MCP2515 si e' staccato dal bus per troppi errori. */
    uint32_t       chip_resets; /**< Riavvii dell'MCP2515 dopo l'accensione. */
    mcp2515_diag_t chip;        /**< Contatori dell'MCP2515. */
    h7_can_stats_t link;        /**< Contatori del protocollo. */
} h7_can_status_t;

/**
 * @brief Configura l'MCP2515 e azzera il protocollo. Va chiamata dopo MX_SPI5_Init().
 * @return true se l'MCP2515 risponde. Se false, h7_can_poll() continua a riprovare.
 */
bool h7_can_init(void);

/**
 * @brief Riceve, trasmette e controlla lo stato dell'MCP2515. Non si blocca in attesa.
 * @param now_ms Istante attuale [ms].
 */
void h7_can_poll(uint32_t now_ms);

/**
 * @brief Ingressi per un passo del modello (ogni 20 ms).
 * @param now_ms Istante attuale [ms].
 * @param in     Ingressi da riempire.
 */
void h7_can_get_inputs(uint32_t now_ms, h7_can_inputs_t *in);

/**
 * @brief Uscite del modello da trasmettere (ogni 20 ms).
 * @param now_ms Istante attuale [ms].
 * @param out    Uscite calcolate.
 */
void h7_can_set_outputs(uint32_t now_ms, const h7_can_outputs_t *out);

/**
 * @brief Copia lo stato diagnostico.
 * @param status Destinazione.
 */
void h7_can_get_status(h7_can_status_t *status);

#ifdef __cplusplus
}
#endif

#endif /* H7_CAN_H */
