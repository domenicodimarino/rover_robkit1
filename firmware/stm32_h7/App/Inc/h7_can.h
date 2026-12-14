/**
 * @file    h7_can.h
 * @author  Domenico Di Marino (P4 - ESP32 e Bus CAN)
 * @brief   Driver CAN STM32H7 sopra MCP2515 (SPI5 + EXTI INT) e link rover.dbc.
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

#if defined(STM32H725xx) || defined(USE_HAL_DRIVER)
#include "main.h"
#endif

/** @brief Numero massimo di cicli di lettura RXB0+RXB1 in una chiamata h7_can_service_rx. */
#define H7_CAN_MAX_DRAIN_ITERS          (8U)

/**
 * @brief Callback applicativa invocata per ogni frame estratto da h7_can_service_rx.
 * @param frame    Puntatore al frame ricevuto dall'MCP2515.
 * @param status   Esito della validazione (DLC, ID, CRC-8, sequence counter).
 * @param user_ctx Contesto utente passato a h7_can_service_rx.
 */
typedef void (*h7_can_rx_cb_t)(const rover_can_frame_t *frame,
                               h7_can_rx_status_t status,
                               void *user_ctx);

#ifdef HAL_SPI_MODULE_ENABLED
/** @brief Configurazione HAL STM32H7 per collegare MCP2515 su SPI5 condivisa con microSD. */
typedef struct {
    SPI_HandleTypeDef *hspi;           /**< Handle SPI HAL (es. &hspi5). */
    GPIO_TypeDef      *cs_port;        /**< Porta GPIO Chip Select MCP2515 (es. GPIOF). */
    uint16_t           cs_pin;         /**< Pin GPIO Chip Select MCP2515. */
    uint32_t           spi_timeout_ms; /**< Timeout singola transazione HAL SPI [ms]. */
    bool (*spi_lock)(void *ctx);       /**< Mutex opzionale SPI5 condivisa con microSD. */
    void (*spi_unlock)(void *ctx);     /**< Rilascio mutex SPI5 condivisa. */
    void              *lock_ctx;       /**< Contesto inoltrato a spi_lock/spi_unlock. */
} h7_can_hal_spi_cfg_t;

/**
 * @brief Inizializza h7_can collegandolo a SPI HAL e GPIO Chip Select di STM32H7.
 * @param hal_cfg Configurazione HAL SPI/CS e lock opzionale.
 * @param osc     Quarzo montato sull'HW-184 (MCP2515_OSC_8MHZ o MCP2515_OSC_16MHZ).
 * @param mode    Modalita target (H7_CAN_MODE_NORMAL o H7_CAN_MODE_LOOPBACK).
 * @return true se MCP2515 e link CAN H7 sono stati inizializzati, false altrimenti.
 */
bool h7_can_init_hal_spi(const h7_can_hal_spi_cfg_t *hal_cfg,
                         mcp2515_osc_t osc,
                         h7_can_mode_t mode);
#endif /* HAL_SPI_MODULE_ENABLED */

/**
 * @brief Inizializza il driver CAN H7 usando callback di trasporto SPI esplicite.
 * @param ops  Tabella callback SPI/delay/lock per MCP2515.
 * @param osc  Frequenza quarzo reale (MCP2515_OSC_8MHZ o MCP2515_OSC_16MHZ).
 * @param mode Modalita target (H7_CAN_MODE_NORMAL o H7_CAN_MODE_LOOPBACK).
 * @return true se inizializzato con successo, false altrimenti.
 */
bool h7_can_init(const mcp2515_ops_t *ops,
                 mcp2515_osc_t osc,
                 h7_can_mode_t mode);

/**
 * @brief Hook O(1) da invocare nell'ISR EXTI sul fronte di discesa del pin INT MCP2515.
 */
void h7_can_exti_isr_handler(void);

/**
 * @brief Indica se e pendente una notifica interrupt EXTI dall'MCP2515.
 * @return true se h7_can_exti_isr_handler e stato segnalato e non ancora servito.
 */
bool h7_can_has_pending_irq(void);

/**
 * @brief Invia un frame CAN da 8 byte gia finalizzato rispettando il pacing 4 ms.
 * @param frame  Frame CAN sorgente (dlc = 8).
 * @param now_ms Timestamp corrente in millisecondi.
 * @return Esito trasmissione.
 */
h7_can_tx_status_t h7_can_send_frame(const rover_can_frame_t *frame, uint32_t now_ms);

/**
 * @brief Verifica pacing/ID, applica seq + CRC-8 al payload da 6 byte e trasmette su MCP2515.
 * @param frame_id Identificativo CAN standard autorizzato per H7.
 * @param payload  Buffer payload da 6 byte (Byte 0..5); Byte 6..7 vengono calcolati qui.
 * @param now_ms   Timestamp corrente in millisecondi.
 * @return Esito trasmissione; frame differiti per pacing non consumano sequence counter.
 */
h7_can_tx_status_t h7_can_send_payload(uint16_t frame_id,
                                       const uint8_t payload[ROVER_MSG_PAYLOAD_LEN],
                                       uint32_t now_ms);

/**
 * @brief Drena i buffer RXB0/RXB1 di MCP2515, valida seq/CRC, aggiorna heartbeat e gestisce Bus-Off.
 * @param now_ms   Timestamp corrente in millisecondi.
 * @param rx_cb    Callback opzionale chiamata per ciascun frame estratto.
 * @param user_ctx Puntatore contesto opzionale passato a rx_cb.
 * @return Numero totale di frame letti dai buffer MCP2515 in questa invocazione.
 */
uint8_t h7_can_service_rx(uint32_t now_ms, h7_can_rx_cb_t rx_cb, void *user_ctx);

/**
 * @brief Verifica se G4 o ESP32 hanno inviato un frame valido entro timeout_ms.
 * @param board      Identificativo nodo (ROVER_BOARD_G4 o ROVER_BOARD_ESP32).
 * @param now_ms     Timestamp corrente in millisecondi.
 * @param timeout_ms Timeout massimo di silenzio ammesso [ms].
 * @return true se il nodo risulta vivo sul bus CAN, false altrimenti.
 */
bool h7_can_is_board_alive(rover_board_id_t board,
                           uint32_t now_ms,
                           uint32_t timeout_ms);

/**
 * @brief Copia le statistiche correnti del link H7 unificate con overflow/Bus-Off di MCP2515.
 * @param out_stats Puntatore alla struttura statistiche di destinazione.
 */
void h7_can_get_stats(h7_can_stats_t *out_stats);

/**
 * @brief Azzera statistiche link, pacing e flag IRQ pendenti.
 */
void h7_can_reset_stats(void);

#ifdef __cplusplus
}
#endif

#endif /* H7_CAN_H */
