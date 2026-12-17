/**
 * @file    g4_can.c
 * @author  Domenico Di Marino (P4 - ESP32 e Bus CAN)
 * @brief   Implementazione driver HAL FDCAN1 (500 kbit/s) per STM32G474RE.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g4_can.h"

#include <stddef.h>

/** @brief Maschera circolare per indici del ring buffer RX (G4_CAN_RX_RING_SIZE - 1). */
#define G4_CAN_RX_RING_MASK             (G4_CAN_RX_RING_SIZE - 1U)

/** @brief Maschera a 11 bit per identificativi CAN standard. */
#define G4_CAN_STD_ID_MASK              (0x7FFU)

/** @brief Capienza massima payload FDCAN copiabile da HAL_FDCAN_GetRxMessage() (DLC 9..15). */
#define G4_CAN_HAL_RX_BUF_SIZE          (64U)

/** @brief Maschera notifiche interrupt abilitate su FDCAN1. */
#define G4_CAN_ACTIVE_ITS               (FDCAN_IT_RX_FIFO0_NEW_MESSAGE | \
                                         FDCAN_IT_RX_FIFO0_MESSAGE_LOST | \
                                         FDCAN_IT_BUS_OFF)

static FDCAN_HandleTypeDef *s_hfdcan = NULL;          /**< Handle HAL FDCAN1 registrato. */
static g4_can_rx_isr_cb_t   s_rx_isr_cb = NULL;       /**< Callback ISR opzionale RX frame. */
static g4_can_link_t        s_link;                   /**< Contesto logico link CAN G4. */
static bool                 s_initialized = false;    /**< Flag inizializzazione driver. */

static rover_can_frame_t    s_rx_ring[G4_CAN_RX_RING_SIZE]; /**< Ring buffer RX FIFO0 ISR->task. */
static volatile uint32_t    s_rx_head = 0U;                 /**< Indice scrittura ring RX (ISR). */
static volatile uint32_t    s_rx_tail = 0U;                 /**< Indice lettura ring RX (task). */
static volatile uint32_t    s_isr_rx_dropped = 0U;          /**< Frame persi in FIFO0/ring RX. */
static volatile uint32_t    s_isr_bus_off_count = 0U;       /**< Conteggio eventi Bus-Off IRQ. */
static volatile bool        s_bus_off_pending = false;      /**< Richiesta recovery Bus-Off. */

/**
 * @brief Copia sicura byte-per-byte di un buffer CAN da 8 byte.
 * @param dst Puntatore al buffer di destinazione.
 * @param src Puntatore al buffer sorgente.
 * @param len Numero di byte da copiare (limitato a ROVER_CAN_DLC).
 */
static void g4_can_copy_bytes(uint8_t *dst, const uint8_t *src, uint8_t len)
{
    uint8_t limit = (len <= (uint8_t)ROVER_CAN_DLC) ? len : (uint8_t)ROVER_CAN_DLC;
    uint8_t i = 0U;

    for (i = 0U; i < limit; i++) {
        dst[i] = src[i];
    }
}

/**
 * @brief Configura un singolo elemento del banco filtri standard di FDCAN1 verso RX FIFO 0.
 * @param hfdcan Puntatore all'handle FDCAN1.
 * @param idx    Indice filtro (0..7).
 * @param type   Tipo filtro HAL (FDCAN_FILTER_DUAL o FDCAN_FILTER_RANGE).
 * @param id1    Primo ID standard a 11 bit (o estremo inferiore range).
 * @param id2    Secondo ID standard a 11 bit (o estremo superiore range).
 * @return true se HAL_FDCAN_ConfigFilter restituisce HAL_OK, false altrimenti.
 */
static bool g4_can_add_std_filter(FDCAN_HandleTypeDef *hfdcan,
                                  uint32_t idx,
                                  uint32_t type,
                                  uint32_t id1,
                                  uint32_t id2)
{
    FDCAN_FilterTypeDef flt = {0};
    HAL_StatusTypeDef hal_st = HAL_ERROR;

    flt.IdType = FDCAN_STANDARD_ID;
    flt.FilterIndex = idx;
    flt.FilterType = type;
    flt.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    flt.FilterID1 = id1 & G4_CAN_STD_ID_MASK;
    flt.FilterID2 = id2 & G4_CAN_STD_ID_MASK;

    hal_st = HAL_FDCAN_ConfigFilter(hfdcan, &flt);
    return (hal_st == HAL_OK);
}

/**
 * @brief Programma i filtri hardware standard FDCAN1 in base alla modalita operativa.
 * @param hfdcan Puntatore all'handle FDCAN1.
 * @param mode   Modalita corrente (NORMAL o LOOPBACK).
 * @return true se tutti i filtri e il filtro globale sono configurati, false altrimenti.
 */
static bool g4_can_configure_filters(FDCAN_HandleTypeDef *hfdcan, g4_can_mode_t mode)
{
    bool ok = false;

    if (mode == G4_CAN_MODE_LOOPBACK) {
        ok = g4_can_add_std_filter(hfdcan, 0U, FDCAN_FILTER_RANGE,
                                   ROVER_ESTOP_H7_FRAME_ID, ROVER_ESP32_STATUS_FRAME_ID);
    } else {
        ok = g4_can_add_std_filter(hfdcan, 0U, FDCAN_FILTER_DUAL,
                                   ROVER_ESTOP_H7_FRAME_ID, ROVER_ESTOP_ESP32_FRAME_ID);
        if (ok) {
            ok = g4_can_add_std_filter(hfdcan, 1U, FDCAN_FILTER_DUAL,
                                       ROVER_ISOLATE_H7_FRAME_ID, ROVER_CMD_H7_FRAME_ID);
        }
        if (ok) {
            ok = g4_can_add_std_filter(hfdcan, 2U, FDCAN_FILTER_RANGE,
                                       ROVER_H7_TOF_DIST_FRAME_ID, ROVER_H7_HEALTH_FRAME_ID);
        }
        if (ok) {
            ok = g4_can_add_std_filter(hfdcan, 3U, FDCAN_FILTER_DUAL,
                                       ROVER_ESP32_JOYSTICK_FRAME_ID, ROVER_G0_WHEEL_STATE_FRAME_ID);
        }
        if (ok) {
            ok = g4_can_add_std_filter(hfdcan, 4U, FDCAN_FILTER_DUAL,
                                       ROVER_G0_IMU_DIAG_FRAME_ID, ROVER_G0_ODOMETRY_FRAME_ID);
        }
        if (ok) {
            ok = g4_can_add_std_filter(hfdcan, 5U, FDCAN_FILTER_DUAL,
                                       ROVER_ESP32_STATUS_FRAME_ID, ROVER_ESP32_STATUS_FRAME_ID);
        }
    }

    if (ok) {
        if (HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                                         FDCAN_REJECT,
                                         FDCAN_REJECT,
                                         FDCAN_FILTER_REMOTE,
                                         FDCAN_FILTER_REMOTE) != HAL_OK) {
            ok = false;
        }
    }

    return ok;
}

/**
 * @brief Invia fisicamente un frame su FDCAN1 dopo che g4_can_link_prepare_tx ha dato OK.
 * @param frame  Frame CAN da 8 byte pronto per la trasmissione.
 * @param now_ms Timestamp corrente in millisecondi.
 * @return G4_CAN_TX_OK se inserito in TX FIFO, altrimenti G4_CAN_TX_ERR_HW_BUSY.
 */
static g4_can_tx_status_t g4_can_hw_transmit(const rover_can_frame_t *frame, uint32_t now_ms)
{
    g4_can_tx_status_t status = G4_CAN_TX_ERR_HW_BUSY;

    if ((s_hfdcan != NULL) && (frame != NULL)) {
        FDCAN_TxHeaderTypeDef tx_hdr = {0};
        uint8_t tx_data[ROVER_CAN_DLC] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};

        tx_hdr.Identifier = (uint32_t)frame->id & G4_CAN_STD_ID_MASK;
        tx_hdr.IdType = FDCAN_STANDARD_ID;
        tx_hdr.TxFrameType = FDCAN_DATA_FRAME;
        tx_hdr.DataLength = FDCAN_DLC_BYTES_8;
        tx_hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
        tx_hdr.BitRateSwitch = FDCAN_BRS_OFF;
        tx_hdr.FDFormat = FDCAN_CLASSIC_CAN;
        tx_hdr.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
        tx_hdr.MessageMarker = 0U;

        g4_can_copy_bytes(tx_data, frame->data, (uint8_t)ROVER_CAN_DLC);

        if (HAL_FDCAN_AddMessageToTxFifoQ(s_hfdcan, &tx_hdr, tx_data) == HAL_OK) {
            g4_can_link_record_tx(&s_link, now_ms);
            status = G4_CAN_TX_OK;
        } else {
            s_link.stats.tx_hw_busy++;
            status = G4_CAN_TX_ERR_HW_BUSY;
        }
    }

    return status;
}

bool g4_can_init(FDCAN_HandleTypeDef *hfdcan,
                 g4_can_mode_t mode,
                 g4_can_rx_isr_cb_t rx_cb)
{
    bool ok = false;

    if (hfdcan != NULL) {
        uint32_t target_hal_mode = (mode == G4_CAN_MODE_LOOPBACK)
                                       ? FDCAN_MODE_INTERNAL_LOOPBACK
                                       : FDCAN_MODE_NORMAL;
        bool init_ok = true;

        s_initialized = false;
        s_hfdcan = NULL;

        if (hfdcan->State == HAL_FDCAN_STATE_BUSY) {
            if (HAL_FDCAN_Stop(hfdcan) != HAL_OK) {
                init_ok = false;
            }
        }

        if (init_ok && ((hfdcan->State == HAL_FDCAN_STATE_RESET) ||
                        (hfdcan->Init.Mode != target_hal_mode))) {
            hfdcan->Init.Mode = target_hal_mode;
            if (HAL_FDCAN_Init(hfdcan) != HAL_OK) {
                init_ok = false;
            }
        }

        if (init_ok) {
            init_ok = g4_can_configure_filters(hfdcan, mode);
        }

        if (init_ok) {
            g4_can_link_init(&s_link, mode);
            s_rx_head = 0U;
            s_rx_tail = 0U;
            s_isr_rx_dropped = 0U;
            s_isr_bus_off_count = 0U;
            s_bus_off_pending = false;
            s_rx_isr_cb = rx_cb;
            s_hfdcan = hfdcan;

            if (HAL_FDCAN_Start(hfdcan) == HAL_OK) {
                if (HAL_FDCAN_ActivateNotification(hfdcan, G4_CAN_ACTIVE_ITS, 0U) == HAL_OK) {
                    s_initialized = true;
                    ok = true;
                } else {
                    (void)HAL_FDCAN_Stop(hfdcan);
                    s_hfdcan = NULL;
                }
            } else {
                s_hfdcan = NULL;
            }
        }
    }

    return ok;
}

g4_can_tx_status_t g4_can_send_frame(const rover_can_frame_t *frame, uint32_t now_ms)
{
    g4_can_tx_status_t status = G4_CAN_TX_ERR_NULL;

    if ((!s_initialized) || (s_hfdcan == NULL)) {
        status = G4_CAN_TX_ERR_HW_BUSY;
    } else if (frame == NULL) {
        status = G4_CAN_TX_ERR_NULL;
    } else {
        status = g4_can_link_prepare_tx(&s_link, frame, now_ms);
        if (status == G4_CAN_TX_OK) {
            status = g4_can_hw_transmit(frame, now_ms);
        }
    }

    return status;
}

g4_can_tx_status_t g4_can_send_payload(uint16_t frame_id,
                                       const uint8_t payload[ROVER_MSG_PAYLOAD_LEN],
                                       uint32_t now_ms)
{
    g4_can_tx_status_t status = G4_CAN_TX_ERR_NULL;

    if ((!s_initialized) || (s_hfdcan == NULL)) {
        status = G4_CAN_TX_ERR_HW_BUSY;
    } else if (payload == NULL) {
        status = G4_CAN_TX_ERR_NULL;
    } else {
        rover_can_frame_t frame = {0};
        uint8_t i = 0U;

        frame.id = frame_id;
        frame.dlc = (uint8_t)ROVER_CAN_DLC;
        for (i = 0U; i < (uint8_t)ROVER_MSG_PAYLOAD_LEN; i++) {
            frame.data[i] = payload[i];
        }
        frame.data[ROVER_MSG_SEQ_INDEX] = 0U;
        frame.data[ROVER_MSG_CRC_INDEX] = 0U;

        status = g4_can_link_prepare_tx(&s_link, &frame, now_ms);
        if (status == G4_CAN_TX_OK) {
            if (g4_can_link_stamp_tx(&s_link, &frame)) {
                status = g4_can_hw_transmit(&frame, now_ms);
            } else {
                status = G4_CAN_TX_ERR_ID;
            }
        }
    }

    return status;
}

bool g4_can_poll_rx(rover_can_frame_t *out_frame,
                    uint32_t now_ms,
                    g4_can_rx_status_t *out_status)
{
    bool has_item = false;

    if (s_initialized) {
        uint32_t tail = s_rx_tail;
        uint32_t head = s_rx_head;

        if (tail != head) {
            rover_can_frame_t local_frame = s_rx_ring[tail];
            g4_can_rx_status_t rx_st = G4_CAN_RX_ERR_NULL;

            __DMB();
            s_rx_tail = (tail + 1U) & G4_CAN_RX_RING_MASK;

            rx_st = g4_can_link_process_rx(&s_link, &local_frame, now_ms);
            if (out_frame != NULL) {
                *out_frame = local_frame;
            }
            if (out_status != NULL) {
                *out_status = rx_st;
            }
            has_item = true;
        }
    }

    return has_item;
}

bool g4_can_service(void)
{
    bool ok = false;

    if (s_initialized && (s_hfdcan != NULL)) {
        FDCAN_ProtocolStatusTypeDef proto = {0};
        bool ctrl_init = (s_hfdcan->Instance != NULL) &&
                         ((s_hfdcan->Instance->CCCR & FDCAN_CCCR_INIT) != 0U);
        bool need_recover = s_bus_off_pending && ctrl_init;

        if (HAL_FDCAN_GetProtocolStatus(s_hfdcan, &proto) == HAL_OK) {
            if ((proto.BusOff != 0U) && ctrl_init) {
                need_recover = true;
            } else if (!ctrl_init) {
                s_bus_off_pending = false;
            } else {
                /* Controller in INIT senza BusOff attivo: nessuna azione. */
            }
        }

        if (need_recover) {
            if (HAL_FDCAN_Stop(s_hfdcan) == HAL_OK) {
                if (HAL_FDCAN_Start(s_hfdcan) == HAL_OK) {
                    if (HAL_FDCAN_ActivateNotification(s_hfdcan, G4_CAN_ACTIVE_ITS, 0U) == HAL_OK) {
                        s_bus_off_pending = false;
                        ok = true;
                    }
                }
            }
        } else {
            ok = true;
        }
    }

    return ok;
}

bool g4_can_is_board_alive(rover_board_id_t board,
                           uint32_t now_ms,
                           uint32_t timeout_ms)
{
    bool alive = false;

    if (s_initialized) {
        alive = g4_can_link_is_board_alive(&s_link, board, now_ms, timeout_ms);
    }

    return alive;
}

void g4_can_get_stats(g4_can_stats_t *out_stats)
{
    if (out_stats != NULL) {
        g4_can_link_get_stats(&s_link, out_stats);
        out_stats->rx_queue_dropped = s_isr_rx_dropped;
        out_stats->bus_off_count = s_isr_bus_off_count;
    }
}

void g4_can_reset_stats(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_isr_rx_dropped = 0U;
    s_isr_bus_off_count = 0U;
    s_bus_off_pending = false;
    g4_can_link_reset_stats(&s_link);
    if (primask == 0U) {
        __enable_irq();
    }
}

void g4_can_on_rx_fifo0_callback(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_fifo0_its)
{
    if ((hfdcan != NULL) && (hfdcan == s_hfdcan)) {
        if ((rx_fifo0_its & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U) {
            s_isr_rx_dropped++;
        }

        if ((rx_fifo0_its & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U) {
            while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U) {
                FDCAN_RxHeaderTypeDef rx_hdr = {0};
                uint8_t rx_data[G4_CAN_HAL_RX_BUF_SIZE] = {0U};

                if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_hdr, rx_data) != HAL_OK) {
                    break;
                }

                if ((rx_hdr.IdType == FDCAN_STANDARD_ID) &&
                    (rx_hdr.RxFrameType == FDCAN_DATA_FRAME)) {
                    uint32_t head = s_rx_head;
                    uint32_t next_head = (head + 1U) & G4_CAN_RX_RING_MASK;

                    if (next_head == s_rx_tail) {
                        s_isr_rx_dropped++;
                    } else {
                        uint8_t dlc_u8 = (uint8_t)rx_hdr.DataLength;

                        s_rx_ring[head].id = (uint16_t)(rx_hdr.Identifier & G4_CAN_STD_ID_MASK);
                        s_rx_ring[head].dlc = dlc_u8;
                        g4_can_copy_bytes(s_rx_ring[head].data, rx_data, dlc_u8);
                        __DMB();
                        s_rx_head = next_head;

                        if (s_rx_isr_cb != NULL) {
                            s_rx_isr_cb(s_rx_ring[head].id);
                        }
                    }
                }
            }
        }
    }
}

void g4_can_on_error_status_callback(FDCAN_HandleTypeDef *hfdcan, uint32_t error_status_its)
{
    if ((hfdcan != NULL) && (hfdcan == s_hfdcan)) {
        if ((error_status_its & FDCAN_IT_BUS_OFF) != 0U) {
            FDCAN_ProtocolStatusTypeDef proto = {0};
            if (HAL_FDCAN_GetProtocolStatus(hfdcan, &proto) == HAL_OK) {
                if (proto.BusOff != 0U) {
                    s_bus_off_pending = true;
                    s_isr_bus_off_count++;
                }
            }
        }
    }
}
