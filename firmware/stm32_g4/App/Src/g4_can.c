/**
 * @file    g4_can.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Implementazione driver HAL FDCAN1 (500 kbit/s) con filtri HW, ISR FIFO0 e loopback test.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g4_can.h"

#include <stddef.h>
#include <string.h>

#include "fdcan.h"
#include "g4_timing.h"
#include "stm32g4xx_hal.h"

#ifdef G4_CAN_LOOPBACK_TEST
#include "usart.h"
#endif

/** @brief Maschera modulo per ring buffer potenza di 2. */
#define G4_CAN_RING_MASK           (G4_CAN_RAW_RX_RING_LEN - 1U)

static g4_can_link_t s_link;
static volatile rover_can_frame_t s_raw_ring[G4_CAN_RAW_RX_RING_LEN];
static volatile uint32_t s_ring_head = 0U;
static volatile uint32_t s_ring_tail = 0U;
static volatile uint32_t s_isr_rx_dropped = 0U;
static volatile uint32_t s_isr_bus_off_count = 0U;
static volatile bool s_bus_off_pending = false;
static bool s_initialized = false;

/**
 * @brief Salva stato PRIMASK e disabilita gli interrupt per brevi sezioni critiche.
 * @return Valore precedente di PRIMASK.
 */
static uint32_t g4_can_enter_crit(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

/**
 * @brief Ripristina lo stato precedente di PRIMASK.
 * @param primask Valore restituito da g4_can_enter_crit().
 */
static void g4_can_exit_crit(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/**
 * @brief Converte il campo DataLength HAL FDCAN (es. FDCAN_DLC_BYTES_8) in byte [0..8].
 * @param hal_dlc Campo RxHeader.DataLength della HAL STM32G4.
 * @return Lunghezza payload in byte (0..8).
 */
static uint8_t g4_can_hal_dlc_to_bytes(uint32_t hal_dlc)
{
    uint8_t bytes = 0U;

    if (hal_dlc == FDCAN_DLC_BYTES_8) {
        bytes = 8U;
    } else if (hal_dlc == FDCAN_DLC_BYTES_0) {
        bytes = 0U;
    } else if (hal_dlc == FDCAN_DLC_BYTES_1) {
        bytes = 1U;
    } else if (hal_dlc == FDCAN_DLC_BYTES_2) {
        bytes = 2U;
    } else if (hal_dlc == FDCAN_DLC_BYTES_3) {
        bytes = 3U;
    } else if (hal_dlc == FDCAN_DLC_BYTES_4) {
        bytes = 4U;
    } else if (hal_dlc == FDCAN_DLC_BYTES_5) {
        bytes = 5U;
    } else if (hal_dlc == FDCAN_DLC_BYTES_6) {
        bytes = 6U;
    } else if (hal_dlc == FDCAN_DLC_BYTES_7) {
        bytes = 7U;
    } else {
        bytes = 0xFFU;
    }

    return bytes;
}

/**
 * @brief Callback HAL chiamata da FDCAN1_IT0_IRQHandler su nuovo messaggio in RX FIFO 0.
 * @param hfdcan      Handle FDCAN sorgente.
 * @param RxFifo0ITs  Bitmask eventi FIFO 0.
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((hfdcan != NULL) && (hfdcan->Instance == FDCAN1) &&
        ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U)) {
        while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U) {
            FDCAN_RxHeaderTypeDef hdr;
            uint8_t data[ROVER_CAN_DLC];

            if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &hdr, data) == HAL_OK) {
                if ((hdr.IdType == FDCAN_STANDARD_ID) && (hdr.RxFrameType == FDCAN_DATA_FRAME)) {
                    uint32_t head = s_ring_head;
                    uint32_t next_head = (head + 1U) & G4_CAN_RING_MASK;

                    if (next_head != s_ring_tail) {
                        uint8_t dlc_bytes = g4_can_hal_dlc_to_bytes(hdr.DataLength);
                        s_raw_ring[head].id = (uint16_t)(hdr.Identifier & 0x7FFU);
                        s_raw_ring[head].dlc = dlc_bytes;
                        for (uint8_t i = 0U; i < ROVER_CAN_DLC; i++) {
                            s_raw_ring[head].data[i] = data[i];
                        }
                        s_ring_head = next_head;
                    } else {
                        s_isr_rx_dropped++;
                    }
                }
            } else {
                break;
            }
        }
    }
}

/**
 * @brief Callback HAL chiamata su cambio stato protocollo FDCAN1 (rilevamento bus-off).
 * @param hfdcan         Handle FDCAN sorgente.
 * @param ErrorStatusITs Bitmask eventi di errore protocollo.
 */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if ((hfdcan != NULL) && (hfdcan->Instance == FDCAN1)) {
        if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U) {
            s_bus_off_pending = true;
            s_isr_bus_off_count++;
        }
    }
}

bool g4_can_init(g4_can_mode_t mode)
{
    bool ok = false;
    FDCAN_FilterTypeDef flt;
    HAL_StatusTypeDef st = HAL_OK;

    (void)HAL_FDCAN_Stop(&hfdcan1);

    hfdcan1.Init.Mode = (mode == G4_CAN_MODE_LOOPBACK)
                            ? FDCAN_MODE_INTERNAL_LOOPBACK
                            : FDCAN_MODE_NORMAL;
    st = HAL_FDCAN_Init(&hfdcan1);

    if (st == HAL_OK) {
        (void)memset(&flt, 0, sizeof(flt));
        flt.IdType = FDCAN_STANDARD_ID;
        flt.FilterIndex = 0U;
        flt.FilterType = FDCAN_FILTER_RANGE;
        flt.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
        flt.FilterID1 = G4_CAN_HW_FILTER_ID_MIN;
        flt.FilterID2 = G4_CAN_HW_FILTER_ID_MAX;
        st = HAL_FDCAN_ConfigFilter(&hfdcan1, &flt);
    }

    if (st == HAL_OK) {
        st = HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                          FDCAN_REJECT,
                                          FDCAN_REJECT,
                                          FDCAN_REJECT_REMOTE,
                                          FDCAN_REJECT_REMOTE);
    }

    if (st == HAL_OK) {
        uint32_t pm = g4_can_enter_crit();
        s_ring_head = 0U;
        s_ring_tail = 0U;
        s_isr_rx_dropped = 0U;
        s_isr_bus_off_count = 0U;
        s_bus_off_pending = false;
        g4_can_link_init(&s_link, mode);
        g4_can_exit_crit(pm);

        st = HAL_FDCAN_Start(&hfdcan1);
    }

    if (st == HAL_OK) {
        st = HAL_FDCAN_ActivateNotification(&hfdcan1,
                                            FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF,
                                            0U);
    }

    if (st == HAL_OK) {
        s_initialized = true;
        ok = true;
    }

    return ok;
}

g4_can_tx_status_t g4_can_send_frame(const rover_can_frame_t *frame, uint32_t now_ms)
{
    g4_can_tx_status_t status = G4_CAN_TX_ERR_NULL;

    if (s_initialized && (frame != NULL)) {
        uint32_t pm = g4_can_enter_crit();

        status = g4_can_link_prepare_tx(&s_link, frame, now_ms);
        if (status == G4_CAN_TX_OK) {
            FDCAN_TxHeaderTypeDef tx_hdr;

            (void)memset(&tx_hdr, 0, sizeof(tx_hdr));
            tx_hdr.Identifier = frame->id;
            tx_hdr.IdType = FDCAN_STANDARD_ID;
            tx_hdr.TxFrameType = FDCAN_DATA_FRAME;
            tx_hdr.DataLength = FDCAN_DLC_BYTES_8;
            tx_hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
            tx_hdr.BitRateSwitch = FDCAN_BRS_OFF;
            tx_hdr.FDFormat = FDCAN_CLASSIC_CAN;
            tx_hdr.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
            tx_hdr.MessageMarker = 0U;

            if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_hdr, (uint8_t *)frame->data) == HAL_OK) {
                g4_can_link_record_tx(&s_link, now_ms);
            } else {
                status = G4_CAN_TX_PACING_WAIT;
            }
        }

        g4_can_exit_crit(pm);
    }

    return status;
}

bool g4_can_send_estop_g4(uint8_t reason_code, uint8_t fault_mask, uint32_t now_ms)
{
    bool sent = false;

    if (s_initialized) {
        struct rover_estop_g4_t msg;
        rover_can_frame_t frame;
        int packed_len;

        (void)memset(&msg, 0, sizeof(msg));
        (void)memset(&frame, 0, sizeof(frame));
        msg.reason = reason_code;
        msg.source_board = (uint8_t)ROVER_BOARD_G4;
        msg.fault_mask = fault_mask;

        frame.id = (uint16_t)ROVER_ESTOP_G4_FRAME_ID;
        frame.dlc = ROVER_CAN_DLC;
        packed_len = rover_estop_g4_pack(frame.data, &msg, ROVER_CAN_DLC);

        if (packed_len == (int)ROVER_CAN_DLC) {
            uint32_t pm = g4_can_enter_crit();
            rover_msg_status_t fin_st = g4_can_link_finalize_tx(&s_link, &frame);
            g4_can_exit_crit(pm);

            if (fin_st == ROVER_MSG_OK) {
                if (g4_can_send_frame(&frame, now_ms) == G4_CAN_TX_OK) {
                    sent = true;
                }
            }
        }
    }

    return sent;
}

uint32_t g4_can_poll_rx(uint32_t now_ms, rover_can_frame_t *out_buf, uint32_t max_out)
{
    uint32_t accepted = 0U;

    if (s_initialized) {
        bool do_recover = false;
        uint32_t isr_drops = 0U;
        uint32_t isr_bus_offs = 0U;
        uint32_t processed = 0U;
        uint32_t pm = g4_can_enter_crit();

        if (s_bus_off_pending) {
            do_recover = true;
            s_bus_off_pending = false;
        }
        isr_drops = s_isr_rx_dropped;
        s_isr_rx_dropped = 0U;
        isr_bus_offs = s_isr_bus_off_count;
        s_isr_bus_off_count = 0U;
        s_link.stats.rx_queue_dropped += isr_drops;
        s_link.stats.bus_off_count += isr_bus_offs;
        g4_can_exit_crit(pm);

        if (do_recover) {
            (void)HAL_FDCAN_Stop(&hfdcan1);
            (void)HAL_FDCAN_Start(&hfdcan1);
        }

        while (processed < G4_CAN_POLL_MAX_FRAMES) {
            rover_can_frame_t raw;
            bool has_item = false;

            pm = g4_can_enter_crit();
            if (s_ring_tail != s_ring_head) {
                uint32_t tail = s_ring_tail;
                raw.id = s_raw_ring[tail].id;
                raw.dlc = s_raw_ring[tail].dlc;
                for (uint8_t i = 0U; i < ROVER_CAN_DLC; i++) {
                    raw.data[i] = s_raw_ring[tail].data[i];
                }
                s_ring_tail = (tail + 1U) & G4_CAN_RING_MASK;
                has_item = true;
            }
            g4_can_exit_crit(pm);

            if (!has_item) {
                break;
            }

            pm = g4_can_enter_crit();
            g4_can_rx_status_t rx_st = g4_can_link_process_rx(&s_link, &raw, now_ms);
            g4_can_exit_crit(pm);

            if (rx_st == G4_CAN_RX_OK) {
                if ((out_buf != NULL) && (accepted < max_out)) {
                    out_buf[accepted] = raw;
                }
                accepted++;
            }
            processed++;
        }
    }

    return accepted;
}

bool g4_can_is_board_alive(rover_board_id_t board, uint32_t now_ms, uint32_t timeout_ms)
{
    bool alive = false;

    if (s_initialized) {
        uint32_t pm = g4_can_enter_crit();
        alive = g4_can_link_is_board_alive(&s_link, board, now_ms, timeout_ms);
        g4_can_exit_crit(pm);
    }

    return alive;
}

bool g4_can_get_stats(g4_can_stats_t *out_stats)
{
    bool ok = false;

    if (s_initialized && (out_stats != NULL)) {
        uint32_t pm = g4_can_enter_crit();
        g4_can_link_get_stats(&s_link, out_stats);
        g4_can_exit_crit(pm);
        ok = true;
    }

    return ok;
}

#ifdef G4_CAN_LOOPBACK_TEST

#define G4_LB_STRESS_FRAMES        (500U)
#define G4_LB_WAIT_TIMEOUT_US      (5000U)
#define G4_LB_NUM_IDS              (14U)

static void g4_lb_dwt_enable(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t g4_lb_elapsed_us(uint32_t start_cyc)
{
    uint32_t delta_cyc = DWT->CYCCNT - start_cyc;
    uint32_t cyc_per_us = SystemCoreClock / 1000000U;
    uint32_t us = 0U;

    if (cyc_per_us > 0U) {
        us = delta_cyc / cyc_per_us;
    }

    return us;
}

static void g4_lb_puts(const char *s)
{
    if (s != NULL) {
        uint16_t len = (uint16_t)strlen(s);
        if (len > 0U) {
            (void)HAL_UART_Transmit(&hlpuart1, (uint8_t *)s, len, 100U);
        }
    }
}

static void g4_lb_put_u32(uint32_t val)
{
    char buf[12];
    uint32_t idx = 0U;

    if (val == 0U) {
        buf[0] = '0';
        idx = 1U;
    } else {
        char rev[12];
        uint32_t r = 0U;
        uint32_t tmp = val;
        while ((tmp > 0U) && (r < 11U)) {
            rev[r] = (char)('0' + (tmp % 10U));
            tmp /= 10U;
            r++;
        }
        while (r > 0U) {
            r--;
            buf[idx] = rev[r];
            idx++;
        }
    }
    buf[idx] = '\0';
    g4_lb_puts(buf);
}

static bool g4_lb_wait_frame(uint32_t now_ms, rover_can_frame_t *out_f, uint32_t *out_rtt_us, uint32_t t0_cyc)
{
    bool got = false;

    while (g4_lb_elapsed_us(t0_cyc) < G4_LB_WAIT_TIMEOUT_US) {
        if (g4_can_poll_rx(now_ms, out_f, 1U) > 0U) {
            if (out_rtt_us != NULL) {
                *out_rtt_us = g4_lb_elapsed_us(t0_cyc);
            }
            got = true;
            break;
        }
    }

    return got;
}

bool g4_can_run_internal_loopback_suite(void)
{
    static const uint16_t k_test_ids[G4_LB_NUM_IDS] = {
        (uint16_t)ROVER_ESTOP_H7_FRAME_ID,
        (uint16_t)ROVER_ESTOP_G4_FRAME_ID,
        (uint16_t)ROVER_ESTOP_ESP32_FRAME_ID,
        (uint16_t)ROVER_ISOLATE_H7_FRAME_ID,
        (uint16_t)ROVER_ISOLATE_G4_FRAME_ID,
        (uint16_t)ROVER_CMD_H7_FRAME_ID,
        (uint16_t)ROVER_CMD_G4_FRAME_ID,
        (uint16_t)ROVER_H7_TOF_DIST_FRAME_ID,
        (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID,
        (uint16_t)ROVER_G4_SONAR_TEMP_FRAME_ID,
        (uint16_t)ROVER_G4_HEALTH_FRAME_ID,
        (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID,
        (uint16_t)ROVER_G0_ODOMETRY_FRAME_ID,
        (uint16_t)ROVER_ESP32_STATUS_FRAME_ID
    };
    bool f1_ok = true;
    bool f2_ok = true;
    bool f3_ok = true;
    uint32_t sim_ms = 100U;

    g4_lb_dwt_enable();
    g4_lb_puts("\r\n=== AVVIO SUITE LOOPBACK INTERNO FDCAN1 STM32G474RE (500 kbit/s) ===\r\n");

    if (!g4_can_init(G4_CAN_MODE_LOOPBACK)) {
        g4_lb_puts("[ERR] g4_can_init(LOOPBACK) fallita!\r\n");
        return false;
    }

    /* --- FASE 1: Round-trip 14 ID rover.dbc --- */
    g4_lb_puts("[FASE 1/3] Round-trip 14 ID CAN @ 500 kbit/s:\r\n");
    for (uint32_t i = 0U; i < G4_LB_NUM_IDS; i++) {
        rover_can_frame_t tx;
        rover_can_frame_t rx;
        uint32_t rtt_us = 0U;
        uint32_t t0_cyc;

        (void)memset(&tx, 0, sizeof(tx));
        (void)memset(&rx, 0, sizeof(rx));
        tx.id = k_test_ids[i];
        tx.dlc = ROVER_CAN_DLC;
        tx.data[0] = (uint8_t)(0x10U + i);
        tx.data[1] = (uint8_t)(0xA0U + i);
        (void)g4_can_link_finalize_tx(&s_link, &tx);

        sim_ms += 5U;
        t0_cyc = DWT->CYCCNT;
        if ((g4_can_send_frame(&tx, sim_ms) != G4_CAN_TX_OK) ||
            (!g4_lb_wait_frame(sim_ms, &rx, &rtt_us, t0_cyc)) ||
            (rx.id != tx.id) ||
            (memcmp(rx.data, tx.data, ROVER_CAN_DLC) != 0)) {
            f1_ok = false;
        }
        g4_lb_puts("  ID=");
        g4_lb_put_u32(tx.id);
        g4_lb_puts(" rtt_us=");
        g4_lb_put_u32(rtt_us);
        g4_lb_puts("\r\n");
    }

    /* --- FASE 2: Stress 500 frame @ 200 frame/s (pacing 5 ms) --- */
    (void)g4_can_init(G4_CAN_MODE_LOOPBACK);
    {
        uint32_t matched = 0U;
        uint32_t rtt_min = 0xFFFFFFFFU;
        uint32_t rtt_max = 0U;
        uint64_t rtt_sum = 0ULL;
        g4_can_stats_t st;

        for (uint32_t k = 0U; k < G4_LB_STRESS_FRAMES; k++) {
            rover_can_frame_t tx;
            rover_can_frame_t rx;
            uint32_t rtt_us = 0U;
            uint32_t t0_cyc;

            (void)memset(&tx, 0, sizeof(tx));
            tx.id = k_test_ids[k % G4_LB_NUM_IDS];
            tx.dlc = ROVER_CAN_DLC;
            tx.data[0] = (uint8_t)(k & 0xFFU);
            tx.data[1] = (uint8_t)((k >> 8U) & 0xFFU);
            (void)g4_can_link_finalize_tx(&s_link, &tx);

            sim_ms += 5U;
            t0_cyc = DWT->CYCCNT;
            if ((g4_can_send_frame(&tx, sim_ms) == G4_CAN_TX_OK) &&
                g4_lb_wait_frame(sim_ms, &rx, &rtt_us, t0_cyc) &&
                (rx.id == tx.id) &&
                (memcmp(rx.data, tx.data, ROVER_CAN_DLC) == 0)) {
                matched++;
                if (rtt_us < rtt_min) {
                    rtt_min = rtt_us;
                }
                if (rtt_us > rtt_max) {
                    rtt_max = rtt_us;
                }
                rtt_sum += (uint64_t)rtt_us;
            }
        }
        (void)g4_can_get_stats(&st);
        if ((matched != G4_LB_STRESS_FRAMES) || (st.rx_err_crc != 0U) ||
            (st.rx_err_seq_dup != 0U) || (st.rx_err_seq_old != 0U) || (st.rx_queue_dropped != 0U)) {
            f2_ok = false;
        }
        g4_lb_puts("[FASE 2/3] Stress 500 frame: matched=");
        g4_lb_put_u32(matched);
        g4_lb_puts(" rtt_min=");
        g4_lb_put_u32(rtt_min);
        g4_lb_puts(" avg=");
        g4_lb_put_u32((uint32_t)(rtt_sum / G4_LB_STRESS_FRAMES));
        g4_lb_puts(" max=");
        g4_lb_put_u32(rtt_max);
        g4_lb_puts(" us\r\n");
    }

    /* --- FASE 3: Pacing 4 ms, bypass ESTOP_G4 (0x11) e fault injection CRC/seq --- */
    (void)g4_can_init(G4_CAN_MODE_LOOPBACK);
    {
        rover_can_frame_t f_base;
        rover_can_frame_t f_bad;
        rover_can_frame_t rx;
        uint32_t rtt_us = 0U;
        uint8_t seq = 10U;
        g4_can_stats_t st;

        (void)memset(&f_base, 0, sizeof(f_base));
        f_base.id = (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID;
        f_base.dlc = ROVER_CAN_DLC;
        f_base.data[0] = 0x55U;
        (void)rover_msg_tx_finalize(f_base.data, &seq);

        /* Invio baseline a t=1000 ms */
        if ((g4_can_send_frame(&f_base, 1000U) != G4_CAN_TX_OK) ||
            (!g4_lb_wait_frame(1000U, &rx, &rtt_us, DWT->CYCCNT))) {
            f3_ok = false;
        }
        /* Pacing: t=1002 ms (+2 ms < 4 ms) deve dare PACING_WAIT */
        if (g4_can_send_frame(&f_base, 1002U) != G4_CAN_TX_PACING_WAIT) {
            f3_ok = false;
        }
        /* Bypass E-Stop: ESTOP_G4 (0x11) a t=1002 ms deve passare subito */
        if ((!g4_can_send_estop_g4(1U, 0U, 1002U)) ||
            (!g4_lb_wait_frame(1002U, &rx, &rtt_us, DWT->CYCCNT))) {
            f3_ok = false;
        }
        /* Fault 1: CRC corrotto su filo hardware FDCAN1 */
        f_bad = f_base;
        f_bad.data[ROVER_MSG_CRC_INDEX] ^= 0xFFU;
        if (g4_can_send_frame(&f_bad, 1010U) != G4_CAN_TX_OK) {
            f3_ok = false;
        }
        HAL_Delay(2U);
        (void)g4_can_poll_rx(1010U, &rx, 1U);

        /* Fault 2: seq duplicato (seq=10) */
        if (g4_can_send_frame(&f_base, 1020U) != G4_CAN_TX_OK) {
            f3_ok = false;
        }
        HAL_Delay(2U);
        (void)g4_can_poll_rx(1020U, &rx, 1U);

        /* Fault 3: seq vecchio (seq=9) */
        f_bad = f_base;
        {
            uint8_t old_seq = 9U;
            (void)rover_msg_tx_finalize(f_bad.data, &old_seq);
        }
        if (g4_can_send_frame(&f_bad, 1030U) != G4_CAN_TX_OK) {
            f3_ok = false;
        }
        HAL_Delay(2U);
        (void)g4_can_poll_rx(1030U, &rx, 1U);

        /* Recovery: seq=11 valido */
        (void)rover_msg_tx_finalize(f_base.data, &seq);
        if ((g4_can_send_frame(&f_base, 1040U) != G4_CAN_TX_OK) ||
            (!g4_lb_wait_frame(1040U, &rx, &rtt_us, DWT->CYCCNT))) {
            f3_ok = false;
        }

        (void)g4_can_get_stats(&st);
        if ((st.tx_pacing_deferred != 1U) || (st.rx_err_crc != 1U) ||
            (st.rx_err_seq_dup != 1U) || (st.rx_err_seq_old != 1U)) {
            f3_ok = false;
        }
        g4_lb_puts("[FASE 3/3] Pacing/Bypass/Fault: defer=");
        g4_lb_put_u32(st.tx_pacing_deferred);
        g4_lb_puts(" crc=");
        g4_lb_put_u32(st.rx_err_crc);
        g4_lb_puts(" dup=");
        g4_lb_put_u32(st.rx_err_seq_dup);
        g4_lb_puts(" old=");
        g4_lb_put_u32(st.rx_err_seq_old);
        g4_lb_puts("\r\n");
    }

    g4_lb_puts("=== RIEPILOGO LOOPBACK FDCAN1 G4: ");
    g4_lb_puts((f1_ok && f2_ok && f3_ok) ? "ESITO=PASS ===\r\n" : "ESITO=FAIL ===\r\n");
    return (f1_ok && f2_ok && f3_ok);
}

#endif /* G4_CAN_LOOPBACK_TEST */
