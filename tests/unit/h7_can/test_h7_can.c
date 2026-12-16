/**
 * @file    test_h7_can.c
 * @author  Domenico Di Marino (P4 - ESP32 e Bus CAN)
 * @brief   Unit test host con simulatore SPI MCP2515 per mcp2515 (TX atomica, RXB0->RXB1, recovery FSM).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "mcp2515.h"
#include "rover.h"

static uint32_t s_tests_run = 0U;
static uint32_t s_tests_failed = 0U;

#define TEST_ASSERT(cond)                                                       \
    do {                                                                        \
        s_tests_run++;                                                          \
        if (!(cond)) {                                                          \
            s_tests_failed++;                                                   \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);              \
        }                                                                       \
    } while (0)

typedef struct {
    uint8_t  regs[128];
    uint8_t  txb[3][13];
    uint8_t  rxb[2][13];
    bool     busy_tx[3];
    bool     fail_spi;
    bool     fail_lock;
    bool     hold_mode_change;
    int      lock_balance;
    uint32_t lock_calls;
    uint32_t xfer_calls;
    uint32_t reset_count;
    uint32_t rts_count;
    uint8_t  last_tx_prio[3];
    uint32_t delay_total_ms;
    rover_can_frame_t last_sent[8];
    uint8_t  last_sent_count;
} mock_mcp2515_t;

static void mock_mcp_reset_state(mock_mcp2515_t *m)
{
    memset(m, 0, sizeof(*m));
    m->regs[0x0EU] = 0x80U; /* CANSTAT Config */
    m->regs[0x0FU] = 0x80U; /* CANCTRL Config */
}

static bool mock_lock(void *ctx)
{
    mock_mcp2515_t *m = (mock_mcp2515_t *)ctx;
    m->lock_calls++;
    if (m->fail_lock) {
        return false;
    }
    m->lock_balance++;
    return true;
}

static void mock_unlock(void *ctx)
{
    mock_mcp2515_t *m = (mock_mcp2515_t *)ctx;
    m->lock_balance--;
}

static void mock_delay_ms(void *ctx, uint32_t ms)
{
    mock_mcp2515_t *m = (mock_mcp2515_t *)ctx;
    /* Verifica che nessun delay avvenga tenendo il lock SPI5 */
    TEST_ASSERT(m->lock_balance == 0);
    m->delay_total_ms += ms;
}

static bool mock_spi_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    mock_mcp2515_t *m = (mock_mcp2515_t *)ctx;
    uint8_t cmd = tx[0];

    m->xfer_calls++;
    if (m->fail_spi) {
        return false;
    }

    if (rx != NULL) {
        memset(rx, 0, len);
    }

    if (cmd == 0xC0U) { /* RESET */
        bool keep_fail = m->fail_spi;
        bool keep_flock = m->fail_lock;
        bool keep_hold = m->hold_mode_change;
        int bal = m->lock_balance;
        uint32_t lcalls = m->lock_calls;
        uint32_t xcalls = m->xfer_calls;
        uint32_t rcnt = m->reset_count + 1U;
        uint32_t dtot = m->delay_total_ms;

        mock_mcp_reset_state(m);
        m->fail_spi = keep_fail;
        m->fail_lock = keep_flock;
        m->hold_mode_change = keep_hold;
        m->lock_balance = bal;
        m->lock_calls = lcalls;
        m->xfer_calls = xcalls;
        m->reset_count = rcnt;
        m->delay_total_ms = dtot;
    } else if ((cmd == 0x03U) && (len >= 3U)) { /* READ */
        uint8_t addr = (uint8_t)(tx[1] & 0x7FU);
        if (rx != NULL) {
            rx[2] = m->regs[addr];
        }
    } else if ((cmd == 0x02U) && (len >= 3U)) { /* WRITE */
        uint8_t addr = (uint8_t)(tx[1] & 0x7FU);
        m->regs[addr] = tx[2];
        if ((addr == 0x0FU) && (!m->hold_mode_change)) { /* CANCTRL -> CANSTAT[7:5] */
            m->regs[0x0EU] = (uint8_t)((m->regs[0x0EU] & 0x1FU) | (tx[2] & 0xE0U));
        }
    } else if ((cmd == 0x05U) && (len >= 4U)) { /* BITMOD */
        uint8_t addr = (uint8_t)(tx[1] & 0x7FU);
        uint8_t mask = tx[2];
        uint8_t val = tx[3];
        m->regs[addr] = (uint8_t)((m->regs[addr] & (uint8_t)(~mask)) | (val & mask));
        if ((addr == 0x0FU) && (!m->hold_mode_change)) {
            m->regs[0x0EU] = (uint8_t)((m->regs[0x0EU] & 0x1FU) | (m->regs[0x0FU] & 0xE0U));
        }
    } else if ((cmd == 0xA0U) && (len >= 2U)) { /* READ_STATUS */
        uint8_t st = 0U;
        if ((m->regs[0x2CU] & 0x01U) != 0U) {
            st |= 0x01U;
        }
        if ((m->regs[0x2CU] & 0x02U) != 0U) {
            st |= 0x02U;
        }
        if (m->busy_tx[0]) {
            st |= 0x04U;
        }
        if (m->busy_tx[1]) {
            st |= 0x10U;
        }
        if (m->busy_tx[2]) {
            st |= 0x40U;
        }
        if (rx != NULL) {
            rx[1] = st;
        }
    } else if ((cmd == 0x40U) || (cmd == 0x42U) || (cmd == 0x44U)) { /* LOAD_TXBn */
        uint8_t slot = (cmd == 0x40U) ? 0U : ((cmd == 0x42U) ? 1U : 2U);
        uint16_t copy_n = ((len - 1U) <= 13U) ? (uint16_t)(len - 1U) : 13U;
        memcpy(m->txb[slot], &tx[1], copy_n);
    } else if ((cmd & 0xF8U) == 0x80U) { /* RTS */
        uint8_t bits = (uint8_t)(cmd & 0x07U);
        uint8_t slot = 0U;

        m->rts_count++;
        for (slot = 0U; slot < 3U; slot++) {
            if ((bits & (uint8_t)(1U << slot)) != 0U) {
                uint8_t ctrl_addr = (uint8_t)(0x30U + (slot * 0x10U));
                m->last_tx_prio[slot] = (uint8_t)(m->regs[ctrl_addr] & 0x03U);
                if (m->last_sent_count < 8U) {
                    rover_can_frame_t *dst = &m->last_sent[m->last_sent_count++];
                    dst->id = (uint16_t)(((uint16_t)m->txb[slot][0] << 3U) |
                                         ((uint16_t)m->txb[slot][1] >> 5U));
                    dst->dlc = (uint8_t)(m->txb[slot][4] & 0x0FU);
                    memcpy(dst->data, &m->txb[slot][5], 8U);
                }
            }
        }
    } else if ((cmd == 0x90U) || (cmd == 0x94U)) { /* READ_RXB0 / RXB1 */
        uint8_t bank = (cmd == 0x90U) ? 0U : 1U;
        if (rx != NULL) {
            memcpy(&rx[1], m->rxb[bank], 13U);
        }
        m->regs[0x2CU] &= (uint8_t)(~(uint8_t)(1U << bank));
    }

    return true;
}

static void mock_inject_rx_bank(mock_mcp2515_t *m, uint8_t bank, const rover_can_frame_t *f)
{
    m->rxb[bank][0] = (uint8_t)(f->id >> 3U);
    m->rxb[bank][1] = (uint8_t)((f->id & 0x07U) << 5U);
    m->rxb[bank][2] = 0U;
    m->rxb[bank][3] = 0U;
    m->rxb[bank][4] = (uint8_t)(f->dlc & 0x0FU);
    memcpy(&m->rxb[bank][5], f->data, 8U);
    m->regs[0x2CU] |= (uint8_t)(1U << bank);
}

static rover_can_frame_t make_signed_frame(uint16_t id, uint8_t b0, uint8_t *tx_seq)
{
    rover_can_frame_t f;

    memset(&f, 0, sizeof(f));
    f.id = id;
    f.dlc = (uint8_t)ROVER_CAN_DLC;
    f.data[0] = b0;
    f.data[1] = 0xAAU;
    f.data[2] = 0x55U;
    f.data[3] = 0x10U;
    f.data[4] = 0x20U;
    f.data[5] = 0x30U;
    (void)rover_msg_tx_finalize(f.data, tx_seq);
    return f;
}

static void test_mcp2515_init_8mhz_16mhz_and_atomic_tx(void)
{
    mock_mcp2515_t mock;
    mcp2515_dev_t dev;
    mcp2515_ops_t ops;
    mcp2515_diag_t diag;
    rover_can_frame_t f;
    rover_can_frame_t batch[MCP2515_MAX_RX_BATCH];
    uint8_t count = 0U;
    uint8_t tx_seq = 0U;
    uint32_t locks_before = 0U;
    uint32_t xfers_before = 0U;

    mock_mcp_reset_state(&mock);
    ops.spi_xfer = mock_spi_xfer;
    ops.delay_ms = mock_delay_ms;
    ops.spi_lock = mock_lock;
    ops.spi_unlock = mock_unlock;
    ops.user_ctx = &mock;

    /* 8 MHz verified bit timing + filters/BUKT=1 */
    TEST_ASSERT(mcp2515_init(&dev, &ops, MCP2515_OSC_8MHZ, MCP2515_MODE_NORMAL));
    TEST_ASSERT(mock.regs[0x2AU] == 0x00U); /* CNF1 */
    TEST_ASSERT(mock.regs[0x29U] == 0x98U); /* CNF2 */
    TEST_ASSERT(mock.regs[0x28U] == 0x01U); /* CNF3 */
    TEST_ASSERT(mock.regs[0x20U] == 0xF0U); /* RXM0SIDH = 0x780 >> 3 */
    TEST_ASSERT(mock.regs[0x24U] == 0xF0U); /* RXM1SIDH = 0x780 >> 3 */
    TEST_ASSERT(mock.regs[0x60U] == 0x04U); /* BUKT=1 */
    TEST_ASSERT(mock.regs[0x2BU] == 0x23U); /* RX0IE|RX1IE|ERRIE */
    TEST_ASSERT((mock.regs[0x0EU] & 0xE0U) == 0x00U); /* NORMAL mode */
    TEST_ASSERT(mock.lock_balance == 0);

    /* 16 MHz bit timing */
    TEST_ASSERT(mcp2515_init(&dev, &ops, MCP2515_OSC_16MHZ, MCP2515_MODE_LOOPBACK));
    TEST_ASSERT(mock.regs[0x2AU] == 0x40U);
    TEST_ASSERT(mock.regs[0x29U] == 0xBAU);
    TEST_ASSERT(mock.regs[0x28U] == 0x03U);
    TEST_ASSERT(mock.regs[0x60U] == 0x64U);
    TEST_ASSERT((mock.regs[0x0EU] & 0xE0U) == 0x40U); /* LOOPBACK */

    /* TX atomica: un solo lock_calls per 4 transazioni SPI (READ_STATUS, BITMOD, LOAD, RTS) */
    mock.busy_tx[0] = true;
    f = make_signed_frame((uint16_t)ROVER_ESTOP_H7_FRAME_ID, 99U, &tx_seq);
    locks_before = mock.lock_calls;
    xfers_before = mock.xfer_calls;
    TEST_ASSERT(mcp2515_send_frame(&dev, &f, true) == MCP2515_TX_OK);
    TEST_ASSERT((mock.lock_calls - locks_before) == 1U);
    TEST_ASSERT((mock.xfer_calls - xfers_before) == 4U);
    TEST_ASSERT(mock.lock_balance == 0);
    TEST_ASSERT(mock.last_tx_prio[1] == 0x03U);
    TEST_ASSERT(mock.last_sent_count == 1U);
    TEST_ASSERT(mock.last_sent[0].id == (uint16_t)ROVER_ESTOP_H7_FRAME_ID);

    /* Fallback BUSY rilascia il lock correttamente */
    mock.busy_tx[1] = true;
    mock.busy_tx[2] = true;
    locks_before = mock.lock_calls;
    TEST_ASSERT(mcp2515_send_frame(&dev, &f, false) == MCP2515_TX_ERR_BUSY);
    TEST_ASSERT((mock.lock_calls - locks_before) == 1U);
    TEST_ASSERT(mock.lock_balance == 0);

    /* Errore acquisizione lock */
    mock.busy_tx[0] = false;
    mock.fail_lock = true;
    TEST_ASSERT(mcp2515_send_frame(&dev, &f, false) == MCP2515_TX_ERR_SPI);
    TEST_ASSERT(mock.lock_balance == 0);
    mock.fail_lock = false;

    /* Errore SPI durante TX rilascia il lock e incrementa spi_err_count */
    mock.fail_spi = true;
    TEST_ASSERT(mcp2515_send_frame(&dev, &f, false) == MCP2515_TX_ERR_SPI);
    TEST_ASSERT(mock.lock_balance == 0);
    mock.fail_spi = false;

    /* Validazione DLC > 8 */
    f.dlc = 9U;
    TEST_ASSERT(mcp2515_send_frame(&dev, &f, false) == MCP2515_TX_ERR_LEN);

    /* Rollover RXB0 + RXB1 drain in una passata */
    {
        rover_can_frame_t r0 = make_signed_frame((uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID, 1U, &tx_seq);
        rover_can_frame_t r1 = make_signed_frame((uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID, 2U, &tx_seq);
        mock_inject_rx_bank(&mock, 0U, &r0);
        mock_inject_rx_bank(&mock, 1U, &r1);
        TEST_ASSERT(mcp2515_read_rx_batch(&dev, batch, MCP2515_MAX_RX_BATCH, &count));
        TEST_ASSERT(count == 2U);
        TEST_ASSERT(batch[0].id == (uint16_t)ROVER_G4_SONAR_DIST_FRAME_ID);
        TEST_ASSERT(batch[1].id == (uint16_t)ROVER_G0_WHEEL_STATE_FRAME_ID);
        TEST_ASSERT((mock.regs[0x2CU] & 0x03U) == 0U);
    }

    mcp2515_get_diag(&dev, &diag);
    TEST_ASSERT(diag.spi_err_count == 2U);
    TEST_ASSERT(mock.lock_balance == 0);
}

static void test_mcp2515_errors_and_nonblocking_recover_fsm(void)
{
    mock_mcp2515_t mock;
    mcp2515_dev_t dev;
    mcp2515_ops_t ops;
    mcp2515_diag_t diag;
    bool bus_off = false;
    uint32_t delay_before = 0U;

    mock_mcp_reset_state(&mock);
    ops.spi_xfer = mock_spi_xfer;
    ops.delay_ms = mock_delay_ms;
    ops.spi_lock = mock_lock;
    ops.spi_unlock = mock_unlock;
    ops.user_ctx = &mock;

    TEST_ASSERT(mcp2515_init(&dev, &ops, MCP2515_OSC_8MHZ, MCP2515_MODE_NORMAL));
    TEST_ASSERT(mcp2515_recover_step(&dev, 100U) == MCP2515_RECOVER_IDLE);

    /* Overflow + Bus-Off detection */
    mock.regs[0x2DU] = 0xE0U; /* RX0OVR | RX1OVR | TXBO */
    mock.regs[0x1CU] = 255U;
    mock.regs[0x1DU] = 12U;
    mock.regs[0x2CU] = 0x20U; /* ERRIF */
    TEST_ASSERT(mcp2515_poll_errors(&dev, &bus_off));
    TEST_ASSERT(bus_off);
    TEST_ASSERT((mock.regs[0x2DU] & 0xC0U) == 0U);
    TEST_ASSERT((mock.regs[0x2CU] & 0x20U) == 0U);
    mcp2515_get_diag(&dev, &diag);
    TEST_ASSERT(diag.rx_overflow_count == 1U);
    TEST_ASSERT(diag.bus_off_count == 1U);
    TEST_ASSERT(diag.tec == 255U);
    TEST_ASSERT(diag.rec == 12U);

    /* Recovery non bloccante: zero chiamate a delay_ms durante start/step */
    delay_before = mock.delay_total_ms;
    TEST_ASSERT(mcp2515_recover_start(&dev, 1000U) == MCP2515_RECOVER_IN_PROGRESS);
    TEST_ASSERT(!dev.initialized);
    TEST_ASSERT(mcp2515_recover_step(&dev, 1001U) == MCP2515_RECOVER_IN_PROGRESS);
    TEST_ASSERT(mcp2515_recover_step(&dev, 1002U) == MCP2515_RECOVER_DONE);
    TEST_ASSERT(dev.initialized);
    TEST_ASSERT(mock.delay_total_ms == delay_before);
    TEST_ASSERT((mock.regs[0x0EU] & 0xE0U) == 0x00U); /* NORMAL mode ripristinato */
    TEST_ASSERT(mock.lock_balance == 0);

    /* Recovery con ritardo cambio modo (WAIT_MODE) e wrap-around uint32_t */
    mock.hold_mode_change = true;
    TEST_ASSERT(mcp2515_recover_start(&dev, 0xFFFFFFFEU) == MCP2515_RECOVER_IN_PROGRESS);
    TEST_ASSERT(mcp2515_recover_step(&dev, 0xFFFFFFFFU) == MCP2515_RECOVER_IN_PROGRESS);
    /* Dopo 2 ms entra in WAIT_MODE perche CANSTAT resta in CONFIG */
    TEST_ASSERT(mcp2515_recover_step(&dev, 0U) == MCP2515_RECOVER_IN_PROGRESS);
    TEST_ASSERT(dev.recover_state == MCP2515_REC_ST_WAIT_MODE);
    TEST_ASSERT(mcp2515_recover_step(&dev, 5U) == MCP2515_RECOVER_IN_PROGRESS);

    /* Simula conferma hardware OPMOD NORMAL in CANSTAT */
    mock.regs[0x0EU] = 0x00U;
    TEST_ASSERT(mcp2515_recover_step(&dev, 6U) == MCP2515_RECOVER_DONE);
    TEST_ASSERT(dev.initialized);
    TEST_ASSERT(mock.delay_total_ms == delay_before);

    /* Timeout in WAIT_MODE -> MCP2515_RECOVER_FAILED */
    TEST_ASSERT(mcp2515_recover_start(&dev, 2000U) == MCP2515_RECOVER_IN_PROGRESS);
    TEST_ASSERT(mcp2515_recover_step(&dev, 2002U) == MCP2515_RECOVER_IN_PROGRESS);
    TEST_ASSERT(mcp2515_recover_step(&dev, 2026U) == MCP2515_RECOVER_IN_PROGRESS);
    TEST_ASSERT(mcp2515_recover_step(&dev, 2027U) == MCP2515_RECOVER_FAILED);
    TEST_ASSERT(!dev.initialized);
    TEST_ASSERT(mock.delay_total_ms == delay_before);
    TEST_ASSERT(mock.lock_balance == 0);
}

int main(void)
{
    test_mcp2515_init_8mhz_16mhz_and_atomic_tx();
    test_mcp2515_errors_and_nonblocking_recover_fsm();

    printf("H7 MCP2515 CAN unit tests: %u/%u passed, %u failed\n",
           (unsigned int)(s_tests_run - s_tests_failed),
           (unsigned int)s_tests_run,
           (unsigned int)s_tests_failed);

    return (s_tests_failed == 0U) ? 0 : 1;
}
