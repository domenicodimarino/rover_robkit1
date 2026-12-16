/**
 * @file    mcp2515.c
 * @author  Domenico Di Marino (P4 - ESP32 e Bus CAN)
 * @brief   Implementazione driver puro C MCP2515 (8/16 MHz @ 500 kbit/s, TX atomica, recovery FSM).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "mcp2515.h"

#include <stddef.h>

/* Istruzioni SPI MCP2515 */
#define MCP_CMD_RESET                   (0xC0U) /**< Reset software MCP2515. */
#define MCP_CMD_READ                    (0x03U) /**< Lettura registro singolo. */
#define MCP_CMD_WRITE                   (0x02U) /**< Scrittura registro singolo. */
#define MCP_CMD_BITMOD                  (0x05U) /**< Modifica mascherata singolo registro. */
#define MCP_CMD_READ_STATUS             (0xA0U) /**< Lettura rapida flag RX/TXREQ/TXIF. */
#define MCP_CMD_LOAD_TXB0               (0x40U) /**< Caricamento TXB0 da TXB0SIDH. */
#define MCP_CMD_LOAD_TXB1               (0x42U) /**< Caricamento TXB1 da TXB1SIDH. */
#define MCP_CMD_LOAD_TXB2               (0x44U) /**< Caricamento TXB2 da TXB2SIDH. */
#define MCP_CMD_RTS_TXB0                (0x81U) /**< Richiesta trasmissione TXB0. */
#define MCP_CMD_RTS_TXB1                (0x82U) /**< Richiesta trasmissione TXB1. */
#define MCP_CMD_RTS_TXB2                (0x84U) /**< Richiesta trasmissione TXB2. */
#define MCP_CMD_READ_RXB0               (0x90U) /**< Lettura RXB0 (azzera RX0IF automaticamente). */
#define MCP_CMD_READ_RXB1               (0x94U) /**< Lettura RXB1 (azzera RX1IF automaticamente). */

/* Indirizzi registri MCP2515 */
#define MCP_REG_RXF0SIDH                (0x00U) /**< Filtro RXF0 SIDH. */
#define MCP_REG_RXF1SIDH                (0x04U) /**< Filtro RXF1 SIDH. */
#define MCP_REG_RXF2SIDH                (0x08U) /**< Filtro RXF2 SIDH. */
#define MCP_REG_RXF3SIDH                (0x10U) /**< Filtro RXF3 SIDH. */
#define MCP_REG_RXF4SIDH                (0x14U) /**< Filtro RXF4 SIDH. */
#define MCP_REG_RXF5SIDH                (0x18U) /**< Filtro RXF5 SIDH. */
#define MCP_REG_RXM0SIDH                (0x20U) /**< Maschera RXM0 SIDH. */
#define MCP_REG_RXM1SIDH                (0x24U) /**< Maschera RXM1 SIDH. */
#define MCP_REG_CANSTAT                 (0x0EU) /**< Stato corrente controller. */
#define MCP_REG_CANCTRL                 (0x0FU) /**< Controllo modalita controller. */
#define MCP_REG_TEC                     (0x1CU) /**< Transmit Error Counter. */
#define MCP_REG_REC                     (0x1DU) /**< Receive Error Counter. */
#define MCP_REG_CNF3                    (0x28U) /**< Configurazione bit timing CNF3. */
#define MCP_REG_CNF2                    (0x29U) /**< Configurazione bit timing CNF2. */
#define MCP_REG_CNF1                    (0x2AU) /**< Configurazione bit timing CNF1. */
#define MCP_REG_CANINTE                 (0x2BU) /**< Abilitazione interrupt MCP2515. */
#define MCP_REG_CANINTF                 (0x2CU) /**< Flag interrupt MCP2515. */
#define MCP_REG_EFLG                    (0x2DU) /**< Flag errori e Bus-Off. */
#define MCP_REG_TXB0CTRL                (0x30U) /**< Controllo buffer TXB0. */
#define MCP_REG_TXB1CTRL                (0x40U) /**< Controllo buffer TXB1. */
#define MCP_REG_TXB2CTRL                (0x50U) /**< Controllo buffer TXB2. */
#define MCP_REG_RXB0CTRL                (0x60U) /**< Controllo buffer RXB0. */
#define MCP_REG_RXB1CTRL                (0x70U) /**< Controllo buffer RXB1. */

/* Maschere bit timing e registri */
#define MCP_MODE_MASK                   (0xE0U) /**< Maschera bit OPMOD in CANCTRL/CANSTAT. */
#define MCP_MODE_NORMAL                 (0x00U) /**< OPMOD Normal. */
#define MCP_MODE_LOOPBACK               (0x40U) /**< OPMOD Loopback. */
#define MCP_MODE_CONFIG                 (0x80U) /**< OPMOD Configuration. */

#define MCP_CNF1_8MHZ_500K              (0x00U) /**< 8 MHz -> 8 TQ, SJW=1, BRP=0. */
#define MCP_CNF2_8MHZ_500K              (0x98U) /**< 8 MHz -> Prop=1, PS1=4 (75% SP). */
#define MCP_CNF3_8MHZ_500K              (0x01U) /**< 8 MHz -> PS2=2. */

#define MCP_CNF1_16MHZ_500K             (0x40U) /**< 16 MHz -> 16 TQ, SJW=2, BRP=0. */
#define MCP_CNF2_16MHZ_500K             (0xBAU) /**< 16 MHz -> Prop=3, PS1=8 (75% SP). */
#define MCP_CNF3_16MHZ_500K             (0x03U) /**< 16 MHz -> PS2=4. */

#define MCP_RXB0CTRL_NORMAL_ROLLOVER    (0x04U) /**< RXM=00 + BUKT=1 (rollover su RXB1). */
#define MCP_RXB1CTRL_NORMAL             (0x00U) /**< RXM=00 su RXB1. */
#define MCP_RXB0CTRL_LOOPBACK_ANY       (0x64U) /**< RXM=11 (qualsiasi ID) + BUKT=1. */
#define MCP_RXB1CTRL_LOOPBACK_ANY       (0x60U) /**< RXM=11 (qualsiasi ID). */

#define MCP_CANINTE_RX_ERR              (0x23U) /**< Abilita RX0IE | RX1IE | ERRIE. */
#define MCP_CANINTF_RX0IF               (0x01U) /**< Flag frame pronto in RXB0. */
#define MCP_CANINTF_RX1IF               (0x02U) /**< Flag frame pronto in RXB1. */
#define MCP_CANINTF_ERRIF               (0x20U) /**< Flag evento errore. */

#define MCP_EFLG_TXBO_BIT               (0x20U) /**< Bit Bus-Off in EFLG. */
#define MCP_EFLG_OVR_MASK               (0xC0U) /**< Bit RX0OVR | RX1OVR in EFLG. */

#define MCP_STAT_TX0REQ_BIT             (0x04U) /**< Bit TXB0 TXREQ in READ_STATUS. */
#define MCP_STAT_TX1REQ_BIT             (0x10U) /**< Bit TXB1 TXREQ in READ_STATUS. */
#define MCP_STAT_TX2REQ_BIT             (0x40U) /**< Bit TXB2 TXREQ in READ_STATUS. */

#define MCP_TXP_HIGHEST                 (0x03U) /**< Priorita TX massima per E-Stop. */
#define MCP_TXP_NORMAL                  (0x01U) /**< Priorita TX standard. */
#define MCP_TXB_PRIO_MASK               (0x03U) /**< Maschera bit TXP[1:0] in TXBnCTRL. */

#define MCP_ROVER_STD_MASK              (0x780U) /**< Accetta ID standard 0x000..0x07F. */
#define MCP_STD_ID_MASK                 (0x7FFU) /**< Maschera CAN standard 11 bit. */
#define MCP_FRAME_BUF_LEN               (14U)    /**< 1 byte cmd + 5 byte header + 8 byte payload. */
#define MCP_MODE_POLL_ATTEMPTS          (MCP2515_MODE_TIMEOUT_MS) /**< Tentativi cambio modo al boot. */
#define MCP_MODE_POLL_STEP_MS           (1U)     /**< Attesa per singolo tentativo modo al boot [ms]. */

/**
 * @brief Acquisisce opzionalmente il lock del bus SPI condiviso.
 * @param dev Descrittore MCP2515.
 * @return true se il lock e acquisito (o non configurato), false su errore lock.
 */
static bool mcp_bus_lock(mcp2515_dev_t *dev)
{
    bool locked = false;

    if (dev != NULL) {
        if (dev->ops.spi_lock != NULL) {
            locked = dev->ops.spi_lock(dev->ops.user_ctx);
            if (!locked) {
                dev->diag.spi_err_count++;
            }
        } else {
            locked = true;
        }
    }

    return locked;
}

/**
 * @brief Rilascia opzionalmente il lock del bus SPI condiviso.
 * @param dev Descrittore MCP2515.
 */
static void mcp_bus_unlock(mcp2515_dev_t *dev)
{
    if ((dev != NULL) && (dev->ops.spi_unlock != NULL)) {
        dev->ops.spi_unlock(dev->ops.user_ctx);
    }
}

/**
 * @brief Esegue una transazione SPI assumendo che il chiamante detenga gia il lock SPI.
 * @param dev Descrittore MCP2515.
 * @param tx  Buffer byte da trasmettere.
 * @param rx  Buffer byte ricevuti (puo essere NULL).
 * @param len Lunghezza della transazione in byte.
 * @return true se la transazione e riuscita, false altrimenti.
 */
static bool mcp_xfer_unlocked(mcp2515_dev_t *dev,
                              const uint8_t *tx,
                              uint8_t *rx,
                              uint16_t len)
{
    bool ok = false;

    if ((dev != NULL) && (dev->ops.spi_xfer != NULL) && (tx != NULL) && (len > 0U)) {
        ok = dev->ops.spi_xfer(dev->ops.user_ctx, tx, rx, len);
        if (!ok) {
            dev->diag.spi_err_count++;
        }
    }

    return ok;
}

/**
 * @brief Esegue una transazione SPI atomica proteggendola con spi_lock/spi_unlock se presenti.
 * @param dev Descrittore MCP2515.
 * @param tx  Buffer byte da trasmettere.
 * @param rx  Buffer byte ricevuti (puo essere NULL).
 * @param len Lunghezza della transazione in byte.
 * @return true se la transazione e riuscita, false altrimenti.
 */
static bool mcp_locked_xfer(mcp2515_dev_t *dev,
                            const uint8_t *tx,
                            uint8_t *rx,
                            uint16_t len)
{
    bool ok = false;

    if ((dev != NULL) && (dev->ops.spi_xfer != NULL) && (tx != NULL) && (len > 0U)) {
        if (mcp_bus_lock(dev)) {
            ok = mcp_xfer_unlocked(dev, tx, rx, len);
            mcp_bus_unlock(dev);
        }
    }

    return ok;
}

/**
 * @brief Modifica selettivamente un sottoinsieme di bit assumendo lock SPI gia acquisito.
 * @param dev  Descrittore MCP2515.
 * @param addr Indirizzo registro.
 * @param mask Maschera bit modificabili.
 * @param val  Nuovi valori dei bit abilitati da mask.
 * @return true se la transazione SPI e riuscita, false altrimenti.
 */
static bool mcp_bit_modify_unlocked(mcp2515_dev_t *dev, uint8_t addr, uint8_t mask, uint8_t val)
{
    const uint8_t tx[4] = {MCP_CMD_BITMOD, addr, mask, val};
    return mcp_xfer_unlocked(dev, tx, NULL, 4U);
}

/**
 * @brief Esegue READ_STATUS (0xA0) assumendo lock SPI gia acquisito.
 * @param dev        Descrittore MCP2515.
 * @param out_status Byte di stato restituito dal controller.
 * @return true se la lettura SPI e riuscita, false altrimenti.
 */
static bool mcp_read_status_unlocked(mcp2515_dev_t *dev, uint8_t *out_status)
{
    const uint8_t tx[2] = {MCP_CMD_READ_STATUS, 0x00U};
    uint8_t rx[2] = {0U, 0U};
    bool ok = false;

    if (out_status != NULL) {
        ok = mcp_xfer_unlocked(dev, tx, rx, 2U);
        if (ok) {
            *out_status = rx[1];
        }
    }

    return ok;
}

/**
 * @brief Invia il comando di reset software (0xC0) all'MCP2515.
 * @param dev Descrittore MCP2515.
 * @return true se il comando SPI e riuscito, false altrimenti.
 */
static bool mcp_reset_chip(mcp2515_dev_t *dev)
{
    const uint8_t tx[1] = {MCP_CMD_RESET};
    return mcp_locked_xfer(dev, tx, NULL, 1U);
}

/**
 * @brief Legge un singolo registro MCP2515 tramite istruzione READ (0x03).
 * @param dev     Descrittore MCP2515.
 * @param addr    Indirizzo registro.
 * @param out_val Valore letto dal registro.
 * @return true se la transazione SPI e riuscita, false altrimenti.
 */
static bool mcp_read_reg(mcp2515_dev_t *dev, uint8_t addr, uint8_t *out_val)
{
    const uint8_t tx[3] = {MCP_CMD_READ, addr, 0x00U};
    uint8_t rx[3] = {0U, 0U, 0U};
    bool ok = false;

    if (out_val != NULL) {
        ok = mcp_locked_xfer(dev, tx, rx, 3U);
        if (ok) {
            *out_val = rx[2];
        }
    }

    return ok;
}

/**
 * @brief Scrive un singolo registro MCP2515 tramite istruzione WRITE (0x02).
 * @param dev  Descrittore MCP2515.
 * @param addr Indirizzo registro.
 * @param val  Valore da scrivere.
 * @return true se la transazione SPI e riuscita, false altrimenti.
 */
static bool mcp_write_reg(mcp2515_dev_t *dev, uint8_t addr, uint8_t val)
{
    const uint8_t tx[3] = {MCP_CMD_WRITE, addr, val};
    return mcp_locked_xfer(dev, tx, NULL, 3U);
}

/**
 * @brief Modifica selettivamente un sottoinsieme di bit tramite BIT_MODIFY (0x05).
 * @param dev  Descrittore MCP2515.
 * @param addr Indirizzo registro.
 * @param mask Maschera bit modificabili.
 * @param val  Nuovi valori dei bit abilitati da mask.
 * @return true se la transazione SPI e riuscita, false altrimenti.
 */
static bool mcp_bit_modify(mcp2515_dev_t *dev, uint8_t addr, uint8_t mask, uint8_t val)
{
    const uint8_t tx[4] = {MCP_CMD_BITMOD, addr, mask, val};
    return mcp_locked_xfer(dev, tx, NULL, 4U);
}

/**
 * @brief Scrive una maschera o un filtro standard a 11 bit (4 registri SIDH..EID0).
 * @param dev       Descrittore MCP2515.
 * @param base_addr Indirizzo base (SIDH) della maschera o del filtro.
 * @param std_id    Valore standard a 11 bit.
 * @return true se tutte le scritture SPI sono riuscite, false altrimenti.
 */
static bool mcp_write_std_filter_regs(mcp2515_dev_t *dev, uint8_t base_addr, uint16_t std_id)
{
    uint16_t masked = std_id & (uint16_t)MCP_STD_ID_MASK;
    uint8_t sidh = (uint8_t)(masked >> 3U);
    uint8_t sidl = (uint8_t)((masked & 0x07U) << 5U);
    bool ok = mcp_write_reg(dev, base_addr, sidh);

    if (ok) {
        ok = mcp_write_reg(dev, (uint8_t)(base_addr + 1U), sidl);
    }
    if (ok) {
        ok = mcp_write_reg(dev, (uint8_t)(base_addr + 2U), 0x00U);
    }
    if (ok) {
        ok = mcp_write_reg(dev, (uint8_t)(base_addr + 3U), 0x00U);
    }

    return ok;
}

/**
 * @brief Configura maschere RXM0/RXM1 e filtri RXF0..RXF5 per gli ID rover (0x000..0x07F).
 * @param dev  Descrittore MCP2515 (in Configuration Mode).
 * @param mode Modalita target.
 * @return true se la configurazione filtri/rollover e riuscita, false altrimenti.
 */
static bool mcp_configure_filters(mcp2515_dev_t *dev, mcp2515_mode_t mode)
{
    static const uint8_t s_filter_addrs[6] = {
        MCP_REG_RXF0SIDH,
        MCP_REG_RXF1SIDH,
        MCP_REG_RXF2SIDH,
        MCP_REG_RXF3SIDH,
        MCP_REG_RXF4SIDH,
        MCP_REG_RXF5SIDH
    };
    bool ok = mcp_write_std_filter_regs(dev, MCP_REG_RXM0SIDH, MCP_ROVER_STD_MASK);
    uint8_t i = 0U;

    if (ok) {
        ok = mcp_write_std_filter_regs(dev, MCP_REG_RXM1SIDH, MCP_ROVER_STD_MASK);
    }

    for (i = 0U; i < 6U; i++) {
        if (!ok) {
            break;
        }
        ok = mcp_write_std_filter_regs(dev, s_filter_addrs[i], 0x000U);
    }

    if (ok) {
        uint8_t rxb0_val = (mode == MCP2515_MODE_LOOPBACK)
                               ? MCP_RXB0CTRL_LOOPBACK_ANY
                               : MCP_RXB0CTRL_NORMAL_ROLLOVER;
        uint8_t rxb1_val = (mode == MCP2515_MODE_LOOPBACK)
                               ? MCP_RXB1CTRL_LOOPBACK_ANY
                               : MCP_RXB1CTRL_NORMAL;

        ok = mcp_write_reg(dev, MCP_REG_RXB0CTRL, rxb0_val);
        if (ok) {
            ok = mcp_write_reg(dev, MCP_REG_RXB1CTRL, rxb1_val);
        }
    }

    return ok;
}

/**
 * @brief Restituisce il valore OPMOD in CANCTRL/CANSTAT corrispondente a dev->mode.
 * @param mode Modalita operativa del driver.
 * @return MCP_MODE_LOOPBACK oppure MCP_MODE_NORMAL.
 */
static uint8_t mcp_target_opmod(mcp2515_mode_t mode)
{
    return (mode == MCP2515_MODE_LOOPBACK) ? MCP_MODE_LOOPBACK : MCP_MODE_NORMAL;
}

/**
 * @brief Programma bit timing, filtri, interrupt e richiede il passaggio al modo target (senza delay).
 * @param dev Descrittore MCP2515 gia in Configuration Mode.
 * @return true se tutte le scritture e verifiche in Configuration Mode sono riuscite, false altrimenti.
 */
static bool mcp_program_registers_and_request_mode(mcp2515_dev_t *dev)
{
    bool ok = false;
    uint8_t canstat = 0U;
    uint8_t cnf1 = (dev->osc == MCP2515_OSC_16MHZ) ? MCP_CNF1_16MHZ_500K : MCP_CNF1_8MHZ_500K;
    uint8_t cnf2 = (dev->osc == MCP2515_OSC_16MHZ) ? MCP_CNF2_16MHZ_500K : MCP_CNF2_8MHZ_500K;
    uint8_t cnf3 = (dev->osc == MCP2515_OSC_16MHZ) ? MCP_CNF3_16MHZ_500K : MCP_CNF3_8MHZ_500K;

    if (mcp_read_reg(dev, MCP_REG_CANSTAT, &canstat) &&
        ((canstat & MCP_MODE_MASK) == MCP_MODE_CONFIG)) {
        bool reg_ok = mcp_write_reg(dev, MCP_REG_CNF1, cnf1) &&
                      mcp_write_reg(dev, MCP_REG_CNF2, cnf2) &&
                      mcp_write_reg(dev, MCP_REG_CNF3, cnf3);

        if (reg_ok) {
            uint8_t r_cnf1 = 0U;
            uint8_t r_cnf2 = 0U;
            uint8_t r_cnf3 = 0U;

            reg_ok = mcp_read_reg(dev, MCP_REG_CNF1, &r_cnf1) &&
                     mcp_read_reg(dev, MCP_REG_CNF2, &r_cnf2) &&
                     mcp_read_reg(dev, MCP_REG_CNF3, &r_cnf3) &&
                     (r_cnf1 == cnf1) && (r_cnf2 == cnf2) && (r_cnf3 == cnf3);
        }

        if (reg_ok) {
            reg_ok = mcp_configure_filters(dev, dev->mode);
        }

        if (reg_ok) {
            reg_ok = mcp_write_reg(dev, MCP_REG_CANINTE, MCP_CANINTE_RX_ERR) &&
                     mcp_write_reg(dev, MCP_REG_CANINTF, 0x00U) &&
                     mcp_write_reg(dev, MCP_REG_EFLG, 0x00U);
        }

        if (reg_ok) {
            uint8_t opmod = mcp_target_opmod(dev->mode);
            ok = mcp_bit_modify(dev, MCP_REG_CANCTRL, MCP_MODE_MASK, opmod);
        }
    }

    return ok;
}

/**
 * @brief Attende la conferma di OPMOD in CANSTAT durante l'inizializzazione di boot.
 * @param dev   Descrittore MCP2515.
 * @param opmod Valore OPMOD atteso.
 * @return true se CANSTAT conferma la modalita richiesta entro MCP_MODE_POLL_ATTEMPTS.
 */
static bool mcp_wait_mode_boot(mcp2515_dev_t *dev, uint8_t opmod)
{
    bool ok = false;
    uint32_t attempt = 0U;
    bool spi_ok = true;

    while ((attempt < (uint32_t)MCP_MODE_POLL_ATTEMPTS) && spi_ok && (!ok)) {
        uint8_t canstat = 0U;
        if (!mcp_read_reg(dev, MCP_REG_CANSTAT, &canstat)) {
            spi_ok = false;
        } else if ((canstat & MCP_MODE_MASK) == (opmod & MCP_MODE_MASK)) {
            ok = true;
        } else {
            dev->ops.delay_ms(dev->ops.user_ctx, MCP_MODE_POLL_STEP_MS);
        }
        attempt++;
    }

    return ok;
}

/**
 * @brief Legge un singolo buffer di ricezione (RXB0 o RXB1) decodificando ID standard e payload.
 * @param dev       Descrittore MCP2515.
 * @param read_cmd  MCP_CMD_READ_RXB0 oppure MCP_CMD_READ_RXB1.
 * @param out_frame Frame CAN estratto dal buffer hardware.
 * @return true se la lettura SPI e riuscita, false altrimenti.
 */
static bool mcp_read_rx_buffer(mcp2515_dev_t *dev,
                               uint8_t read_cmd,
                               rover_can_frame_t *out_frame)
{
    bool ok = false;

    if (out_frame != NULL) {
        const uint8_t tx[MCP_FRAME_BUF_LEN] = {
            read_cmd, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U
        };
        uint8_t rx[MCP_FRAME_BUF_LEN] = {
            0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U
        };

        if (mcp_locked_xfer(dev, tx, rx, MCP_FRAME_BUF_LEN)) {
            uint16_t sidh = (uint16_t)rx[1];
            uint16_t sidl = (uint16_t)rx[2];
            uint8_t dlc = (uint8_t)(rx[5] & 0x0FU);
            uint8_t copy_len = (dlc <= (uint8_t)ROVER_CAN_DLC) ? dlc : (uint8_t)ROVER_CAN_DLC;
            uint8_t i = 0U;

            out_frame->id = (uint16_t)((sidh << 3U) | (sidl >> 5U));
            out_frame->dlc = dlc;
            for (i = 0U; i < (uint8_t)ROVER_CAN_DLC; i++) {
                out_frame->data[i] = (i < copy_len) ? rx[6U + i] : 0U;
            }
            ok = true;
        }
    }

    return ok;
}

bool mcp2515_init(mcp2515_dev_t *dev,
                  const mcp2515_ops_t *ops,
                  mcp2515_osc_t osc,
                  mcp2515_mode_t mode)
{
    bool ok = false;

    if ((dev != NULL) && (ops != NULL) &&
        (ops->spi_xfer != NULL) && (ops->delay_ms != NULL)) {
        dev->ops = *ops;
        dev->osc = osc;
        dev->mode = mode;
        dev->initialized = false;
        dev->recover_state = MCP2515_REC_ST_IDLE;
        dev->recover_start_ms = 0U;
        dev->diag.tec = 0U;
        dev->diag.rec = 0U;
        dev->diag.eflg = 0U;
        dev->diag.rx_overflow_count = 0U;
        dev->diag.bus_off_count = 0U;
        dev->diag.spi_err_count = 0U;

        if (mcp_reset_chip(dev)) {
            dev->ops.delay_ms(dev->ops.user_ctx, MCP2515_RESET_SETTLE_MS);
            if (mcp_program_registers_and_request_mode(dev) &&
                mcp_wait_mode_boot(dev, mcp_target_opmod(mode))) {
                dev->initialized = true;
                ok = true;
            }
        }
    }

    return ok;
}

mcp2515_tx_status_t mcp2515_send_frame(mcp2515_dev_t *dev,
                                       const rover_can_frame_t *frame,
                                       bool high_priority)
{
    mcp2515_tx_status_t status = MCP2515_TX_ERR_NULL;

    if ((dev != NULL) && dev->initialized && (frame != NULL)) {
        if (frame->dlc > (uint8_t)ROVER_CAN_DLC) {
            status = MCP2515_TX_ERR_LEN;
        } else if (!mcp_bus_lock(dev)) {
            status = MCP2515_TX_ERR_SPI;
        } else {
            uint8_t hw_status = 0U;

            if (!mcp_read_status_unlocked(dev, &hw_status)) {
                status = MCP2515_TX_ERR_SPI;
            } else {
                uint8_t ctrl_reg = 0U;
                uint8_t load_cmd = 0U;
                uint8_t rts_cmd = 0U;
                bool slot_found = true;

                if ((hw_status & MCP_STAT_TX0REQ_BIT) == 0U) {
                    ctrl_reg = MCP_REG_TXB0CTRL;
                    load_cmd = MCP_CMD_LOAD_TXB0;
                    rts_cmd = MCP_CMD_RTS_TXB0;
                } else if ((hw_status & MCP_STAT_TX1REQ_BIT) == 0U) {
                    ctrl_reg = MCP_REG_TXB1CTRL;
                    load_cmd = MCP_CMD_LOAD_TXB1;
                    rts_cmd = MCP_CMD_RTS_TXB1;
                } else if ((hw_status & MCP_STAT_TX2REQ_BIT) == 0U) {
                    ctrl_reg = MCP_REG_TXB2CTRL;
                    load_cmd = MCP_CMD_LOAD_TXB2;
                    rts_cmd = MCP_CMD_RTS_TXB2;
                } else {
                    slot_found = false;
                }

                if (!slot_found) {
                    status = MCP2515_TX_ERR_BUSY;
                } else {
                    uint8_t tx_prio = high_priority ? MCP_TXP_HIGHEST : MCP_TXP_NORMAL;
                    uint8_t tx_buf[MCP_FRAME_BUF_LEN] = {
                        load_cmd, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U
                    };
                    const uint8_t rts_buf[1] = {rts_cmd};
                    uint16_t masked_id = frame->id & (uint16_t)MCP_STD_ID_MASK;
                    uint8_t i = 0U;

                    tx_buf[1] = (uint8_t)(masked_id >> 3U);
                    tx_buf[2] = (uint8_t)((masked_id & 0x07U) << 5U);
                    tx_buf[3] = 0x00U;
                    tx_buf[4] = 0x00U;
                    tx_buf[5] = frame->dlc & 0x0FU;
                    for (i = 0U; i < frame->dlc; i++) {
                        tx_buf[6U + i] = frame->data[i];
                    }

                    if (mcp_bit_modify_unlocked(dev, ctrl_reg, MCP_TXB_PRIO_MASK, tx_prio) &&
                        mcp_xfer_unlocked(dev, tx_buf, NULL, MCP_FRAME_BUF_LEN) &&
                        mcp_xfer_unlocked(dev, rts_buf, NULL, 1U)) {
                        status = MCP2515_TX_OK;
                    } else {
                        status = MCP2515_TX_ERR_SPI;
                    }
                }
            }

            mcp_bus_unlock(dev);
        }
    }

    return status;
}

bool mcp2515_read_rx_batch(mcp2515_dev_t *dev,
                           rover_can_frame_t *out_frames,
                           uint8_t max_frames,
                           uint8_t *out_count)
{
    bool ok = false;

    if (out_count != NULL) {
        *out_count = 0U;
    }

    if ((dev != NULL) && dev->initialized && (out_frames != NULL) &&
        (out_count != NULL) && (max_frames > 0U)) {
        uint8_t intf = 0U;
        if (mcp_read_reg(dev, MCP_REG_CANINTF, &intf)) {
            uint8_t count = 0U;
            bool xfer_ok = true;

            if ((intf & MCP_CANINTF_RX0IF) != 0U) {
                if (mcp_read_rx_buffer(dev, MCP_CMD_READ_RXB0, &out_frames[count])) {
                    count++;
                } else {
                    xfer_ok = false;
                }
            }

            if (xfer_ok && ((intf & MCP_CANINTF_RX1IF) != 0U) && (count < max_frames)) {
                if (mcp_read_rx_buffer(dev, MCP_CMD_READ_RXB1, &out_frames[count])) {
                    count++;
                } else {
                    xfer_ok = false;
                }
            }

            *out_count = count;
            ok = xfer_ok;
        }
    }

    return ok;
}

bool mcp2515_poll_errors(mcp2515_dev_t *dev, bool *out_bus_off)
{
    bool ok = false;

    if (out_bus_off != NULL) {
        *out_bus_off = false;
    }

    if ((dev != NULL) && dev->initialized) {
        uint8_t eflg = 0U;
        uint8_t tec = 0U;
        uint8_t rec = 0U;
        uint8_t intf = 0U;

        if (mcp_read_reg(dev, MCP_REG_EFLG, &eflg) &&
            mcp_read_reg(dev, MCP_REG_TEC, &tec) &&
            mcp_read_reg(dev, MCP_REG_REC, &rec) &&
            mcp_read_reg(dev, MCP_REG_CANINTF, &intf)) {
            bool clear_ok = true;

            dev->diag.eflg = eflg;
            dev->diag.tec = tec;
            dev->diag.rec = rec;

            if ((eflg & MCP_EFLG_OVR_MASK) != 0U) {
                dev->diag.rx_overflow_count++;
                clear_ok = mcp_bit_modify(dev, MCP_REG_EFLG, MCP_EFLG_OVR_MASK, 0x00U);
            }

            if (clear_ok && ((intf & MCP_CANINTF_ERRIF) != 0U)) {
                clear_ok = mcp_bit_modify(dev, MCP_REG_CANINTF, MCP_CANINTF_ERRIF, 0x00U);
            }

            if ((eflg & MCP_EFLG_TXBO_BIT) != 0U) {
                dev->diag.bus_off_count++;
                if (out_bus_off != NULL) {
                    *out_bus_off = true;
                }
            }

            ok = clear_ok;
        }
    }

    return ok;
}

mcp2515_recover_status_t mcp2515_recover_start(mcp2515_dev_t *dev, uint32_t now_ms)
{
    mcp2515_recover_status_t st = MCP2515_RECOVER_FAILED;

    if ((dev != NULL) && (dev->ops.spi_xfer != NULL)) {
        dev->initialized = false;
        dev->recover_state = MCP2515_REC_ST_IDLE;
        if (mcp_reset_chip(dev)) {
            dev->recover_start_ms = now_ms;
            dev->recover_state = MCP2515_REC_ST_WAIT_RESET;
            st = MCP2515_RECOVER_IN_PROGRESS;
        }
    }

    return st;
}

mcp2515_recover_status_t mcp2515_recover_step(mcp2515_dev_t *dev, uint32_t now_ms)
{
    mcp2515_recover_status_t st = MCP2515_RECOVER_FAILED;

    if ((dev != NULL) && (dev->ops.spi_xfer != NULL)) {
        switch (dev->recover_state) {
            case MCP2515_REC_ST_IDLE:
                st = MCP2515_RECOVER_IDLE;
                break;

            case MCP2515_REC_ST_WAIT_RESET: {
                uint32_t elapsed_ms = (uint32_t)(now_ms - dev->recover_start_ms);
                if (elapsed_ms < (uint32_t)MCP2515_RESET_SETTLE_MS) {
                    st = MCP2515_RECOVER_IN_PROGRESS;
                } else if (!mcp_program_registers_and_request_mode(dev)) {
                    dev->recover_state = MCP2515_REC_ST_IDLE;
                    st = MCP2515_RECOVER_FAILED;
                } else {
                    uint8_t canstat = 0U;
                    uint8_t target = mcp_target_opmod(dev->mode);

                    if (mcp_read_reg(dev, MCP_REG_CANSTAT, &canstat) &&
                        ((canstat & MCP_MODE_MASK) == (target & MCP_MODE_MASK))) {
                        dev->initialized = true;
                        dev->recover_state = MCP2515_REC_ST_IDLE;
                        st = MCP2515_RECOVER_DONE;
                    } else {
                        dev->recover_start_ms = now_ms;
                        dev->recover_state = MCP2515_REC_ST_WAIT_MODE;
                        st = MCP2515_RECOVER_IN_PROGRESS;
                    }
                }
                break;
            }

            case MCP2515_REC_ST_WAIT_MODE: {
                uint8_t canstat = 0U;
                uint8_t target = mcp_target_opmod(dev->mode);
                uint32_t elapsed_ms = (uint32_t)(now_ms - dev->recover_start_ms);

                if (!mcp_read_reg(dev, MCP_REG_CANSTAT, &canstat)) {
                    dev->recover_state = MCP2515_REC_ST_IDLE;
                    st = MCP2515_RECOVER_FAILED;
                } else if ((canstat & MCP_MODE_MASK) == (target & MCP_MODE_MASK)) {
                    dev->initialized = true;
                    dev->recover_state = MCP2515_REC_ST_IDLE;
                    st = MCP2515_RECOVER_DONE;
                } else if (elapsed_ms >= (uint32_t)MCP2515_MODE_TIMEOUT_MS) {
                    dev->recover_state = MCP2515_REC_ST_IDLE;
                    st = MCP2515_RECOVER_FAILED;
                } else {
                    st = MCP2515_RECOVER_IN_PROGRESS;
                }
                break;
            }

            default:
                dev->recover_state = MCP2515_REC_ST_IDLE;
                st = MCP2515_RECOVER_FAILED;
                break;
        }
    }

    return st;
}

void mcp2515_get_diag(const mcp2515_dev_t *dev, mcp2515_diag_t *out_diag)
{
    if ((dev != NULL) && (out_diag != NULL)) {
        *out_diag = dev->diag;
    }
}
