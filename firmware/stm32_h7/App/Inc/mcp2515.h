/**
 * @file    mcp2515.h
 * @author  Domenico Di Marino (P4 - ESP32 e Bus CAN)
 * @brief   Driver puro C per controller CAN MCP2515 su SPI (8 MHz e 16 MHz @ 500 kbit/s).
 *
 * Strato hardware neutro progettato per l'uso condiviso su SPI5 di STM32H725 insieme alla
 * microSD tramite callback opzionali di lock/unlock:
 *   - mcp2515_send_frame() mantiene il lock SPI atomico sull'intera sequenza
 *     READ_STATUS -> selezione TXBn -> priorita -> LOAD_TXBn -> RTS (21 byte SPI, < 0,3 ms);
 *   - cascata hardware RXB0 -> RXB1 (BUKT=1) con svuotamento ordinato in mcp2515_read_rx_batch();
 *   - recovery non bloccante da Bus-Off tramite macchina a stati (mcp2515_recover_start() /
 *     mcp2515_recover_step(), zero HAL_Delay nei task real-time), in aggiunta all'auto-recovery
 *     ISO 11898-1 gestito dall'hardware MCP2515.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef MCP2515_H
#define MCP2515_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "rover_msg.h"
#include "rover_params.h"

/** @brief Numero massimo di frame estraibili da una singola lettura RXB0 + RXB1. */
#define MCP2515_MAX_RX_BATCH            (2U)

/** @brief Attesa minima di stabilizzazione oscillatore dopo comando RESET 0xC0 [ms]. */
#define MCP2515_RESET_SETTLE_MS         (2U)

/** @brief Timeout massimo per la conferma cambio modo OPMOD in CANSTAT [ms]. */
#define MCP2515_MODE_TIMEOUT_MS         (25U)

/** @brief Frequenza del quarzo montato sul modulo HW-184 / MCP2515. */
typedef enum {
    MCP2515_OSC_8MHZ  = 0, /**< Quarzo 8 MHz (HW-184 verificato a 500 kbit/s). */
    MCP2515_OSC_16MHZ = 1  /**< Quarzo 16 MHz a 500 kbit/s. */
} mcp2515_osc_t;

/** @brief Modalita operativa configurata sul controller MCP2515. */
typedef enum {
    MCP2515_MODE_NORMAL   = 0, /**< Modalita normale su bus CAN con filtro rover (0x000..0x07F). */
    MCP2515_MODE_LOOPBACK = 1  /**< Modalita loopback interno per autotest SPI/controller. */
} mcp2515_mode_t;

/** @brief Esito della richiesta di accodamento TX su MCP2515. */
typedef enum {
    MCP2515_TX_OK       = 0, /**< Frame caricato su TXBn e RTS inviato con successo. */
    MCP2515_TX_ERR_NULL = 1, /**< Puntatore nullo o driver non inizializzato. */
    MCP2515_TX_ERR_LEN  = 2, /**< Lunghezza DLC non valida (> ROVER_CAN_DLC). */
    MCP2515_TX_ERR_BUSY = 3, /**< Tutti e tre i buffer TXB0..TXB2 occupati. */
    MCP2515_TX_ERR_SPI  = 4  /**< Errore di transazione SPI o acquisizione lock. */
} mcp2515_tx_status_t;

/** @brief Stato interno della macchina a stati di recovery non bloccante MCP2515. */
typedef enum {
    MCP2515_REC_ST_IDLE       = 0, /**< Nessun recovery in corso. */
    MCP2515_REC_ST_WAIT_RESET = 1, /**< Reset 0xC0 inviato: attesa MCP2515_RESET_SETTLE_MS. */
    MCP2515_REC_ST_WAIT_MODE  = 2  /**< Registri riconfigurati: attesa conferma OPMOD in CANSTAT. */
} mcp2515_recover_state_t;

/** @brief Esito di una chiamata a mcp2515_recover_start() o mcp2515_recover_step(). */
typedef enum {
    MCP2515_RECOVER_IDLE        = 0, /**< Nessun recovery attivo. */
    MCP2515_RECOVER_IN_PROGRESS = 1, /**< Recovery in corso, richiamare mcp2515_recover_step(). */
    MCP2515_RECOVER_DONE        = 2, /**< Recovery completato e controller nuovamente operativo. */
    MCP2515_RECOVER_FAILED      = 3  /**< Recovery fallito per errore SPI, parametri o timeout. */
} mcp2515_recover_status_t;

/** @brief Interfaccia di trasporto SPI/tempo astratta per porting su HAL o mock host. */
typedef struct {
    /** @brief Esegue una transazione SPI full-duplex completa (CS basso -> xfer -> CS alto). */
    bool (*spi_xfer)(void *ctx, const uint8_t *tx, uint8_t *rx, uint16_t len);
    /** @brief Attesa in millisecondi usata esclusivamente al boot dentro mcp2515_init(). */
    void (*delay_ms)(void *ctx, uint32_t ms);
    /** @brief Acquisisce opzionalmente il mutex del bus SPI condiviso (puo essere NULL). */
    bool (*spi_lock)(void *ctx);
    /** @brief Rilascia opzionalmente il mutex del bus SPI condiviso (puo essere NULL). */
    void (*spi_unlock)(void *ctx);
    void *user_ctx; /**< Contesto utente inoltrato a tutte le callback. */
} mcp2515_ops_t;

/** @brief Diagnostica hardware letta dai registri interni dell'MCP2515. */
typedef struct {
    uint8_t  tec;               /**< Transmit Error Counter hardware (reg 0x1C). */
    uint8_t  rec;               /**< Receive Error Counter hardware (reg 0x1D). */
    uint8_t  eflg;              /**< Ultimo valore letto da EFLG (reg 0x2D). */
    uint32_t rx_overflow_count; /**< Overflow RX0OVR/RX1OVR rilevati e azzerati. */
    uint32_t bus_off_count;     /**< Eventi TXBO (Bus-Off) rilevati. */
    uint32_t spi_err_count;     /**< Transazioni SPI o acquisizioni lock fallite. */
} mcp2515_diag_t;

/** @brief Descrittore di istanza del controller CAN MCP2515. */
typedef struct {
    mcp2515_ops_t           ops;              /**< Callback di trasporto SPI e sincronizzazione. */
    mcp2515_osc_t           osc;              /**< Quarzo configurato (8 MHz o 16 MHz). */
    mcp2515_mode_t          mode;             /**< Modalita operativa corrente. */
    bool                    initialized;      /**< True dopo inizializzazione hardware riuscita. */
    mcp2515_recover_state_t recover_state;    /**< Stato FSM recovery non bloccante. */
    uint32_t                recover_start_ms; /**< Timestamp inizio fase recovery corrente [ms]. */
    mcp2515_diag_t          diag;             /**< Contatori diagnostici cumulativi. */
} mcp2515_dev_t;

/**
 * @brief Resetta, verifica e configura l'MCP2515 a 500 kbit/s al boot (prima dello scheduler).
 * @param dev  Puntatore al descrittore MCP2515.
 * @param ops  Tabella callback SPI/delay/lock (delay_ms usata solo in questa init di boot).
 * @param osc  Frequenza quarzo reale del modulo (MCP2515_OSC_8MHZ o MCP2515_OSC_16MHZ).
 * @param mode Modalita target (MCP2515_MODE_NORMAL o MCP2515_MODE_LOOPBACK).
 * @return true se il chip risponde correttamente e passa nel modo richiesto, false altrimenti.
 */
bool mcp2515_init(mcp2515_dev_t *dev,
                  const mcp2515_ops_t *ops,
                  mcp2515_osc_t osc,
                  mcp2515_mode_t mode);

/**
 * @brief Carica e trasmette atomicamente un frame CAN standard sul primo buffer TXB0..TXB2 libero.
 *
 * Il lock SPI (ops.spi_lock / ops.spi_unlock) viene mantenuto sull'intera sequenza
 * READ_STATUS -> scelta buffer -> priorita -> LOAD_TXBn -> RTS (21 byte totali su SPI),
 * prevenendo race condition tra chiamanti concorrenti sullo stesso buffer di trasmissione.
 *
 * @param dev           Puntatore al descrittore MCP2515.
 * @param frame         Frame CAN standard (dlc <= ROVER_CAN_DLC).
 * @param high_priority True per priorita TX massima (es. E-Stop 0x10), false per normale.
 * @return Esito accodamento hardware TX.
 */
mcp2515_tx_status_t mcp2515_send_frame(mcp2515_dev_t *dev,
                                       const rover_can_frame_t *frame,
                                       bool high_priority);

/**
 * @brief Legge i buffer RXB0 e/o RXB1 attivi in CANINTF in un'unica passata ordinata.
 * @param dev        Puntatore al descrittore MCP2515.
 * @param out_frames Array destinazione (capienza almeno max_frames).
 * @param max_frames Numero massimo di frame estraibili (tipicamente MCP2515_MAX_RX_BATCH).
 * @param out_count  Numero effettivo di frame estratti (0..max_frames).
 * @return true se la lettura SPI e andata a buon fine, false su errore SPI/parametri.
 */
bool mcp2515_read_rx_batch(mcp2515_dev_t *dev,
                           rover_can_frame_t *out_frames,
                           uint8_t max_frames,
                           uint8_t *out_count);

/**
 * @brief Legge TEC/REC/EFLG, azzera eventuali flag di overflow/ERRIF e segnala Bus-Off.
 * @param dev         Puntatore al descrittore MCP2515.
 * @param out_bus_off Puntatore opzionale impostato a true se TXBO (0x20) e attivo in EFLG.
 * @return true se lo stato errori e stato letto correttamente via SPI, false su errore.
 */
bool mcp2515_poll_errors(mcp2515_dev_t *dev, bool *out_bus_off);

/**
 * @brief Avvia il recovery non bloccante dell'MCP2515 (invia RESET 0xC0 senza alcun delay).
 * @param dev    Puntatore al descrittore MCP2515.
 * @param now_ms Timestamp corrente in millisecondi.
 * @return MCP2515_RECOVER_IN_PROGRESS se il reset e stato avviato, MCP2515_RECOVER_FAILED altrimenti.
 */
mcp2515_recover_status_t mcp2515_recover_start(mcp2515_dev_t *dev, uint32_t now_ms);

/**
 * @brief Avanza di uno step la macchina a stati di recovery non bloccante (zero delay bloccanti).
 *
 * Da richiamare periodicamente (es. nel task CAN a 20 ms o a 2..5 ms) finche restituisce
 * MCP2515_RECOVER_DONE oppure MCP2515_RECOVER_FAILED. Non invoca mai ops.delay_ms().
 *
 * @param dev    Puntatore al descrittore MCP2515.
 * @param now_ms Timestamp corrente in millisecondi.
 * @return Stato corrente del recovery non bloccante.
 */
mcp2515_recover_status_t mcp2515_recover_step(mcp2515_dev_t *dev, uint32_t now_ms);

/**
 * @brief Copia in sicurezza l'istantanea diagnostica del controller MCP2515.
 * @param dev      Puntatore al descrittore MCP2515.
 * @param out_diag Puntatore alla struttura diagnostica di destinazione.
 */
void mcp2515_get_diag(const mcp2515_dev_t *dev, mcp2515_diag_t *out_diag);

#ifdef __cplusplus
}
#endif

#endif /* MCP2515_H */
