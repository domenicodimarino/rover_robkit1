/**
 * @file    h7_can_link.h
 * @author  Domenico Di Marino (P4 - ESP32 e Bus CAN)
 * @brief   Logica pura di filtro ID, pacing TX 4 ms, validazione seq/CRC e heartbeat CAN per STM32H7.
 *
 * Modulo privo di dipendenze HAL/RTOS per unit test su host PC e verifica statica MISRA-C:2012.
 * Allineato a firmware/common/rover.dbc e rover_params.h.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef H7_CAN_LINK_H
#define H7_CAN_LINK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "rover_msg.h"
#include "rover_params.h"

/* Identificativi CAN standard a 11 bit allineati a firmware/common/rover.dbc */
#define H7_CAN_ID_ESTOP_H7              (0x10U) /**< Stop emergenza emesso da H7. */
#define H7_CAN_ID_ESTOP_G4              (0x11U) /**< Stop emergenza emesso da G4. */
#define H7_CAN_ID_ESTOP_ESP32           (0x12U) /**< Stop emergenza emesso da ESP32. */
#define H7_CAN_ID_ISOLATE_H7            (0x18U) /**< Richiesta isolamento emessa da H7. */
#define H7_CAN_ID_ISOLATE_G4            (0x19U) /**< Richiesta isolamento emessa da G4. */
#define H7_CAN_ID_CMD_H7                (0x20U) /**< Comando guida da H7. */
#define H7_CAN_ID_CMD_G4                (0x21U) /**< Comando guida da G4. */
#define H7_CAN_ID_H7_TOF_DIST           (0x30U) /**< Distanze ToF 3 zone da H7. */
#define H7_CAN_ID_H7_ATTITUDE_TOF       (0x31U) /**< Assetto IMU e flag ToF da H7. */
#define H7_CAN_ID_H7_HEADING_IMU        (0x32U) /**< Heading e gyro da H7. */
#define H7_CAN_ID_H7_HEALTH             (0x33U) /**< Batteria e diagnostica da H7. */
#define H7_CAN_ID_G4_SONAR_DIST         (0x38U) /**< Distanze 3 sonar da G4. */
#define H7_CAN_ID_G4_SONAR_TEMP         (0x39U) /**< Stato ostacoli e temperatura da G4. */
#define H7_CAN_ID_JOYSTICK              (0x3AU) /**< Comandi joystick/gamepad (0x3A). */
#define H7_CAN_ID_G4_HEALTH             (0x3BU) /**< Batteria e diagnostica da G4. */
#define H7_CAN_ID_G0_WHEEL_STATE        (0x40U) /**< Velocita ruote e stato G0. */
#define H7_CAN_ID_G0_IMU_DIAG           (0x41U) /**< Diagnostica IMU/rail 6V G0. */
#define H7_CAN_ID_G0_ODOMETRY           (0x50U) /**< Odometria Midpoint G0. */
#define H7_CAN_ID_ESP32_STATUS          (0x58U) /**< Stato arbitro ESP32. */

/** @brief Numero massimo di ID CAN gestiti dal link STM32H7. */
#define H7_CAN_MAX_CHANNELS             (19U)

/** @brief Intervallo minimo di pacing TX sul bus CAN per proteggere RXB0/RXB1 di H7 [ms]. */
#define H7_CAN_PACING_MS                (ROVER_CAN_PACING_MS)

/** @brief Modalita operativa del link CAN STM32H7. */
typedef enum {
    H7_CAN_MODE_NORMAL   = 0, /**< Modalita nominale sul bus CAN a 500 kbit/s. */
    H7_CAN_MODE_LOOPBACK = 1  /**< Modalita loopback interno: tutti i 19 ID ammessi. */
} h7_can_mode_t;

/** @brief Esito della preparazione/invio di un frame CAN lato STM32H7. */
typedef enum {
    H7_CAN_TX_OK          = 0, /**< Frame autorizzato o accodato con successo su MCP2515. */
    H7_CAN_TX_PACING_WAIT = 1, /**< Trasmissione rinviata per rispettare il pacing minimo di 4 ms. */
    H7_CAN_TX_ERR_NULL    = 2, /**< Puntatore nullo in ingresso. */
    H7_CAN_TX_ERR_LEN     = 3, /**< Lunghezza DLC diversa da ROVER_CAN_DLC (8 byte). */
    H7_CAN_TX_ERR_ID      = 4, /**< Identificativo CAN non ammesso in trasmissione. */
    H7_CAN_TX_ERR_HW_BUSY = 5  /**< Buffer TX MCP2515 occupati, errore SPI o driver non pronto. */
} h7_can_tx_status_t;

/** @brief Esito della validazione di un frame CAN ricevuto lato STM32H7. */
typedef enum {
    H7_CAN_RX_OK          = 0, /**< Frame valido (DLC, ID, CRC-8 e seq OK). */
    H7_CAN_RX_ERR_NULL    = 1, /**< Puntatore nullo in ingresso. */
    H7_CAN_RX_ERR_LEN     = 2, /**< Lunghezza DLC diversa da ROVER_CAN_DLC (8 byte). */
    H7_CAN_RX_ERR_ID      = 3, /**< Identificativo CAN sconosciuto o non destinato a H7. */
    H7_CAN_RX_ERR_CRC     = 4, /**< Verifica CRC-8 (Byte 7) fallita. */
    H7_CAN_RX_ERR_SEQ_DUP = 5, /**< Sequence counter duplicato rispetto all'ultimo frame valido. */
    H7_CAN_RX_ERR_SEQ_OLD = 6  /**< Sequence counter vecchio o fuori ordine. */
} h7_can_rx_status_t;

/** @brief Statistiche diagnostiche e heartbeat del collegamento CAN STM32H7. */
typedef struct {
    uint32_t tx_frames;          /**< Numero totale di frame trasmessi con successo. */
    uint32_t tx_pacing_deferred; /**< Numero di richieste TX rinviate per pacing 4 ms. */
    uint32_t tx_err_invalid;     /**< Richieste TX scartate (NULL, DLC != 8 o ID non ammesso). */
    uint32_t tx_hw_busy;         /**< Richieste TX fallite per buffer TX occupati o errore SPI. */
    uint32_t rx_frames_ok;       /**< Frame RX validati (CRC-8 e seq OK). */
    uint32_t rx_err_len;         /**< Frame RX scartati per DLC != 8. */
    uint32_t rx_err_id;          /**< Frame RX scartati per ID sconosciuto o non destinato a H7. */
    uint32_t rx_err_crc;         /**< Frame RX scartati per errore CRC-8. */
    uint32_t rx_err_seq_dup;     /**< Frame RX scartati per sequence counter duplicato. */
    uint32_t rx_err_seq_old;     /**< Frame RX scartati per sequence counter vecchio. */
    uint32_t rx_queue_dropped;   /**< Overflow RX0OVR/RX1OVR rilevati su MCP2515. */
    uint32_t bus_off_count;      /**< Eventi Bus-Off rilevati su MCP2515. */
    uint32_t last_g4_rx_ms;      /**< Timestamp ultimo frame valido ricevuto da G4 [ms]. */
    uint32_t last_esp32_rx_ms;   /**< Timestamp ultimo frame valido ricevuto da ESP32 [ms]. */
    bool     has_g4_rx;          /**< True dopo il primo frame valido ricevuto da G4. */
    bool     has_esp32_rx;       /**< True dopo il primo frame valido ricevuto da ESP32. */
} h7_can_stats_t;

/** @brief Contesto puro (senza dipendenze HAL/SPI) del collegamento CAN STM32H7. */
typedef struct {
    h7_can_mode_t  mode;                           /**< Modalita corrente (NORMAL o LOOPBACK). */
    rover_seq_rx_t seq_rx[H7_CAN_MAX_CHANNELS];    /**< Contatori seq RX indipendenti per ID. */
    uint8_t        tx_seq[H7_CAN_MAX_CHANNELS];    /**< Contatori seq TX indipendenti per ID. */
    uint32_t       last_tx_ms;                     /**< Timestamp ultima TX committata [ms]. */
    bool           has_tx;                         /**< True dopo almeno una TX committata. */
    h7_can_stats_t stats;                          /**< Contatori diagnostici ed heartbeat. */
} h7_can_link_t;

/**
 * @brief Inizializza il contesto del link CAN H7, i contatori seq e le statistiche.
 * @param ctx  Puntatore al contesto da inizializzare.
 * @param mode Modalita operativa (H7_CAN_MODE_NORMAL o H7_CAN_MODE_LOOPBACK).
 */
void h7_can_link_init(h7_can_link_t *ctx, h7_can_mode_t mode);

/**
 * @brief Verifica se un ID CAN e autorizzato alla trasmissione dalla board H7.
 * @param mode     Modalita operativa corrente.
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return true se l'ID e ammesso in TX, false altrimenti.
 */
bool h7_can_link_is_tx_allowed(h7_can_mode_t mode, uint16_t frame_id);

/**
 * @brief Verifica se un ID CAN e atteso in ricezione dalla board H7.
 * @param mode     Modalita operativa corrente.
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return true se l'ID e atteso in RX, false altrimenti.
 */
bool h7_can_link_is_rx_allowed(h7_can_mode_t mode, uint16_t frame_id);

/**
 * @brief Verifica se un frame CAN ha priorita di emergenza con bypass del pacing 4 ms.
 * @param mode     Modalita operativa corrente.
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return true se il frame salta il vincolo di pacing 4 ms, false altrimenti.
 */
bool h7_can_link_is_priority_bypass(h7_can_mode_t mode, uint16_t frame_id);

/**
 * @brief Verifica se un identificativo corrisponde a uno dei frame ESTOP (0x10..0x12).
 * @param frame_id Identificativo CAN standard a 11 bit.
 * @return true se ESTOP_H7, ESTOP_G4 o ESTOP_ESP32; false altrimenti.
 */
bool h7_can_link_is_estop_id(uint16_t frame_id);

/**
 * @brief Verifica se un frame TX rispetta lunghezza, ID autorizzato e pacing 4 ms.
 * @param ctx    Puntatore al contesto del link CAN.
 * @param frame  Puntatore al frame CAN sorgente.
 * @param now_ms Timestamp corrente in millisecondi.
 * @return H7_CAN_TX_OK se autorizzato all'invio immediato, altrimenti attesa o errore.
 */
h7_can_tx_status_t h7_can_link_prepare_tx(h7_can_link_t *ctx,
                                          const rover_can_frame_t *frame,
                                          uint32_t now_ms);

/**
 * @brief Popola seq (Byte 6) e CRC-8 (Byte 7) di un frame TX H7 in base al proprio ID.
 * @param ctx   Puntatore al contesto del link CAN.
 * @param frame Puntatore al frame CAN con payload Byte 0..5 gia popolato e dlc = 8.
 * @return true se seq e CRC-8 sono stati scritti, false se input o ID non validi.
 */
bool h7_can_link_stamp_tx(h7_can_link_t *ctx, rover_can_frame_t *frame);

/**
 * @brief Registra una trasmissione accettata dal controller MCP2515 aggiornando il pacing.
 * @param ctx    Puntatore al contesto del link CAN.
 * @param now_ms Timestamp corrente in millisecondi.
 */
void h7_can_link_record_tx(h7_can_link_t *ctx, uint32_t now_ms);

/**
 * @brief Valida un frame CAN ricevuto (DLC, ID atteso, CRC-8, seq) e aggiorna heartbeat.
 * @param ctx    Puntatore al contesto del link CAN.
 * @param frame  Puntatore al frame CAN ricevuto.
 * @param now_ms Timestamp corrente in millisecondi.
 * @return Esito dettagliato della validazione RX.
 */
h7_can_rx_status_t h7_can_link_process_rx(h7_can_link_t *ctx,
                                          const rover_can_frame_t *frame,
                                          uint32_t now_ms);

/**
 * @brief Verifica se G4 o ESP32 risultano attivi entro il timeout di heartbeat specificato.
 * @param ctx        Puntatore al contesto del link CAN.
 * @param board      Identificativo board da controllare (ROVER_BOARD_G4 o ROVER_BOARD_ESP32).
 * @param now_ms     Timestamp corrente in millisecondi.
 * @param timeout_ms Finestra massima dall'ultimo frame valido [ms].
 * @return true se ricevuto un frame valido dalla board entro timeout_ms, false altrimenti.
 */
bool h7_can_link_is_board_alive(const h7_can_link_t *ctx,
                                rover_board_id_t board,
                                uint32_t now_ms,
                                uint32_t timeout_ms);

/**
 * @brief Copia in sicurezza le statistiche correnti del link CAN H7.
 * @param ctx       Puntatore al contesto del link CAN.
 * @param out_stats Puntatore alla struttura di destinazione.
 */
void h7_can_link_get_stats(const h7_can_link_t *ctx, h7_can_stats_t *out_stats);

/**
 * @brief Azzera statistiche, heartbeat e stato pacing preservando la modalita corrente.
 * @param ctx Puntatore al contesto del link CAN.
 */
void h7_can_link_reset_stats(h7_can_link_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* H7_CAN_LINK_H */
