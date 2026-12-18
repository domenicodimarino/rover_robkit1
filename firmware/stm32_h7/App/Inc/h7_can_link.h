/**
 * @file    h7_can_link.h
 * @author  Edmondo (P1 - STM32H7)
 * @brief   Protocollo CAN della H7: dai messaggi del bus agli ingressi del modello e viceversa.
 *
 * Logica pura, senza HAL, FreeRTOS o MCP2515: si prova su PC.
 *
 * Uso previsto:
 *   - a ogni messaggio letto dal controller CAN: h7_can_link_on_rx();
 *   - ogni 20 ms: h7_can_link_get_inputs() -> passo del modello -> h7_can_link_set_outputs();
 *   - ogni ms circa: h7_can_link_tx_peek() -> invio -> h7_can_link_tx_commit() se accettato.
 *
 * Il contesto non e' protetto: tutte le chiamate devono venire da un solo task, oppure
 * stare sotto lo stesso mutex. Nessuna funzione va chiamata da interrupt.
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

/** @brief Numero di messaggi che la H7 ascolta. */
#define H7_CAN_RX_COUNT                 (12U)

/** @brief Messaggi periodici inviati a ogni ciclo da 20 ms (0x20, 0x30..0x33). */
#define H7_CAN_TX_PERIODIC_COUNT        (5U)

/** @brief Contatori di sequenza TX: i 5 periodici, piu' ESTOP_H7 e ISOLATE_H7. */
#define H7_CAN_TX_COUNT                 (7U)

/** @brief Distanza minima tra due messaggi periodici [ms]: 4 ms meno 1 di tolleranza sul tick. */
#define H7_CAN_TX_GAP_MIN_MS            (ROVER_CAN_PACING_MS - 1U)

/** @brief Ripetizione di ESTOP_H7 e ISOLATE_H7 [ms]. */
#define H7_CAN_EVENT_REPEAT_MS          (50U)

/** @brief Numero di invii di ISOLATE_H7 quando la G4 e' persa. */
#define H7_CAN_ISOLATE_REPEATS          (3U)

/** @brief Attesa massima del primo 0x40 dopo l'accensione [ms]. */
#define H7_CAN_G0_STARTUP_MS            (2000U)

/** @brief Silenzio oltre il quale un messaggio puo' ripartire da una sequenza qualsiasi [ms]. */
#define H7_CAN_SEQ_RESYNC_MS            (500U)

/** @brief Temperatura usata finche' non arriva il primo 0x39 [gradi C]. */
#define H7_CAN_TEMP_DEFAULT_C           (25.0F)

/* Bit di H7_ATTITUDE_TOF.tof_flags (0x31), come li produce il modello T24
 * (rover_tof_params.m) e li legge il supervisore G4. */
#define H7_TOF_FLAG_OK                  ((uint8_t)(1U << 0U)) /**< ToF funzionante. */
#define H7_TOF_FLAG_OBS_LEFT            ((uint8_t)(1U << 1U)) /**< Ostacolo vicino a sinistra. */
#define H7_TOF_FLAG_OBS_RIGHT           ((uint8_t)(1U << 2U)) /**< Ostacolo vicino a destra. */
#define H7_TOF_FLAG_CLIFF               ((uint8_t)(1U << 3U)) /**< Vuoto o scalino. */
#define H7_TOF_FLAG_OBS_FRONT           ((uint8_t)(1U << 4U)) /**< Ostacolo vicino davanti. */
#define H7_TOF_FLAG_SENSOR_FAULT        ((uint8_t)(1U << 5U)) /**< Guasto ToF confermato (modello T24). */

/**
 * @brief Modo del rover, con gli stessi valori dell'enum H7Mode del modello.
 *
 * Va nel campo fsm_state di CMD_H7, numerato come fsm_state della G4.
 * op_mode (rover_op_mode_t, STOP = 4) si ricava da questo modo e da
 * speed_level (specifiche sez. 4.10).
 */
typedef enum {
    H7_CAN_MODE_INIT        = 0,
    H7_CAN_MODE_OPERATIONAL = 1,
    H7_CAN_MODE_DEGRADED    = 2,
    H7_CAN_MODE_FAULT_STOP  = 3
} h7_can_mode_t;

/** @brief Esito di h7_can_link_on_rx(). */
typedef enum {
    H7_CAN_RX_OK      = 0, /**< Messaggio valido e usato. */
    H7_CAN_RX_IGNORED = 1, /**< ID non destinato alla H7. */
    H7_CAN_RX_ERR_ARG = 2, /**< Puntatore nullo. */
    H7_CAN_RX_ERR_LEN = 3, /**< Lunghezza diversa da 8 byte. */
    H7_CAN_RX_ERR_CRC = 4, /**< CRC errato. */
    H7_CAN_RX_ERR_SEQ = 5  /**< Messaggio ripetuto o vecchio. */
} h7_can_rx_status_t;

/** @brief Dati ricevuti dal CAN, pronti per un passo del modello. */
typedef struct {
    /* Ingressi del modello H7_Rover_Controller */
    bool     g4_msg_valid;    /**< G4 viva: messaggio valido dall'ultimo passo, dopo il primo 0x39. */
    bool     g4_sonar_ok;     /**< I tre sonar funzionano e il dato e' recente. */
    bool     esp_msg_valid;   /**< ESP32 viva: messaggio valido dall'ultimo passo. */
    bool     enc_fault;       /**< Almeno un encoder guasto. */
    bool     motor_fault;     /**< Stallo, entrambi gli encoder guasti oppure G0 muto. */
    bool     driver_fault;    /**< Driver motori o alimentazione a 6 V guasti. */
    bool     double_click;    /**< Livello di CLICK_AUTO: il fronte lo cerca il modello. */
    bool     joypad_ok;       /**< Joypad collegato e dato recente. */
    float    temp_c;          /**< Temperatura misurata dalla G4 [gradi C]. */
    /* Dati per i comportamenti degli stati (non ancora nel modello) */
    bool     click_180;       /**< Livello di CLICK_180. */
    int16_t  joy_v_permille;  /**< Levetta avanti/indietro [-1000..1000], 0 se joypad non valido. */
    int16_t  joy_w_permille;  /**< Levetta destra/sinistra [-1000..1000], 0 se joypad non valido. */
    uint16_t sonar_front_mm;  /**< Distanza sonar frontale [mm]. */
    uint16_t sonar_left_mm;   /**< Distanza sonar sinistro [mm]. */
    uint16_t sonar_right_mm;  /**< Distanza sonar destro [mm]. */
    bool     sonar_dist_valid; /**< Le tre distanze sono recenti. */
    int16_t  wheel_left_mms;  /**< Velocita' ruota sinistra [mm/s]. */
    int16_t  wheel_right_mms; /**< Velocita' ruota destra [mm/s]. */
    bool     wheel_valid;     /**< Le velocita' delle ruote sono recenti. */
    bool     h7_isolated;     /**< L'ESP32 ha escluso la H7. */
} h7_can_inputs_t;

/** @brief Uscite del modello e misure della H7 da trasmettere in un ciclo. */
typedef struct {
    h7_can_mode_t mode;           /**< Uscita h7_mode. */
    uint8_t  speed_level;         /**< Uscita speed_level. */
    bool     g4_lost;             /**< Uscita g4_lost. */
    int16_t  v_cmd_mms;           /**< Velocita' richiesta [mm/s]. */
    int16_t  omega_cmd_mrads;     /**< Rotazione richiesta [mrad/s]. */
    rover_brake_mode_t brake_mode; /**< Tipo di frenata. */
    uint8_t  stop_reason;         /**< Causa dello stop, per ESTOP_H7. */
    uint16_t fault_flags;         /**< Guasti, per H7_HEALTH ed ESTOP_H7. */
    uint16_t tof_front_mm;        /**< ToF frontale [mm]. */
    uint16_t tof_left_mm;         /**< ToF sinistra [mm]. */
    uint16_t tof_right_mm;        /**< ToF destra [mm]. */
    uint8_t  tof_flags;           /**< Combinazione di H7_TOF_FLAG_*. */
    uint8_t  imu_status;          /**< Stato IMU. */
    int16_t  pitch_cdeg;          /**< Beccheggio [centesimi di grado]. */
    int16_t  roll_cdeg;           /**< Rollio [centesimi di grado]. */
    uint16_t heading_cdeg;        /**< Direzione bussola [centesimi di grado]. */
    int16_t  yaw_rate_mrads;      /**< Velocita' di rotazione misurata [mrad/s]. */
    int16_t  accel_x_mg;          /**< Accelerazione longitudinale [mg]. */
    uint16_t batt_mv;             /**< Tensione batteria [mV]. */
    uint8_t  batt_pct;            /**< Carica batteria [%]. */
} h7_can_outputs_t;

/** @brief Contatori diagnostici. */
typedef struct {
    uint32_t rx_ok;       /**< Messaggi validi. */
    uint32_t rx_ignored;  /**< Messaggi di altri nodi. */
    uint32_t rx_err_len;  /**< Lunghezza errata. */
    uint32_t rx_err_crc;  /**< CRC errato. */
    uint32_t rx_err_seq;  /**< Messaggi ripetuti o vecchi. */
    uint32_t rx_events;   /**< Stop o esclusioni ricevuti (solo registrati). */
    uint32_t tx_ok;       /**< Messaggi accettati dal controller CAN. */
    uint32_t tx_missed;   /**< Messaggi periodici non partiti entro il ciclo. */
} h7_can_stats_t;

/** @brief Stato di un messaggio ricevuto. */
typedef struct {
    rover_seq_rx_t seq;                 /**< Controllo della sequenza. */
    uint32_t       last_ms;             /**< Istante dell'ultimo messaggio valido [ms]. */
    bool           seen;                /**< Ricevuto almeno una volta. */
    uint8_t        data[ROVER_CAN_DLC]; /**< Ultimo contenuto valido. */
} h7_can_rx_slot_t;

/** @brief Contesto del protocollo. I campi sono interni al modulo. */
typedef struct {
    uint32_t         start_ms;
    h7_can_rx_slot_t rx[H7_CAN_RX_COUNT];
    bool             g4_new;
    bool             esp_new;
    h7_can_outputs_t out;
    uint32_t         cycle_ms;
    uint32_t         last_tx_ms;
    bool             has_tx;
    uint8_t          pending;
    uint8_t          tx_seq[H7_CAN_TX_COUNT];
    bool             stop_active;
    bool             stop_sent;
    uint32_t         stop_ms;
    bool             g4_lost_prev;
    uint8_t          isolate_left;
    uint32_t         isolate_ms;
    h7_can_stats_t   stats;
} h7_can_link_t;

/**
 * @brief Azzera il contesto.
 * @param ctx    Contesto.
 * @param now_ms Istante attuale [ms].
 */
void h7_can_link_init(h7_can_link_t *ctx, uint32_t now_ms);

/**
 * @brief Controlla e memorizza un messaggio ricevuto.
 * @param ctx    Contesto.
 * @param frame  Messaggio letto dal controller CAN.
 * @param now_ms Istante attuale [ms].
 * @return Esito del controllo.
 */
h7_can_rx_status_t h7_can_link_on_rx(h7_can_link_t *ctx,
                                     const rover_can_frame_t *frame,
                                     uint32_t now_ms);

/**
 * @brief Prepara gli ingressi per un passo del modello. Va chiamata una volta ogni 20 ms.
 * @param ctx    Contesto.
 * @param now_ms Istante attuale [ms].
 * @param in     Ingressi da riempire.
 */
void h7_can_link_get_inputs(h7_can_link_t *ctx, uint32_t now_ms, h7_can_inputs_t *in);

/**
 * @brief Avvia un nuovo ciclo di trasmissione con le uscite appena calcolate.
 * @param ctx    Contesto.
 * @param out    Uscite del modello e misure.
 * @param now_ms Istante attuale [ms].
 */
void h7_can_link_set_outputs(h7_can_link_t *ctx, const h7_can_outputs_t *out, uint32_t now_ms);

/**
 * @brief Restituisce il prossimo messaggio da inviare adesso, se c'e'.
 *
 * Non cambia lo stato: se il controller CAN e' occupato basta richiamarla.
 *
 * @param ctx    Contesto.
 * @param now_ms Istante attuale [ms].
 * @param frame  Messaggio completo di sequenza e CRC.
 * @param urgent true per ESTOP_H7, da inviare con la priorita' massima.
 * @return true se c'e' un messaggio da inviare.
 */
bool h7_can_link_tx_peek(const h7_can_link_t *ctx,
                         uint32_t now_ms,
                         rover_can_frame_t *frame,
                         bool *urgent);

/**
 * @brief Conferma che il controller CAN ha accettato il messaggio dato da h7_can_link_tx_peek().
 * @param ctx      Contesto.
 * @param frame_id ID del messaggio accettato.
 * @param now_ms   Istante attuale [ms].
 */
void h7_can_link_tx_commit(h7_can_link_t *ctx, uint16_t frame_id, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* H7_CAN_LINK_H */
