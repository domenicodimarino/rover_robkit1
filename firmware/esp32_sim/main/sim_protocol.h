/**
 * @file sim_protocol.h
 * @brief Logica pura C (MISRA-C:2012) del simulatore e monitor CAN rover.dbc (19 ID, T30/T38).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef SIM_PROTOCOL_H
#define SIM_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#include "rover.h"
#include "rover_msg.h"
#include "rover_params.h"

/** @brief Numero totale di canali CAN definiti in rover.dbc. */
#define SIM_CHAN_COUNT              (19U)
/** @brief Numero massimo di frame emessi in un singolo ciclo da 20 ms (5 slot x 4 ms). */
#define SIM_MAX_CYCLE_FRAMES        (5U)
/** @brief Numero totale di scenari ciclici di validazione T38. */
#define SIM_SCENARIO_COUNT          (6U)
/** @brief Numero di SEQ_OLD consecutivi sullo stesso ID che attiva il resync automatico (riavvio veloce). */
#define SIM_SEQ_OLD_RESYNC_LIMIT    (3U)

/** @brief Maschera bit per esclusione TX di board reali collegate al bus fisico. */
#define SIM_EXCLUDE_NONE_MASK       (0x00U) /**< Nessuna board esclusa (simula tutti i 19 ID). */
#define SIM_EXCLUDE_H7_BIT          (0x01U) /**< Esclude TX degli ID STM32H7. */
#define SIM_EXCLUDE_G4_BIT          (0x02U) /**< Esclude TX degli ID STM32G4. */
#define SIM_EXCLUDE_ESP32_BIT       (0x04U) /**< Esclude TX degli ID ESP32 bridge. */
#define SIM_EXCLUDE_G0_BIT          (0x08U) /**< Esclude TX degli ID telemetria STM32G0. */

/* Parametri fisici nominali allineati a Spec v1.7 (pacco 4xAA 6,0 V) */
#define SIM_NOMINAL_V_MMS           (180)    /**< Velocita lineare nominale simulata [mm/s]. */
#define SIM_DEGRADED_V_MMS          (120)    /**< Velocita lineare degradata L1 [mm/s]. */
#define SIM_DISAGREE_G4_V_MMS       (100)    /**< Velocita G4 in disaccordo con H7 (|dv| = 80 > 30 mm/s). */
#define SIM_SONAR_CLEAR_MM          (2500U)  /**< Distanza sonar libera simulata [mm]. */
#define SIM_TOF_CLEAR_MM            (1500U)  /**< Distanza ToF libera simulata [mm]. */
#define SIM_BATT_4XAA_MV            (6000U)  /**< Tensione nominale pacco 4xAA NiMH/Alkaline [mV]. */
#define SIM_BATT_4XAA_PCT           (100U)   /**< Stato di carica nominale batteria [%]. */
#define SIM_TEMP_NOMINAL_DECI_C     (250)    /**< Temperatura ambiente nominale [0.1 C = 25.0 C]. */
#define SIM_JOY_NOMINAL_V_PERMILLE  (720)    /**< Comando joystick proporzionale a 180/250 mm/s. */
#define SIM_CRC_FLIP_MASK           (0x01U)  /**< Maschera XOR per corruzione CRC-8 in FAULT_INJ. */

/** @brief Scenari ciclici emessi dal simulatore CAN (T38). */
typedef enum {
    SIM_SCEN_NOMINAL   = 0, /**< H7 + G4 concordi + rotazione completa sensori/health/G0/status. */
    SIM_SCEN_H7_FAIL   = 1, /**< Perdita H7: solo G4 degradata (120 mm/s) + ISOLATE_G4 -> H7. */
    SIM_SCEN_G4_FAIL   = 2, /**< Perdita G4: solo H7 degradata (120 mm/s) + ISOLATE_H7 -> G4. */
    SIM_SCEN_DISAGREE  = 3, /**< Disaccordo H7 (180 mm/s) vs G4 (100 mm/s, |dv| = 80 mm/s). */
    SIM_SCEN_DUAL_FAIL = 4, /**< Doppia avaria: silenzio totale H7 + G4 sul bus. */
    SIM_SCEN_FAULT_INJ = 5  /**< ESTOP H7/G4/ESP32 validi + corruzioni CRC, SEQ_DUP e SEQ_OLD. */
} sim_scenario_t;

/** @brief Esito della validazione di un singolo frame CAN ricevuto. */
typedef enum {
    SIM_RX_OK             = 0, /**< Frame valido (DLC=8, ID noto, CRC-8 e seq OK). */
    SIM_RX_ERR_DLC        = 1, /**< DLC diverso da ROVER_CAN_DLC (8 byte). */
    SIM_RX_ERR_UNKNOWN_ID = 2, /**< ID CAN non presente in rover.dbc. */
    SIM_RX_ERR_CRC        = 3, /**< CRC-8 del payload errato. */
    SIM_RX_ERR_SEQ_DUP    = 4, /**< Contatore sequenza duplicato. */
    SIM_RX_ERR_SEQ_OLD    = 5  /**< Contatore sequenza vecchio/fuori ordine. */
} sim_rx_status_t;

/** @brief Statistiche e stato sequenza di un singolo canale CAN rover.dbc. */
typedef struct {
    rover_seq_rx_t seq_ctx;        /**< Contesto validazione sequence counter del canale. */
    uint8_t        seq_old_consec; /**< Contatore SEQ_OLD consecutivi per auto-resync su riavvio. */
    uint32_t       rx_ok;          /**< Frame validi ricevuti su questo ID. */
    uint32_t       crc_err;        /**< Errori CRC-8 rilevati su questo ID. */
    uint32_t       seq_dup;        /**< Errori sequenza duplicata su questo ID. */
    uint32_t       seq_old;        /**< Errori sequenza vecchia su questo ID. */
    uint32_t       seq_gaps;       /**< Frame stimati persi per salti di sequenza (delta > 1). */
    uint32_t       last_rx_ms;     /**< Timestamp ultimo frame valido ricevuto [ms]. */
    bool           seen;           /**< True dopo almeno un frame valido su questo ID. */
} sim_channel_stat_t;

/** @brief Stato completo del monitor RX CAN su tutti e 19 gli ID rover.dbc. */
typedef struct {
    sim_channel_stat_t channels[SIM_CHAN_COUNT]; /**< Statistiche per singolo ID rover.dbc. */
    uint32_t total_ok;                           /**< Totale frame validi ricevuti. */
    uint32_t total_crc_err;                      /**< Totale errori CRC-8. */
    uint32_t total_seq_dup;                      /**< Totale sequenze duplicate. */
    uint32_t total_seq_old;                      /**< Totale sequenze vecchie. */
    uint32_t total_seq_gaps;                     /**< Totale frame stimati persi (salti di sequenza). */
    uint32_t total_seq_resyncs;                  /**< Totale resync automatici dopo 3 SEQ_OLD consecutivi. */
    uint32_t total_unknown_id;                   /**< Totale frame con ID fuori rover.dbc. */
    uint32_t total_dlc_err;                      /**< Totale frame con DLC != 8. */
    int16_t  last_h7_v_mms;                      /**< Ultima velocita valida ricevuta da CMD_H7. */
    int16_t  last_g4_v_mms;                      /**< Ultima velocita valida ricevuta da CMD_G4. */
    uint8_t  last_h7_mode;                       /**< Ultimo op_mode ricevuto da CMD_H7. */
    uint8_t  last_g4_mode;                       /**< Ultimo op_mode ricevuto da CMD_G4. */
    uint8_t  last_esp32_master;                  /**< Ultimo active_master da ESP32_STATUS. */
    uint8_t  last_esp32_isolated;                /**< Ultima isolated_mask da ESP32_STATUS. */
    uint16_t last_h7_batt_mv;                    /**< Ultima tensione batteria da H7_HEALTH [mV]. */
    uint16_t last_g4_batt_mv;                    /**< Ultima tensione batteria da G4_HEALTH [mV]. */
    int16_t  last_g0_v_right_mms;                /**< Ultima velocita ruota destra da G0_WHEEL_STATE. */
    int16_t  last_g0_v_left_mms;                 /**< Ultima velocita ruota sinistra da G0_WHEEL_STATE. */
    bool     disagree_active;                    /**< True se |H7_v - G4_v| > ROVER_CONSENSUS_DV_MMS. */
} sim_rx_monitor_t;

/** @brief Stato del generatore TX degli scenari ciclici (contatori sequenza e maschera esclusione). */
typedef struct {
    uint8_t seq[SIM_CHAN_COUNT]; /**< Contatore sequenza TX per ciascuno dei 19 ID. */
    uint8_t exclude_boards_mask; /**< Bitmask SIM_EXCLUDE_* delle board reali escluse dalla TX. */
} sim_tx_gen_t;

/**
 * @brief Mappa un ID CAN di rover.dbc nell'indice di canale [0 .. SIM_CHAN_COUNT - 1].
 * @param id      Identificativo CAN a 11 bit.
 * @param out_idx Puntatore di uscita per l'indice (puo essere NULL).
 * @return true se l'ID appartiene a rover.dbc, false altrimenti.
 */
bool sim_rx_id_to_index(uint16_t id, uint8_t *out_idx);

/**
 * @brief Restituisce l'ID CAN associato all'indice di canale.
 * @param idx Indice canale [0 .. SIM_CHAN_COUNT - 1].
 * @return ID CAN a 11 bit, oppure 0U se indice fuori range.
 */
uint16_t sim_rx_channel_id(uint8_t idx);

/**
 * @brief Restituisce il nome mnemonico del canale CAN rover.dbc.
 * @param idx Indice canale [0 .. SIM_CHAN_COUNT - 1].
 * @return Stringa costante descrittiva.
 */
const char *sim_rx_channel_name(uint8_t idx);

/**
 * @brief Restituisce la descrizione testuale dello scenario di simulazione.
 * @param scen Scenario selezionato.
 * @return Stringa costante descrittiva.
 */
const char *sim_scenario_name(sim_scenario_t scen);

/**
 * @brief Inizializza il monitor RX azzerando contatori, sequenze e snapshot.
 * @param mon Puntatore al contesto monitor RX.
 */
void sim_rx_init(sim_rx_monitor_t *mon);

/**
 * @brief Valida e registra un frame CAN ricevuto sul bus.
 * @param mon    Puntatore al contesto monitor RX.
 * @param frame  Frame CAN ricevuto.
 * @param now_ms Timestamp corrente [ms].
 * @return Esito della validazione del frame.
 */
sim_rx_status_t sim_rx_process_frame(sim_rx_monitor_t *mon,
                                     const rover_can_frame_t *frame,
                                     uint32_t now_ms);

/**
 * @brief Aggiorna il flag disagree_active in base alla liveness corrente di H7 e G4.
 * @param mon    Puntatore al contesto monitor RX.
 * @param now_ms Timestamp corrente [ms].
 */
void sim_rx_refresh_disagree(sim_rx_monitor_t *mon, uint32_t now_ms);

/**
 * @brief Verifica se una board (H7, G4, ESP32 o G0) ha trasmesso entro timeout_ms.
 * @param mon        Puntatore al contesto monitor RX.
 * @param board      Board da verificare.
 * @param now_ms     Timestamp corrente [ms].
 * @param timeout_ms Soglia massima di silenzio [ms].
 * @return true se almeno un ID della board risulta attivo entro timeout_ms.
 */
bool sim_rx_is_board_alive(const sim_rx_monitor_t *mon,
                           rover_board_id_t board,
                           uint32_t now_ms,
                           uint32_t timeout_ms);

/**
 * @brief Inizializza il generatore di scenari TX azzerando tutti i sequence counter.
 * @param gen Puntatore al generatore TX.
 */
void sim_tx_init(sim_tx_gen_t *gen);

/**
 * @brief Imposta la bitmask delle board reali escluse dalla trasmissione degli scenari.
 * @param gen  Puntatore al generatore TX.
 * @param mask Bitmask combinazione di SIM_EXCLUDE_*_BIT (0 = emette tutti i 19 ID).
 */
void sim_tx_set_exclude_mask(sim_tx_gen_t *gen, uint8_t mask);

/**
 * @brief Costruisce fino a SIM_MAX_CYCLE_FRAMES (5) frame CAN per un ciclo da 20 ms.
 * @param gen        Puntatore al generatore TX.
 * @param scen       Scenario corrente.
 * @param cycle_idx  Indice del ciclo all'interno dello scenario corrente (0, 1, 2, ...).
 * @param out_frames Array di destinazione da SIM_MAX_CYCLE_FRAMES elementi.
 * @param out_count  Numero di frame prodotti in questo ciclo [0 .. SIM_MAX_CYCLE_FRAMES].
 * @return true se la generazione e riuscita, false su parametri NULL o scenario invalido.
 */
bool sim_tx_build_cycle(sim_tx_gen_t *gen,
                        sim_scenario_t scen,
                        uint32_t cycle_idx,
                        rover_can_frame_t out_frames[SIM_MAX_CYCLE_FRAMES],
                        uint8_t *out_count);

#endif /* SIM_PROTOCOL_H */
