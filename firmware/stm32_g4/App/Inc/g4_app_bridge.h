/**
 * @file    g4_app_bridge.h
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Ponte applicativo puro tra bus CAN, UART di riserva, sensori G4 e g4_supervisor.
 *
 * Modulo privo di dipendenze HAL/FreeRTOS (aritmetica intera pura, zero float/double)
 * progettato per unit test su host PC, verifica MISRA-C:2012 e collegamento diretto ai
 * task FreeRTOS della board STM32G4.
 *
 * Funzioni svolte:
 *   - decodifica e caching dei frame RX da CAN primario (0x10..0x58) e UART di riserva
 *     G4 <-> H7 (USART3) con fallback trasparente Spec. Sez. 4.7;
 *   - aggregazione dei sensori locali G4 (3 sonar HC-SR04 F-L-F-R, temperatura MCU, VBAT);
 *   - popolamento degli ingressi ExtU_g4_supervisor_T (con convenzione segni joystick
 *     allineata a ESP32_JOYSTICK 0x3A e maschera guasti sensori priva di doppio conteggio
 *     quando H7 e isolata);
 *   - sincronizzazione di g4_mode_state_t dalle uscite ExtY_g4_supervisor_T;
 *   - schedulazione TX pacata a 4 ms (bypass su 0x11 ESTOP_G4) con generazione simultanea
 *     del frame CAN (cantools + seq/CRC-8) e della cornice UART di riserva da 14 byte.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G4_APP_BRIDGE_H
#define G4_APP_BRIDGE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "g4_can_link.h"
#include "g4_env_monitor.h"
#include "g4_mode.h"
#include "g4_sonar_sched.h"
#include "g4_supervisor.h"
#include "g4_uart_link.h"
#include "rover.h"
#include "rover_msg.h"
#include "rover_params.h"

/** @brief Bit SENSOR_FAULT nel campo H7_ATTITUDE_TOF.tof_flags (bit 5, allineato a T24). */
#define G4_TOF_FLAG_SENSOR_FAULT_BIT    ((uint8_t)(1U << 5U))

/** @brief Numero di frame periodici trasmessi da G4 in ogni ciclo da 20 ms. */
#define G4_BRIDGE_PERIODIC_SLOTS        (4U)

/** @brief Copia timestampata dei dati H7 ricevuti da un singolo canale (CAN o UART). */
typedef struct {
    struct rover_cmd_h7_t          cmd_h7;       /**< Ultimo 0x20 CMD_H7 decodificato. */
    uint32_t                       cmd_h7_ms;    /**< Timestamp ricezione 0x20 [ms]. */
    bool                           has_cmd_h7;   /**< True se almeno un 0x20 valido ricevuto. */

    struct rover_h7_tof_dist_t     tof_dist;     /**< Ultimo 0x30 H7_TOF_DIST decodificato. */
    uint32_t                       tof_dist_ms;  /**< Timestamp ricezione 0x30 [ms]. */
    bool                           has_tof_dist; /**< True se almeno un 0x30 valido ricevuto. */

    struct rover_h7_attitude_tof_t attitude_tof; /**< Ultimo 0x31 H7_ATTITUDE_TOF decodificato. */
    uint32_t                       att_ms;       /**< Timestamp ricezione 0x31 [ms]. */
    bool                           has_att;      /**< True se almeno un 0x31 valido ricevuto. */

    struct rover_h7_heading_imu_t  heading_imu;  /**< Ultimo 0x32 H7_HEADING_IMU decodificato. */
    uint32_t                       heading_ms;   /**< Timestamp ricezione 0x32 [ms]. */
    bool                           has_heading;  /**< True se almeno un 0x32 valido ricevuto. */

    struct rover_h7_health_t       health;       /**< Ultimo 0x33 H7_HEALTH decodificato. */
    uint32_t                       health_ms;    /**< Timestamp ricezione 0x33 [ms]. */
    bool                           has_health;   /**< True se almeno un 0x33 valido ricevuto. */
} g4_h7_rx_cache_t;

/** @brief Contesto completo (privo di dipendenze HAL/RTOS) del ponte applicativo G4. */
typedef struct {
    g4_can_link_t                  can_link;           /**< Gestore link CAN (seq/CRC/pacing/heartbeat). */
    g4_uart_link_t                 uart_link;          /**< Gestore link UART di riserva G4 <-> H7. */
    g4_sonar_sched_t               sonar;              /**< Scheduler 3 sonar F-L-F-R + diagnostica. */
    g4_env_monitor_t               env;                /**< Monitor analogico temperatura/batteria. */
    g4_mode_state_t                mode;               /**< Stato operativo RTSA della board G4. */

    g4_h7_rx_cache_t               h7_can;             /**< Ultimi frame H7 ricevuti su CAN primario. */
    g4_h7_rx_cache_t               h7_uart;            /**< Ultimi frame H7 ricevuti su UART backup. */

    struct rover_esp32_joystick_t  joy_rx;             /**< Ultimo 0x3A ESP32_JOYSTICK decodificato. */
    uint32_t                       joy_rx_ms;          /**< Timestamp ricezione 0x3A [ms]. */
    bool                           has_joy_rx;         /**< True dopo primo 0x3A valido. */

    struct rover_g0_wheel_state_t  g0_wheel_rx;        /**< Ultimo 0x40 G0_WHEEL_STATE decodificato. */
    uint32_t                       g0_wheel_rx_ms;     /**< Timestamp ricezione 0x40 [ms]. */
    bool                           has_g0_wheel_rx;    /**< True dopo primo 0x40 valido. */

    struct rover_esp32_status_t    esp32_status_rx;    /**< Ultimo 0x58 ESP32_STATUS decodificato. */
    uint32_t                       esp32_status_rx_ms; /**< Timestamp ricezione 0x58 [ms]. */
    bool                           has_esp32_status;   /**< True dopo primo 0x58 valido. */

    bool                           selftest_ok;        /**< Esito autotest periferiche locali G4. */
    bool                           local_estop_hw;     /**< Pulsante fisico E-Stop locale G4 attivo. */
    bool                           remote_estop_h7;    /**< Ricevuto 0x10 ESTOP_H7 (latched). */
    bool                           remote_estop_esp32; /**< Ricevuto 0x12 ESTOP_ESP32 (latched). */
    bool                           isolated_by_h7;     /**< Flag diagnostico RX 0x18 ISOLATE_H7 verso G4 (non inibisce TX, Spec. Sez. 4.5). */
    bool                           temp_sensor_hw_fault; /**< Guasto HW ADC sensore temp MCU fuori [600..1400] (bit 7 sensor_fault_mask). */

    ExtY_g4_supervisor_T           last_out;           /**< Ultime uscite prodotte da g4_supervisor. */
    bool                           has_sup_out;        /**< True dopo almeno un passo del supervisore. */

    bool                           pending_estop_tx;      /**< Richiesta invio immediato 0x11 ESTOP_G4. */
    bool                           estop_tx_sent;         /**< True dopo invio 0x11 per l'evento corrente. */
    bool                           pending_isolate_h7_tx; /**< Richiesta invio 0x19 ISOLATE_G4 (target H7). */
    bool                           isolate_h7_tx_sent;    /**< True dopo invio 0x19 per isolamento H7. */

    uint32_t                       tx_cycle_start_ms;  /**< Timestamp inizio ciclo periodico 20 ms [ms]. */
    uint8_t                        tx_cycle_slot;      /**< Prossimo slot periodico [0..4] (4 = ciclo completo). */
    bool                           tx_cycle_started;   /**< True dopo l'avvio del primo ciclo periodico. */
} g4_app_bridge_t;

/**
 * @brief Inizializza il ponte applicativo G4 e tutti i sottomoduli puri associati.
 * @param ctx       Puntatore al contesto del ponte applicativo.
 * @param can_mode  Modalita link CAN (G4_CAN_MODE_NORMAL o G4_CAN_MODE_LOOPBACK).
 * @param uart_mode Modalita link UART di backup (G4_UART_MODE_NORMAL o G4_UART_MODE_LOOPBACK).
 */
void g4_app_bridge_init(g4_app_bridge_t *ctx,
                        g4_can_mode_t can_mode,
                        g4_uart_mode_t uart_mode);

/**
 * @brief Imposta lo stato dell'autotest hardware locale della G4.
 * @param ctx         Puntatore al contesto del ponte applicativo.
 * @param selftest_ok True quando l'inizializzazione periferiche G4 e completata.
 */
void g4_app_bridge_set_selftest_ok(g4_app_bridge_t *ctx, bool selftest_ok);

/**
 * @brief Aggiorna lo stato del pulsante fisico di emergenza locale G4.
 * @param ctx       Puntatore al contesto del ponte applicativo.
 * @param estop_hw  True se il pulsante rosso locale di emergenza e attivo.
 */
void g4_app_bridge_set_local_estop(g4_app_bridge_t *ctx, bool estop_hw);

/**
 * @brief Notifica 3 deadline miss consecutivi inibendo ogni trasmissione CAN/UART (fail-silent).
 * @param ctx Puntatore al contesto del ponte applicativo.
 */
void g4_app_bridge_notify_deadline_fault(g4_app_bridge_t *ctx);

/**
 * @brief Valida e ingerisce un frame CAN ricevuto sul bus primario FDCAN1.
 * @param ctx    Puntatore al contesto del ponte applicativo.
 * @param frame  Frame CAN ricevuto.
 * @param now_ms Timestamp corrente [ms].
 * @return Esito dettagliato della validazione CAN.
 */
g4_can_rx_status_t g4_app_bridge_on_can_rx(g4_app_bridge_t *ctx,
                                           const rover_can_frame_t *frame,
                                           uint32_t now_ms);

/**
 * @brief Alimenta il parser UART di riserva (USART3) con un singolo byte ricevuto da H7.
 * @param ctx    Puntatore al contesto del ponte applicativo.
 * @param byte   Byte ricevuto da USART3.
 * @param now_ms Timestamp corrente [ms].
 * @return Stato del parser/validatore UART di riserva.
 */
g4_uart_rx_status_t g4_app_bridge_on_uart_byte(g4_app_bridge_t *ctx,
                                               uint8_t byte,
                                               uint32_t now_ms);

/**
 * @brief Ingerisce un frame H7 gia validato dal driver UART di riserva (g4_uart_backup_poll_rx).
 * @param ctx    Puntatore al contesto del ponte applicativo.
 * @param frame  Frame CAN da 8 byte estratto e validato su USART3.
 * @param now_ms Timestamp corrente [ms].
 * @return true se il frame e stato accettato nella cache UART di backup, false altrimenti.
 */
bool g4_app_bridge_on_uart_frame(g4_app_bridge_t *ctx,
                                 const rover_can_frame_t *frame,
                                 uint32_t now_ms);

/**
 * @brief Registra l'esito fisico di uno slot sonar nello scheduler F-L-F-R.
 * @param ctx         Puntatore al contesto del ponte applicativo.
 * @param id          Sonar misurato (FRONT, LEFT o RIGHT).
 * @param status      Esito fisico (VALID, OPEN_SPACE o HW_FAULT).
 * @param dist_mm     Distanza misurata [mm] (usata se status == G4_SONAR_READ_VALID).
 * @param is_rotating True se il rover sta ruotando sul posto.
 * @param now_ms      Timestamp corrente [ms].
 */
void g4_app_bridge_record_sonar(g4_app_bridge_t *ctx,
                                g4_sonar_id_t id,
                                g4_sonar_read_status_t status,
                                uint16_t dist_mm,
                                bool is_rotating,
                                uint32_t now_ms);

/**
 * @brief Aggiorna il monitor analogico locale G4 (sensore temperatura interno MCU e batteria VBAT).
 * @param ctx       Puntatore al contesto del ponte applicativo.
 * @param joy_x_raw Lettura grezza ADC1_IN1 (0..4095; 2048 se non collegato localmente).
 * @param joy_y_raw Lettura grezza ADC1_IN2 (0..4095; 2048 se non collegato localmente).
 * @param temp_raw  Lettura grezza sensore interno STM32G474 ADC1_IN16 (0..4095).
 * @param batt_raw  Lettura grezza ADC1_IN7 (0..4095).
 * @param dt_ms     Intervallo trascorso dall'ultimo aggiornamento [ms].
 */
void g4_app_bridge_update_env(g4_app_bridge_t *ctx,
                              uint16_t joy_x_raw,
                              uint16_t joy_y_raw,
                              uint16_t temp_raw,
                              uint16_t batt_raw,
                              uint32_t dt_ms);

/**
 * @brief Costruisce la struttura di ingressi ExtU_g4_supervisor_T per il passo da 20 ms.
 *
 * Applica il fallback CAN -> UART per tutti i dati H7 (0x20, 0x30, 0x31), adatta la
 * convenzione di segno di ESP32_JOYSTICK.joy_w_permille a g4_supervisor_U.joy_x e
 * compone sensor_fault_mask evitando il doppio conteggio dei sensori H7 quando H7 e isolata.
 *
 * @param ctx    Puntatore al contesto del ponte applicativo.
 * @param now_ms Timestamp corrente [ms].
 * @param out_u  Struttura di destinazione per gli ingressi del supervisore.
 * @return true se popolata correttamente, false se ctx o out_u sono NULL.
 */
bool g4_app_bridge_build_supervisor_in(g4_app_bridge_t *ctx,
                                       uint32_t now_ms,
                                       ExtU_g4_supervisor_T *out_u);

/**
 * @brief Applica le uscite prodotte da g4_supervisor_step() aggiornando modo ed eventi TX.
 * @param ctx Puntatore al contesto del ponte applicativo.
 * @param out Puntatore alle uscite del supervisore.
 * @return true se applicato correttamente, false se ctx o out sono NULL.
 */
bool g4_app_bridge_apply_supervisor_out(g4_app_bridge_t *ctx,
                                        const ExtY_g4_supervisor_T *out);

/**
 * @brief Estrae il prossimo frame TX da inviare (con pacing 4 ms e bypass 0x11 ESTOP_G4).
 *
 * Rispetta lo stato fail-silent (tx_inhibited): se attivo restituisce sempre false.
 * Quando restituisce true, out_can contiene gia seq (Byte 6) e CRC-8 (Byte 7) pronti
 * per FDCAN1; se out_uart e non NULL, contiene la cornice UART di riserva da 14 byte.
 *
 * @param ctx      Puntatore al contesto del ponte applicativo.
 * @param now_ms   Timestamp corrente [ms].
 * @param out_can  Puntatore al frame CAN pronto per l'invio su FDCAN1.
 * @param out_uart Buffer opzionale da ROVER_UART_FRAME_LEN (14) byte per USART3 (puo essere NULL).
 * @return true se un frame e pronto per la trasmissione immediata, false altrimenti.
 */
bool g4_app_bridge_next_tx(g4_app_bridge_t *ctx,
                           uint32_t now_ms,
                           rover_can_frame_t *out_can,
                           uint8_t out_uart[ROVER_UART_FRAME_LEN]);

/**
 * @brief Verifica se H7 e viva su almeno uno tra bus CAN primario e UART di riserva.
 * @param ctx    Puntatore al contesto del ponte applicativo.
 * @param now_ms Timestamp corrente [ms].
 * @return true se H7 ha inviato un frame valido entro ROVER_TIMEOUT_BOARD_MS, false altrimenti.
 */
bool g4_app_bridge_is_h7_alive(const g4_app_bridge_t *ctx, uint32_t now_ms);

/**
 * @brief Verifica se ESP32 e viva sul bus CAN primario entro ROVER_TIMEOUT_BOARD_MS.
 * @param ctx    Puntatore al contesto del ponte applicativo.
 * @param now_ms Timestamp corrente [ms].
 * @return true se ESP32 ha inviato un frame valido entro 100 ms, false altrimenti.
 */
bool g4_app_bridge_is_esp32_alive(const g4_app_bridge_t *ctx, uint32_t now_ms);

/**
 * @brief Indica se H7 ha inviato una richiesta 0x18 ISOLATE_H7 con bersaglio G4.
 *
 * Flag puramente diagnostico per il task FreeRTOS/logging: per Spec. Sez. 4.5 G4 non si
 * auto-inibisce su 0x18 (l'arbitraggio spetta all'ESP32; tx_inhibited scatta solo dopo
 * 3 deadline miss consecutivi locali, Spec. Sez. 4.8).
 *
 * @param ctx Puntatore al contesto del ponte applicativo.
 * @return true se e stato ricevuto 0x18 ISOLATE_H7 verso G4, false altrimenti.
 */
bool g4_app_bridge_is_isolated_by_h7(const g4_app_bridge_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* G4_APP_BRIDGE_H */
