/**
 * @file    g4_sonar_sched.h
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Scheduler sequenziale anti-crosstalk F-L-F-R (40 ms/slot) e diagnostica 3 sonar G4.
 *
 * Modulo puro in aritmetica intera (zero dipendenze HAL/RTOS): gestisce lo schema
 * di lettura sequenziale Frontale -> Sinistro -> Frontale -> Destro, il rilevamento
 * ostacoli improvvisi (< 700 mm o calo >= 300 mm) e la diagnostica sensore guasto.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G4_SONAR_SCHED_H
#define G4_SONAR_SCHED_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "g4_hw_params.h"

/** @brief Numero di sonar fisici collegati a STM32G4 (Front, Left, Right). */
#define G4_SONAR_COUNT              (3U)
/** @brief Lunghezza sequenza anti-crosstalk F-L-F-R (4 slot x 40 ms = 160 ms). */
#define G4_SONAR_SEQ_LEN            (4U)
/** @brief Valore sentinella di timeout / misura non valida [mm] (log_format.md). */
#define G4_SONAR_TIMEOUT_MM         (65535U)
/** @brief Numero di timeout consecutivi sullo stesso sonar per dichiararlo guasto. */
#define G4_SONAR_FAULT_CONSEC_TO    (5U)
/** @brief Eta massima saturata per campo CAN G4_SONAR_TEMP.sonar_age_ms [ms]. */
#define G4_SONAR_AGE_MAX_MS         (255U)

/** @brief Bitmask ostacolo improvviso (G4_SONAR_TEMP.sudden_obs_flags). */
#define G4_SUDDEN_FRONT_BIT         ((uint8_t)(1U << 0U))
#define G4_SUDDEN_LEFT_BIT          ((uint8_t)(1U << 1U))
#define G4_SUDDEN_RIGHT_BIT         ((uint8_t)(1U << 2U))

/** @brief Bitmask stato salute sonar (G4_SONAR_TEMP.sonar_health: 1 = OK, 0 = FAULT). */
#define G4_SONAR_HEALTH_FRONT_BIT   ((uint8_t)(1U << 0U))
#define G4_SONAR_HEALTH_LEFT_BIT    ((uint8_t)(1U << 1U))
#define G4_SONAR_HEALTH_RIGHT_BIT   ((uint8_t)(1U << 2U))

/** @brief Identificativo logico dei 3 sonar G4. */
typedef enum {
    G4_SONAR_ID_FRONT = 0, /**< Sonar frontale (0 deg). */
    G4_SONAR_ID_LEFT  = 1, /**< Sonar sinistro (-45 deg). */
    G4_SONAR_ID_RIGHT = 2  /**< Sonar destro (+45 deg). */
} g4_sonar_id_t;

/** @brief Esito fisico della lettura di un sonar in uno slot da 40 ms. */
typedef enum {
    G4_SONAR_READ_VALID      = 0, /**< Eco valido entro portata [0..4000 mm]. */
    G4_SONAR_READ_OPEN_SPACE = 1, /**< Strada libera: fronte ECHO visto ma nessun ostacolo <= 4000 mm (sensore sano). */
    G4_SONAR_READ_HW_FAULT   = 2  /**< Guasto HW: nessun fronte ECHO dopo trigger o pin bloccato (5 consecutivi -> fault). */
} g4_sonar_read_status_t;

/** @brief Stato completo dello scheduler F-L-F-R e delle misure correnti dei 3 sonar. */
typedef struct {
    uint8_t  slot_idx;                             /**< Indice slot corrente [0..3] (0=F,1=L,2=F,3=R). */
    uint16_t dist_mm[G4_SONAR_COUNT];              /**< Ultima distanza valida [mm] (o 65535). */
    uint16_t prev_dist_mm[G4_SONAR_COUNT];         /**< Lettura precedente per rilevamento sudden drop. */
    uint8_t  consec_timeout[G4_SONAR_COUNT];       /**< Contatore timeout consecutivi per sensore. */
    bool     has_valid[G4_SONAR_COUNT];            /**< True dopo almeno una misura valida. */
    uint32_t last_valid_ms[G4_SONAR_COUNT];        /**< Timestamp ultima lettura valida [ms]. */
    uint8_t  sonar_health;                         /**< Bitmask salute (bit 0=F, 1=L, 2=R; 1=OK). */
    uint8_t  sudden_obs_flags;                     /**< Bitmask ostacolo improvviso (bit 0=F, 1=L, 2=R). */
} g4_sonar_sched_t;

/**
 * @brief Inizializza lo scheduler sonar allo slot 0 (Front) con sensori sani e distanze N/D.
 * @param sched Puntatore allo stato dello scheduler.
 */
void g4_sonar_sched_init(g4_sonar_sched_t *sched);

/**
 * @brief Restituisce il sonar da triggerare nello slot corrente e avanza lo slot F-L-F-R.
 * @param sched Puntatore allo stato dello scheduler.
 * @return Identificativo del sonar (FRONT, LEFT o RIGHT) per questo slot da 40 ms.
 */
g4_sonar_id_t g4_sonar_sched_next_sensor(g4_sonar_sched_t *sched);

/**
 * @brief Registra il risultato di uno slot sonar distinguendo ostacolo, spazio aperto e guasto HW.
 * @param sched       Puntatore allo stato dello scheduler.
 * @param id          Sonar letto (FRONT, LEFT o RIGHT).
 * @param status      Esito fisico dello slot (VALID, OPEN_SPACE o HW_FAULT).
 * @param dist_mm     Distanza misurata in mm (usata solo se status == G4_SONAR_READ_VALID).
 * @param is_rotating True se il rover sta ruotando sul posto (sospende sudden_obs, Spec. Sez. 4.3).
 * @param now_ms      Timestamp corrente in millisecondi.
 */
void g4_sonar_sched_record_status(g4_sonar_sched_t *sched,
                                  g4_sonar_id_t id,
                                  g4_sonar_read_status_t status,
                                  uint16_t dist_mm,
                                  bool is_rotating,
                                  uint32_t now_ms);

/**
 * @brief Wrapper compatibile: registra eco valido (true) o guasto HW / assenza risposta ECHO (false).
 * @note  Per spazio aperto (> 4 m con fronte ECHO visto ma senza ostacolo) usare
 *        g4_sonar_sched_record_status(..., G4_SONAR_READ_OPEN_SPACE, ...).
 * @param sched       Puntatore allo stato dello scheduler.
 * @param id          Sonar letto (FRONT, LEFT o RIGHT).
 * @param echo_valid  True se misura valida, false su mancata risposta HW del sensore.
 * @param dist_mm     Distanza misurata in mm (ignorata se echo_valid == false).
 * @param is_rotating True se il rover sta ruotando sul posto (sospende sudden_obs, Spec. Sez. 4.3).
 * @param now_ms      Timestamp corrente in millisecondi.
 */
void g4_sonar_sched_record(g4_sonar_sched_t *sched,
                           g4_sonar_id_t id,
                           bool echo_valid,
                           uint16_t dist_mm,
                           bool is_rotating,
                           uint32_t now_ms);

/**
 * @brief Calcola l'eta dell'ultima misura valida del sonar frontale saturata a 255 ms.
 * @param sched  Puntatore allo stato dello scheduler.
 * @param now_ms Timestamp corrente in millisecondi.
 * @return Eta in ms [0..255] (255 se nessuna misura valida ancora ricevuta).
 */
uint8_t g4_sonar_sched_front_age_ms(const g4_sonar_sched_t *sched, uint32_t now_ms);

/**
 * @brief Restituisce la distanza pronta per CAN G4_SONAR_DIST (0..4000 mm; 4000 se N/D).
 * @param sched Puntatore allo stato dello scheduler.
 * @param id    Sonar richiesto.
 * @return Distanza clamped in [0..G4_SONAR_MAX_VALID_MM].
 */
uint16_t g4_sonar_sched_get_can_mm(const g4_sonar_sched_t *sched, g4_sonar_id_t id);

#ifdef __cplusplus
}
#endif

#endif /* G4_SONAR_SCHED_H */
