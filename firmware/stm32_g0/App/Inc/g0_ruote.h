/**
 * @file g0_ruote.h
 * @brief Controllo di velocità delle due ruote: anticipo, PID, stacco e limiti del duty.
 *
 * Il progetto dei guadagni è in models/matlab_stateflow/g0/run_g0_pid_progetto.m.
 * Logica pura, senza HAL né FreeRTOS; si chiama ogni 10 ms.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G0_RUOTE_H
#define G0_RUOTE_H

#include <stdbool.h>
#include <stdint.h>

#include "pid_controller.h"

/** @brief Stato di una ruota. */
typedef struct {
    pid_stato_t pid;
    float   rif_prec;  /**< Riferimento del passo precedente [rad/s]. */
    float   rif_fil;   /**< Riferimento filtrato, seguito dal PID [rad/s]. */
    uint8_t n_fermo;   /**< Periodi di fila senza moto. */
    bool    bloccata;  /**< La ruota non è partita: duty zero fino al riferimento nullo. */
} g0_ruota_t;

/** @brief Stato del controllo. */
typedef struct {
    g0_ruota_t r; /**< Destra. */
    g0_ruota_t l; /**< Sinistra. */
} g0_ruote_t;

/** @brief Ingressi di un passo. */
typedef struct {
    bool  attivo;  /**< Falso: controllo azzerato e duty zero. */
    float w_rif_r; /**< Velocità richiesta, destra [rad/s]. */
    float w_rif_l; /**< Velocità richiesta, sinistra [rad/s]. */
    float vel_r;   /**< Velocità misurata, destra [conteggi/s]. */
    float vel_l;   /**< Velocità misurata, sinistra [conteggi/s]. */
    bool  esame_r; /**< Encoder destro in esame: i periodi senza moto non si contano. */
    bool  esame_l; /**< Encoder sinistro in esame. */
} g0_ruote_in_t;

/** @brief Uscite di un passo. Duty in [-0,9, 0,9], positivo = avanti. */
typedef struct {
    float duty_r;
    float duty_l;
    bool  saturo_r;   /**< Duty limitato in questo passo. */
    bool  saturo_l;
    bool  bloccata_r; /**< Ruota ferma nonostante lo stacco. */
    bool  bloccata_l;
} g0_ruote_out_t;

/**
 * @brief Azzera il controllo delle due ruote.
 * @param s Stato del controllo.
 */
void g0_ruote_init(g0_ruote_t *s);

/**
 * @brief Un passo del controllo delle due ruote.
 *
 * Se una ruota è bloccata si fermano tutte e due, per non girare su sé stessi.
 *
 * @param s   Stato del controllo.
 * @param in  Riferimenti e velocità misurate.
 * @param out Duty e segnalazioni.
 */
void g0_ruote_passo(g0_ruote_t *s, const g0_ruote_in_t *in, g0_ruote_out_t *out);

#endif /* G0_RUOTE_H */
