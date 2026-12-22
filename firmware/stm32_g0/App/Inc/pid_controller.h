/**
 * @file pid_controller.h
 * @brief PID discreto a passo fisso con anti-windup a clamping.
 *
 * u = Kp e + I - Kd dy/dt, con I sommato dopo l'uscita (Eulero in avanti) e la
 * derivata calcolata sulla misura. L'uscita e l'aggiornamento dell'integrale sono
 * due funzioni: tra le due chi usa il PID aggiunge l'anticipo e applica i suoi limiti.
 * Logica pura e rientrante, senza HAL né FreeRTOS.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <stdbool.h>

/** @brief Guadagni del PID, già riferiti al passo Ts. */
typedef struct {
    float kp;    /**< Kp. */
    float ki_ts; /**< Ki * Ts. */
    float kd_ts; /**< Kd / Ts. */
    float i_max; /**< Limite dell'integrale, nei due versi. */
} pid_param_t;

/** @brief Stato di un PID. */
typedef struct {
    float integ;      /**< Termine integrale, nell'unità dell'uscita. */
    float misura_prec; /**< Misura del passo precedente. */
    bool  avviato;    /**< Falso finché non c'è una misura precedente. */
} pid_stato_t;

/**
 * @brief Azzera integrale e memoria della derivata.
 * @param s Stato del PID.
 */
void pid_azzera(pid_stato_t *s);

/**
 * @brief Uscita del PID, senza limiti.
 * @param p      Guadagni.
 * @param s      Stato del PID.
 * @param errore Riferimento meno misura.
 * @param misura Misura, per la derivata.
 * @return Kp e + I - Kd dy/dt.
 */
float pid_uscita(const pid_param_t *p, pid_stato_t *s, float errore, float misura);

/**
 * @brief Aggiorna l'integrale con anti-windup a clamping.
 *
 * L'integrale resta fermo se il comando è stato limitato e l'errore spinge ancora
 * oltre il limite.
 *
 * @param p         Guadagni.
 * @param s         Stato del PID.
 * @param errore    Errore usato in pid_uscita().
 * @param richiesto Comando prima dei limiti.
 * @param applicato Comando dopo i limiti.
 */
void pid_integra(const pid_param_t *p, pid_stato_t *s, float errore, float richiesto,
                 float applicato);

#endif /* PID_CONTROLLER_H */
