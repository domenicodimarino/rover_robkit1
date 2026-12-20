/**
 * @file    g4_sonar_sched.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Implementazione scheduler sequenziale F-L-F-R e diagnostica 3 sonar G4.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g4_sonar_sched.h"

#include <stddef.h>

/**
 * @brief Restituisce il bit di maschera (bit 0=F, 1=L, 2=R) per un sonar.
 * @param id Identificativo sonar.
 * @return Maschera a singolo bit o 0U se invalido.
 */
static uint8_t g4_sonar_bit(g4_sonar_id_t id)
{
    uint8_t bit = 0U;

    if (id == G4_SONAR_ID_FRONT) {
        bit = G4_SONAR_HEALTH_FRONT_BIT;
    } else if (id == G4_SONAR_ID_LEFT) {
        bit = G4_SONAR_HEALTH_LEFT_BIT;
    } else if (id == G4_SONAR_ID_RIGHT) {
        bit = G4_SONAR_HEALTH_RIGHT_BIT;
    } else {
        bit = 0U;
    }

    return bit;
}

void g4_sonar_sched_init(g4_sonar_sched_t *sched)
{
    if (sched != NULL) {
        sched->slot_idx = 0U;
        for (uint8_t i = 0U; i < G4_SONAR_COUNT; i++) {
            sched->dist_mm[i] = G4_SONAR_TIMEOUT_MM;
            sched->prev_dist_mm[i] = G4_SONAR_TIMEOUT_MM;
            sched->consec_timeout[i] = 0U;
            sched->has_valid[i] = false;
            sched->last_valid_ms[i] = 0U;
        }
        sched->sonar_health = (uint8_t)(G4_SONAR_HEALTH_FRONT_BIT |
                                        G4_SONAR_HEALTH_LEFT_BIT |
                                        G4_SONAR_HEALTH_RIGHT_BIT);
        sched->sudden_obs_flags = 0U;
    }
}

g4_sonar_id_t g4_sonar_sched_next_sensor(g4_sonar_sched_t *sched)
{
    static const g4_sonar_id_t k_sonar_seq[G4_SONAR_SEQ_LEN] = {
        G4_SONAR_ID_FRONT,
        G4_SONAR_ID_LEFT,
        G4_SONAR_ID_FRONT,
        G4_SONAR_ID_RIGHT
    };
    g4_sonar_id_t selected = G4_SONAR_ID_FRONT;

    if (sched != NULL) {
        uint8_t cur = sched->slot_idx % G4_SONAR_SEQ_LEN;
        selected = k_sonar_seq[cur];
        sched->slot_idx = (uint8_t)((cur + 1U) % G4_SONAR_SEQ_LEN);
    }

    return selected;
}

void g4_sonar_sched_record_status(g4_sonar_sched_t *sched,
                                  g4_sonar_id_t id,
                                  g4_sonar_read_status_t status,
                                  uint16_t dist_mm,
                                  bool is_rotating,
                                  uint32_t now_ms)
{
    if ((sched != NULL) && ((uint8_t)id < G4_SONAR_COUNT)) {
        uint8_t idx = (uint8_t)id;
        uint8_t bit = g4_sonar_bit(id);
        uint8_t inv_bit = (uint8_t)(~bit);

        if ((status == G4_SONAR_READ_HW_FAULT) ||
            ((status == G4_SONAR_READ_VALID) && (dist_mm == G4_SONAR_TIMEOUT_MM))) {
            if (sched->consec_timeout[idx] < G4_SONAR_FAULT_CONSEC_TO) {
                sched->consec_timeout[idx]++;
            }
            if (sched->consec_timeout[idx] >= G4_SONAR_FAULT_CONSEC_TO) {
                sched->sonar_health &= inv_bit;
            }
            sched->sudden_obs_flags &= inv_bit;
            sched->dist_mm[idx] = G4_SONAR_TIMEOUT_MM;
        } else if (status == G4_SONAR_READ_OPEN_SPACE) {
            /* Spazio aperto (> 4 m): il sensore ha risposto al trigger ed e sano. */
            sched->consec_timeout[idx] = 0U;
            sched->sonar_health |= bit;
            sched->sudden_obs_flags &= inv_bit;
            sched->prev_dist_mm[idx] = sched->dist_mm[idx];
            sched->dist_mm[idx] = (uint16_t)G4_SONAR_MAX_VALID_MM;
            sched->has_valid[idx] = true;
            sched->last_valid_ms[idx] = now_ms;
        } else {
            uint16_t clamped_mm = (dist_mm > G4_SONAR_MAX_VALID_MM)
                                      ? (uint16_t)G4_SONAR_MAX_VALID_MM
                                      : dist_mm;
            uint16_t prev_mm = sched->dist_mm[idx];
            bool sudden = false;

            sched->consec_timeout[idx] = 0U;
            sched->sonar_health |= bit;

            if (!is_rotating) {
                /* Ostacolo improvviso (Spec. Sez. 4.3): compare gia < 700 mm oppure cala >= 300 mm */
                if ((clamped_mm < (uint16_t)ROVER_SONAR_SUDDEN_MM) &&
                    ((!sched->has_valid[idx]) || (prev_mm >= (uint16_t)ROVER_SONAR_SUDDEN_MM))) {
                    sudden = true;
                } else if (sched->has_valid[idx] && (prev_mm != G4_SONAR_TIMEOUT_MM) &&
                           (prev_mm > clamped_mm)) {
                    uint16_t drop_mm = (uint16_t)(prev_mm - clamped_mm);
                    if ((drop_mm >= (uint16_t)ROVER_SONAR_SUDDEN_DELTA_MM) &&
                        (clamped_mm < (uint16_t)ROVER_SONAR_SUDDEN_MM)) {
                        sudden = true;
                    }
                } else {
                    sudden = false;
                }
            }

            if (sudden) {
                sched->sudden_obs_flags |= bit;
            } else {
                sched->sudden_obs_flags &= inv_bit;
            }

            sched->prev_dist_mm[idx] = prev_mm;
            sched->dist_mm[idx] = clamped_mm;
            sched->has_valid[idx] = true;
            sched->last_valid_ms[idx] = now_ms;
        }
    }
}

void g4_sonar_sched_record(g4_sonar_sched_t *sched,
                           g4_sonar_id_t id,
                           bool echo_valid,
                           uint16_t dist_mm,
                           bool is_rotating,
                           uint32_t now_ms)
{
    g4_sonar_read_status_t st =
        (echo_valid && (dist_mm != G4_SONAR_TIMEOUT_MM))
            ? G4_SONAR_READ_VALID
            : G4_SONAR_READ_HW_FAULT;

    g4_sonar_sched_record_status(sched, id, st, dist_mm, is_rotating, now_ms);
}

uint8_t g4_sonar_sched_front_age_ms(const g4_sonar_sched_t *sched, uint32_t now_ms)
{
    uint8_t age_out = G4_SONAR_AGE_MAX_MS;

    if ((sched != NULL) && sched->has_valid[(uint8_t)G4_SONAR_ID_FRONT]) {
        uint32_t last_ms = sched->last_valid_ms[(uint8_t)G4_SONAR_ID_FRONT];
        if (now_ms >= last_ms) {
            uint32_t diff_ms = now_ms - last_ms;
            if (diff_ms >= (uint32_t)G4_SONAR_AGE_MAX_MS) {
                age_out = G4_SONAR_AGE_MAX_MS;
            } else {
                age_out = (uint8_t)diff_ms;
            }
        } else {
            age_out = 0U;
        }
    }

    return age_out;
}

uint16_t g4_sonar_sched_get_can_mm(const g4_sonar_sched_t *sched, g4_sonar_id_t id)
{
    uint16_t out_mm = (uint16_t)G4_SONAR_MAX_VALID_MM;

    if ((sched != NULL) && ((uint8_t)id < G4_SONAR_COUNT)) {
        uint16_t cur = sched->dist_mm[(uint8_t)id];
        if (cur < (uint16_t)G4_SONAR_MAX_VALID_MM) {
            out_mm = cur;
        }
    }

    return out_mm;
}
