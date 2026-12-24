/**
 * @file g0_testo.h
 * @brief Righe di testo per la seriale di debug, senza stdio.
 *
 * Logica pura, senza HAL né FreeRTOS, solo interi. La riga non è terminata da zero.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G0_TESTO_H
#define G0_TESTO_H

#include <stdbool.h>
#include <stdint.h>

/** @brief Riga in costruzione. */
typedef struct {
    char    *buf;    /**< Buffer della riga. */
    uint16_t cap;    /**< Dimensione del buffer. */
    uint16_t len;    /**< Caratteri scritti. */
    bool     troppo; /**< Il testo non ci stava: la riga è incompleta. */
} g0_testo_t;

/** @brief Comincia una riga vuota in buf. */
void g0_testo_inizia(g0_testo_t *t, char *buf, uint16_t cap);

/** @brief Aggiunge una stringa. */
void g0_testo_str(g0_testo_t *t, const char *s);

/** @brief Aggiunge una stringa e la completa con spazi fino a n caratteri. */
void g0_testo_str_n(g0_testo_t *t, const char *s, uint16_t n);

/** @brief Aggiunge un'etichetta e un numero senza segno. */
void g0_testo_u32(g0_testo_t *t, const char *nome, uint32_t v);

/** @brief Aggiunge un'etichetta e un numero con segno. */
void g0_testo_i32(g0_testo_t *t, const char *nome, int32_t v);

/** @brief Aggiunge un'etichetta e un numero esadecimale maiuscolo, almeno due cifre. */
void g0_testo_hex(g0_testo_t *t, const char *nome, uint32_t v);

#endif /* G0_TESTO_H */
