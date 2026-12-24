/**
 * @file g0_testo.c
 * @brief Righe di testo per la seriale di debug, senza stdio.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "g0_testo.h"

#include <stddef.h>

/* Cifre di un uint32_t in base 10 */
#define G0_CIFRE_MAX (10U)

static void g0_testo_car(g0_testo_t *t, char c)
{
    if (t->len < t->cap) {
        t->buf[t->len] = c;
        t->len++;
    } else {
        t->troppo = true;
    }
}

/* Cifre di v nella base indicata, con zeri davanti fino a n_min */
static void g0_testo_cifre(g0_testo_t *t, uint32_t v, uint32_t base, uint32_t n_min)
{
    static const char cifre[] = "0123456789ABCDEF";
    char tmp[G0_CIFRE_MAX];
    uint32_t resto = v;
    uint32_t n = 0U;

    do {
        tmp[n] = cifre[resto % base];
        resto /= base;
        n++;
    } while (((resto != 0U) || (n < n_min)) && (n < G0_CIFRE_MAX));

    while (n > 0U) {
        n--;
        g0_testo_car(t, tmp[n]);
    }
}

void g0_testo_inizia(g0_testo_t *t, char *buf, uint16_t cap)
{
    t->buf = buf;
    t->cap = cap;
    t->len = 0U;
    t->troppo = false;
}

void g0_testo_str(g0_testo_t *t, const char *s)
{
    if (s != NULL) {
        for (uint32_t i = 0U; s[i] != '\0'; i++) {
            g0_testo_car(t, s[i]);
        }
    }
}

void g0_testo_str_n(g0_testo_t *t, const char *s, uint16_t n)
{
    uint32_t fine = (uint32_t)t->len + n;

    g0_testo_str(t, s);
    while ((t->len < fine) && (!t->troppo)) {
        g0_testo_car(t, ' ');
    }
}

void g0_testo_u32(g0_testo_t *t, const char *nome, uint32_t v)
{
    g0_testo_str(t, nome);
    g0_testo_cifre(t, v, 10U, 1U);
}

void g0_testo_i32(g0_testo_t *t, const char *nome, int32_t v)
{
    uint32_t modulo = (uint32_t)v;

    g0_testo_str(t, nome);
    if (v < 0) {
        g0_testo_car(t, '-');
        modulo = 0U - modulo;
    }
    g0_testo_cifre(t, modulo, 10U, 1U);
}

void g0_testo_hex(g0_testo_t *t, const char *nome, uint32_t v)
{
    g0_testo_str(t, nome);
    g0_testo_cifre(t, v, 16U, 2U);
}
