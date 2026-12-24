/**
 * @file test_g0_testo.c
 * @brief Prove su host delle righe di testo del G0, confrontate con snprintf.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "g0_testo.h"

#define N_CASUALI (20000U)

static unsigned n_ok;
static unsigned n_tot;

static void uguale(const g0_testo_t *t, const char *atteso, const char *nome)
{
    size_t n = strlen(atteso);

    n_tot++;
    if ((!t->troppo) && (t->len == n) && (memcmp(t->buf, atteso, n) == 0)) {
        n_ok++;
    } else {
        (void)printf("[FAIL] %s: atteso \"%s\", avuto \"%.*s\"\n", nome, atteso, (int)t->len, t->buf);
    }
}

static void verifica(int ok, const char *nome)
{
    n_tot++;
    if (ok != 0) {
        n_ok++;
    } else {
        (void)printf("[FAIL] %s\n", nome);
    }
}

static void prova_numero(uint32_t v)
{
    char a[64];
    char b[64];
    g0_testo_t t;

    g0_testo_inizia(&t, b, (uint16_t)sizeof(b));
    g0_testo_u32(&t, "u=", v);
    g0_testo_i32(&t, " i=", (int32_t)v);
    g0_testo_hex(&t, " x=", v);
    (void)snprintf(a, sizeof(a), "u=%" PRIu32 " i=%" PRId32 " x=%02" PRIX32, v, (int32_t)v, v);
    uguale(&t, a, "numero");
}

static void prova_numeri(void)
{
    static const uint32_t limiti[] = {0U, 1U, 9U, 10U, 15U, 16U, 99U, 100U, 255U, 256U, 65535U, 999999999U,
                                      1000000000U, 0x7FFFFFFFU, 0x80000000U, 0x80000001U, 0xFFFFFFFFU};
    uint32_t v = 0x12345678U;

    for (size_t i = 0U; i < (sizeof(limiti) / sizeof(limiti[0])); i++) {
        prova_numero(limiti[i]);
    }
    for (uint32_t i = 0U; i < N_CASUALI; i++) {
        v ^= v << 13U;
        v ^= v >> 17U;
        v ^= v << 5U;
        prova_numero(v >> (i % 32U));
    }
}

static void prova_stringhe(void)
{
    char b[16];
    g0_testo_t t;

    g0_testo_inizia(&t, b, (uint16_t)sizeof(b));
    uguale(&t, "", "riga vuota");
    g0_testo_str_n(&t, "tDiag", 10U);
    g0_testo_str(&t, "|");
    uguale(&t, "tDiag     |", "riempimento");

    g0_testo_inizia(&t, b, (uint16_t)sizeof(b));
    g0_testo_str_n(&t, "tTelemetry1", 10U);
    uguale(&t, "tTelemetry1", "nome più lungo del campo");

    g0_testo_inizia(&t, b, (uint16_t)sizeof(b));
    g0_testo_str(&t, NULL);
    uguale(&t, "", "stringa assente");
}

static void prova_pieno(void)
{
    char b[9];
    g0_testo_t t;

    (void)memset(b, '#', sizeof(b));
    g0_testo_inizia(&t, b, 8U);
    g0_testo_str(&t, "12345678");
    uguale(&t, "12345678", "buffer pieno esatto");
    g0_testo_u32(&t, "", 9U);
    verifica(t.troppo && (t.len == 8U), "testo troppo lungo segnalato");
    g0_testo_str_n(&t, "a", 10U);
    verifica(t.troppo && (b[8] == '#'), "niente fuori dal buffer");
}

int main(void)
{
    prova_numeri();
    prova_stringhe();
    prova_pieno();
    (void)printf("g0_testo: %u/%u\n", n_ok, n_tot);
    return (n_ok == n_tot) ? EXIT_SUCCESS : EXIT_FAILURE;
}
