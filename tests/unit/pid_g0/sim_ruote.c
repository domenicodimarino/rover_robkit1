/**
 * @file sim_ruote.c
 * @brief Anello chiuso su PC: rampe, uniciclo, controllo delle ruote e driver veri, con un
 *        modello delle ruote (primo ordine, attrito, stacco da ferma, conteggi interi).
 *
 * L'anello è chiuso da g0_ruote; g0_motor_ctrl (generato) riceve gli stessi ingressi e deve
 * dare le stesse uscite. Ogni prova copre gli estremi di K, tau, stacco e attrito. Obiettivi da 0,10 m/s in su: sovraelongazione entro il 10%,
 * assestamento al 5% entro 0,30 s dalla fine della rampa, errore a regime entro l'1%.
 * Sono richiesti sulle medie misurate al banco; sugli intervalli più larghi si richiede
 * solo l'errore a regime, e la tabella segna dove gli altri due non sono rispettati.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "g0_motor_ctrl.h"
#include "g0_motor_driver.h"
#include "g0_ruote.h"
#include "rover_braking_ramps.h"
#include "rover_unicycle.h"

#define TS       (0.01)
#define RAGGIO   (0.0325)
#define PI_GRECO (3.14159265358979323846)
#define CONT_RAD (1092.0 / (2.0 * PI_GRECO))
#define PASSI    (520)

typedef struct {
    double k;       /* rad/s per duty 1 */
    double tau;     /* s */
    double stacco;  /* duty di partenza da ferma */
    double attrito; /* duty perso in moto */
} motore_t;

typedef struct {
    double w;
    double pos;
} ruota_t;

typedef struct {
    double sovra;
    double assest;
    double errore;
} misura_t;

static double w_storia[PASSI][2];
static double scarto;       /* duty: a mano meno generato, sugli stessi ingressi */
static int segnali_diversi; /* periodi con saturo o bloccata diversi */

/** @brief 10 ms di una ruota, a passi di 1 ms. */
static void muovi(ruota_t *r, const motore_t *m, double u)
{
    for (int i = 0; i < 10; i++) {
        if (((fabs(r->w) < 0.05) && (fabs(u) <= m->stacco)) || ((fabs(u) < 0.13) && (fabs(r->w) < 0.45))) {
            r->w = 0.0;
        } else {
            const double base = (fabs(r->w) >= 0.05) ? r->w : u;
            const double verso = (base > 0.0) ? 1.0 : -1.0;
            const double n = r->w + ((((m->k * (u - (m->attrito * verso))) - r->w) / m->tau) * 0.001);

            r->w = ((n * r->w) < 0.0) ? 0.0 : n;
        }
        r->pos += r->w * 0.001;
    }
}

static uint16_t contatore(double pos)
{
    return (uint16_t)((uint32_t)(int32_t)(-floor(pos * CONT_RAD)) & 0xFFFFU);
}

/** @brief Una corsa: v0 dal passo 10, v1 dal passo i1, con la rotazione omega. */
static void corsa(const motore_t m[2], double v0, double v1, double omega, int i1)
{
    static g0_ruote_t stato;
    ruota_t r[2] = {{0.0, 0.0}, {0.0, 0.0}};
    g0_ruote_out_t y;

    (void)memset(&g0_motor_driver_DW, 0, sizeof(g0_motor_driver_DW));
    (void)memset(&g0_motor_driver_Y, 0, sizeof(g0_motor_driver_Y));
    (void)memset(&g0_motor_ctrl_DW, 0, sizeof(g0_motor_ctrl_DW));
    (void)memset(&g0_motor_ctrl_Y, 0, sizeof(g0_motor_ctrl_Y));
    (void)memset(&rover_braking_ramps_DW, 0, sizeof(rover_braking_ramps_DW));
    g0_motor_driver_initialize();
    g0_ruote_init(&stato);

    for (int k = 0; k < PASSI; k++) {
        double u[2];

        rover_braking_ramps_U.v_target_ms = (float)((k >= i1) ? v1 : ((k >= 10) ? v0 : 0.0));
        rover_braking_ramps_U.omega_target_rads = (float)((k >= 10) ? omega : 0.0);
        rover_braking_ramps_step();
        rover_unicycle_U.v_cmd = rover_braking_ramps_Y.v_ramp_ms;
        rover_unicycle_U.omega_cmd = rover_braking_ramps_Y.omega_ramp_rads;
        rover_unicycle_step();

        {
            const g0_ruote_in_t in = {true, rover_unicycle_Y.omega_R_ref, rover_unicycle_Y.omega_L_ref,
                                      g0_motor_driver_Y.vel_r, g0_motor_driver_Y.vel_l, false, false};

            g0_ruote_passo(&stato, &in, &y);
            g0_motor_ctrl_U.attivo = in.attivo;
            g0_motor_ctrl_U.w_rif_r = in.w_rif_r;
            g0_motor_ctrl_U.w_rif_l = in.w_rif_l;
            g0_motor_ctrl_U.vel_r = in.vel_r;
            g0_motor_ctrl_U.vel_l = in.vel_l;
            g0_motor_ctrl_U.esame_r = in.esame_r;
            g0_motor_ctrl_U.esame_l = in.esame_l;
            g0_motor_ctrl_step();
        }
        scarto = fmax(scarto, fabs((double)y.duty_r - (double)g0_motor_ctrl_Y.duty_r));
        scarto = fmax(scarto, fabs((double)y.duty_l - (double)g0_motor_ctrl_Y.duty_l));
        if ((y.bloccata_r != g0_motor_ctrl_Y.bloccata_r) || (y.bloccata_l != g0_motor_ctrl_Y.bloccata_l) ||
            (y.saturo_r != g0_motor_ctrl_Y.saturo_r) || (y.saturo_l != g0_motor_ctrl_Y.saturo_l)) {
            segnali_diversi++;
        }
        g0_motor_driver_U.enable = true;
        g0_motor_driver_U.a_modulato = true;
        g0_motor_driver_U.salto_a = 0.4F;
        g0_motor_driver_U.duty_r = y.duty_r;
        g0_motor_driver_U.duty_l = y.duty_l;
        g0_motor_driver_U.cmd_seq++;
        g0_motor_driver_U.enc_r = contatore(r[0].pos);
        g0_motor_driver_U.enc_l = contatore(r[1].pos);
        g0_motor_driver_step();

        u[0] = g0_motor_driver_Y.mod_a ? (((2.0 * g0_motor_driver_Y.ccr_ph_a) / 6400.0) - 1.0) : 0.0;
        u[1] = (double)g0_motor_driver_Y.ccr_b / 49960.0;
        u[1] = g0_motor_driver_Y.ph_b ? -u[1] : u[1];
        for (int i = 0; i < 2; i++) {
            muovi(&r[i], &m[i], u[i]);
            w_storia[k][i] = r[i].w;
        }
    }
}

/** @brief Peggiore delle due ruote rispetto a v1, dal passo i1. */
static misura_t misura(double v0, double v1, int i1)
{
    const double rif = v1 / RAGGIO;
    const double salto = (v1 > v0) ? 1.0 : -1.0;
    misura_t m = {0.0, 0.0, 0.0};

    for (int i = 0; i < 2; i++) {
        double somma = 0.0;
        int fuori = i1 - 1;

        for (int k = i1; k < PASSI; k++) {
            m.sovra = fmax(m.sovra, (100.0 * salto * (w_storia[k][i] - rif)) / fabs(rif));
            if (fabs((w_storia[k][i] / rif) - 1.0) > 0.05) {
                fuori = k;
            }
            if (k >= (PASSI - 100)) {
                somma += w_storia[k][i];
            }
        }
        m.assest = fmax(m.assest, ((fuori - i1 + 1) * TS) - (fabs(v1 - v0) / 0.5));
        m.errore = fmax(m.errore, 100.0 * fabs((somma / (100.0 * rif)) - 1.0));
    }
    return m;
}

typedef struct {
    const char *nome;
    double k[3];
    double tau[2];
    double attrito[2];
    bool obiettivi; /* gli obiettivi devono essere rispettati */
} griglia_t;

int main(void)
{
    static const double PROVE[8][2] = {{0.0, 0.05}, {0.0, 0.10}, {0.0, 0.15}, {0.0, 0.20},
                                       {0.0, -0.10}, {0.10, 0.20}, {0.20, 0.10}, {0.15, -0.15}};
    static const griglia_t GRIGLIE[4] = {
        {"medie del banco", {8.4, 8.8, 9.5}, {0.05, 0.09}, {0.08, 0.11}, true},
        {"tau fino a 0,10 s", {7.9, 9.0, 10.7}, {0.039, 0.10}, {0.06, 0.11}, false},
        {"tau fino a 0,155 s", {7.9, 9.0, 10.7}, {0.039, 0.155}, {0.06, 0.11}, false},
        {"tau fino a 0,20 s", {7.9, 9.0, 10.7}, {0.039, 0.20}, {0.06, 0.11}, false}};
    static const double STACCO[2] = {0.25, 0.35};
    static const double CURVE[4][2] = {{0.0, 2.0}, {0.0, -2.0}, {0.20, 2.0}, {-0.10, 1.0}};
    static const double PASSO = 0.135;
    int corse = 0;
    int falliti = 0;

    for (int g = 0; g < 4; g++) {
        const griglia_t *gr = &GRIGLIE[g];

        (void)printf("%s\n  prova [m/s]      sovra    assest   errore\n", gr->nome);
        for (int p = 0; p < 8; p++) {
            const double v0 = PROVE[p][0];
            const double v1 = PROVE[p][1];
            const int i1 = (fabs(v0) > 0.0) ? 210 : 10;
            misura_t peggio = {0.0, 0.0, 0.0};
            bool dentro;
            bool ok;

            for (int i = 0; i < 24; i++) {
                const int o = 23 - i;
                const motore_t m[2] = {
                    {gr->k[i % 3], gr->tau[(i / 3) % 2], STACCO[(i / 6) % 2], gr->attrito[i / 12]},
                    {gr->k[o % 3], gr->tau[(o / 3) % 2], STACCO[(o / 6) % 2], gr->attrito[o / 12]}};
                misura_t x;

                corsa(m, v0, v1, 0.0, i1);
                x = misura(v0, v1, i1);
                peggio.sovra = fmax(peggio.sovra, x.sovra);
                peggio.assest = fmax(peggio.assest, x.assest);
                peggio.errore = fmax(peggio.errore, x.errore);
                corse++;
            }
            dentro = (peggio.sovra <= 10.0) && (peggio.assest <= 0.305);
            ok = (peggio.errore <= 1.0) && ((fabs(v1) < 0.10) || (!gr->obiettivi) || dentro);
            if (!ok) {
                falliti++;
            }
            (void)printf("  %5.2f -> %5.2f  %6.1f%%  %6.2f s  %6.2f%%  %s\n", v0, v1, peggio.sovra, peggio.assest,
                         peggio.errore, (!ok) ? "FAIL" : (dentro ? "ok" : "oltre gli obiettivi"));
        }
    }
    /* Rotazione sul posto e curve; oltre 0,20 m/s le due ruote si riducono in proporzione */
    (void)printf("curve\n  v [m/s]  omega [rad/s]  destra e sinistra [m/s]\n");
    for (int c = 0; c < 4; c++) {
        const motore_t m[2] = {{8.8, 0.07, 0.30, 0.095}, {9.3, 0.06, 0.30, 0.095}};
        double atteso[2] = {CURVE[c][0] + ((CURVE[c][1] * PASSO) / 2.0), CURVE[c][0] - ((CURVE[c][1] * PASSO) / 2.0)};
        const double massimo = fmax(fabs(atteso[0]), fabs(atteso[1]));
        double media[2] = {0.0, 0.0};
        bool ok = true;

        corsa(m, CURVE[c][0], CURVE[c][0], CURVE[c][1], 10);
        for (int r = 0; r < 2; r++) {
            atteso[r] *= (massimo > 0.20) ? (0.20 / massimo) : 1.0;
            for (int k = PASSI - 100; k < PASSI; k++) {
                media[r] += (w_storia[k][r] * RAGGIO) / 100.0;
            }
            ok = ok && (fabs((media[r] / atteso[r]) - 1.0) <= 0.01);
        }
        corse++;
        if (!ok) {
            falliti++;
        }
        (void)printf("  %5.2f    %5.1f          %.3f  %.3f  %s\n", CURVE[c][0], CURVE[c][1], media[0], media[1],
                     ok ? "ok" : "FAIL");
    }

    if ((scarto > 1.0e-5) || (segnali_diversi != 0)) {
        falliti++;
    }
    (void)printf("Confronto con g0_motor_ctrl, %d corse sugli stessi ingressi: scarto massimo %.1e di duty, "
                 "segnalazioni diverse %d\n", corse, scarto, segnali_diversi);
    (void)printf("[%s] anello chiuso\n", (falliti == 0) ? "PASS" : "FAIL");
    return (falliti == 0) ? 0 : 1;
}
