/**
 * @file test_g0_fdir_anello.c
 * @brief Prova in anello chiuso dei guasti del G0: codice generato di g0_fdir, rampe,
 *        uniciclo, controllo delle ruote e g0_motor_driver, nell'ordine di tMotor, con un
 *        modello delle due ruote (primo ordine, attrito, stacco) e del giroscopio.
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

#include "g0_fdir/g0_fdir.h"
#include "g0_motor_ctrl/g0_motor_ctrl.h"
#include "g0_motor_driver/g0_motor_driver.h"
#include "g0_ruote.h"
#include "rover_braking_ramps/rover_braking_ramps.h"
#include "rover_unicycle/rover_unicycle.h"

#define DX          (0U)
#define SX          (1U)
#define RAGGIO      (0.0325)
#define PASSO       (0.135)
#define CONT_PER_RAD (1092.0 / 6.283185307179586)

#define BIT_DRIVER  (0x03U)
#define BIT_ENC_SX  (0x04U)
#define BIT_ENC_DX  (0x08U)
#define BIT_FERMA_SX (0x10U)
#define BIT_FERMA_DX (0x20U)
#define BIT_IMU     (0x40U)
#define BIT_TENSIONE (0x80U)

/* 1 = controllo generato (g0_motor_ctrl), 0 = scritto a mano (g0_ruote) */
#ifndef PID_GENERATO
#define PID_GENERATO (0)
#endif

/** @brief Ruota: G(s) = K/(tau s + 1) con attrito e duty minimo per partire da ferma. */
typedef struct {
    double k;
    double tau;
    double stacco;
    double attrito;
    double w;
    double pos;
    bool bloccata;
    bool encoder_guasto;
    uint16_t enc;
} ruota_t;

/** @brief Condizioni della prova. */
typedef struct {
    ruota_t ruote[2];
    double gyro_errore;
    float gyro;
    bool sollevato;
    bool imu_guasta;
    bool linea_alta;
    uint16_t vbatt_mv;
    uint16_t seq;
    uint32_t k;
    uint8_t visti;
    int32_t strada; /**< Conteggi destra meno sinistra, come per l'odometria. */
} banco_t;

static g0_ruote_out_t ctrl; /* uscite del controllo in prova */
#if (PID_GENERATO == 0)
static g0_ruote_t stato_pid;
#endif

static void riparti(banco_t *b, double k, double tau, double stacco, double attrito)
{
    const ruota_t r = { k, tau, stacco, attrito, 0.0, 0.0, false, false, 0U };

    (void)memset(b, 0, sizeof(*b));
    b->ruote[DX] = r;
    b->ruote[SX] = r;
    b->linea_alta = true;
    b->vbatt_mv = 6000U;

    (void)memset(&g0_fdir_DW, 0, sizeof(g0_fdir_DW));
    (void)memset(&g0_fdir_B, 0, sizeof(g0_fdir_B));
    (void)memset(&g0_motor_ctrl_DW, 0, sizeof(g0_motor_ctrl_DW));
    (void)memset(&g0_motor_ctrl_Y, 0, sizeof(g0_motor_ctrl_Y));
    (void)memset(&g0_motor_driver_DW, 0, sizeof(g0_motor_driver_DW));
    (void)memset(&g0_motor_driver_Y, 0, sizeof(g0_motor_driver_Y));
    (void)memset(&rover_unicycle_Y, 0, sizeof(rover_unicycle_Y));
    g0_fdir_initialize();
    rover_braking_ramps_initialize();
    rover_unicycle_initialize();
    g0_motor_ctrl_initialize();
#if (PID_GENERATO == 0)
    g0_ruote_init(&stato_pid);
#endif
    (void)memset(&ctrl, 0, sizeof(ctrl));
    g0_motor_driver_initialize();
    rover_braking_ramps_U.reset_ramp = true;
    rover_braking_ramps_step();
}

static void muovi_ruota(ruota_t *r, double duty)
{
    for (uint32_t i = 0U; i < 10U; i++) {
        const bool ferma = fabs(r->w) < 0.05;

        if (r->bloccata || (ferma && (fabs(duty) <= r->stacco)) ||
            ((fabs(duty) < 0.13) && (fabs(r->w) < 0.45))) {
            r->w = 0.0;
        } else {
            const double verso = copysign(1.0, ferma ? duty : r->w);
            const double n = r->w + ((((r->k * (duty - (r->attrito * verso))) - r->w) / r->tau) * 0.001);
            r->w = ((n * r->w) < 0.0) ? 0.0 : n;
        }
        r->pos += r->w * 0.001;
    }
    if (!r->encoder_guasto) {
        /* In avanti i contatori scendono */
        const int32_t conteggi = (int32_t)floor(-r->pos * CONT_PER_RAD);
        const uint32_t contatore = (uint32_t)conteggi;
        r->enc = (uint16_t)(contatore & 0xFFFFU);
    }
}

/** @brief Un periodo di tMotor e il movimento delle ruote nei 10 ms successivi. */
static void passo(banco_t *b, float v, float omega)
{
    double duty_dx = 0.0;
    double duty_sx;

    g0_fdir_U.stby = g0_motor_driver_Y.stby;
    g0_fdir_U.linea_alta = b->linea_alta;
    g0_fdir_U.vbatt_mv = b->vbatt_mv;
    g0_fdir_U.imu_guasta = b->imu_guasta;
    g0_fdir_U.gyro_z = b->gyro;
    g0_fdir_U.vel_r = g0_motor_driver_Y.vel_r;
    g0_fdir_U.vel_l = g0_motor_driver_Y.vel_l;
    g0_fdir_U.ticks_r = g0_motor_driver_Y.ticks_r;
    g0_fdir_U.ticks_l = g0_motor_driver_Y.ticks_l;
    g0_fdir_U.w_rif_r = rover_unicycle_Y.omega_R_ref;
    g0_fdir_U.w_rif_l = rover_unicycle_Y.omega_L_ref;
    g0_fdir_U.bloccata_r = ctrl.bloccata_r;
    g0_fdir_U.bloccata_l = ctrl.bloccata_l;
    g0_fdir_U.v_cmd = v;
    g0_fdir_U.omega_cmd = omega;
    g0_fdir_step();
    b->visti |= g0_fdir_Y.guasti;
    b->strada += (int32_t)g0_fdir_Y.conteggi_r - (int32_t)g0_fdir_Y.conteggi_l;

    rover_braking_ramps_U.reset_ramp = g0_fdir_Y.ferma;
    rover_braking_ramps_U.v_target_ms = g0_fdir_Y.v_rif;
    rover_braking_ramps_U.omega_target_rads = g0_fdir_Y.omega_rif;
    rover_braking_ramps_U.brake_mode = 0U;
    rover_braking_ramps_step();
    rover_unicycle_U.v_cmd = rover_braking_ramps_Y.v_ramp_ms;
    rover_unicycle_U.omega_cmd = rover_braking_ramps_Y.omega_ramp_rads;
    rover_unicycle_step();
#if (PID_GENERATO != 0)
    g0_motor_ctrl_U.attivo = !g0_fdir_Y.ferma;
    g0_motor_ctrl_U.w_rif_r = rover_unicycle_Y.omega_R_ref;
    g0_motor_ctrl_U.w_rif_l = rover_unicycle_Y.omega_L_ref;
    g0_motor_ctrl_U.vel_r = g0_fdir_Y.vel_ruota_r;
    g0_motor_ctrl_U.vel_l = g0_fdir_Y.vel_ruota_l;
    g0_motor_ctrl_U.esame_r = g0_fdir_Y.esame_r;
    g0_motor_ctrl_U.esame_l = g0_fdir_Y.esame_l;
    g0_motor_ctrl_step();
    ctrl.duty_r = g0_motor_ctrl_Y.duty_r;
    ctrl.duty_l = g0_motor_ctrl_Y.duty_l;
    ctrl.bloccata_r = g0_motor_ctrl_Y.bloccata_r;
    ctrl.bloccata_l = g0_motor_ctrl_Y.bloccata_l;
#else
    {
        const g0_ruote_in_t in = {.attivo = !g0_fdir_Y.ferma,
                                  .w_rif_r = rover_unicycle_Y.omega_R_ref,
                                  .w_rif_l = rover_unicycle_Y.omega_L_ref,
                                  .vel_r = g0_fdir_Y.vel_ruota_r,
                                  .vel_l = g0_fdir_Y.vel_ruota_l,
                                  .esame_r = g0_fdir_Y.esame_r,
                                  .esame_l = g0_fdir_Y.esame_l};
        g0_ruote_passo(&stato_pid, &in, &ctrl);
    }
#endif

    b->seq++;
    g0_motor_driver_U.enable = !g0_fdir_Y.ferma;
    g0_motor_driver_U.duty_r = ctrl.duty_r;
    g0_motor_driver_U.duty_l = ctrl.duty_l;
    g0_motor_driver_U.cmd_seq = b->seq;
    g0_motor_driver_U.a_modulato = true;
    g0_motor_driver_U.salto_a = 0.4F;
    g0_motor_driver_U.enc_r = b->ruote[DX].enc;
    g0_motor_driver_U.enc_l = b->ruote[SX].enc;
    g0_motor_driver_step();

    if (g0_motor_driver_Y.mod_a) {
        duty_dx = ((2.0 * (double)g0_motor_driver_Y.ccr_ph_a) / 6400.0) - 1.0;
    }
    duty_sx = (double)g0_motor_driver_Y.ccr_b / 49960.0;
    if (g0_motor_driver_Y.ph_b) {
        duty_sx = -duty_sx;
    }
    muovi_ruota(&b->ruote[DX], duty_dx);
    muovi_ruota(&b->ruote[SX], duty_sx);

    /* Il giroscopio si legge ogni 20 ms */
    b->k++;
    if ((b->k % 2U) == 0U) {
        const double giro = (b->ruote[DX].w - b->ruote[SX].w) * (RAGGIO / PASSO);
        b->gyro = (float)((b->sollevato ? 0.0 : giro) + b->gyro_errore);
    }
}

static void corri(banco_t *b, float v, float omega, uint32_t periodi)
{
    for (uint32_t i = 0U; i < periodi; i++) {
        passo(b, v, omega);
    }
}

static double vel(const banco_t *b, uint32_t ruota)
{
    return b->ruote[ruota].w * RAGGIO;
}

static bool ferme(const banco_t *b)
{
    return (fabs(b->ruote[DX].w) <= 0.0) && (fabs(b->ruote[SX].w) <= 0.0);
}

static uint32_t esito(const char *nome, bool ok, const banco_t *b)
{
    (void)printf("[%s] %s: bit 0x%02x, destra %.3f, sinistra %.3f m/s\n", ok ? "PASS" : "FAIL", nome,
                 (unsigned int)b->visti, vel(b, DX), vel(b, SX));
    return ok ? 0U : 1U;
}

/** @brief Marcia, curve, rotazione e inversioni senza guasti, agli estremi delle ruote. */
static uint32_t prova_regolare(void)
{
    static const double K[3] = { 8.4, 9.0, 9.5 };
    static const double TAU[3] = { 0.05, 0.07, 0.10 };
    static const double STACCO[2] = { 0.25, 0.35 };
    static const float V[8] = { 0.03F, 0.10F, 0.20F, -0.10F, 0.0F, 0.0F, 0.15F, 0.0F };
    static const float OMEGA[8] = { 0.0F, 0.5F, 0.0F, 0.0F, 2.0F, -2.0F, 1.0F, 0.0F };
    uint32_t falsi = 0U;
    uint32_t corse = 0U;

    for (uint32_t i = 0U; i < (81U * 4U * 2U); i++) {
        banco_t b;

        riparti(&b, K[i % 3U], TAU[(i / 3U) % 3U], STACCO[(i / 81U) % 2U], 0.095);
        b.ruote[SX].k = K[(i / 9U) % 3U];
        b.ruote[SX].tau = TAU[(i / 27U) % 3U];
        b.ruote[SX].stacco = STACCO[(i / 162U) % 2U];
        b.gyro_errore = ((i % 2U) == 0U) ? 0.035 : -0.035;
        b.sollevato = (i >= 324U);
        for (uint32_t j = 0U; j < 8U; j++) {
            corri(&b, V[j], OMEGA[j], 150U);
        }
        corse++;
        if (b.visti != 0U) {
            falsi++;
        }
    }
    (void)printf("[%s] nessun falso allarme: %u corse, %u con guasti\n", (falsi == 0U) ? "PASS" : "FAIL",
                 (unsigned int)corse, (unsigned int)falsi);
    return falsi;
}

/** @brief Comando di una prova degli encoder. */
typedef struct {
    float v;
    float omega;
    bool da_ferma;
} caso_t;

/**
 * @brief Un encoder guasto, in marcia o già da fermo: segnalato solo quello, nessuno stop,
 *        velocità vere entro 12 mm/s dalle attese, conteggi fermi a rover fermo.
 */
static bool encoder_ok(banco_t *b, uint32_t ruota, const caso_t *c)
{
    const uint8_t bit = (ruota == DX) ? BIT_ENC_DX : BIT_ENC_SX;
    const float scala = fminf(1.0F, 0.06F / (fabsf(c->v) + (0.0675F * fabsf(c->omega))));
    const double att_dx = (double)(scala * (c->v + (0.0675F * c->omega)));
    const double att_sx = (double)(scala * (c->v - (0.0675F * c->omega)));
    int32_t strada;
    bool ok;

    if (!c->da_ferma) {
        corri(b, c->v, c->omega, 200U);
    }
    b->ruote[ruota].encoder_guasto = true;
    corri(b, c->v, c->omega, 100U);
    ok = (g0_fdir_Y.guasti == bit);
    corri(b, c->v, c->omega, 400U);
    ok = ok && (b->visti == bit) && (!g0_fdir_Y.ferma) &&
         (fabs(vel(b, DX) - att_dx) < 0.012) && (fabs(vel(b, SX) - att_sx) < 0.012);
    corri(b, 0.0F, 0.0F, 100U);
    strada = b->strada;
    corri(b, 0.0F, 0.0F, 500U);
    return ok && ferme(b) && (b->strada == strada) && (b->visti == bit);
}

/** @brief Encoder guasti con tutte le ruote della griglia, anche diverse tra loro. */
static uint32_t prova_encoder(void)
{
    static const caso_t CASI[10] = {
        { 0.20F, 0.0F, false }, { -0.15F, 0.0F, false }, { 0.0F, 2.0F, false }, { 0.10F, 1.0F, false },
        { 0.04F, 0.0F, false }, { 0.10F, 0.0F, true },   { 0.04F, 0.0F, true }, { 0.0F, 2.0F, true },
        { 0.0F, -1.0F, true },  { 0.20F, 1.0F, true }
    };
    static const double K[3] = { 6.3, 8.4, 9.5 };
    static const double TAU[3] = { 0.05, 0.07, 0.10 };
    static const double STACCO[2] = { 0.25, 0.35 };
    uint32_t falliti = 0U;

    for (uint32_t c = 0U; c < 10U; c++) {
        for (uint32_t r = DX; r <= SX; r++) {
            uint32_t no = 0U;

            for (uint32_t i = 0U; i < 216U; i++) {
                banco_t b;

                riparti(&b, K[i % 3U], TAU[(i / 3U) % 3U], STACCO[(i / 9U) % 2U], 0.095);
                b.ruote[SX].tau = TAU[(i / 18U) % 3U];
                b.ruote[SX].stacco = STACCO[(i / 54U) % 2U];
                b.gyro_errore = ((i / 108U) == 0U) ? 0.017 : -0.017;
                if (!encoder_ok(&b, r, &CASI[c])) {
                    if (no == 0U) {
                        (void)printf("       primo: i=%u bit 0x%02x, destra %.3f, sinistra %.3f\n", (unsigned int)i,
                                     (unsigned int)b.visti, vel(&b, DX), vel(&b, SX));
                    }
                    no++;
                }
            }
            (void)printf("[%s] encoder %s, %.2f m/s e %.1f rad/s%s: %u/216\n", (no == 0U) ? "PASS" : "FAIL",
                         (r == DX) ? "destro" : "sinistro", (double)CASI[c].v, (double)CASI[c].omega,
                         CASI[c].da_ferma ? " da ferma" : "", (unsigned int)(216U - no));
            falliti += no;
        }
    }
    return falliti;
}

/** @brief Ruota davvero bloccata a terra, in marcia o da ferma: stop e solo il suo bit. */
static uint32_t prova_bloccata(void)
{
    static const caso_t CASI[6] = {
        { 0.20F, 0.0F, false }, { -0.15F, 0.0F, false }, { 0.0F, 2.0F, false },
        { 0.10F, 0.0F, true },  { 0.04F, 0.0F, true },   { 0.0F, 2.0F, true }
    };
    static const double K[3] = { 6.3, 8.4, 9.5 };
    static const double TAU[3] = { 0.05, 0.07, 0.10 };
    static const double ERRORE[3] = { -0.035, 0.0, 0.035 };
    uint32_t no = 0U;

    for (uint32_t i = 0U; i < (6U * 2U * 9U * 3U); i++) {
        const caso_t *c = &CASI[i % 6U];
        const uint32_t r = (i / 6U) % 2U;
        const uint8_t bit = (r == DX) ? BIT_FERMA_DX : BIT_FERMA_SX;
        banco_t b;

        riparti(&b, K[(i / 12U) % 3U], TAU[(i / 36U) % 3U], 0.30, 0.095);
        b.gyro_errore = ERRORE[i / 108U];
        if (!c->da_ferma) {
            corri(&b, c->v, c->omega, 200U);
        }
        b.ruote[r].bloccata = true;
        corri(&b, c->v, c->omega, 200U);
        if ((b.visti != bit) || (!ferme(&b))) {
            if (no == 0U) {
                (void)printf("       primo: i=%u bit 0x%02x\n", (unsigned int)i, (unsigned int)b.visti);
            }
            no++;
        }
    }
    (void)printf("[%s] ruota bloccata a terra: %u/324\n", (no == 0U) ? "PASS" : "FAIL", (unsigned int)(324U - no));
    return no;
}

/** @brief Guasti che devono fermare il rover. */
static uint32_t prove_stop(void)
{
    uint32_t falliti = 0U;
    banco_t b;

    riparti(&b, 9.0, 0.07, 0.30, 0.095);
    corri(&b, 0.15F, 0.0F, 200U);
    b.ruote[DX].encoder_guasto = true;
    b.ruote[SX].encoder_guasto = true;
    corri(&b, 0.15F, 0.0F, 80U);
    falliti += esito("due encoder guasti", (b.visti == (BIT_FERMA_DX | BIT_FERMA_SX)) && ferme(&b), &b);

    riparti(&b, 9.0, 0.07, 0.30, 0.095);
    corri(&b, 0.15F, 0.0F, 200U);
    b.ruote[DX].encoder_guasto = true;
    corri(&b, 0.15F, 0.0F, 100U);
    b.imu_guasta = true;
    corri(&b, 0.15F, 0.0F, 50U);
    falliti += esito("encoder destro e IMU", (b.visti == (BIT_ENC_DX | BIT_FERMA_DX | BIT_IMU)) && ferme(&b), &b);

    riparti(&b, 9.0, 0.07, 0.30, 0.095);
    corri(&b, 0.15F, 0.0F, 200U);
    b.linea_alta = false;
    corri(&b, 0.15F, 0.0F, 60U);
    falliti += esito("driver", (b.visti == BIT_DRIVER) && ferme(&b), &b);

    riparti(&b, 9.0, 0.07, 0.30, 0.095);
    corri(&b, 0.15F, 0.0F, 200U);
    b.vbatt_mv = 3800U;
    corri(&b, 0.15F, 0.0F, 100U);
    falliti += esito("tensione bassa", (b.visti == BIT_TENSIONE) && ferme(&b), &b);
    return falliti;
}

/**
 * @brief Esegue tutte le prove in anello chiuso.
 * @return 0 se riuscite, 1 altrimenti.
 */
int main(void)
{
    uint32_t falliti = prova_regolare();

    falliti += prova_encoder();
    falliti += prova_bloccata();
    falliti += prove_stop();
    return (falliti == 0U) ? 0 : 1;
}
