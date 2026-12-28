/**
 * @file test_prove_app.c
 * @brief Prove al PC delle prove sui motori di app_freertos.c, con pin e registri simulati.
 *        prove_app.py inserisce le funzioni vere al posto dei segnaposto.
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

#include "g0_ident_seq.h"
#include "g0_motor_driver.h"

/* @TIPO@ */

/* EXTI: un fronte resta in FPR1 solo con la linea abilitata in IMR1 e FTSR1 (RM0444, Tabella 66) */
static struct {
    uint32_t FTSR1;
    uint32_t FPR1;
    uint32_t IMR1;
    uint32_t EXTICR[4];
} exti;
#define EXTI                (&exti)
#define EXTI_EXTICR4_EXTI15 (0x07000000U)
#define EXTI_FTSR1_FT15     (0x8000U)
#define EXTI_FPR1_FPIF15    (0x8000U)
#define EXTI_IMR1_IM15      (0x8000U)

typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
enum { PIN_SW2, PIN_EN, PIN_STBY, PIN_N };
#define SW2_GPIO_Port            (0)
#define SW2_Pin                  (PIN_SW2)
#define MOT_EN_FAULT_GPIO_Port   (0)
#define MOT_EN_FAULT_Pin         (PIN_EN)
#define MOT_STBY_RESET_GPIO_Port (0)
#define MOT_STBY_RESET_Pin       (PIN_STBY)
#define __HAL_TIM_GET_COUNTER(h) (*(h))

enum { G0_CMD_ATTESA, G0_CMD_ATTIVO, G0_CMD_SCADUTO, G0_CMD_ESTOP };
#define ROVER_BRAKE_EMERGENCY    (2)
#define ROVER_G0_FAULT_ENC_LEFT  (0x04U)
#define ROVER_G0_FAULT_ENC_RIGHT (0x08U)

static GPIO_PinState pin[PIN_N];
static uint16_t htim14;
static struct {
    int stato;
    int v_rif;
    int omega_rif;
    uint8_t freno_rif;
} g0_comandi_Y;
static struct {
    bool ferma;
    uint8_t guasti;
} g0_fdir_Y;
static bool g0_fail_silent;
static volatile uint8_t g0_seq_avvia;
static float g0_duty_r;
static float g0_duty_l;
static uint16_t g0_vbatt;
static uint8_t g0_en_stato;
static g0_seq_log_t g0_seq_log;
static uint8_t led;
#if (G0_GUASTI_SIMULATI != 0)
static uint8_t g0_guasto_sim;
#endif

static GPIO_PinState HAL_GPIO_ReadPin(int porta, int n)
{
    (void)porta;
    return pin[n];
}

static void HAL_GPIO_WritePin(int porta, int n, GPIO_PinState v)
{
    (void)porta;
    if ((n == PIN_EN) && (pin[n] == GPIO_PIN_SET) && (v == GPIO_PIN_RESET)) {
        exti.FPR1 |= exti.IMR1 & exti.FTSR1 & 0x8000U;
    }
    pin[n] = v;
}

static void g0_busy_wait_us(uint16_t t0, uint16_t us)
{
    (void)t0;
    (void)us;
}

static void g0_seq_led(uint8_t n)
{
    led = n;
}

/* @FUNZIONI@ */

static uint32_t falliti;

static void verifica(const char *nome, bool ok)
{
    (void)printf("[%s] %s\n", ok ? "PASS" : "FAIL", nome);
    if (!ok) {
        falliti++;
    }
}

static void accendi(void)
{
    (void)memset(&exti, 0, sizeof(exti));
    (void)memset(&g0_seq_log, 0, sizeof(g0_seq_log));
    (void)memset(&g0_comandi_Y, 0, sizeof(g0_comandi_Y));
    (void)memset(&g0_fdir_Y, 0, sizeof(g0_fdir_Y));
    g0_seq_log.magic = G0_SEQ_MAGIC;
    g0_seq_log.max_livelli = (uint8_t)G0_SEQ_MAX_LIVELLI;
    g0_seq_log.en_primo = G0_EN_NESSUNA;
    g0_fail_silent = false;
    g0_seq_avvia = 0U;
    g0_vbatt = 5400U;
    pin[PIN_SW2] = GPIO_PIN_SET;
    pin[PIN_EN] = GPIO_PIN_SET;
    pin[PIN_STBY] = GPIO_PIN_SET;
#if (G0_GUASTI_SIMULATI != 0)
    g0_guasto_sim = 0U;
#endif
    g0_ident_seq_initialize();
    g0_motor_driver_initialize();
/* @EXTI@ */
}

/* Un periodo di tMotor: stesso ordine di g0_motor_step; dà il duty chiesto più grande */
static float passo(void)
{
    const ExtY_g0_ident_seq_T *s = &g0_ident_seq_Y;
    bool prova;
    bool duty;

    g0_en_leggi();
    prova = g0_seq_step();
    duty = prova && !g0_seq_controllo(s->prova);
    g0_motor_driver_U.enable = true;
    g0_motor_driver_U.a_modulato = true;
    g0_motor_driver_U.cmd_seq++;
    g0_motor_driver_U.duty_r = duty ? s->duty_r : 0.0F;
    g0_motor_driver_U.duty_l = duty ? s->duty_l : 0.0F;
    g0_motor_driver_U.salto_a = (prova && (s->prova >= G0_SEQ_PROVA_PARTENZE)) ? G0_SALTO_PARTENZE : 0.4F;
    g0_motor_driver_step();
    if (prova) {
        g0_seq_registra(&g0_motor_driver_Y, g0_motor_driver_U.duty_r);
    } else {
        g0_seq_registra_stop(&g0_motor_driver_Y);
    }
    return fmaxf(fabsf(g0_motor_driver_U.duty_r), fabsf(g0_motor_driver_U.duty_l));
}

static float gira(uint32_t n)
{
    float massimo = 0.0F;
    for (uint32_t i = 0U; i < n; i++) {
        massimo = fmaxf(massimo, passo());
    }
    return massimo;
}

static void premi(uint32_t volte)
{
    for (uint32_t i = 0U; i < volte; i++) {
        pin[PIN_SW2] = GPIO_PIN_RESET;
        (void)gira(10U);
        pin[PIN_SW2] = GPIO_PIN_SET;
        (void)gira(10U);
    }
}

#if (G0_PID_DA_SW2 == 0)
static void avvia(uint8_t prova)
{
    accendi();
    g0_seq_avvia = prova;
    (void)gira(5U);
    g0_seq_avvia = 0U;
}

static int applicato_max(void)
{
    int massimo = 0;
    for (uint32_t i = 0U; i < g0_seq_log.n; i++) {
        const int a = (g0_seq_log.appl_r[i] < 0) ? -g0_seq_log.appl_r[i] : g0_seq_log.appl_r[i];
        massimo = (a > massimo) ? a : massimo;
    }
    return massimo;
}

static uint8_t en_del_campione(uint16_t n)
{
    return (uint8_t)((g0_seq_log.en[n / 4U] >> (2U * (n % 4U))) & 3U);
}

static void caduta_breve(void)
{
    HAL_GPIO_WritePin(0, PIN_EN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(0, PIN_EN, GPIO_PIN_SET);
}

static void prove_debugger(void)
{
    const g0_seq_log_t *l = &g0_seq_log;
    uint16_t n;

    for (uint8_t p = 6U; p <= 9U; p++) {
        avvia(p);
        (void)gira(2000U);
        verifica("partenze complete, fino a 0,50, linea verificata",
                 (l->stato == G0_SEQ_COMPLETA) && (l->prova == p) && (l->en_prova == 1U) &&
                 (l->en_cadute == 0U) && (l->en_primo == G0_EN_NESSUNA) && (applicato_max() == 50) &&
                 (l->limitati == 0U));
    }

    avvia(6U);
    exti.IMR1 = 0U;
    verifica("linea non verificata: ferma prima di muovere le ruote",
             (gira(2000U) == 0.0F) && (l->stato == G0_SEQ_INTERROTTA) && (l->n <= 25U));

    avvia(6U);
    (void)gira(800U);
    n = l->n;
    caduta_breve();
    verifica("caduta breve: partenza ferma nello stesso periodo",
             (passo() == 0.0F) && (l->stato == G0_SEQ_INTERROTTA));
    verifica("il campione della caduta è registrato, una volta sola",
             (l->n == (n + 1U)) && (l->en_cadute == 1U) && (l->en_primo == n) &&
             (en_del_campione(n) == G0_EN_CADUTA) && (l->vbatt_30[n] == 180U));
    verifica("non riparte", (gira(500U) == 0.0F) && (l->n == (n + 1U)));

    accendi();
    g0_seq_avvia = 6U;
    (void)gira(800U);
    pin[PIN_EN] = GPIO_PIN_RESET;
    verifica("linea bassa con la richiesta ancora scritta: non riparte",
             (gira(500U) == 0.0F) && (l->stato == G0_SEQ_INTERROTTA) && (l->n > 700U));

    avvia(1U);
    (void)gira(800U);
    n = l->n;
    caduta_breve();
    (void)gira(1500U);
    verifica("prova 1: la caduta si registra e la corsa finisce",
             (l->stato == G0_SEQ_COMPLETA) && (l->en_cadute == 1U) && (l->en_primo == n) &&
             (en_del_campione(n) == G0_EN_CADUTA));

    avvia(1U);
    (void)gira(2000U);
    verifica("prova 1 da ferma: applicato mai oltre 0,40", applicato_max() == 40);

    /* tSafety mette il driver in standby, che tiene bassa la linea, prima del passo di tMotor */
    avvia(1U);
    (void)gira(800U);
    n = l->n;
    pin[PIN_STBY] = GPIO_PIN_RESET;
    HAL_GPIO_WritePin(0, PIN_EN, GPIO_PIN_RESET);
    g0_comandi_Y.stato = G0_CMD_ESTOP;
    verifica("E-Stop: corsa ferma, nessuna caduta contata",
             (gira(100U) == 0.0F) && (l->stato == G0_SEQ_INTERROTTA) && (l->en_cadute == 0U) && (l->n == n));

    accendi();
    g0_comandi_Y.stato = G0_CMD_ESTOP;
    g0_seq_avvia = 6U;
    (void)gira(50U);
    g0_comandi_Y.stato = G0_CMD_ATTIVO;
    verifica("richiesta durante uno stop: non parte quando lo stop rientra",
             (gira(500U) == 0.0F) && (l->stato == G0_SEQ_VUOTA));

#if (G0_GUASTI_SIMULATI != 0)
    avvia(8U);
    (void)gira(800U);
    g0_guasto_sim = G0_SIM_LINEA;
    verifica("linea bassa simulata: partenza ferma",
             (passo() == 0.0F) && (l->stato == G0_SEQ_INTERROTTA) && (l->en_cadute == 1U));
#endif
}
#else
static void prove_sw2(void)
{
    static const int STOP[3] = { G0_CMD_ESTOP, G0_CMD_SCADUTO, G0_CMD_ATTESA };
    const g0_seq_log_t *l = &g0_seq_log;

    accendi();
    (void)gira(50U);
    premi(1U);
    (void)gira(400U);
    verifica("senza ESP32 non parte", l->stato == G0_SEQ_VUOTA);
    g0_comandi_Y.stato = G0_CMD_ATTIVO;
    (void)gira(400U);
    verifica("e non parte quando l'ESP32 si collega", l->stato == G0_SEQ_VUOTA);

    for (uint8_t p = 1U; p <= 2U; p++) {
        accendi();
        g0_comandi_Y.stato = G0_CMD_ATTIVO;
        (void)gira(50U);
        premi(p);
        (void)gira(2300U);
        verifica("SW2: una pressione marcia, due manovre, LED come le pressioni",
                 (l->stato == G0_SEQ_COMPLETA) && (l->prova == (p + 3U)) && (l->n == 1950U) && (led == p));
    }

    accendi();
    g0_comandi_Y.stato = G0_CMD_ATTIVO;
    (void)gira(50U);
    premi(3U);
    (void)gira(400U);
    verifica("tre pressioni: nessuna prova", l->stato == G0_SEQ_VUOTA);

    accendi();
    g0_comandi_Y.stato = G0_CMD_ATTIVO;
    g0_comandi_Y.v_rif = 100;
    (void)gira(50U);
    premi(1U);
    (void)gira(400U);
    verifica("con un comando di moto non parte", l->stato == G0_SEQ_VUOTA);

    for (uint32_t i = 0U; i < 5U; i++) {
        bool in_corsa;
        accendi();
        g0_comandi_Y.stato = G0_CMD_ATTIVO;
        (void)gira(50U);
        premi(1U);
        (void)gira(400U);
        in_corsa = (l->stato == G0_SEQ_IN_CORSA);
        if (i < 3U) {
            g0_comandi_Y.stato = STOP[i];
        } else if (i == 3U) {
            g0_comandi_Y.omega_rif = 100;
        } else {
            g0_fail_silent = true;
        }
        (void)passo();
        verifica("E-Stop, scaduti, ESP32 assente, comando di moto, SW1: ferma",
                 in_corsa && (l->stato == G0_SEQ_INTERROTTA) && (led == 0U));
    }
}
#endif

int main(void)
{
#if (G0_PID_DA_SW2 == 0)
    accendi();
    (void)gira(50U);
    premi(1U);
    (void)gira(230U);
    verifica("SW2: prova 1", (g0_seq_log.prova == 1U) && (g0_seq_log.stato == G0_SEQ_IN_CORSA) && (led == 1U));
    prove_debugger();
#else
    prove_sw2();
#endif
    return (falliti == 0U) ? 0 : 1;
}
