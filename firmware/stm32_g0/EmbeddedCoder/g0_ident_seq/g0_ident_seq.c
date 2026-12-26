/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_ident_seq.c
 *
 * Code generated for Simulink model 'g0_ident_seq'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Mon Dec 21 16:22:07 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "g0_ident_seq.h"
#include <stdint.h>
#include <stdbool.h>

/* Named constants for Chart: '<Root>/Pulsante' */
#define g0_ident_seq_IN_Bloccato       ((uint8_t)1U)
#define g0_ident_seq_IN_Premuto        ((uint8_t)2U)
#define g0_ident_seq_IN_Rilasciato     ((uint8_t)3U)
#define g0_ident_seq_IN_Scelta         ((uint8_t)4U)
#define g0_ident_seq_MAX_PROVA         ((uint8_t)3U)
#define g0_ident_seq_PAUSA             ((uint8_t)200U)
#define g0_ident_seq_RIMBALZO          ((uint8_t)5U)

/* Named constants for Chart: '<Root>/Sequenza' */
#define g0_ident_seq_IN_Attesa         ((uint8_t)1U)
#define g0_ident_seq_IN_Corsa          ((uint8_t)2U)
#define g0_ident_seq_IN_Fine           ((uint8_t)3U)

/* Block signals (default storage) */
B_g0_ident_seq_T g0_ident_seq_B;

/* Block states (default storage) */
DW_g0_ident_seq_T g0_ident_seq_DW;

/* External inputs (root inport signals with default storage) */
ExtU_g0_ident_seq_T g0_ident_seq_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_g0_ident_seq_T g0_ident_seq_Y;

/* Real-time model */
static RT_MODEL_g0_ident_seq_T g0_ident_seq_M_;
RT_MODEL_g0_ident_seq_T *const g0_ident_seq_M = &g0_ident_seq_M_;

/* Forward declaration for local functions */
static uint8_t g0_ident_seq_richiesta(void);
static void g0_ident_seq_dimensioni(uint8_t p, uint8_t *l, uint16_t *q);
static float g0_ident_seq_duty_livello(uint8_t p, uint8_t n);

/* Function for Chart: '<Root>/Sequenza' */
static uint8_t g0_ident_seq_richiesta(void)
{
  uint8_t p;
  p = 0U;

  /* Inport: '<Root>/prova_dbg' */
  if ((g0_ident_seq_U.prova_dbg >= ((uint8_t)1)) && (g0_ident_seq_U.prova_dbg <=
       ((uint8_t)3))) {
    p = g0_ident_seq_U.prova_dbg;
  } else if ((g0_ident_seq_B.scelta >= ((uint8_t)1)) && (g0_ident_seq_B.scelta <=
              ((uint8_t)3))) {
    p = g0_ident_seq_B.scelta;
  } else {
    /* no actions */
  }

  /* End of Inport: '<Root>/prova_dbg' */
  return p;
}

/* Function for Chart: '<Root>/Sequenza' */
static void g0_ident_seq_dimensioni(uint8_t p, uint8_t *l, uint16_t *q)
{
  static const uint8_t b[3] = { 13U, 30U, 13U };

  static const uint8_t c[3] = { 150U, 65U, 150U };

  *l = 0U;
  *q = 0U;
  if ((p >= ((uint8_t)1)) && (p <= ((uint8_t)3))) {
    *l = b[((int32_t)p) - 1];
    *q = (uint16_t)c[((int32_t)p) - 1];
  }
}

/* Function for Chart: '<Root>/Sequenza' */
static float g0_ident_seq_duty_livello(uint8_t p, uint8_t n)
{
  int8_t c;
  static const int8_t b[13] = { 0, 40, 60, 80, 60, 40, 0, -40, -60, -80, -60,
    -40, 0 };

  static const int8_t e[30] = { 0, 15, 20, 25, 30, 35, 40, 45, 50, 40, 30, 25,
    20, 15, 10, 0, -15, -20, -25, -30, -35, -40, -45, -50, -40, -30, -25, -20,
    -15, -10 };

  static const int8_t f[13] = { 0, 40, 70, 90, 90, 60, 0, -40, -70, -90, -90,
    -60, 0 };

  c = 0;
  if (((p == ((uint8_t)1)) && (n >= ((uint8_t)1))) && (n <= ((uint8_t)13))) {
    c = b[((int32_t)n) - 1];
  } else if (((p == ((uint8_t)2)) && (n >= ((uint8_t)1))) && (n <= ((uint8_t)30)))
  {
    c = e[((int32_t)n) - 1];
  } else if (((p == ((uint8_t)3)) && (n >= ((uint8_t)1))) && (n <= ((uint8_t)13)))
  {
    c = f[((int32_t)n) - 1];
  } else {
    /* no actions */
  }

  return ((float)c) / 100.0F;
}

/* Model step function */
void g0_ident_seq_step(void)
{
  uint32_t tmp;
  bool d;
  bool guard1;

  /* Chart: '<Root>/Pulsante' incorporates:
   *  Inport: '<Root>/abilita'
   *  Inport: '<Root>/sw2'
   *  Outport: '<Root>/pressioni'
   */
  guard1 = false;
  switch (g0_ident_seq_DW.is_c3_g0_ident_seq) {
   case g0_ident_seq_IN_Bloccato:
    if ((g0_ident_seq_U.abilita) && (!g0_ident_seq_U.sw2)) {
      g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Rilasciato;
      g0_ident_seq_DW.n_rimb = 0U;
      g0_ident_seq_DW.n_pausa = 0U;
    }
    break;

   case g0_ident_seq_IN_Premuto:
    if (!g0_ident_seq_U.abilita) {
      g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Bloccato;
      g0_ident_seq_B.scelta = 0U;

      /* Outport: '<Root>/pressioni' */
      g0_ident_seq_Y.pressioni = 0U;
    } else if (g0_ident_seq_DW.n_rimb >= ((uint8_t)g0_ident_seq_RIMBALZO)) {
      g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Rilasciato;
      g0_ident_seq_DW.n_rimb = 0U;
      g0_ident_seq_DW.n_pausa = 0U;
    } else if (g0_ident_seq_U.sw2) {
      g0_ident_seq_DW.n_rimb = 0U;
    } else {
      g0_ident_seq_DW.n_rimb = (uint8_t)((int32_t)(((int32_t)
        g0_ident_seq_DW.n_rimb) + 1));
    }
    break;

   case g0_ident_seq_IN_Rilasciato:
    if (!g0_ident_seq_U.abilita) {
      guard1 = true;
    } else if ((g0_ident_seq_DW.n_rimb >= ((uint8_t)g0_ident_seq_RIMBALZO)) &&
               (g0_ident_seq_Y.pressioni <= ((uint8_t)g0_ident_seq_MAX_PROVA)))
    {
      /* Outport: '<Root>/pressioni' */
      g0_ident_seq_Y.pressioni = (uint8_t)((int32_t)(((int32_t)
        g0_ident_seq_Y.pressioni) + 1));
      g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Premuto;
      g0_ident_seq_DW.n_rimb = 0U;
    } else if ((g0_ident_seq_DW.n_pausa >= ((uint8_t)g0_ident_seq_PAUSA)) &&
               (g0_ident_seq_Y.pressioni > ((uint8_t)g0_ident_seq_MAX_PROVA))) {
      guard1 = true;
    } else if (((g0_ident_seq_DW.n_pausa >= ((uint8_t)g0_ident_seq_PAUSA)) &&
                (!g0_ident_seq_U.sw2)) && (g0_ident_seq_Y.pressioni > ((uint8_t)
                 0))) {
      g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Scelta;
      g0_ident_seq_B.scelta = g0_ident_seq_Y.pressioni;
    } else {
      if (g0_ident_seq_U.sw2) {
        tmp = ((uint32_t)g0_ident_seq_DW.n_rimb) + 1U;
        if ((((uint32_t)g0_ident_seq_DW.n_rimb) + 1U) > ((uint32_t)255U)) {
          tmp = 255U;
        }

        g0_ident_seq_DW.n_rimb = (uint8_t)tmp;
      } else {
        g0_ident_seq_DW.n_rimb = 0U;
      }

      if ((g0_ident_seq_U.sw2) && (g0_ident_seq_Y.pressioni > ((uint8_t)
            g0_ident_seq_MAX_PROVA))) {
        g0_ident_seq_DW.n_pausa = 0U;
      } else if (g0_ident_seq_DW.n_pausa < ((uint8_t)g0_ident_seq_PAUSA)) {
        g0_ident_seq_DW.n_pausa = (uint8_t)((int32_t)(((int32_t)
          g0_ident_seq_DW.n_pausa) + 1));
      } else {
        /* no actions */
      }
    }
    break;

   default:
    /* case IN_Scelta: */
    g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Bloccato;
    g0_ident_seq_B.scelta = 0U;

    /* Outport: '<Root>/pressioni' */
    g0_ident_seq_Y.pressioni = 0U;
    break;
  }

  if (guard1) {
    g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Bloccato;
    g0_ident_seq_B.scelta = 0U;

    /* Outport: '<Root>/pressioni' */
    g0_ident_seq_Y.pressioni = 0U;
  }

  /* End of Chart: '<Root>/Pulsante' */

  /* Chart: '<Root>/Sequenza' incorporates:
   *  Inport: '<Root>/ferma'
   *  Outport: '<Root>/livelli'
   *  Outport: '<Root>/livello'
   *  Outport: '<Root>/periodi'
   *  Outport: '<Root>/prova'
   */
  switch (g0_ident_seq_DW.is_c1_g0_ident_seq) {
   case g0_ident_seq_IN_Attesa:
    /* Outport: '<Root>/registra' */
    g0_ident_seq_Y.registra = false;

    /* Outport: '<Root>/fine' */
    g0_ident_seq_Y.fine = false;
    d = ((g0_ident_seq_richiesta() > ((uint8_t)0)) && (!g0_ident_seq_U.ferma));
    if (d) {
      g0_ident_seq_DW.is_c1_g0_ident_seq = g0_ident_seq_IN_Corsa;

      /* Outport: '<Root>/prova' */
      g0_ident_seq_Y.prova = g0_ident_seq_richiesta();
      g0_ident_seq_dimensioni(g0_ident_seq_Y.prova, &g0_ident_seq_Y.livelli,
        &g0_ident_seq_Y.periodi);

      /* Outport: '<Root>/livello' incorporates:
       *  Outport: '<Root>/livelli'
       *  Outport: '<Root>/periodi'
       *  Outport: '<Root>/prova'
       */
      g0_ident_seq_Y.livello = 1U;
      g0_ident_seq_DW.n_per = 1U;

      /* Outport: '<Root>/duty_r' incorporates:
       *  Outport: '<Root>/livello'
       *  Outport: '<Root>/prova'
       */
      g0_ident_seq_Y.duty_r = g0_ident_seq_duty_livello(g0_ident_seq_Y.prova, 1);

      /* Outport: '<Root>/duty_l' incorporates:
       *  Outport: '<Root>/duty_r'
       */
      g0_ident_seq_Y.duty_l = g0_ident_seq_Y.duty_r;

      /* Outport: '<Root>/registra' */
      g0_ident_seq_Y.registra = true;
    }
    break;

   case g0_ident_seq_IN_Corsa:
    /* Outport: '<Root>/registra' */
    g0_ident_seq_Y.registra = true;
    if ((g0_ident_seq_U.ferma) || ((g0_ident_seq_Y.livello >=
          g0_ident_seq_Y.livelli) && (g0_ident_seq_DW.n_per >=
          g0_ident_seq_Y.periodi))) {
      g0_ident_seq_DW.is_c1_g0_ident_seq = g0_ident_seq_IN_Fine;

      /* Outport: '<Root>/duty_r' */
      g0_ident_seq_Y.duty_r = 0.0F;

      /* Outport: '<Root>/duty_l' */
      g0_ident_seq_Y.duty_l = 0.0F;

      /* Outport: '<Root>/registra' */
      g0_ident_seq_Y.registra = false;

      /* Outport: '<Root>/livello' */
      g0_ident_seq_Y.livello = 0U;

      /* Outport: '<Root>/prova' */
      g0_ident_seq_Y.prova = 0U;

      /* Outport: '<Root>/livelli' */
      g0_ident_seq_Y.livelli = 0U;

      /* Outport: '<Root>/periodi' */
      g0_ident_seq_Y.periodi = 0U;

      /* Outport: '<Root>/fine' */
      g0_ident_seq_Y.fine = true;
    } else if (g0_ident_seq_DW.n_per >= g0_ident_seq_Y.periodi) {
      tmp = ((uint32_t)g0_ident_seq_Y.livello) + 1U;
      if ((((uint32_t)g0_ident_seq_Y.livello) + 1U) > ((uint32_t)255U)) {
        tmp = 255U;
      }

      /* Outport: '<Root>/livello' */
      g0_ident_seq_Y.livello = (uint8_t)tmp;
      g0_ident_seq_DW.n_per = 1U;

      /* Outport: '<Root>/duty_r' incorporates:
       *  Outport: '<Root>/livello'
       *  Outport: '<Root>/prova'
       */
      g0_ident_seq_Y.duty_r = g0_ident_seq_duty_livello(g0_ident_seq_Y.prova,
        g0_ident_seq_Y.livello);

      /* Outport: '<Root>/duty_l' incorporates:
       *  Outport: '<Root>/duty_r'
       */
      g0_ident_seq_Y.duty_l = g0_ident_seq_Y.duty_r;
    } else {
      g0_ident_seq_DW.n_per = (uint16_t)((int32_t)(((int32_t)
        g0_ident_seq_DW.n_per) + 1));
    }
    break;

   default:
    /* Outport: '<Root>/registra' */
    /* case IN_Fine: */
    g0_ident_seq_Y.registra = false;

    /* Outport: '<Root>/fine' */
    g0_ident_seq_Y.fine = true;
    d = ((g0_ident_seq_richiesta() == ((uint8_t)0)) && (!g0_ident_seq_U.ferma));
    if (d) {
      g0_ident_seq_DW.is_c1_g0_ident_seq = g0_ident_seq_IN_Attesa;

      /* Outport: '<Root>/duty_r' */
      g0_ident_seq_Y.duty_r = 0.0F;

      /* Outport: '<Root>/duty_l' */
      g0_ident_seq_Y.duty_l = 0.0F;

      /* Outport: '<Root>/livello' */
      g0_ident_seq_Y.livello = 0U;

      /* Outport: '<Root>/prova' */
      g0_ident_seq_Y.prova = 0U;

      /* Outport: '<Root>/livelli' */
      g0_ident_seq_Y.livelli = 0U;

      /* Outport: '<Root>/periodi' */
      g0_ident_seq_Y.periodi = 0U;

      /* Outport: '<Root>/fine' */
      g0_ident_seq_Y.fine = false;
    }
    break;
  }

  /* End of Chart: '<Root>/Sequenza' */
}

/* Model initialize function */
void g0_ident_seq_initialize(void)
{
  /* Chart: '<Root>/Pulsante' */
  g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Bloccato;

  /* Chart: '<Root>/Sequenza' */
  g0_ident_seq_DW.is_c1_g0_ident_seq = g0_ident_seq_IN_Attesa;
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
