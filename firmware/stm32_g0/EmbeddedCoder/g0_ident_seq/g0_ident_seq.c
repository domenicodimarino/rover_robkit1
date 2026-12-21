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
 * C/C++ source code generated on : Sun Dec 20 22:12:08 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "g0_ident_seq.h"
#include <stdint.h>

/* Named constants for Chart: '<Root>/Sequenza' */
#define g0_ident_seq_DURATA            ((uint16_t)150U)
#define g0_ident_seq_IN_Attesa         ((uint8_t)1U)
#define g0_ident_seq_IN_Corsa          ((uint8_t)2U)
#define g0_ident_seq_IN_Fine           ((uint8_t)3U)
#define g0_ident_seq_N_LIVELLI         ((uint8_t)13U)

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
static float g0_ident_seq_duty_livello(uint8_t n);

/* Function for Chart: '<Root>/Sequenza' */
static float g0_ident_seq_duty_livello(uint8_t n)
{
  float d;
  static const float b[13] = { 0.0F, 0.4F, 0.6F, 0.8F, 0.6F, 0.4F, 0.0F, -0.4F,
    -0.6F, -0.8F, -0.6F, -0.4F, 0.0F };

  d = 0.0F;
  if ((n >= ((uint8_t)1)) && (n <= ((uint8_t)13))) {
    d = b[((int32_t)n) - 1];
  }

  return d;
}

/* Model step function */
void g0_ident_seq_step(void)
{
  uint32_t tmp;

  /* Chart: '<Root>/Sequenza' incorporates:
   *  Inport: '<Root>/avvia'
   *  Inport: '<Root>/ferma'
   *  Outport: '<Root>/livello'
   */
  switch (g0_ident_seq_DW.is_c3_g0_ident_seq) {
   case g0_ident_seq_IN_Attesa:
    /* Outport: '<Root>/registra' */
    g0_ident_seq_Y.registra = false;

    /* Outport: '<Root>/fine' */
    g0_ident_seq_Y.fine = false;
    if ((g0_ident_seq_U.avvia) && (!g0_ident_seq_U.ferma)) {
      g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Corsa;

      /* Outport: '<Root>/livello' */
      g0_ident_seq_Y.livello = 1U;
      g0_ident_seq_DW.n_per = 1U;

      /* Outport: '<Root>/duty_r' */
      g0_ident_seq_Y.duty_r = g0_ident_seq_duty_livello(1);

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
    if ((g0_ident_seq_U.ferma) || ((g0_ident_seq_Y.livello >= ((uint8_t)
           g0_ident_seq_N_LIVELLI)) && (g0_ident_seq_DW.n_per >= ((uint16_t)
           ((uint8_t)g0_ident_seq_DURATA))))) {
      g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Fine;

      /* Outport: '<Root>/duty_r' */
      g0_ident_seq_Y.duty_r = 0.0F;

      /* Outport: '<Root>/duty_l' */
      g0_ident_seq_Y.duty_l = 0.0F;

      /* Outport: '<Root>/registra' */
      g0_ident_seq_Y.registra = false;

      /* Outport: '<Root>/livello' */
      g0_ident_seq_Y.livello = 0U;

      /* Outport: '<Root>/fine' */
      g0_ident_seq_Y.fine = true;
    } else if (g0_ident_seq_DW.n_per >= ((uint16_t)((uint8_t)g0_ident_seq_DURATA)))
    {
      tmp = ((uint32_t)g0_ident_seq_Y.livello) + 1U;
      if ((((uint32_t)g0_ident_seq_Y.livello) + 1U) > ((uint32_t)255U)) {
        tmp = 255U;
      }

      /* Outport: '<Root>/livello' */
      g0_ident_seq_Y.livello = (uint8_t)tmp;
      g0_ident_seq_DW.n_per = 1U;

      /* Outport: '<Root>/duty_r' incorporates:
       *  Outport: '<Root>/livello'
       */
      g0_ident_seq_Y.duty_r = g0_ident_seq_duty_livello(g0_ident_seq_Y.livello);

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
    if ((!g0_ident_seq_U.avvia) && (!g0_ident_seq_U.ferma)) {
      g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Attesa;

      /* Outport: '<Root>/duty_r' */
      g0_ident_seq_Y.duty_r = 0.0F;

      /* Outport: '<Root>/duty_l' */
      g0_ident_seq_Y.duty_l = 0.0F;

      /* Outport: '<Root>/livello' */
      g0_ident_seq_Y.livello = 0U;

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
  /* Chart: '<Root>/Sequenza' */
  g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Attesa;
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
