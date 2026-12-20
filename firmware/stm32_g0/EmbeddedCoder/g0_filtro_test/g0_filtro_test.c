/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_filtro_test.c
 *
 * Code generated for Simulink model 'g0_filtro_test'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Sun Dec 20 22:00:20 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "g0_filtro_test.h"

/* External inputs (root inport signals with default storage) */
ExtU_g0_filtro_test_T g0_filtro_test_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_g0_filtro_test_T g0_filtro_test_Y;

/* Real-time model */
static RT_MODEL_g0_filtro_test_T g0_filtro_test_M_;
RT_MODEL_g0_filtro_test_T *const g0_filtro_test_M = &g0_filtro_test_M_;

/* Model step function */
void g0_filtro_test_step(void)
{
  /* Sum: '<Root>/Somma' incorporates:
   *  Gain: '<Root>/Guadagno'
   *  Inport: '<Root>/u'
   *  Sum: '<Root>/Errore'
   *  UnitDelay: '<Root>/Memoria'
   */
  g0_filtro_test_Y.y += (g0_filtro_test_U.u - g0_filtro_test_Y.y) * 0.2F;

  /* Saturate: '<Root>/Limite' */
  if (g0_filtro_test_Y.y > 1.0F) {
    /* Sum: '<Root>/Somma' */
    g0_filtro_test_Y.y = 1.0F;
  } else if (g0_filtro_test_Y.y < -1.0F) {
    /* Sum: '<Root>/Somma' */
    g0_filtro_test_Y.y = -1.0F;
  } else {
    /* no actions */
  }

  /* End of Saturate: '<Root>/Limite' */
}

/* Model initialize function */
void g0_filtro_test_initialize(void)
{
  /* (no initialization code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
