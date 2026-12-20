/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_deadline_check.c
 *
 * Code generated for Simulink model 'g0_deadline_check'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Sun Dec 20 22:00:30 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "g0_deadline_check.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

/* Named constants for Chart: '<Root>/Controllo' */
#define g0_deadline_check_IN_FailSilent ((uint8_t)1U)
#define g0_deadline_check_IN_Normale   ((uint8_t)2U)

/* Model step function */
void g0_deadline_check_step(RT_MODEL_g0_deadline_check_T *const
  g0_deadline_check_M, bool g0_deadline_check_U_late, uint8_t
  g0_deadline_check_U_max_miss, bool *g0_deadline_check_Y_fail, uint8_t
  *g0_deadline_check_Y_n_miss)
{
  DW_g0_deadline_check_T *g0_deadline_check_DW = g0_deadline_check_M->dwork;
  uint32_t tmp;

  /* Chart: '<Root>/Controllo' incorporates:
   *  Inport: '<Root>/late'
   *  Inport: '<Root>/max_miss'
   *  Outport: '<Root>/n_miss'
   */
  if (g0_deadline_check_DW->is_c3_g0_deadline_check == ((uint8_t)
       g0_deadline_check_IN_FailSilent)) {
    /* Outport: '<Root>/fail' */
    *g0_deadline_check_Y_fail = true;
  } else {
    /* Outport: '<Root>/fail' */
    /* case IN_Normale: */
    *g0_deadline_check_Y_fail = false;
    tmp = ((uint32_t)(*g0_deadline_check_Y_n_miss)) + 1U;
    if ((((uint32_t)(*g0_deadline_check_Y_n_miss)) + 1U) > ((uint32_t)255U)) {
      tmp = 255U;
    }

    if (g0_deadline_check_U_late && (((int32_t)tmp) >= ((int32_t)
          g0_deadline_check_U_max_miss))) {
      tmp = ((uint32_t)(*g0_deadline_check_Y_n_miss)) + 1U;
      if ((((uint32_t)(*g0_deadline_check_Y_n_miss)) + 1U) > ((uint32_t)255U)) {
        tmp = 255U;
      }

      *g0_deadline_check_Y_n_miss = (uint8_t)tmp;
      g0_deadline_check_DW->is_c3_g0_deadline_check =
        g0_deadline_check_IN_FailSilent;

      /* Outport: '<Root>/fail' */
      *g0_deadline_check_Y_fail = true;
    } else if (g0_deadline_check_U_late) {
      tmp = ((uint32_t)(*g0_deadline_check_Y_n_miss)) + 1U;
      if ((((uint32_t)(*g0_deadline_check_Y_n_miss)) + 1U) > ((uint32_t)255U)) {
        tmp = 255U;
      }

      *g0_deadline_check_Y_n_miss = (uint8_t)tmp;
    } else {
      *g0_deadline_check_Y_n_miss = 0U;
    }
  }

  /* End of Chart: '<Root>/Controllo' */
}

/* Model initialize function */
void g0_deadline_check_initialize(RT_MODEL_g0_deadline_check_T *const
  g0_deadline_check_M, bool *g0_deadline_check_U_late, uint8_t
  *g0_deadline_check_U_max_miss, bool *g0_deadline_check_Y_fail, uint8_t
  *g0_deadline_check_Y_n_miss)
{
  DW_g0_deadline_check_T *g0_deadline_check_DW = g0_deadline_check_M->dwork;

  /* Registration code */

  /* states (dwork) */
  (void) memset((void *)g0_deadline_check_DW, 0,
                sizeof(DW_g0_deadline_check_T));

  /* external inputs */
  *g0_deadline_check_U_late = false;
  *g0_deadline_check_U_max_miss = 0U;

  /* external outputs */
  *g0_deadline_check_Y_fail = false;
  *g0_deadline_check_Y_n_miss = 0U;

  /* Chart: '<Root>/Controllo' */
  g0_deadline_check_DW->is_c3_g0_deadline_check = g0_deadline_check_IN_Normale;

  /* Outport: '<Root>/fail' incorporates:
   *  Chart: '<Root>/Controllo'
   * */
  *g0_deadline_check_Y_fail = false;

  /* Outport: '<Root>/n_miss' incorporates:
   *  Chart: '<Root>/Controllo'
   * */
  *g0_deadline_check_Y_n_miss = 0U;
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
