/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_comandi.c
 *
 * Code generated for Simulink model 'g0_comandi'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Tue Dec 22 14:12:45 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "g0_comandi.h"
#include <stdint.h>

/* Named constants for Chart: '<Root>/Stati' */
#define g0_comandi_IN_Attesa           ((uint8_t)1U)
#define g0_comandi_IN_Attivo           ((uint8_t)2U)
#define g0_comandi_IN_Estop            ((uint8_t)3U)
#define g0_comandi_IN_Scaduto          ((uint8_t)4U)

/* Block states (default storage) */
DW_g0_comandi_T g0_comandi_DW;

/* External inputs (root inport signals with default storage) */
ExtU_g0_comandi_T g0_comandi_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_g0_comandi_T g0_comandi_Y;

/* Real-time model */
static RT_MODEL_g0_comandi_T g0_comandi_M_;
RT_MODEL_g0_comandi_T *const g0_comandi_M = &g0_comandi_M_;

/* Forward declaration for local functions */
static void g0_comandi_enter_atomic_Attivo(void);

/* Function for Chart: '<Root>/Stati' */
static void g0_comandi_enter_atomic_Attivo(void)
{
  /* Outport: '<Root>/stato' */
  g0_comandi_Y.stato = 1U;
  g0_comandi_DW.n = 0U;

  /* Inport: '<Root>/v_cmd' */
  g0_comandi_DW.v_ult = g0_comandi_U.v_cmd;

  /* Inport: '<Root>/omega_cmd' */
  g0_comandi_DW.omega_ult = g0_comandi_U.omega_cmd;

  /* Inport: '<Root>/freno_cmd' */
  g0_comandi_DW.freno_ult = g0_comandi_U.freno_cmd;
  g0_comandi_DW.tenuta = (g0_comandi_U.freno_cmd >= ((uint8_t)2));

  /* Inport: '<Root>/fermo' */
  g0_comandi_DW.tenuta = (((!g0_comandi_U.fermo) || (g0_comandi_DW.freno_ult >=
    ((uint8_t)2))) && (g0_comandi_DW.tenuta));
  if (g0_comandi_DW.tenuta) {
    /* Outport: '<Root>/v_rif' */
    g0_comandi_Y.v_rif = 0;

    /* Outport: '<Root>/omega_rif' */
    g0_comandi_Y.omega_rif = 0;

    /* Outport: '<Root>/freno_rif' */
    g0_comandi_Y.freno_rif = 2U;
  } else {
    /* Outport: '<Root>/v_rif' */
    g0_comandi_Y.v_rif = g0_comandi_DW.v_ult;

    /* Outport: '<Root>/omega_rif' */
    g0_comandi_Y.omega_rif = g0_comandi_DW.omega_ult;

    /* Outport: '<Root>/freno_rif' */
    g0_comandi_Y.freno_rif = g0_comandi_DW.freno_ult;
  }
}

/* Model step function */
void g0_comandi_step(void)
{
  uint32_t tmp;

  /* Chart: '<Root>/Stati' incorporates:
   *  Inport: '<Root>/cmd_nuovo'
   *  Inport: '<Root>/estop_nuovo'
   *  Inport: '<Root>/fermo'
   *  Inport: '<Root>/freno_cmd'
   *  Inport: '<Root>/omega_cmd'
   *  Inport: '<Root>/v_cmd'
   */
  switch (g0_comandi_DW.is_c3_g0_comandi) {
   case g0_comandi_IN_Attesa:
    /* Outport: '<Root>/stato' */
    g0_comandi_Y.stato = 0U;
    if ((g0_comandi_U.cmd_nuovo) && (!g0_comandi_U.estop_nuovo)) {
      g0_comandi_DW.is_c3_g0_comandi = g0_comandi_IN_Attivo;
      g0_comandi_enter_atomic_Attivo();
    } else if (g0_comandi_U.estop_nuovo) {
      g0_comandi_DW.is_c3_g0_comandi = g0_comandi_IN_Estop;

      /* Outport: '<Root>/stato' */
      g0_comandi_Y.stato = 3U;
      g0_comandi_DW.n = 0U;

      /* Outport: '<Root>/v_rif' */
      g0_comandi_Y.v_rif = 0;

      /* Outport: '<Root>/omega_rif' */
      g0_comandi_Y.omega_rif = 0;

      /* Outport: '<Root>/freno_rif' */
      g0_comandi_Y.freno_rif = 2U;
    } else {
      /* no actions */
    }
    break;

   case g0_comandi_IN_Attivo:
    /* Outport: '<Root>/stato' */
    g0_comandi_Y.stato = 1U;
    tmp = ((uint32_t)g0_comandi_DW.n) + 1U;
    if ((((uint32_t)g0_comandi_DW.n) + 1U) > ((uint32_t)255U)) {
      tmp = 255U;
    }

    if (((!g0_comandi_U.cmd_nuovo) && (!g0_comandi_U.estop_nuovo)) && (tmp >=
         ((uint32_t)25U))) {
      g0_comandi_DW.is_c3_g0_comandi = g0_comandi_IN_Scaduto;

      /* Outport: '<Root>/stato' */
      g0_comandi_Y.stato = 2U;

      /* Outport: '<Root>/v_rif' */
      g0_comandi_Y.v_rif = 0;

      /* Outport: '<Root>/omega_rif' */
      g0_comandi_Y.omega_rif = 0;

      /* Outport: '<Root>/freno_rif' */
      g0_comandi_Y.freno_rif = 1U;
    } else if (g0_comandi_U.estop_nuovo) {
      g0_comandi_DW.is_c3_g0_comandi = g0_comandi_IN_Estop;

      /* Outport: '<Root>/stato' */
      g0_comandi_Y.stato = 3U;
      g0_comandi_DW.n = 0U;

      /* Outport: '<Root>/v_rif' */
      g0_comandi_Y.v_rif = 0;

      /* Outport: '<Root>/omega_rif' */
      g0_comandi_Y.omega_rif = 0;

      /* Outport: '<Root>/freno_rif' */
      g0_comandi_Y.freno_rif = 2U;
    } else {
      if (g0_comandi_U.cmd_nuovo) {
        g0_comandi_DW.n = 0U;
        g0_comandi_DW.v_ult = g0_comandi_U.v_cmd;
        g0_comandi_DW.omega_ult = g0_comandi_U.omega_cmd;
        g0_comandi_DW.freno_ult = g0_comandi_U.freno_cmd;
        g0_comandi_DW.tenuta = ((g0_comandi_U.freno_cmd >= ((uint8_t)2)) ||
          (g0_comandi_DW.tenuta));
      } else {
        tmp = ((uint32_t)g0_comandi_DW.n) + 1U;
        if ((((uint32_t)g0_comandi_DW.n) + 1U) > ((uint32_t)255U)) {
          tmp = 255U;
        }

        g0_comandi_DW.n = (uint8_t)tmp;
      }

      g0_comandi_DW.tenuta = (((!g0_comandi_U.fermo) || (g0_comandi_DW.freno_ult
        >= ((uint8_t)2))) && (g0_comandi_DW.tenuta));
      if (g0_comandi_DW.tenuta) {
        /* Outport: '<Root>/v_rif' */
        g0_comandi_Y.v_rif = 0;

        /* Outport: '<Root>/omega_rif' */
        g0_comandi_Y.omega_rif = 0;

        /* Outport: '<Root>/freno_rif' */
        g0_comandi_Y.freno_rif = 2U;
      } else {
        /* Outport: '<Root>/v_rif' */
        g0_comandi_Y.v_rif = g0_comandi_DW.v_ult;

        /* Outport: '<Root>/omega_rif' */
        g0_comandi_Y.omega_rif = g0_comandi_DW.omega_ult;

        /* Outport: '<Root>/freno_rif' */
        g0_comandi_Y.freno_rif = g0_comandi_DW.freno_ult;
      }
    }
    break;

   case g0_comandi_IN_Estop:
    /* Outport: '<Root>/stato' */
    g0_comandi_Y.stato = 3U;
    tmp = ((uint32_t)g0_comandi_DW.n) + 1U;
    if ((((uint32_t)g0_comandi_DW.n) + 1U) > ((uint32_t)255U)) {
      tmp = 255U;
    }

    if (((g0_comandi_U.cmd_nuovo) && (!g0_comandi_U.estop_nuovo)) && (tmp >=
         ((uint32_t)25U))) {
      g0_comandi_DW.is_c3_g0_comandi = g0_comandi_IN_Attivo;
      g0_comandi_enter_atomic_Attivo();
    } else if (g0_comandi_U.estop_nuovo) {
      g0_comandi_DW.n = 0U;
    } else if (g0_comandi_DW.n < ((uint8_t)25)) {
      g0_comandi_DW.n = (uint8_t)((int32_t)(((int32_t)g0_comandi_DW.n) + 1));
    } else {
      /* no actions */
    }
    break;

   default:
    /* Outport: '<Root>/stato' */
    /* case IN_Scaduto: */
    g0_comandi_Y.stato = 2U;
    if ((g0_comandi_U.cmd_nuovo) && (!g0_comandi_U.estop_nuovo)) {
      g0_comandi_DW.is_c3_g0_comandi = g0_comandi_IN_Attivo;
      g0_comandi_enter_atomic_Attivo();
    } else if (g0_comandi_U.estop_nuovo) {
      g0_comandi_DW.is_c3_g0_comandi = g0_comandi_IN_Estop;

      /* Outport: '<Root>/stato' */
      g0_comandi_Y.stato = 3U;
      g0_comandi_DW.n = 0U;

      /* Outport: '<Root>/v_rif' */
      g0_comandi_Y.v_rif = 0;

      /* Outport: '<Root>/omega_rif' */
      g0_comandi_Y.omega_rif = 0;

      /* Outport: '<Root>/freno_rif' */
      g0_comandi_Y.freno_rif = 2U;
    } else {
      /* no actions */
    }
    break;
  }

  /* End of Chart: '<Root>/Stati' */
}

/* Model initialize function */
void g0_comandi_initialize(void)
{
  /* Chart: '<Root>/Stati' */
  g0_comandi_DW.is_c3_g0_comandi = g0_comandi_IN_Attesa;
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
