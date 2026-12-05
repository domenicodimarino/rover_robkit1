/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g4_safety_demo.c
 *
 * Code generated for Simulink model 'g4_safety_demo'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.1 (R2025a) 21-Nov-2024
 * C/C++ source code generated on : Sat Dec  5 16:38:13 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "g4_safety_demo.h"

/* Block states (default storage) */
DW_g4_safety_demo_T g4_safety_demo_DW;

/* External inputs (root inport signals with default storage) */
ExtU_g4_safety_demo_T g4_safety_demo_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_g4_safety_demo_T g4_safety_demo_Y;

/* Real-time model */
static RT_MODEL_g4_safety_demo_T g4_safety_demo_M_;
RT_MODEL_g4_safety_demo_T *const g4_safety_demo_M = &g4_safety_demo_M_;

/* Model step function */
void g4_safety_demo_step(void)
{
  /* Truth Table: '<Root>/G4_Safety_Table' incorporates:
   *  Inport: '<Root>/batt_mv'
   *  Inport: '<Root>/dist_front_mm'
   *  Inport: '<Root>/estop_btn'
   *  Inport: '<Root>/temp_dc'
   */
  /*  Pulsante E-Stop premuto */
  /*  Ostacolo emergenza < 750 mm */
  /*  Ostacolo rientrato >= 850 mm */
  /*  Allarme temp o batteria */
  /*  Rientro isteresi temp e batt */
  /*  Stato precedente ESTOP */
  /*  Stato precedente DEGRADED */
  if (g4_safety_demo_U.estop_btn != 0) {
    /*  Modalita ESTOP (0 mm/s) */
    g4_safety_demo_DW.prev_mode = 3U;

    /* Outport: '<Root>/sys_mode' */
    g4_safety_demo_Y.sys_mode = 3U;

    /* Outport: '<Root>/vel_limit_mms' */
    g4_safety_demo_Y.vel_limit_mms = 0;
  } else if (g4_safety_demo_U.dist_front_mm < 750) {
    /*  Modalita ESTOP (0 mm/s) */
    g4_safety_demo_DW.prev_mode = 3U;

    /* Outport: '<Root>/sys_mode' */
    g4_safety_demo_Y.sys_mode = 3U;

    /* Outport: '<Root>/vel_limit_mms' */
    g4_safety_demo_Y.vel_limit_mms = 0;
  } else if ((g4_safety_demo_U.dist_front_mm < 850) &&
             (g4_safety_demo_DW.prev_mode == 3)) {
    /* Outport: '<Root>/sys_mode' */
    /*  Modalita ESTOP (0 mm/s) */
    g4_safety_demo_Y.sys_mode = 3U;

    /* Outport: '<Root>/vel_limit_mms' */
    g4_safety_demo_Y.vel_limit_mms = 0;
  } else if ((g4_safety_demo_U.temp_dc >= 500) || (g4_safety_demo_U.batt_mv <=
              6900)) {
    /*  Modalita DEGRADED (250 mm/s) */
    g4_safety_demo_DW.prev_mode = 2U;

    /* Outport: '<Root>/sys_mode' */
    g4_safety_demo_Y.sys_mode = 2U;

    /* Outport: '<Root>/vel_limit_mms' */
    g4_safety_demo_Y.vel_limit_mms = 250;
  } else if (((g4_safety_demo_U.temp_dc > 470) || (g4_safety_demo_U.batt_mv <
               7200)) && (g4_safety_demo_DW.prev_mode == 2)) {
    /* Outport: '<Root>/sys_mode' */
    /*  Modalita DEGRADED (250 mm/s) */
    g4_safety_demo_Y.sys_mode = 2U;

    /* Outport: '<Root>/vel_limit_mms' */
    g4_safety_demo_Y.vel_limit_mms = 250;
  } else {
    /*  Default */
    /*  Modalita NORMAL (500 mm/s) */
    g4_safety_demo_DW.prev_mode = 1U;

    /* Outport: '<Root>/sys_mode' */
    g4_safety_demo_Y.sys_mode = 1U;

    /* Outport: '<Root>/vel_limit_mms' */
    g4_safety_demo_Y.vel_limit_mms = 500;
  }

  /* End of Truth Table: '<Root>/G4_Safety_Table' */
}

/* Model initialize function */
void g4_safety_demo_initialize(void)
{
  /* SystemInitialize for Truth Table: '<Root>/G4_Safety_Table' */
  g4_safety_demo_DW.prev_mode = 1U;
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
