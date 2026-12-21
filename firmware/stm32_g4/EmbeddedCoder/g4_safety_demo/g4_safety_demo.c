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
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Sun Dec 20 19:12:05 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "g4_safety_demo.h"
#include <stdint.h>
#include <stdbool.h>

/* Named constants for Chart: '<Root>/G4_Safety_Chart' */
#define g4_safety_demo_IN_DEGRADED     ((uint8_t)1U)
#define g4_safety_demo_IN_ESTOP        ((uint8_t)2U)
#define g4_safety_demo_IN_NORMAL       ((uint8_t)3U)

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
  bool tmp;

  /* Chart: '<Root>/G4_Safety_Chart' incorporates:
   *  Inport: '<Root>/batt_mv'
   *  Inport: '<Root>/dist_front_mm'
   *  Inport: '<Root>/estop_btn'
   *  Inport: '<Root>/temp_dc'
   */
  if (g4_safety_demo_DW.is_active_c3_g4_safety_demo == ((uint8_t)0)) {
    g4_safety_demo_DW.is_active_c3_g4_safety_demo = 1U;
    g4_safety_demo_DW.is_c3_g4_safety_demo = g4_safety_demo_IN_NORMAL;

    /* Outport: '<Root>/sys_mode' */
    g4_safety_demo_Y.sys_mode = 1U;

    /* Outport: '<Root>/vel_limit_mms' */
    g4_safety_demo_Y.vel_limit_mms = 250;
  } else {
    switch (g4_safety_demo_DW.is_c3_g4_safety_demo) {
     case g4_safety_demo_IN_DEGRADED:
      /* Outport: '<Root>/sys_mode' */
      g4_safety_demo_Y.sys_mode = 2U;

      /* Outport: '<Root>/vel_limit_mms' */
      g4_safety_demo_Y.vel_limit_mms = 120;
      if ((((g4_safety_demo_U.estop_btn != ((uint8_t)0)) ||
            (g4_safety_demo_U.dist_front_mm < ((uint16_t)750))) ||
           (g4_safety_demo_U.temp_dc >= ((int16_t)550))) ||
          (g4_safety_demo_U.batt_mv <= ((uint16_t)6600))) {
        g4_safety_demo_DW.is_c3_g4_safety_demo = g4_safety_demo_IN_ESTOP;

        /* Outport: '<Root>/sys_mode' */
        g4_safety_demo_Y.sys_mode = 3U;

        /* Outport: '<Root>/vel_limit_mms' */
        g4_safety_demo_Y.vel_limit_mms = 0;
      } else if ((g4_safety_demo_U.temp_dc <= ((int16_t)420)) &&
                 (g4_safety_demo_U.batt_mv >= ((uint16_t)7500))) {
        g4_safety_demo_DW.is_c3_g4_safety_demo = g4_safety_demo_IN_NORMAL;

        /* Outport: '<Root>/sys_mode' */
        g4_safety_demo_Y.sys_mode = 1U;

        /* Outport: '<Root>/vel_limit_mms' */
        g4_safety_demo_Y.vel_limit_mms = 250;
      } else {
        /* no actions */
      }
      break;

     case g4_safety_demo_IN_ESTOP:
      /* Outport: '<Root>/sys_mode' */
      g4_safety_demo_Y.sys_mode = 3U;

      /* Outport: '<Root>/vel_limit_mms' */
      g4_safety_demo_Y.vel_limit_mms = 0;
      tmp = ((g4_safety_demo_U.estop_btn == ((uint8_t)0)) &&
             (g4_safety_demo_U.dist_front_mm >= ((uint16_t)850)));
      if (((tmp && (g4_safety_demo_U.temp_dc < ((int16_t)520))) &&
           (g4_safety_demo_U.batt_mv > ((uint16_t)6900))) &&
          ((g4_safety_demo_U.temp_dc >= ((int16_t)450)) ||
           (g4_safety_demo_U.batt_mv <= ((uint16_t)7200)))) {
        g4_safety_demo_DW.is_c3_g4_safety_demo = g4_safety_demo_IN_DEGRADED;

        /* Outport: '<Root>/sys_mode' */
        g4_safety_demo_Y.sys_mode = 2U;

        /* Outport: '<Root>/vel_limit_mms' */
        g4_safety_demo_Y.vel_limit_mms = 120;
      } else if ((tmp && (g4_safety_demo_U.temp_dc < ((int16_t)450))) &&
                 (g4_safety_demo_U.batt_mv > ((uint16_t)7200))) {
        g4_safety_demo_DW.is_c3_g4_safety_demo = g4_safety_demo_IN_NORMAL;

        /* Outport: '<Root>/sys_mode' */
        g4_safety_demo_Y.sys_mode = 1U;

        /* Outport: '<Root>/vel_limit_mms' */
        g4_safety_demo_Y.vel_limit_mms = 250;
      } else {
        /* no actions */
      }
      break;

     default:
      /* Outport: '<Root>/sys_mode' */
      /* case IN_NORMAL: */
      g4_safety_demo_Y.sys_mode = 1U;

      /* Outport: '<Root>/vel_limit_mms' */
      g4_safety_demo_Y.vel_limit_mms = 250;
      if ((((g4_safety_demo_U.estop_btn != ((uint8_t)0)) ||
            (g4_safety_demo_U.dist_front_mm < ((uint16_t)750))) ||
           (g4_safety_demo_U.temp_dc >= ((int16_t)550))) ||
          (g4_safety_demo_U.batt_mv <= ((uint16_t)6600))) {
        g4_safety_demo_DW.is_c3_g4_safety_demo = g4_safety_demo_IN_ESTOP;

        /* Outport: '<Root>/sys_mode' */
        g4_safety_demo_Y.sys_mode = 3U;

        /* Outport: '<Root>/vel_limit_mms' */
        g4_safety_demo_Y.vel_limit_mms = 0;
      } else if ((g4_safety_demo_U.temp_dc >= ((int16_t)450)) ||
                 (g4_safety_demo_U.batt_mv <= ((uint16_t)7200))) {
        g4_safety_demo_DW.is_c3_g4_safety_demo = g4_safety_demo_IN_DEGRADED;

        /* Outport: '<Root>/sys_mode' */
        g4_safety_demo_Y.sys_mode = 2U;

        /* Outport: '<Root>/vel_limit_mms' */
        g4_safety_demo_Y.vel_limit_mms = 120;
      } else {
        /* no actions */
      }
      break;
    }
  }

  /* End of Chart: '<Root>/G4_Safety_Chart' */
}

/* Model initialize function */
void g4_safety_demo_initialize(void)
{
  /* (no initialization code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
