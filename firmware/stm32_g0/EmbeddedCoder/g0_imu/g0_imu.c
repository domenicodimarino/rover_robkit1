/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_imu.c
 *
 * Code generated for Simulink model 'g0_imu'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Sun Dec 20 22:00:43 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "g0_imu.h"
#include <stdint.h>
#include <stdbool.h>

/* Block states (default storage) */
DW_g0_imu_T g0_imu_DW;

/* External inputs (root inport signals with default storage) */
ExtU_g0_imu_T g0_imu_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_g0_imu_T g0_imu_Y;

/* Real-time model */
static RT_MODEL_g0_imu_T g0_imu_M_;
RT_MODEL_g0_imu_T *const g0_imu_M = &g0_imu_M_;

/* Model step function */
void g0_imu_step(void)
{
  int32_t i;
  int16_t raw[6];
  bool exitg1;
  bool y;

  /* MATLAB Function: '<Root>/Misure' incorporates:
   *  Inport: '<Root>/acc_raw'
   *  Inport: '<Root>/gyr_raw'
   *  Inport: '<Root>/nuovo'
   */
  if (g0_imu_U.nuovo) {
    g0_imu_DW.n_err = 0U;
    raw[0] = g0_imu_U.acc_raw[0];
    raw[3] = g0_imu_U.gyr_raw[0];
    raw[1] = g0_imu_U.acc_raw[1];
    raw[4] = g0_imu_U.gyr_raw[1];
    raw[2] = g0_imu_U.acc_raw[2];
    raw[5] = g0_imu_U.gyr_raw[2];
    y = true;
    i = 0;
    exitg1 = false;
    while ((!exitg1) && (i < ((int32_t)((int8_t)6)))) {
      if (raw[i] != g0_imu_DW.prec[i]) {
        y = false;
        exitg1 = true;
      } else {
        i++;
      }
    }

    if (y) {
      if (g0_imu_DW.n_uguali < ((uint8_t)25)) {
        g0_imu_DW.n_uguali = (uint8_t)((int32_t)(((int32_t)g0_imu_DW.n_uguali) +
          1));
      }
    } else {
      g0_imu_DW.n_uguali = 0U;
    }

    for (i = 0; i < 6; i++) {
      g0_imu_DW.prec[i] = raw[i];
    }

    g0_imu_DW.acc_m[0] = ((float)g0_imu_U.acc_raw[0]) * 0.000598205661F;
    g0_imu_DW.gyr_m[0] = ((float)g0_imu_U.gyr_raw[0]) * 0.00122173049F;
    g0_imu_DW.acc_m[1] = ((float)g0_imu_U.acc_raw[1]) * 0.000598205661F;
    g0_imu_DW.gyr_m[1] = ((float)g0_imu_U.gyr_raw[1]) * 0.00122173049F;
    g0_imu_DW.acc_m[2] = ((float)g0_imu_U.acc_raw[2]) * 0.000598205661F;
    g0_imu_DW.gyr_m[2] = ((float)g0_imu_U.gyr_raw[2]) * 0.00122173049F;
  } else if (g0_imu_DW.n_err < ((uint8_t)5)) {
    g0_imu_DW.n_err = (uint8_t)((int32_t)(((int32_t)g0_imu_DW.n_err) + 1));
  } else {
    /* no actions */
  }

  /* Outport: '<Root>/acc' incorporates:
   *  MATLAB Function: '<Root>/Misure'
   */
  g0_imu_Y.acc[0] = g0_imu_DW.acc_m[0];

  /* Outport: '<Root>/gyr' incorporates:
   *  MATLAB Function: '<Root>/Misure'
   */
  g0_imu_Y.gyr[0] = g0_imu_DW.gyr_m[0];

  /* Outport: '<Root>/acc' incorporates:
   *  MATLAB Function: '<Root>/Misure'
   */
  g0_imu_Y.acc[1] = g0_imu_DW.acc_m[1];

  /* Outport: '<Root>/gyr' incorporates:
   *  MATLAB Function: '<Root>/Misure'
   */
  g0_imu_Y.gyr[1] = g0_imu_DW.gyr_m[1];

  /* Outport: '<Root>/acc' incorporates:
   *  MATLAB Function: '<Root>/Misure'
   */
  g0_imu_Y.acc[2] = g0_imu_DW.acc_m[2];

  /* Outport: '<Root>/gyr' incorporates:
   *  MATLAB Function: '<Root>/Misure'
   */
  g0_imu_Y.gyr[2] = g0_imu_DW.gyr_m[2];

  /* Outport: '<Root>/guasto' incorporates:
   *  MATLAB Function: '<Root>/Misure'
   */
  g0_imu_Y.guasto = ((g0_imu_DW.n_err >= ((uint8_t)5)) || (g0_imu_DW.n_uguali >=
    ((uint8_t)25)));
}

/* Model initialize function */
void g0_imu_initialize(void)
{
  /* (no initialization code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
