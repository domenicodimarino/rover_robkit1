/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: rover_unicycle.c
 *
 * Code generated for Simulink model 'rover_unicycle'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Thu Dec 10 10:00:06 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "rover_unicycle.h"
#include "rtwtypes.h"

/* External inputs (root inport signals with default storage) */
ExtU_rover_unicycle_T rover_unicycle_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_rover_unicycle_T rover_unicycle_Y;

/* Real-time model */
static RT_MODEL_rover_unicycle_T rover_unicycle_M_;
RT_MODEL_rover_unicycle_T *const rover_unicycle_M = &rover_unicycle_M_;

/* Model step function */
void rover_unicycle_step(void)
{
  real32_T rtb_gain_rL;
  real32_T rtb_gain_rR;

  /* Saturate: '<Root>/sat_v' incorporates:
   *  Inport: '<Root>/v_cmd'
   */
  if (rover_unicycle_U.v_cmd > 0.25F) {
    /* Sum: '<Root>/sum_vL' */
    rover_unicycle_Y.v_L_ref = 0.25F;
  } else if (rover_unicycle_U.v_cmd < -0.25F) {
    /* Sum: '<Root>/sum_vL' */
    rover_unicycle_Y.v_L_ref = -0.25F;
  } else {
    /* Sum: '<Root>/sum_vL' */
    rover_unicycle_Y.v_L_ref = rover_unicycle_U.v_cmd;
  }

  /* End of Saturate: '<Root>/sat_v' */

  /* Saturate: '<Root>/sat_omega' incorporates:
   *  Inport: '<Root>/omega_cmd'
   */
  if (rover_unicycle_U.omega_cmd > 2.0F) {
    rtb_gain_rL = 2.0F;
  } else if (rover_unicycle_U.omega_cmd < -2.0F) {
    rtb_gain_rL = -2.0F;
  } else {
    rtb_gain_rL = rover_unicycle_U.omega_cmd;
  }

  /* Gain: '<Root>/gain_half_b' incorporates:
   *  Saturate: '<Root>/sat_omega'
   */
  rtb_gain_rL *= 0.0675F;

  /* Sum: '<Root>/sum_vR' */
  rtb_gain_rR = rover_unicycle_Y.v_L_ref + rtb_gain_rL;

  /* Outport: '<Root>/omega_R_ref' incorporates:
   *  Gain: '<Root>/gain_inv_rR'
   */
  rover_unicycle_Y.omega_R_ref = 30.7692318F * rtb_gain_rR;

  /* Outport: '<Root>/v_R_ref' */
  rover_unicycle_Y.v_R_ref = rtb_gain_rR;

  /* Sum: '<Root>/sum_vL' */
  rover_unicycle_Y.v_L_ref -= rtb_gain_rL;

  /* Outport: '<Root>/omega_L_ref' incorporates:
   *  Gain: '<Root>/gain_inv_rL'
   */
  rover_unicycle_Y.omega_L_ref = 30.7692318F * rover_unicycle_Y.v_L_ref;

  /* Gain: '<Root>/gain_rR' incorporates:
   *  Inport: '<Root>/omega_R_meas'
   */
  rtb_gain_rR = 0.0325F * rover_unicycle_U.omega_R_meas;

  /* Gain: '<Root>/gain_rL' incorporates:
   *  Inport: '<Root>/omega_L_meas'
   */
  rtb_gain_rL = 0.0325F * rover_unicycle_U.omega_L_meas;

  /* Outport: '<Root>/v_meas' incorporates:
   *  Gain: '<Root>/gain_half_v'
   *  Sum: '<Root>/sum_v_meas'
   */
  rover_unicycle_Y.v_meas = (rtb_gain_rR + rtb_gain_rL) * 0.5F;

  /* Outport: '<Root>/omega_meas' incorporates:
   *  Gain: '<Root>/gain_inv_b'
   *  Sum: '<Root>/diff_v_meas'
   */
  rover_unicycle_Y.omega_meas = (rtb_gain_rR - rtb_gain_rL) * 7.40740728F;
}

/* Model initialize function */
void rover_unicycle_initialize(void)
{
  /* (no initialization code required) */
}

/* Model terminate function */
void rover_unicycle_terminate(void)
{
  /* (no terminate code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
