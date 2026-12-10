/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: rover_odometry.c
 *
 * Code generated for Simulink model 'rover_odometry'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Thu Dec 10 10:00:13 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "rover_odometry.h"
#include <math.h>
#include "rtwtypes.h"

/* Block states (default storage) */
DW_rover_odometry_T rover_odometry_DW;

/* External inputs (root inport signals with default storage) */
ExtU_rover_odometry_T rover_odometry_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_rover_odometry_T rover_odometry_Y;

/* Real-time model */
static RT_MODEL_rover_odometry_T rover_odometry_M_;
RT_MODEL_rover_odometry_T *const rover_odometry_M = &rover_odometry_M_;

/* Model step function */
void rover_odometry_step(void)
{
  real32_T rtb_gain_half_ds;
  real32_T rtb_gain_k_enc_L;
  real32_T rtb_gain_k_enc_R;

  /* Gain: '<Root>/gain_k_enc_R' incorporates:
   *  DataTypeConversion: '<Root>/cast_ticks_R'
   *  Inport: '<Root>/delta_ticks_R'
   */
  rtb_gain_k_enc_R = 0.000378154655F * (real32_T)rover_odometry_U.delta_ticks_R;

  /* Gain: '<Root>/gain_k_enc_L' incorporates:
   *  DataTypeConversion: '<Root>/cast_ticks_L'
   *  Inport: '<Root>/delta_ticks_L'
   */
  rtb_gain_k_enc_L = 0.000378154655F * (real32_T)rover_odometry_U.delta_ticks_L;

  /* Gain: '<Root>/gain_half_ds' incorporates:
   *  Sum: '<Root>/sum_ds'
   */
  rtb_gain_half_ds = (rtb_gain_k_enc_R + rtb_gain_k_enc_L) * 0.5F;

  /* Gain: '<Root>/gain_inv_b' incorporates:
   *  Sum: '<Root>/diff_ds'
   */
  rtb_gain_k_enc_R = (rtb_gain_k_enc_R - rtb_gain_k_enc_L) * 7.40740728F;

  /* Sum: '<Root>/sum_theta_mid' incorporates:
   *  Gain: '<Root>/gain_half_dtheta'
   *  UnitDelay: '<Root>/delay_theta'
   */
  rtb_gain_k_enc_L = 0.5F * rtb_gain_k_enc_R +
    rover_odometry_DW.delay_theta_DSTATE;

  /* Switch: '<Root>/sw_reset_x' incorporates:
   *  Constant: '<Root>/const_zero'
   *  Inport: '<Root>/reset_pose'
   *  Product: '<Root>/prod_dx'
   *  Product: '<Root>/prod_dy'
   *  Sum: '<Root>/sum_x'
   *  Sum: '<Root>/sum_y'
   *  Switch: '<Root>/sw_reset_theta'
   *  Switch: '<Root>/sw_reset_y'
   *  Trigonometry: '<Root>/cos_mid'
   *  Trigonometry: '<Root>/sin_mid'
   *  UnitDelay: '<Root>/delay_x'
   *  UnitDelay: '<Root>/delay_y'
   */
  if (rover_odometry_U.reset_pose) {
    rover_odometry_DW.delay_x_DSTATE = 0.0F;
    rover_odometry_DW.delay_y_DSTATE = 0.0F;

    /* Sum: '<Root>/sum_theta' incorporates:
     *  Constant: '<Root>/const_zero'
     *  UnitDelay: '<Root>/delay_theta'
     *  UnitDelay: '<Root>/delay_x'
     *  UnitDelay: '<Root>/delay_y'
     */
    rover_odometry_DW.delay_theta_DSTATE = 0.0F;
  } else {
    rover_odometry_DW.delay_x_DSTATE += rtb_gain_half_ds * cosf(rtb_gain_k_enc_L);
    rover_odometry_DW.delay_y_DSTATE += rtb_gain_half_ds * sinf(rtb_gain_k_enc_L);

    /* Sum: '<Root>/sum_theta' incorporates:
     *  Product: '<Root>/prod_dx'
     *  Product: '<Root>/prod_dy'
     *  Sum: '<Root>/sum_x'
     *  Sum: '<Root>/sum_y'
     *  Trigonometry: '<Root>/cos_mid'
     *  Trigonometry: '<Root>/sin_mid'
     *  UnitDelay: '<Root>/delay_theta'
     *  UnitDelay: '<Root>/delay_x'
     *  UnitDelay: '<Root>/delay_y'
     */
    rover_odometry_DW.delay_theta_DSTATE += rtb_gain_k_enc_R;

    /* Switch: '<S1>/sw_high' incorporates:
     *  Constant: '<S1>/const_pi'
     *  RelationalOperator: '<S1>/cmp_ge_pi'
     */
    if (rover_odometry_DW.delay_theta_DSTATE >= 3.14159274F) {
      /* Sum: '<Root>/sum_theta' incorporates:
       *  Constant: '<S1>/const_two_pi'
       *  Sum: '<S1>/sub_2pi'
       */
      rover_odometry_DW.delay_theta_DSTATE -= 6.28318548F;
    }

    /* End of Switch: '<S1>/sw_high' */

    /* Switch: '<S1>/sw_low' incorporates:
     *  Constant: '<S1>/const_neg_pi'
     *  RelationalOperator: '<S1>/cmp_lt_npi'
     */
    if (rover_odometry_DW.delay_theta_DSTATE < -3.14159274F) {
      /* Sum: '<Root>/sum_theta' incorporates:
       *  Constant: '<S1>/const_two_pi'
       *  Sum: '<S1>/add_2pi'
       *  UnitDelay: '<Root>/delay_theta'
       */
      rover_odometry_DW.delay_theta_DSTATE += 6.28318548F;
    }

    /* End of Switch: '<S1>/sw_low' */
  }

  /* End of Switch: '<Root>/sw_reset_x' */

  /* Outport: '<Root>/x_m' incorporates:
   *  UnitDelay: '<Root>/delay_x'
   */
  rover_odometry_Y.x_m = rover_odometry_DW.delay_x_DSTATE;

  /* Outport: '<Root>/y_m' incorporates:
   *  UnitDelay: '<Root>/delay_y'
   */
  rover_odometry_Y.y_m = rover_odometry_DW.delay_y_DSTATE;

  /* Outport: '<Root>/theta_rad' incorporates:
   *  UnitDelay: '<Root>/delay_theta'
   */
  rover_odometry_Y.theta_rad = rover_odometry_DW.delay_theta_DSTATE;
}

/* Model initialize function */
void rover_odometry_initialize(void)
{
  /* (no initialization code required) */
}

/* Model terminate function */
void rover_odometry_terminate(void)
{
  /* (no terminate code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
