/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: rover_braking_ramps.c
 *
 * Code generated for Simulink model 'rover_braking_ramps'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Mon Dec 28 16:05:55 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "rover_braking_ramps.h"
#include <math.h>
#include <stdbool.h>

/* Block states (default storage) */
DW_rover_braking_ramps_T rover_braking_ramps_DW;

/* External inputs (root inport signals with default storage) */
ExtU_rover_braking_ramps_T rover_braking_ramps_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_rover_braking_ramps_T rover_braking_ramps_Y;

/* Real-time model */
static RT_MODEL_rover_braking_ramps_T rover_braking_ramps_M_;
RT_MODEL_rover_braking_ramps_T *const rover_braking_ramps_M =
  &rover_braking_ramps_M_;

/* Model step function */
void rover_braking_ramps_step(void)
{
  float rtb_clamp_dv_lo;
  float rtb_sw_dv_max;
  bool rtb_cmp_is_emerg;
  bool rtb_cmp_is_normal;

  /* RelationalOperator: '<Root>/cmp_is_normal' incorporates:
   *  Constant: '<Root>/const_mode_none'
   *  Inport: '<Root>/brake_mode'
   */
  rtb_cmp_is_normal = (rover_braking_ramps_U.brake_mode == ((uint8_t)0));

  /* RelationalOperator: '<Root>/cmp_is_emerg' incorporates:
   *  Constant: '<Root>/const_mode_emerg'
   *  Inport: '<Root>/brake_mode'
   */
  rtb_cmp_is_emerg = (rover_braking_ramps_U.brake_mode >= ((uint8_t)2));

  /* Switch: '<Root>/sw_reset_v' incorporates:
   *  Constant: '<Root>/const_zero_f'
   *  Inport: '<Root>/reset_ramp'
   *  MinMax: '<Root>/clamp_dv_hi'
   *  MinMax: '<Root>/clamp_dv_lo'
   *  MinMax: '<Root>/clamp_dw_hi'
   *  MinMax: '<Root>/clamp_dw_lo'
   *  Sum: '<Root>/sum_err_v'
   *  Sum: '<Root>/sum_err_w'
   *  Sum: '<Root>/sum_v_next'
   *  Sum: '<Root>/sum_w_next'
   *  Switch: '<Root>/sw_dv_max'
   *  Switch: '<Root>/sw_dv_norm_or_smooth'
   *  Switch: '<Root>/sw_reset_w'
   *  UnaryMinus: '<Root>/neg_dv_max'
   *  UnaryMinus: '<Root>/neg_dw_max'
   *  UnitDelay: '<Root>/delay_v'
   *  UnitDelay: '<Root>/delay_w'
   */
  if (rover_braking_ramps_U.reset_ramp) {
    rover_braking_ramps_DW.delay_v_DSTATE = 0.0F;
    rover_braking_ramps_DW.delay_w_DSTATE = 0.0F;
  } else {
    if (rtb_cmp_is_emerg) {
      /* Switch: '<Root>/sw_dv_max' incorporates:
       *  Constant: '<Root>/const_dv_emerg'
       */
      rtb_sw_dv_max = 0.01F;
    } else if (rtb_cmp_is_normal) {
      /* Switch: '<Root>/sw_dv_norm_or_smooth' incorporates:
       *  Constant: '<Root>/const_dv_acc'
       *  Switch: '<Root>/sw_dv_max'
       */
      rtb_sw_dv_max = 0.005F;
    } else {
      /* Switch: '<Root>/sw_dv_max' incorporates:
       *  Constant: '<Root>/const_dv_smooth'
       *  Switch: '<Root>/sw_dv_norm_or_smooth'
       */
      rtb_sw_dv_max = 0.00349999988F;
    }

    /* Switch: '<Root>/sw_v_eff' incorporates:
     *  Constant: '<Root>/const_zero_f'
     *  Switch: '<Root>/sw_dv_max'
     *  Switch: '<Root>/sw_dv_norm_or_smooth'
     */
    if (rtb_cmp_is_normal) {
      /* Saturate: '<Root>/sat_v' incorporates:
       *  Inport: '<Root>/v_target_ms'
       */
      if (rover_braking_ramps_U.v_target_ms > 0.25F) {
        rtb_clamp_dv_lo = 0.25F;
      } else if (rover_braking_ramps_U.v_target_ms < -0.25F) {
        rtb_clamp_dv_lo = -0.25F;
      } else {
        rtb_clamp_dv_lo = rover_braking_ramps_U.v_target_ms;
      }

      /* End of Saturate: '<Root>/sat_v' */
    } else {
      rtb_clamp_dv_lo = 0.0F;
    }

    /* End of Switch: '<Root>/sw_v_eff' */
    rover_braking_ramps_DW.delay_v_DSTATE += fminf(fmaxf(rtb_clamp_dv_lo -
      rover_braking_ramps_DW.delay_v_DSTATE, -rtb_sw_dv_max), rtb_sw_dv_max);

    /* Switch: '<Root>/sw_dw_max' incorporates:
     *  Constant: '<Root>/const_dw_emerg'
     *  Constant: '<Root>/const_dw_smooth'
     *  MinMax: '<Root>/clamp_dv_hi'
     *  MinMax: '<Root>/clamp_dv_lo'
     *  Sum: '<Root>/sum_err_v'
     *  Sum: '<Root>/sum_v_next'
     *  Switch: '<Root>/sw_dw_norm_or_smooth'
     *  UnaryMinus: '<Root>/neg_dv_max'
     *  UnitDelay: '<Root>/delay_v'
     */
    if (rtb_cmp_is_emerg) {
      rtb_sw_dv_max = 0.08F;
    } else if (rtb_cmp_is_normal) {
      /* Switch: '<Root>/sw_dw_norm_or_smooth' incorporates:
       *  Constant: '<Root>/const_dw_norm'
       */
      rtb_sw_dv_max = 0.04F;
    } else {
      rtb_sw_dv_max = 0.03F;
    }

    /* End of Switch: '<Root>/sw_dw_max' */

    /* Switch: '<Root>/sw_w_eff' incorporates:
     *  Constant: '<Root>/const_zero_f'
     */
    if (rtb_cmp_is_normal) {
      /* Saturate: '<Root>/sat_omega' incorporates:
       *  Inport: '<Root>/omega_target_rads'
       */
      if (rover_braking_ramps_U.omega_target_rads > 2.0F) {
        rtb_clamp_dv_lo = 2.0F;
      } else if (rover_braking_ramps_U.omega_target_rads < -2.0F) {
        rtb_clamp_dv_lo = -2.0F;
      } else {
        rtb_clamp_dv_lo = rover_braking_ramps_U.omega_target_rads;
      }

      /* End of Saturate: '<Root>/sat_omega' */
    } else {
      rtb_clamp_dv_lo = 0.0F;
    }

    /* End of Switch: '<Root>/sw_w_eff' */
    rover_braking_ramps_DW.delay_w_DSTATE += fminf(fmaxf(rtb_clamp_dv_lo -
      rover_braking_ramps_DW.delay_w_DSTATE, -rtb_sw_dv_max), rtb_sw_dv_max);
  }

  /* End of Switch: '<Root>/sw_reset_v' */

  /* Outport: '<Root>/v_ramp_ms' incorporates:
   *  UnitDelay: '<Root>/delay_v'
   */
  rover_braking_ramps_Y.v_ramp_ms = rover_braking_ramps_DW.delay_v_DSTATE;

  /* Outport: '<Root>/is_stopped' incorporates:
   *  Abs: '<Root>/abs_v'
   *  Abs: '<Root>/abs_w'
   *  Constant: '<Root>/const_v_eps'
   *  Constant: '<Root>/const_w_eps'
   *  Logic: '<Root>/and_stopped'
   *  RelationalOperator: '<Root>/cmp_v_stop'
   *  RelationalOperator: '<Root>/cmp_w_stop'
   *  UnitDelay: '<Root>/delay_v'
   *  UnitDelay: '<Root>/delay_w'
   */
  rover_braking_ramps_Y.is_stopped = ((fabsf
    (rover_braking_ramps_DW.delay_v_DSTATE) <= 0.001F) && (fabsf
    (rover_braking_ramps_DW.delay_w_DSTATE) <= 0.01F));

  /* Outport: '<Root>/omega_ramp_rads' incorporates:
   *  UnitDelay: '<Root>/delay_w'
   */
  rover_braking_ramps_Y.omega_ramp_rads = rover_braking_ramps_DW.delay_w_DSTATE;
}

/* Model initialize function */
void rover_braking_ramps_initialize(void)
{
  /* (no initialization code required) */
}

/* Model terminate function */
void rover_braking_ramps_terminate(void)
{
  /* (no terminate code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
