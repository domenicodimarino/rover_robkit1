/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_motor_ctrl_private.h
 *
 * Code generated for Simulink model 'g0_motor_ctrl'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Tue Dec 22 18:12:31 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef g0_motor_ctrl_private_h_
#define g0_motor_ctrl_private_h_
#include <stdbool.h>
#include <stdint.h>
#include "g0_motor_ctrl.h"
#include "g0_motor_ctrl_types.h"

extern void g0_motor_ctrl_Destra(bool rtu_attivo, float rtu_w_rif, float rtu_vel,
  bool rtu_altra_bloccata, bool rtu_esame, float *rty_duty, bool *rty_saturo,
  bool *rty_bloccata, DW_Destra_g0_motor_ctrl_T *localDW);

#endif                                 /* g0_motor_ctrl_private_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
