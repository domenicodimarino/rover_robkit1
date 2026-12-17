/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_deadline_check.h
 *
 * Code generated for Simulink model 'g0_deadline_check'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Thu Dec 10 13:50:10 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef g0_deadline_check_h_
#define g0_deadline_check_h_
#ifndef g0_deadline_check_COMMON_INCLUDES_
#define g0_deadline_check_COMMON_INCLUDES_
#include <stdbool.h>
#include <stdint.h>
#endif                                 /* g0_deadline_check_COMMON_INCLUDES_ */

#include "g0_deadline_check_types.h"
#include <string.h>

/* Macros for accessing real-time model data structure */
#ifndef rtmGetRootDWork
#define rtmGetRootDWork(rtm)           ((rtm)->dwork)
#endif

#ifndef rtmSetRootDWork
#define rtmSetRootDWork(rtm, val)      ((rtm)->dwork = (val))
#endif

#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* Block states (default storage) for system '<Root>' */
typedef struct {
  uint8_t is_c3_g0_deadline_check;     /* '<Root>/Controllo' */
} DW_g0_deadline_check_T;

/* Real-time Model Data Structure */
struct tag_RTM_g0_deadline_check_T {
  const char * volatile errorStatus;
  DW_g0_deadline_check_T *dwork;
};

/* Model entry point functions */
extern void g0_deadline_check_initialize(RT_MODEL_g0_deadline_check_T *const
  g0_deadline_check_M, bool *g0_deadline_check_U_late, uint8_t
  *g0_deadline_check_U_max_miss, bool *g0_deadline_check_Y_fail, uint8_t
  *g0_deadline_check_Y_n_miss);
extern void g0_deadline_check_step(RT_MODEL_g0_deadline_check_T *const
  g0_deadline_check_M, bool g0_deadline_check_U_late, uint8_t
  g0_deadline_check_U_max_miss, bool *g0_deadline_check_Y_fail, uint8_t
  *g0_deadline_check_Y_n_miss);

/*-
 * The generated code includes comments that allow you to trace directly
 * back to the appropriate location in the model.  The basic format
 * is <system>/block_name, where system is the system number (uniquely
 * assigned by Simulink) and block_name is the name of the block.
 *
 * Use the MATLAB hilite_system command to trace the generated code back
 * to the model.  For example,
 *
 * hilite_system('<S3>')    - opens system 3
 * hilite_system('<S3>/Kp') - opens and selects block Kp which resides in S3
 *
 * Here is the system hierarchy for this model
 *
 * '<Root>' : 'g0_deadline_check'
 * '<S1>'   : 'g0_deadline_check/Controllo'
 */
#endif                                 /* g0_deadline_check_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
