/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: rover_unicycle.h
 *
 * Code generated for Simulink model 'rover_unicycle'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Thu Dec 10 13:10:04 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef rover_unicycle_h_
#define rover_unicycle_h_
#ifndef rover_unicycle_COMMON_INCLUDES_
#define rover_unicycle_COMMON_INCLUDES_
#include <stdbool.h>
#include <stdint.h>
#endif                                 /* rover_unicycle_COMMON_INCLUDES_ */

#include "rover_unicycle_types.h"

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* External inputs (root inport signals with default storage) */
typedef struct {
  float v_cmd;                         /* '<Root>/v_cmd' */
  float omega_cmd;                     /* '<Root>/omega_cmd' */
  float omega_R_meas;                  /* '<Root>/omega_R_meas' */
  float omega_L_meas;                  /* '<Root>/omega_L_meas' */
} ExtU_rover_unicycle_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  float omega_R_ref;                   /* '<Root>/omega_R_ref' */
  float omega_L_ref;                   /* '<Root>/omega_L_ref' */
  float v_R_ref;                       /* '<Root>/v_R_ref' */
  float v_L_ref;                       /* '<Root>/v_L_ref' */
  float v_meas;                        /* '<Root>/v_meas' */
  float omega_meas;                    /* '<Root>/omega_meas' */
} ExtY_rover_unicycle_T;

/* Real-time Model Data Structure */
struct tag_RTM_rover_unicycle_T {
  const char * volatile errorStatus;
};

/* External inputs (root inport signals with default storage) */
extern ExtU_rover_unicycle_T rover_unicycle_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_rover_unicycle_T rover_unicycle_Y;

/* Model entry point functions */
extern void rover_unicycle_initialize(void);
extern void rover_unicycle_step(void);
extern void rover_unicycle_terminate(void);

/* Real-time Model object */
extern RT_MODEL_rover_unicycle_T *const rover_unicycle_M;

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
 * '<Root>' : 'rover_unicycle'
 */
#endif                                 /* rover_unicycle_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
