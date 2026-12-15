/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: rover_braking_ramps.h
 *
 * Code generated for Simulink model 'rover_braking_ramps'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Fri Dec 11 15:46:02 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef rover_braking_ramps_h_
#define rover_braking_ramps_h_
#ifndef rover_braking_ramps_COMMON_INCLUDES_
#define rover_braking_ramps_COMMON_INCLUDES_
#include <stdbool.h>
#include <stdint.h>
#endif                                /* rover_braking_ramps_COMMON_INCLUDES_ */

#include "rover_braking_ramps_types.h"

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* Block states (default storage) for system '<Root>' */
typedef struct {
  float delay_v_DSTATE;                /* '<Root>/delay_v' */
  float delay_w_DSTATE;                /* '<Root>/delay_w' */
} DW_rover_braking_ramps_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  float v_target_ms;                   /* '<Root>/v_target_ms' */
  float omega_target_rads;             /* '<Root>/omega_target_rads' */
  uint8_t brake_mode;                  /* '<Root>/brake_mode' */
  bool reset_ramp;                     /* '<Root>/reset_ramp' */
} ExtU_rover_braking_ramps_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  float v_ramp_ms;                     /* '<Root>/v_ramp_ms' */
  float omega_ramp_rads;               /* '<Root>/omega_ramp_rads' */
  bool is_stopped;                     /* '<Root>/is_stopped' */
} ExtY_rover_braking_ramps_T;

/* Real-time Model Data Structure */
struct tag_RTM_rover_braking_ramps_T {
  const char * volatile errorStatus;
};

/* Block states (default storage) */
extern DW_rover_braking_ramps_T rover_braking_ramps_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_rover_braking_ramps_T rover_braking_ramps_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_rover_braking_ramps_T rover_braking_ramps_Y;

/* Model entry point functions */
extern void rover_braking_ramps_initialize(void);
extern void rover_braking_ramps_step(void);
extern void rover_braking_ramps_terminate(void);

/* Real-time Model object */
extern RT_MODEL_rover_braking_ramps_T *const rover_braking_ramps_M;

/*-
 * These blocks were eliminated from the model due to optimizations:
 *
 * Block '<S1>/Data Type Duplicate' : Unused code path elimination
 * Block '<S1>/Data Type Propagation' : Unused code path elimination
 * Block '<S2>/Data Type Duplicate' : Unused code path elimination
 * Block '<S2>/Data Type Propagation' : Unused code path elimination
 */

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
 * '<Root>' : 'rover_braking_ramps'
 * '<S1>'   : 'rover_braking_ramps/clamp_dv'
 * '<S2>'   : 'rover_braking_ramps/clamp_dw'
 */
#endif                                 /* rover_braking_ramps_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
