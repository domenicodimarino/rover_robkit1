/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: rover_odometry.h
 *
 * Code generated for Simulink model 'rover_odometry'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 26.2 (R2026b) 22-May-2026
 * C/C++ source code generated on : Wed Dec  9 14:27:48 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef rover_odometry_h_
#define rover_odometry_h_
#ifndef rover_odometry_COMMON_INCLUDES_
#define rover_odometry_COMMON_INCLUDES_
#include <stdbool.h>
#include <stdint.h>
#endif                                 /* rover_odometry_COMMON_INCLUDES_ */

#include "rover_odometry_types.h"

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* Block signals and states (default storage) for system '<Root>' */
typedef struct {
  float delay_x_DSTATE;                /* '<Root>/delay_x' */
  float delay_theta_DSTATE;            /* '<Root>/delay_theta' */
  float delay_y_DSTATE;                /* '<Root>/delay_y' */
} DW_rover_odometry_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  int32_t delta_ticks_R;               /* '<Root>/delta_ticks_R' */
  int32_t delta_ticks_L;               /* '<Root>/delta_ticks_L' */
  bool reset_pose;                     /* '<Root>/reset_pose' */
} ExtU_rover_odometry_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  float x_m;                           /* '<Root>/x_m' */
  float y_m;                           /* '<Root>/y_m' */
  float theta_rad;                     /* '<Root>/theta_rad' */
} ExtY_rover_odometry_T;

/* Real-time Model Data Structure */
struct tag_RTM_rover_odometry_T {
  const char * volatile errorStatus;
};

/* Block signals and states (default storage) */
extern DW_rover_odometry_T rover_odometry_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_rover_odometry_T rover_odometry_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_rover_odometry_T rover_odometry_Y;

/* Model entry point functions */
extern void rover_odometry_initialize(void);
extern void rover_odometry_step(void);
extern void rover_odometry_terminate(void);

/* Real-time Model object */
extern RT_MODEL_rover_odometry_T *const rover_odometry_M;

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
 * '<Root>' : 'rover_odometry'
 * '<S1>'   : 'rover_odometry/normalize_angle'
 */
#endif                                 /* rover_odometry_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
