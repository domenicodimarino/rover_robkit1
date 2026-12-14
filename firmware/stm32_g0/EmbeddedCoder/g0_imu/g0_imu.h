/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_imu.h
 *
 * Code generated for Simulink model 'g0_imu'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Mon Dec 14 16:17:14 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef g0_imu_h_
#define g0_imu_h_
#ifndef g0_imu_COMMON_INCLUDES_
#define g0_imu_COMMON_INCLUDES_
#include <stdbool.h>
#include <stdint.h>
#endif                                 /* g0_imu_COMMON_INCLUDES_ */

#include "g0_imu_types.h"

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* Block states (default storage) for system '<Root>' */
typedef struct {
  float acc_m[3];                      /* '<Root>/Misure' */
  float gyr_m[3];                      /* '<Root>/Misure' */
  int16_t prec[6];                     /* '<Root>/Misure' */
  uint8_t n_err;                       /* '<Root>/Misure' */
  uint8_t n_uguali;                    /* '<Root>/Misure' */
} DW_g0_imu_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  int16_t acc_raw[3];                  /* '<Root>/acc_raw' */
  int16_t gyr_raw[3];                  /* '<Root>/gyr_raw' */
  bool nuovo;                          /* '<Root>/nuovo' */
} ExtU_g0_imu_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  float acc[3];                        /* '<Root>/acc' */
  float gyr[3];                        /* '<Root>/gyr' */
  bool guasto;                         /* '<Root>/guasto' */
} ExtY_g0_imu_T;

/* Real-time Model Data Structure */
struct tag_RTM_g0_imu_T {
  const char * volatile errorStatus;
};

/* Block states (default storage) */
extern DW_g0_imu_T g0_imu_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_g0_imu_T g0_imu_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_g0_imu_T g0_imu_Y;

/* Model entry point functions */
extern void g0_imu_initialize(void);
extern void g0_imu_step(void);

/* Real-time Model object */
extern RT_MODEL_g0_imu_T *const g0_imu_M;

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
 * '<Root>' : 'g0_imu'
 * '<S1>'   : 'g0_imu/Misure'
 */
#endif                                 /* g0_imu_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
