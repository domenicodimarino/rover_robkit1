/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_filtro_test.h
 *
 * Code generated for Simulink model 'g0_filtro_test'.
 *
 * Model version                  : 1.3
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Thu Dec 10 13:50:00 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef g0_filtro_test_h_
#define g0_filtro_test_h_
#ifndef g0_filtro_test_COMMON_INCLUDES_
#define g0_filtro_test_COMMON_INCLUDES_
#include <stdbool.h>
#include <stdint.h>
#endif                                 /* g0_filtro_test_COMMON_INCLUDES_ */

#include "g0_filtro_test_types.h"

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* External inputs (root inport signals with default storage) */
typedef struct {
  float u;                             /* '<Root>/u' */
} ExtU_g0_filtro_test_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  float y;                             /* '<Root>/y' */
} ExtY_g0_filtro_test_T;

/* Real-time Model Data Structure */
struct tag_RTM_g0_filtro_test_T {
  const char * volatile errorStatus;
};

/* External inputs (root inport signals with default storage) */
extern ExtU_g0_filtro_test_T g0_filtro_test_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_g0_filtro_test_T g0_filtro_test_Y;

/* Model entry point functions */
extern void g0_filtro_test_initialize(void);
extern void g0_filtro_test_step(void);

/* Real-time Model object */
extern RT_MODEL_g0_filtro_test_T *const g0_filtro_test_M;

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
 * '<Root>' : 'g0_filtro_test'
 */
#endif                                 /* g0_filtro_test_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
