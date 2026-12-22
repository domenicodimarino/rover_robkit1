/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g4_safety_demo.h
 *
 * Code generated for Simulink model 'g4_safety_demo'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Sun Dec 20 19:12:05 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef g4_safety_demo_h_
#define g4_safety_demo_h_
#ifndef g4_safety_demo_COMMON_INCLUDES_
#define g4_safety_demo_COMMON_INCLUDES_
#include <stdbool.h>
#include <stdint.h>
#endif                                 /* g4_safety_demo_COMMON_INCLUDES_ */

#include "g4_safety_demo_types.h"

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* Block states (default storage) for system '<Root>' */
typedef struct {
  uint8_t is_active_c3_g4_safety_demo; /* '<Root>/G4_Safety_Chart' */
  uint8_t is_c3_g4_safety_demo;        /* '<Root>/G4_Safety_Chart' */
} DW_g4_safety_demo_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  uint16_t dist_front_mm;              /* '<Root>/dist_front_mm' */
  int16_t temp_dc;                     /* '<Root>/temp_dc' */
  uint16_t batt_mv;                    /* '<Root>/batt_mv' */
  uint8_t estop_btn;                   /* '<Root>/estop_btn' */
} ExtU_g4_safety_demo_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  uint8_t sys_mode;                    /* '<Root>/sys_mode' */
  int16_t vel_limit_mms;               /* '<Root>/vel_limit_mms' */
} ExtY_g4_safety_demo_T;

/* Real-time Model Data Structure */
struct tag_RTM_g4_safety_demo_T {
  const char * volatile errorStatus;
};

/* Block states (default storage) */
extern DW_g4_safety_demo_T g4_safety_demo_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_g4_safety_demo_T g4_safety_demo_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_g4_safety_demo_T g4_safety_demo_Y;

/* Model entry point functions */
extern void g4_safety_demo_initialize(void);
extern void g4_safety_demo_step(void);

/* Real-time Model object */
extern RT_MODEL_g4_safety_demo_T *const g4_safety_demo_M;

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
 * '<Root>' : 'g4_safety_demo'
 * '<S1>'   : 'g4_safety_demo/G4_Safety_Chart'
 */
#endif                                 /* g4_safety_demo_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
