/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_comandi.h
 *
 * Code generated for Simulink model 'g0_comandi'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Tue Dec 22 14:12:45 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef g0_comandi_h_
#define g0_comandi_h_
#ifndef g0_comandi_COMMON_INCLUDES_
#define g0_comandi_COMMON_INCLUDES_
#include <stdbool.h>
#include <stdint.h>
#endif                                 /* g0_comandi_COMMON_INCLUDES_ */

#include "g0_comandi_types.h"

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* Block states (default storage) for system '<Root>' */
typedef struct {
  int16_t v_ult;                       /* '<Root>/Stati' */
  int16_t omega_ult;                   /* '<Root>/Stati' */
  uint8_t n;                           /* '<Root>/Stati' */
  uint8_t freno_ult;                   /* '<Root>/Stati' */
  uint8_t is_c3_g0_comandi;            /* '<Root>/Stati' */
  bool tenuta;                         /* '<Root>/Stati' */
} DW_g0_comandi_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  bool cmd_nuovo;                      /* '<Root>/cmd_nuovo' */
  int16_t v_cmd;                       /* '<Root>/v_cmd' */
  int16_t omega_cmd;                   /* '<Root>/omega_cmd' */
  uint8_t freno_cmd;                   /* '<Root>/freno_cmd' */
  bool estop_nuovo;                    /* '<Root>/estop_nuovo' */
  bool fermo;                          /* '<Root>/fermo' */
} ExtU_g0_comandi_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  uint8_t stato;                       /* '<Root>/stato' */
  int16_t v_rif;                       /* '<Root>/v_rif' */
  int16_t omega_rif;                   /* '<Root>/omega_rif' */
  uint8_t freno_rif;                   /* '<Root>/freno_rif' */
} ExtY_g0_comandi_T;

/* Real-time Model Data Structure */
struct tag_RTM_g0_comandi_T {
  const char * volatile errorStatus;
};

/* Block states (default storage) */
extern DW_g0_comandi_T g0_comandi_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_g0_comandi_T g0_comandi_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_g0_comandi_T g0_comandi_Y;

/* Model entry point functions */
extern void g0_comandi_initialize(void);
extern void g0_comandi_step(void);

/* Real-time Model object */
extern RT_MODEL_g0_comandi_T *const g0_comandi_M;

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
 * '<Root>' : 'g0_comandi'
 * '<S1>'   : 'g0_comandi/Stati'
 */
#endif                                 /* g0_comandi_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
