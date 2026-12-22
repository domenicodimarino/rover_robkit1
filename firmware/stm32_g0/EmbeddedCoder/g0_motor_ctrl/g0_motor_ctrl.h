/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_motor_ctrl.h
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

#ifndef g0_motor_ctrl_h_
#define g0_motor_ctrl_h_
#ifndef g0_motor_ctrl_COMMON_INCLUDES_
#define g0_motor_ctrl_COMMON_INCLUDES_
#include <stdbool.h>
#include <stdint.h>
#endif                                 /* g0_motor_ctrl_COMMON_INCLUDES_ */

#include "g0_motor_ctrl_types.h"

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* Block states (default storage) for system '<Root>/Destra' */
typedef struct {
  float integ;                         /* '<Root>/Destra' */
  float rif_prec;                      /* '<Root>/Destra' */
  float rif_fil;                       /* '<Root>/Destra' */
  float w_prec;                        /* '<Root>/Destra' */
  uint8_t n_fermo;                     /* '<Root>/Destra' */
  bool stop;                           /* '<Root>/Destra' */
} DW_Destra_g0_motor_ctrl_T;

/* Block states (default storage) for system '<Root>' */
typedef struct {
  bool Ritardo_l_DSTATE;               /* '<Root>/Ritardo_l' */
  bool Ritardo_r_DSTATE;               /* '<Root>/Ritardo_r' */
  DW_Destra_g0_motor_ctrl_T sf_Sinistra;/* '<Root>/Sinistra' */
  DW_Destra_g0_motor_ctrl_T sf_Destra; /* '<Root>/Destra' */
} DW_g0_motor_ctrl_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  bool attivo;                         /* '<Root>/attivo' */
  float w_rif_r;                       /* '<Root>/w_rif_r' */
  float w_rif_l;                       /* '<Root>/w_rif_l' */
  float vel_r;                         /* '<Root>/vel_r' */
  float vel_l;                         /* '<Root>/vel_l' */
  bool esame_r;                        /* '<Root>/esame_r' */
  bool esame_l;                        /* '<Root>/esame_l' */
} ExtU_g0_motor_ctrl_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  float duty_r;                        /* '<Root>/duty_r' */
  float duty_l;                        /* '<Root>/duty_l' */
  bool saturo_r;                       /* '<Root>/saturo_r' */
  bool saturo_l;                       /* '<Root>/saturo_l' */
  bool bloccata_r;                     /* '<Root>/bloccata_r' */
  bool bloccata_l;                     /* '<Root>/bloccata_l' */
} ExtY_g0_motor_ctrl_T;

/* Real-time Model Data Structure */
struct tag_RTM_g0_motor_ctrl_T {
  const char * volatile errorStatus;
};

/* Block states (default storage) */
extern DW_g0_motor_ctrl_T g0_motor_ctrl_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_g0_motor_ctrl_T g0_motor_ctrl_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_g0_motor_ctrl_T g0_motor_ctrl_Y;

/* Model entry point functions */
extern void g0_motor_ctrl_initialize(void);
extern void g0_motor_ctrl_step(void);

/* Real-time Model object */
extern RT_MODEL_g0_motor_ctrl_T *const g0_motor_ctrl_M;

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
 * '<Root>' : 'g0_motor_ctrl'
 * '<S1>'   : 'g0_motor_ctrl/Arresto'
 * '<S2>'   : 'g0_motor_ctrl/Destra'
 * '<S3>'   : 'g0_motor_ctrl/Limite'
 * '<S4>'   : 'g0_motor_ctrl/Sinistra'
 */
#endif                                 /* g0_motor_ctrl_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
