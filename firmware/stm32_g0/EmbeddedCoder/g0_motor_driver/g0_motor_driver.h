/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_motor_driver.h
 *
 * Code generated for Simulink model 'g0_motor_driver'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Mon Dec 28 16:19:44 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef g0_motor_driver_h_
#define g0_motor_driver_h_
#ifndef g0_motor_driver_COMMON_INCLUDES_
#define g0_motor_driver_COMMON_INCLUDES_
#include <stdbool.h>
#include <stdint.h>
#endif                                 /* g0_motor_driver_COMMON_INCLUDES_ */

#include "g0_motor_driver_types.h"

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* Block states (default storage) for system '<Root>' */
typedef struct {
  int32_t buf_r[10];                   /* '<Root>/Encoder' */
  int32_t buf_l[10];                   /* '<Root>/Encoder' */
  uint16_t seq_prec;                   /* '<Root>/Uscite' */
  uint16_t eta;                        /* '<Root>/Uscite' */
  uint16_t prec_r;                     /* '<Root>/Encoder' */
  uint16_t prec_l;                     /* '<Root>/Encoder' */
  uint8_t is_c3_g0_motor_driver;       /* '<Root>/Stati' */
  bool eta_not_empty;                  /* '<Root>/Uscite' */
  bool primo;                          /* '<Root>/Encoder' */
} DW_g0_motor_driver_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  bool enable;                         /* '<Root>/enable' */
  float duty_r;                        /* '<Root>/duty_r' */
  float duty_l;                        /* '<Root>/duty_l' */
  uint16_t enc_r;                      /* '<Root>/enc_r' */
  uint16_t enc_l;                      /* '<Root>/enc_l' */
  uint16_t cmd_seq;                    /* '<Root>/cmd_seq' */
  bool a_modulato;                     /* '<Root>/a_modulato' */
  float salto_a;                       /* '<Root>/salto_a' */
} ExtU_g0_motor_driver_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  bool stby;                           /* '<Root>/stby' */
  bool ref;                            /* '<Root>/ref' */
  uint16_t ccr_a;                      /* '<Root>/ccr_a' */
  uint16_t ccr_ph_a;                   /* '<Root>/ccr_ph_a' */
  bool mod_a;                          /* '<Root>/mod_a' */
  bool ph_a;                           /* '<Root>/ph_a' */
  uint16_t ccr_b;                      /* '<Root>/ccr_b' */
  bool ph_b;                           /* '<Root>/ph_b' */
  int16_t ticks_r;                     /* '<Root>/ticks_r' */
  int16_t ticks_l;                     /* '<Root>/ticks_l' */
  float vel_r;                         /* '<Root>/vel_r' */
  float vel_l;                         /* '<Root>/vel_l' */
} ExtY_g0_motor_driver_T;

/* Real-time Model Data Structure */
struct tag_RTM_g0_motor_driver_T {
  const char * volatile errorStatus;
};

/* Block states (default storage) */
extern DW_g0_motor_driver_T g0_motor_driver_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_g0_motor_driver_T g0_motor_driver_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_g0_motor_driver_T g0_motor_driver_Y;

/* Model entry point functions */
extern void g0_motor_driver_initialize(void);
extern void g0_motor_driver_step(void);

/* Real-time Model object */
extern RT_MODEL_g0_motor_driver_T *const g0_motor_driver_M;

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
 * '<Root>' : 'g0_motor_driver'
 * '<S1>'   : 'g0_motor_driver/Encoder'
 * '<S2>'   : 'g0_motor_driver/Stati'
 * '<S3>'   : 'g0_motor_driver/Uscite'
 */
#endif                                 /* g0_motor_driver_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
