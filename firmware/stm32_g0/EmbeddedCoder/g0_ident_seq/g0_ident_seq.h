/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_ident_seq.h
 *
 * Code generated for Simulink model 'g0_ident_seq'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Mon Dec 28 16:30:57 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef g0_ident_seq_h_
#define g0_ident_seq_h_
#ifndef g0_ident_seq_COMMON_INCLUDES_
#define g0_ident_seq_COMMON_INCLUDES_
#include <stdbool.h>
#include <stdint.h>
#endif                                 /* g0_ident_seq_COMMON_INCLUDES_ */

#include "g0_ident_seq_types.h"

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* Block signals (default storage) */
typedef struct {
  uint8_t scelta;                      /* '<Root>/Pulsante' */
} B_g0_ident_seq_T;

/* Block states (default storage) for system '<Root>' */
typedef struct {
  uint16_t n_per;                      /* '<Root>/Sequenza' */
  uint8_t is_c1_g0_ident_seq;          /* '<Root>/Sequenza' */
  uint8_t n_rimb;                      /* '<Root>/Pulsante' */
  uint8_t n_pausa;                     /* '<Root>/Pulsante' */
  uint8_t is_c3_g0_ident_seq;          /* '<Root>/Pulsante' */
} DW_g0_ident_seq_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  bool sw2;                            /* '<Root>/sw2' */
  bool abilita;                        /* '<Root>/abilita' */
  uint8_t prova_dbg;                   /* '<Root>/prova_dbg' */
  bool ferma;                          /* '<Root>/ferma' */
  bool pulsante_ctrl;                  /* '<Root>/pulsante_ctrl' */
} ExtU_g0_ident_seq_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  float duty_r;                        /* '<Root>/duty_r' */
  float duty_l;                        /* '<Root>/duty_l' */
  bool registra;                       /* '<Root>/registra' */
  uint8_t livello;                     /* '<Root>/livello' */
  bool fine;                           /* '<Root>/fine' */
  uint8_t prova;                       /* '<Root>/prova' */
  uint8_t livelli;                     /* '<Root>/livelli' */
  uint16_t periodi;                    /* '<Root>/periodi' */
  uint8_t pressioni;                   /* '<Root>/pressioni' */
  float v_rif;                         /* '<Root>/v_rif' */
  float omega_rif;                     /* '<Root>/omega_rif' */
  uint8_t freno_rif;                   /* '<Root>/freno_rif' */
} ExtY_g0_ident_seq_T;

/* Real-time Model Data Structure */
struct tag_RTM_g0_ident_seq_T {
  const char * volatile errorStatus;
};

/* Block signals (default storage) */
extern B_g0_ident_seq_T g0_ident_seq_B;

/* Block states (default storage) */
extern DW_g0_ident_seq_T g0_ident_seq_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_g0_ident_seq_T g0_ident_seq_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_g0_ident_seq_T g0_ident_seq_Y;

/* Model entry point functions */
extern void g0_ident_seq_initialize(void);
extern void g0_ident_seq_step(void);

/* Real-time Model object */
extern RT_MODEL_g0_ident_seq_T *const g0_ident_seq_M;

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
 * '<Root>' : 'g0_ident_seq'
 * '<S1>'   : 'g0_ident_seq/Pulsante'
 * '<S2>'   : 'g0_ident_seq/Sequenza'
 */
#endif                                 /* g0_ident_seq_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
