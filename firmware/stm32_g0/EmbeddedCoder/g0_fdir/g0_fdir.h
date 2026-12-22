/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_fdir.h
 *
 * Code generated for Simulink model 'g0_fdir'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Tue Dec 22 18:14:00 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef g0_fdir_h_
#define g0_fdir_h_
#ifndef g0_fdir_COMMON_INCLUDES_
#define g0_fdir_COMMON_INCLUDES_
#include <stdbool.h>
#include <stdint.h>
#endif                                 /* g0_fdir_COMMON_INCLUDES_ */

#include "g0_fdir_types.h"

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* Block signals (default storage) */
typedef struct {
  bool encoder_r;                      /* '<Root>/Encoder' */
  bool encoder_l;                      /* '<Root>/Encoder' */
} B_g0_fdir_T;

/* Block states (default storage) for system '<Root>' */
typedef struct {
  float resto;                         /* '<Root>/Uscite' */
  uint8_t n;                           /* '<Root>/Tensione' */
  uint8_t is_c6_g0_fdir;               /* '<Root>/Tensione' */
  uint8_t pos;                         /* '<Root>/Linea' */
  uint8_t conta;                       /* '<Root>/Linea' */
  uint8_t attesa;                      /* '<Root>/Linea' */
  uint8_t n_r;                         /* '<Root>/Encoder' */
  uint8_t n_l;                         /* '<Root>/Encoder' */
  uint8_t is_c7_g0_fdir;               /* '<Root>/Encoder' */
  uint8_t is_c5_g0_fdir;               /* '<Root>/Driver' */
  bool basse[50];                      /* '<Root>/Linea' */
} DW_g0_fdir_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  bool stby;                           /* '<Root>/stby' */
  bool linea_alta;                     /* '<Root>/linea_alta' */
  uint16_t vbatt_mv;                   /* '<Root>/vbatt_mv' */
  bool imu_guasta;                     /* '<Root>/imu_guasta' */
  float gyro_z;                        /* '<Root>/gyro_z' */
  float vel_r;                         /* '<Root>/vel_r' */
  float vel_l;                         /* '<Root>/vel_l' */
  int16_t ticks_r;                     /* '<Root>/ticks_r' */
  int16_t ticks_l;                     /* '<Root>/ticks_l' */
  float w_rif_r;                       /* '<Root>/w_rif_r' */
  float w_rif_l;                       /* '<Root>/w_rif_l' */
  bool bloccata_r;                     /* '<Root>/bloccata_r' */
  bool bloccata_l;                     /* '<Root>/bloccata_l' */
  float v_cmd;                         /* '<Root>/v_cmd' */
  float omega_cmd;                     /* '<Root>/omega_cmd' */
} ExtU_g0_fdir_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  uint8_t guasti;                      /* '<Root>/guasti' */
  bool ferma;                          /* '<Root>/ferma' */
  float v_rif;                         /* '<Root>/v_rif' */
  float omega_rif;                     /* '<Root>/omega_rif' */
  float vel_ruota_r;                   /* '<Root>/vel_ruota_r' */
  float vel_ruota_l;                   /* '<Root>/vel_ruota_l' */
  int16_t conteggi_r;                  /* '<Root>/conteggi_r' */
  int16_t conteggi_l;                  /* '<Root>/conteggi_l' */
  bool esame_r;                        /* '<Root>/esame_r' */
  bool esame_l;                        /* '<Root>/esame_l' */
} ExtY_g0_fdir_T;

/* Real-time Model Data Structure */
struct tag_RTM_g0_fdir_T {
  const char * volatile errorStatus;
};

/* Block signals (default storage) */
extern B_g0_fdir_T g0_fdir_B;

/* Block states (default storage) */
extern DW_g0_fdir_T g0_fdir_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_g0_fdir_T g0_fdir_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_g0_fdir_T g0_fdir_Y;

/* Model entry point functions */
extern void g0_fdir_initialize(void);
extern void g0_fdir_step(void);

/* Real-time Model object */
extern RT_MODEL_g0_fdir_T *const g0_fdir_M;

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
 * '<Root>' : 'g0_fdir'
 * '<S1>'   : 'g0_fdir/Driver'
 * '<S2>'   : 'g0_fdir/Encoder'
 * '<S3>'   : 'g0_fdir/Limiti'
 * '<S4>'   : 'g0_fdir/Linea'
 * '<S5>'   : 'g0_fdir/Stima'
 * '<S6>'   : 'g0_fdir/Tensione'
 * '<S7>'   : 'g0_fdir/Uscite'
 */
#endif                                 /* g0_fdir_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
