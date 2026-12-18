/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: rover_tof_zones.h
 *
 * Code generated for Simulink model 'rover_tof_zones'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Fri Dec 18 14:14:37 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef rover_tof_zones_h_
#define rover_tof_zones_h_
#ifndef rover_tof_zones_COMMON_INCLUDES_
#define rover_tof_zones_COMMON_INCLUDES_
#include <stdbool.h>
#include <stdint.h>
#endif                                 /* rover_tof_zones_COMMON_INCLUDES_ */

#include "rover_tof_zones_types.h"
#include <string.h>
#include "rt_defines.h"

/* Macros for accessing real-time model data structure */
#ifndef rtmGetRootDWork
#define rtmGetRootDWork(rtm)           ((rtm)->dwork)
#endif

#ifndef rtmSetRootDWork
#define rtmSetRootDWork(rtm, val)      ((rtm)->dwork = (val))
#endif

#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* Block states (default storage) for system '<Root>' */
typedef struct {
  uint32_t prev_mlo;                   /* '<Root>/tof_3zones_processor' */
  uint32_t prev_mhi;                   /* '<Root>/tof_3zones_processor' */
  uint16_t prev_z[64];                 /* '<Root>/tof_3zones_processor' */
  uint16_t last_front;                 /* '<Root>/tof_3zones_processor' */
  uint16_t last_left;                  /* '<Root>/tof_3zones_processor' */
  uint16_t last_right;                 /* '<Root>/tof_3zones_processor' */
  uint16_t last_cliff;                 /* '<Root>/tof_3zones_processor' */
  uint8_t consec_invalid;              /* '<Root>/tof_3zones_processor' */
  uint8_t stuck_cnt;                   /* '<Root>/tof_3zones_processor' */
  uint8_t has_prev;                    /* '<Root>/tof_3zones_processor' */
  uint8_t has_valid_out;               /* '<Root>/tof_3zones_processor' */
  uint8_t last_flags;                  /* '<Root>/tof_3zones_processor' */
  uint8_t last_act;                    /* '<Root>/tof_3zones_processor' */
  uint8_t last_brk;                    /* '<Root>/tof_3zones_processor' */
} DW_rover_tof_zones_T;

/* Real-time Model Data Structure */
struct tag_RTM_rover_tof_zones_T {
  const char * volatile errorStatus;
  DW_rover_tof_zones_T *dwork;
};

/* Model entry point functions */
extern void rover_tof_zones_initialize(RT_MODEL_rover_tof_zones_T *const
  rover_tof_zones_M, uint16_t rover_tof_zones_U_z_mm[64], uint32_t
  *rover_tof_zones_U_valid_mask_lo, uint32_t *rover_tof_zones_U_valid_mask_hi,
  uint16_t *rover_tof_zones_Y_tof_front_mm, uint16_t
  *rover_tof_zones_Y_tof_left_mm, uint16_t *rover_tof_zones_Y_tof_right_mm,
  uint16_t *rover_tof_zones_Y_tof_cliff_max_mm, uint8_t
  *rover_tof_zones_Y_tof_flags, uint8_t *rover_tof_zones_Y_tof_action, uint8_t
  *rover_tof_zones_Y_tof_brake_mode);
extern void rover_tof_zones_step(RT_MODEL_rover_tof_zones_T *const
  rover_tof_zones_M, uint16_t rover_tof_zones_U_z_mm[64], uint32_t
  rover_tof_zones_U_valid_mask_lo, uint32_t rover_tof_zones_U_valid_mask_hi,
  uint16_t *rover_tof_zones_Y_tof_front_mm, uint16_t
  *rover_tof_zones_Y_tof_left_mm, uint16_t *rover_tof_zones_Y_tof_right_mm,
  uint16_t *rover_tof_zones_Y_tof_cliff_max_mm, uint8_t
  *rover_tof_zones_Y_tof_flags, uint8_t *rover_tof_zones_Y_tof_action, uint8_t
  *rover_tof_zones_Y_tof_brake_mode);
extern void rover_tof_zones_terminate(RT_MODEL_rover_tof_zones_T *const
  rover_tof_zones_M);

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
 * '<Root>' : 'rover_tof_zones'
 * '<S1>'   : 'rover_tof_zones/tof_3zones_processor'
 */
#endif                                 /* rover_tof_zones_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
