/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: H7_Rover_Controller_types.h
 *
 * Code generated for Simulink model 'H7_Rover_Controller'.
 *
 * Model version                  : 1.30
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Fri Dec 18 11:20:44 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef H7_Rover_Controller_types_h_
#define H7_Rover_Controller_types_h_
#include <stdint.h>
#ifndef DEFINED_TYPEDEF_FOR_H7Mode_
#define DEFINED_TYPEDEF_FOR_H7Mode_

typedef enum {
  H7Mode_INIT = 0,                     /* Default value */
  H7Mode_OPERATIONAL,
  H7Mode_DEGRADED,
  H7Mode_FAULT_STOP
} H7Mode;

#endif

#ifndef DEFINED_TYPEDEF_FOR_DriveMode_
#define DEFINED_TYPEDEF_FOR_DriveMode_

typedef enum {
  DriveMode_MANUAL = 0,                /* Default value */
  DriveMode_AUTONOMOUS
} DriveMode;

#endif

/* Forward declaration for rtModel */
typedef struct tag_RTM_H7_Rover_Controller_T RT_MODEL_H7_Rover_Controller_T;

#endif                                 /* H7_Rover_Controller_types_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
