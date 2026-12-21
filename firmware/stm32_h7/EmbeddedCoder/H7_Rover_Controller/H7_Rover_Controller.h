/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: H7_Rover_Controller.h
 *
 * Code generated for Simulink model 'H7_Rover_Controller'.
 *
 * Model version                  : 1.33
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Sun Dec 20 14:04:15 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef H7_Rover_Controller_h_
#define H7_Rover_Controller_h_
#ifndef H7_Rover_Controller_COMMON_INCLUDES_
#define H7_Rover_Controller_COMMON_INCLUDES_
#include <stdbool.h>
#include <stdint.h>
#endif                                /* H7_Rover_Controller_COMMON_INCLUDES_ */

#include "H7_Rover_Controller_types.h"
#include <string.h>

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
  uint32_t durationCounter_1;          /* '<Root>/H7Supervisor' */
  uint32_t durationCounter_1_j;        /* '<S1>/Temperatura' */
  uint32_t durationCounter_1_g;        /* '<S1>/Temperatura' */
  uint32_t durationCounter_1_e;        /* '<S1>/Temperatura' */
  uint32_t durationCounter_1_ed;       /* '<S1>/G4' */
  uint32_t durationCounter_1_d;        /* '<S1>/ESP32' */
  uint32_t durationCounter_1_b;        /* '<S1>/Batteria' */
  uint32_t durationCounter_1_b2;       /* '<S1>/Batteria' */
  uint32_t durationCounter_1_f;        /* '<S1>/Batteria' */
  uint8_t is_active_c1_H7_Rover_Controlle;/* '<Root>/H7Supervisor' */
  uint8_t is_c1_H7_Rover_Controller;   /* '<Root>/H7Supervisor' */
  uint8_t temporalCounter_i1;          /* '<Root>/H7Supervisor' */
  uint8_t is_active_c3_H7_Rover_Controlle;/* '<Root>/Guida' */
  uint8_t is_c3_H7_Rover_Controller;   /* '<Root>/Guida' */
  uint8_t is_GUIDA_ATTIVA;             /* '<Root>/Guida' */
  uint8_t is_active_c4_H7_Rover_Controlle;/* '<S1>/Temperatura' */
  uint8_t is_c4_H7_Rover_Controller;   /* '<S1>/Temperatura' */
  uint8_t is_TEMP_NON_CRITICA;         /* '<S1>/Temperatura' */
  uint8_t is_active_c6_H7_Rover_Controlle;/* '<S1>/G4' */
  uint8_t is_c6_H7_Rover_Controller;   /* '<S1>/G4' */
  uint8_t temporalCounter_i1_d;        /* '<S1>/G4' */
  uint8_t is_active_c7_H7_Rover_Controlle;/* '<S1>/ESP32' */
  uint8_t is_c7_H7_Rover_Controller;   /* '<S1>/ESP32' */
  uint8_t temporalCounter_i1_j;        /* '<S1>/ESP32' */
  uint8_t is_active_c2_H7_Rover_Controlle;/* '<S1>/Batteria' */
  uint8_t is_c2_H7_Rover_Controller;   /* '<S1>/Batteria' */
  uint8_t is_BATT_NON_CRITICA;         /* '<S1>/Batteria' */
  uint8_t is_active_c9_H7_Rover_Controlle;/* '<S1>/Autotest' */
  uint8_t is_c9_H7_Rover_Controller;   /* '<S1>/Autotest' */
  uint8_t temporalCounter_i1_a;        /* '<S1>/Autotest' */
  bool double_click_start;             /* '<Root>/Guida' */
} DW_H7_Rover_Controller_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  bool tof_fault;                      /* '<Root>/tof_fault' */
  bool mag_fault;                      /* '<Root>/mag_fault' */
  bool imu_fault;                      /* '<Root>/imu_fault' */
  bool enc_fault;                      /* '<Root>/enc_fault' */
  bool motor_fault;                    /* '<Root>/motor_fault' */
  bool driver_fault;                   /* '<Root>/driver_fault' */
  bool g4_msg_valid;                   /* '<Root>/g4_msg_valid' */
  bool g4_sonar_ok;                    /* '<Root>/g4_sonar_ok' */
  bool esp_msg_valid;                  /* '<Root>/esp_msg_valid' */
  uint8_t batt_pct;                    /* '<Root>/batt_pct' */
  float temp_c;                        /* '<Root>/temp_c' */
  bool selftest_done;                  /* '<Root>/selftest_done' */
  bool double_click;                   /* '<Root>/double_click' */
  bool joypad_ok;                      /* '<Root>/joypad_ok' */
} ExtU_H7_Rover_Controller_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  H7Mode h7_mode;                      /* '<Root>/h7_mode' */
  uint8_t speed_level;                 /* '<Root>/speed_level' */
  DriveMode drive_mode;                /* '<Root>/drive_mode' */
  bool g4_lost;                        /* '<Root>/g4_lost' */
  uint8_t n_sensor_faults;             /* '<Root>/n_sensor_faults' */
} ExtY_H7_Rover_Controller_T;

/* Real-time Model Data Structure */
struct tag_RTM_H7_Rover_Controller_T {
  const char * volatile errorStatus;
  DW_H7_Rover_Controller_T *dwork;
};

/* Model entry point functions */
extern void H7_Rover_Controller_initialize(RT_MODEL_H7_Rover_Controller_T *const
  H7_Rover_Controller_M, ExtU_H7_Rover_Controller_T *H7_Rover_Controller_U,
  ExtY_H7_Rover_Controller_T *H7_Rover_Controller_Y);
extern void H7_Rover_Controller_step(RT_MODEL_H7_Rover_Controller_T *const
  H7_Rover_Controller_M, ExtU_H7_Rover_Controller_T *H7_Rover_Controller_U,
  ExtY_H7_Rover_Controller_T *H7_Rover_Controller_Y);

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
 * '<Root>' : 'H7_Rover_Controller'
 * '<S1>'   : 'H7_Rover_Controller/ClassificatoreGuasti'
 * '<S2>'   : 'H7_Rover_Controller/Guida'
 * '<S3>'   : 'H7_Rover_Controller/H7Supervisor'
 * '<S4>'   : 'H7_Rover_Controller/LivelloVelocita'
 * '<S5>'   : 'H7_Rover_Controller/ClassificatoreGuasti/Autotest'
 * '<S6>'   : 'H7_Rover_Controller/ClassificatoreGuasti/Batteria'
 * '<S7>'   : 'H7_Rover_Controller/ClassificatoreGuasti/ESP32'
 * '<S8>'   : 'H7_Rover_Controller/ClassificatoreGuasti/G4'
 * '<S9>'   : 'H7_Rover_Controller/ClassificatoreGuasti/Regole'
 * '<S10>'  : 'H7_Rover_Controller/ClassificatoreGuasti/Temperatura'
 */
#endif                                 /* H7_Rover_Controller_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
