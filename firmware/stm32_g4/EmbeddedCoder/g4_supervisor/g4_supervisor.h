/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g4_supervisor.h
 *
 * Code generated for Simulink model 'g4_supervisor'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Sat Dec 26 11:19:08 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef g4_supervisor_h_
#define g4_supervisor_h_
#ifndef g4_supervisor_COMMON_INCLUDES_
#define g4_supervisor_COMMON_INCLUDES_
#include <stdbool.h>
#include <stdint.h>
#endif                                 /* g4_supervisor_COMMON_INCLUDES_ */

#include "g4_supervisor_types.h"

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* Block states (default storage) for system '<Root>' */
typedef struct {
  int32_t enc_int_acc;                 /* '<Root>/g4_motion_controller' */
  uint16_t turn_180_cnt;               /* '<Root>/g4_motion_controller' */
  uint16_t avoid_min_cnt;              /* '<Root>/g4_motion_controller' */
  uint16_t static_avoid_min_cnt;       /* '<Root>/g4_motion_controller' */
  uint16_t prev_f_mm;                  /* '<Root>/g4_motion_controller' */
  uint16_t prev_l_mm;                  /* '<Root>/g4_motion_controller' */
  uint16_t prev_r_mm;                  /* '<Root>/g4_motion_controller' */
  uint16_t mov_first_dist;             /* '<Root>/g4_motion_controller' */
  uint16_t mov_age;                    /* '<Root>/g4_motion_controller' */
  uint16_t mov_steer_cnt;              /* '<Root>/g4_motion_controller' */
  uint16_t init_cnt;                   /* '<Root>/g4_fault_classifier' */
  uint16_t temp_warn_cnt;              /* '<Root>/g4_fault_classifier' */
  uint16_t temp_clr_cnt;               /* '<Root>/g4_fault_classifier' */
  uint16_t temp_crit_cnt;              /* '<Root>/g4_fault_classifier' */
  uint16_t batt_warn_cnt;              /* '<Root>/g4_fault_classifier' */
  uint16_t batt_clr_cnt;               /* '<Root>/g4_fault_classifier' */
  uint16_t batt_crit_cnt;              /* '<Root>/g4_fault_classifier' */
  uint16_t h7_mon_cnt;                 /* '<Root>/g4_fault_classifier' */
  uint16_t esp_mon_cnt;                /* '<Root>/g4_fault_classifier' */
  uint16_t g0_mon_cnt;                 /* '<Root>/g4_fault_classifier' */
  uint16_t deg_clear_cnt;              /* '<Root>/g4_fault_classifier' */
  int8_t avoid_dir;                    /* '<Root>/g4_motion_controller' */
  int8_t static_avoid_dir;             /* '<Root>/g4_motion_controller' */
  int8_t mov_steer_dir;                /* '<Root>/g4_motion_controller' */
  uint8_t drv_mode;                    /* '<Root>/g4_motion_controller' */
  uint8_t joy_ever_seen;               /* '<Root>/g4_motion_controller' */
  uint8_t prev_click_auto;             /* '<Root>/g4_motion_controller' */
  uint8_t prev_click_180;              /* '<Root>/g4_motion_controller' */
  uint8_t sudden_pending;              /* '<Root>/g4_motion_controller' */
  uint8_t sudden_src_mask;             /* '<Root>/g4_motion_controller' */
  uint8_t prev_f_ok;                   /* '<Root>/g4_motion_controller' */
  uint8_t prev_l_ok;                   /* '<Root>/g4_motion_controller' */
  uint8_t prev_r_ok;                   /* '<Root>/g4_motion_controller' */
  uint8_t prev_f_in_mov;               /* '<Root>/g4_motion_controller' */
  uint8_t prev_l_in_mov;               /* '<Root>/g4_motion_controller' */
  uint8_t prev_r_in_mov;               /* '<Root>/g4_motion_controller' */
  uint8_t post_rot_rearm;              /* '<Root>/g4_motion_controller' */
  uint8_t mov_first_id;                /* '<Root>/g4_motion_controller' */
  uint8_t dis_cnt;                     /* '<Root>/g4_motion_controller' */
  uint8_t is_active_c3_g4_supervisor;  /* '<Root>/g4_mode_chart' */
  uint8_t is_c3_g4_supervisor;         /* '<Root>/g4_mode_chart' */
  uint8_t temp_high_latch;             /* '<Root>/g4_fault_classifier' */
  uint8_t batt_low_latch;              /* '<Root>/g4_fault_classifier' */
  uint8_t h7_mon_state;                /* '<Root>/g4_fault_classifier' */
  uint8_t esp_mon_state;               /* '<Root>/g4_fault_classifier' */
  uint8_t g0_mon_state;                /* '<Root>/g4_fault_classifier' */
  uint8_t h7_iso_latch;                /* '<Root>/g4_fault_classifier' */
  uint8_t grave_code_latch;            /* '<Root>/g4_fault_classifier' */
} DW_g4_supervisor_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  uint8_t selftest_ok;                 /* '<Root>/selftest_ok' */
  uint8_t estop_hw;                    /* '<Root>/estop_hw' */
  uint8_t esp32_alive;                 /* '<Root>/esp32_alive' */
  uint8_t h7_alive;                    /* '<Root>/h7_alive' */
  int16_t joy_x;                       /* '<Root>/joy_x' */
  int16_t joy_y;                       /* '<Root>/joy_y' */
  uint8_t joy_buttons;                 /* '<Root>/joy_buttons' */
  uint8_t joy_health;                  /* '<Root>/joy_health' */
  uint16_t sonar_front_mm;             /* '<Root>/sonar_front_mm' */
  uint16_t sonar_left_mm;              /* '<Root>/sonar_left_mm' */
  uint16_t sonar_right_mm;             /* '<Root>/sonar_right_mm' */
  uint8_t sonar_valid_mask;            /* '<Root>/sonar_valid_mask' */
  uint16_t tof_min_mm;                 /* '<Root>/tof_min_mm' */
  uint8_t tof_flags;                   /* '<Root>/tof_flags' */
  int16_t pitch_cdeg;                  /* '<Root>/pitch_cdeg' */
  int16_t v_left_mms;                  /* '<Root>/v_left_mms' */
  int16_t v_right_mms;                 /* '<Root>/v_right_mms' */
  uint8_t batt_pct;                    /* '<Root>/batt_pct' */
  int16_t temp_deci_c;                 /* '<Root>/temp_deci_c' */
  uint16_t sensor_fault_mask;          /* '<Root>/sensor_fault_mask' */
  uint8_t g0_fault_flags;              /* '<Root>/g0_fault_flags' */
  int16_t h7_cmd_v_mms;                /* '<Root>/h7_cmd_v_mms' */
  int16_t h7_cmd_w_mrads;              /* '<Root>/h7_cmd_w_mrads' */
  uint8_t h7_mode;                     /* '<Root>/h7_mode' */
  uint8_t g0_alive;                    /* '<Root>/g0_alive' */
} ExtU_g4_supervisor_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  int16_t v_cmd_mms;                   /* '<Root>/v_cmd_mms' */
  int16_t w_cmd_mrads;                 /* '<Root>/w_cmd_mrads' */
  uint8_t brake_mode;                  /* '<Root>/brake_mode' */
  uint8_t fsm_state;                   /* '<Root>/fsm_state' */
  uint8_t op_mode;                     /* '<Root>/op_mode' */
  uint8_t drive_mode;                  /* '<Root>/drive_mode' */
  uint8_t degraded_level;              /* '<Root>/degraded_level' */
  uint8_t h7_isolated;                 /* '<Root>/h7_isolated' */
  uint8_t h7_disagree_cnt;             /* '<Root>/h7_disagree_cnt' */
  uint8_t estop_req;                   /* '<Root>/estop_req' */
  uint8_t fault_code;                  /* '<Root>/fault_code' */
} ExtY_g4_supervisor_T;

/* Real-time Model Data Structure */
struct tag_RTM_g4_supervisor_T {
  const char * volatile errorStatus;
};

/* Block states (default storage) */
extern DW_g4_supervisor_T g4_supervisor_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_g4_supervisor_T g4_supervisor_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_g4_supervisor_T g4_supervisor_Y;

/* Model entry point functions */
extern void g4_supervisor_initialize(void);
extern void g4_supervisor_step(void);

/* Real-time Model object */
extern RT_MODEL_g4_supervisor_T *const g4_supervisor_M;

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
 * '<Root>' : 'g4_supervisor'
 * '<S1>'   : 'g4_supervisor/g4_fault_classifier'
 * '<S2>'   : 'g4_supervisor/g4_mode_chart'
 * '<S3>'   : 'g4_supervisor/g4_motion_controller'
 */
#endif                                 /* g4_supervisor_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
