/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g4_supervisor.c
 *
 * Code generated for Simulink model 'g4_supervisor'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Sat Dec 19 18:01:18 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "g4_supervisor.h"
#include <stdint.h>
#include <stdbool.h>

/* Named constants for Chart: '<Root>/g4_mode_chart' */
#define g4_supervisor_IN_DEGRADED_L1   ((uint8_t)1U)
#define g4_supervisor_IN_DEGRADED_L2   ((uint8_t)2U)
#define g4_supervisor_IN_FAULT_STOP    ((uint8_t)3U)
#define g4_supervisor_IN_INIT          ((uint8_t)4U)
#define g4_supervisor_IN_OPERATIONAL   ((uint8_t)5U)

/* Block states (default storage) */
DW_g4_supervisor_T g4_supervisor_DW;

/* External inputs (root inport signals with default storage) */
ExtU_g4_supervisor_T g4_supervisor_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_g4_supervisor_T g4_supervisor_Y;

/* Real-time model */
static RT_MODEL_g4_supervisor_T g4_supervisor_M_;
RT_MODEL_g4_supervisor_T *const g4_supervisor_M = &g4_supervisor_M_;

/* Model step function */
void g4_supervisor_step(void)
{
  int32_t abs_vl;
  int32_t abs_vr;
  int32_t jy;
  int32_t q1;
  int32_t w_ref;
  uint32_t qY;
  uint8_t bit_i;
  uint8_t click_180;
  uint8_t click_auto;
  uint8_t minor_fault;
  uint8_t non_grave_cnt;
  uint8_t sf_cnt;
  bool deg_obs_front;
  bool deg_obs_front_tmp;
  bool front_ok;
  bool guard1;
  bool guard2;
  bool is_stopped;
  bool left_ok;
  bool right_ok;
  bool run_consensus;
  bool run_normal_path;
  bool tof_ok;

  /* MATLAB Function: '<Root>/g4_fault_classifier' incorporates:
   *  Inport: '<Root>/batt_pct'
   *  Inport: '<Root>/esp32_alive'
   *  Inport: '<Root>/estop_hw'
   *  Inport: '<Root>/g0_fault_flags'
   *  Inport: '<Root>/h7_alive'
   *  Inport: '<Root>/selftest_ok'
   *  Inport: '<Root>/sensor_fault_mask'
   *  Inport: '<Root>/sonar_valid_mask'
   *  Inport: '<Root>/temp_deci_c'
   *  Inport: '<Root>/tof_flags'
   */
  if (g4_supervisor_U.selftest_ok == 0) {
    if (g4_supervisor_DW.init_cnt < 100) {
      g4_supervisor_DW.init_cnt++;
    }
  } else {
    g4_supervisor_DW.init_cnt = 0U;
  }

  click_180 = (uint8_t)(g4_supervisor_DW.init_cnt >= 100);
  switch (g4_supervisor_DW.h7_mon_state) {
   case 0U:
    if (g4_supervisor_U.h7_alive != 0) {
      g4_supervisor_DW.h7_mon_state = 1U;
      g4_supervisor_DW.h7_mon_cnt = 0U;
    } else {
      if (g4_supervisor_DW.h7_mon_cnt < 100) {
        g4_supervisor_DW.h7_mon_cnt++;
      }

      if (g4_supervisor_DW.h7_mon_cnt >= 100) {
        g4_supervisor_DW.h7_mon_state = 2U;
      }
    }
    break;

   case 1U:
    if (g4_supervisor_U.h7_alive == 0) {
      if (g4_supervisor_DW.h7_mon_cnt < 5) {
        g4_supervisor_DW.h7_mon_cnt++;
      }

      if (g4_supervisor_DW.h7_mon_cnt >= 5) {
        g4_supervisor_DW.h7_mon_state = 2U;
      }
    } else {
      g4_supervisor_DW.h7_mon_cnt = 0U;
    }
    break;
  }

  switch (g4_supervisor_DW.esp_mon_state) {
   case 0U:
    if (g4_supervisor_U.esp32_alive != 0) {
      g4_supervisor_DW.esp_mon_state = 1U;
      g4_supervisor_DW.esp_mon_cnt = 0U;
    } else {
      if (g4_supervisor_DW.esp_mon_cnt < 100) {
        g4_supervisor_DW.esp_mon_cnt++;
      }

      if (g4_supervisor_DW.esp_mon_cnt >= 100) {
        g4_supervisor_DW.esp_mon_state = 2U;
      }
    }
    break;

   case 1U:
    if (g4_supervisor_U.esp32_alive == 0) {
      if (g4_supervisor_DW.esp_mon_cnt < 5) {
        g4_supervisor_DW.esp_mon_cnt++;
      }

      if (g4_supervisor_DW.esp_mon_cnt >= 5) {
        g4_supervisor_DW.esp_mon_state = 2U;
      }
    } else {
      g4_supervisor_DW.esp_mon_cnt = 0U;
    }
    break;
  }

  click_auto = (uint8_t)(((g4_supervisor_U.selftest_ok != 0) || (click_180 != 0))
    && (g4_supervisor_DW.h7_mon_state != 0) && (g4_supervisor_DW.esp_mon_state
    != 0));
  if (g4_supervisor_DW.temp_high_latch == 0) {
    g4_supervisor_DW.temp_clr_cnt = 0U;
    if (g4_supervisor_U.temp_deci_c >= 450) {
      if (g4_supervisor_DW.temp_warn_cnt < 150) {
        g4_supervisor_DW.temp_warn_cnt++;
      }

      if (g4_supervisor_DW.temp_warn_cnt >= 150) {
        g4_supervisor_DW.temp_high_latch = 1U;
      }
    } else {
      g4_supervisor_DW.temp_warn_cnt = 0U;
    }
  } else {
    g4_supervisor_DW.temp_warn_cnt = 150U;
    if (g4_supervisor_U.temp_deci_c <= 400) {
      if (g4_supervisor_DW.temp_clr_cnt < 150) {
        g4_supervisor_DW.temp_clr_cnt++;
      }

      if (g4_supervisor_DW.temp_clr_cnt >= 150) {
        g4_supervisor_DW.temp_high_latch = 0U;
        g4_supervisor_DW.temp_warn_cnt = 0U;
        g4_supervisor_DW.temp_clr_cnt = 0U;
      }
    } else {
      g4_supervisor_DW.temp_clr_cnt = 0U;
    }
  }

  if (g4_supervisor_U.temp_deci_c >= 550) {
    if (g4_supervisor_DW.temp_crit_cnt < 250) {
      g4_supervisor_DW.temp_crit_cnt++;
    }
  } else {
    g4_supervisor_DW.temp_crit_cnt = 0U;
  }

  if (g4_supervisor_DW.batt_low_latch == 0) {
    g4_supervisor_DW.batt_clr_cnt = 0U;
    if (g4_supervisor_U.batt_pct <= 25) {
      if (g4_supervisor_DW.batt_warn_cnt < 100) {
        g4_supervisor_DW.batt_warn_cnt++;
      }

      if (g4_supervisor_DW.batt_warn_cnt >= 100) {
        g4_supervisor_DW.batt_low_latch = 1U;
      }
    } else {
      g4_supervisor_DW.batt_warn_cnt = 0U;
    }
  } else {
    g4_supervisor_DW.batt_warn_cnt = 100U;
    if (g4_supervisor_U.batt_pct >= 30) {
      if (g4_supervisor_DW.batt_clr_cnt < 100) {
        g4_supervisor_DW.batt_clr_cnt++;
      }

      if (g4_supervisor_DW.batt_clr_cnt >= 100) {
        g4_supervisor_DW.batt_low_latch = 0U;
        g4_supervisor_DW.batt_warn_cnt = 0U;
        g4_supervisor_DW.batt_clr_cnt = 0U;
      }
    } else {
      g4_supervisor_DW.batt_clr_cnt = 0U;
    }
  }

  if (g4_supervisor_U.batt_pct <= 10) {
    if (g4_supervisor_DW.batt_crit_cnt < 100) {
      g4_supervisor_DW.batt_crit_cnt++;
    }
  } else {
    g4_supervisor_DW.batt_crit_cnt = 0U;
  }

  if (g4_supervisor_DW.h7_mon_state == 2) {
    g4_supervisor_DW.h7_iso_latch = 1U;
  }

  sf_cnt = 0U;
  qY = g4_supervisor_U.sensor_fault_mask & 7U;
  if (qY != 0U) {
    sf_cnt = 1U;
  }

  for (bit_i = 3; bit_i < 8; bit_i++) {
    if (((uint32_t)(1 << bit_i) & g4_supervisor_U.sensor_fault_mask) != 0U) {
      sf_cnt++;
    }
  }

  non_grave_cnt = sf_cnt;
  if (g4_supervisor_DW.batt_low_latch != 0) {
    non_grave_cnt = (uint8_t)(sf_cnt + 1);
  }

  if (g4_supervisor_DW.temp_high_latch != 0) {
    non_grave_cnt++;
  }

  if (g4_supervisor_DW.h7_iso_latch != 0) {
    non_grave_cnt++;
  }

  if (click_180 != 0) {
    non_grave_cnt++;
  }

  front_ok = (((g4_supervisor_U.sensor_fault_mask & 8U) != 0U) ||
              ((g4_supervisor_U.tof_flags & 32U) != 0U));
  bit_i = 0U;
  g4_supervisor_Y.fault_code = 0U;
  if (g4_supervisor_U.estop_hw != 0) {
    bit_i = 1U;
    g4_supervisor_Y.fault_code = 1U;
  } else if (g4_supervisor_DW.esp_mon_state == 2) {
    bit_i = 1U;
    g4_supervisor_Y.fault_code = 2U;
  } else if (g4_supervisor_DW.batt_crit_cnt >= 100) {
    bit_i = 1U;
    g4_supervisor_Y.fault_code = 3U;
  } else if (g4_supervisor_DW.temp_crit_cnt >= 250) {
    bit_i = 1U;
    g4_supervisor_Y.fault_code = 4U;
  } else if (((g4_supervisor_U.g0_fault_flags & 179U) != 0U) ||
             (((g4_supervisor_U.sensor_fault_mask & 96U) == 96U) ||
              ((g4_supervisor_U.g0_fault_flags & 12U) == 12U))) {
    bit_i = 1U;
    g4_supervisor_Y.fault_code = 5U;
  } else if ((click_auto != 0) && ((qY != 0U) ||
              ((g4_supervisor_U.sonar_valid_mask & 7U) != 7U)) && (front_ok ||
              (g4_supervisor_DW.h7_iso_latch != 0))) {
    bit_i = 1U;
    g4_supervisor_Y.fault_code = 6U;
  } else if (non_grave_cnt >= 3) {
    bit_i = 1U;
    g4_supervisor_Y.fault_code = 7U;
  }

  if ((bit_i != 0) && (g4_supervisor_DW.grave_code_latch == 0)) {
    g4_supervisor_DW.grave_code_latch = g4_supervisor_Y.fault_code;
  }

  if (g4_supervisor_DW.grave_code_latch != 0) {
    bit_i = 1U;
    g4_supervisor_Y.fault_code = g4_supervisor_DW.grave_code_latch;
  }

  minor_fault = 0U;
  g4_supervisor_Y.degraded_level = 0U;
  if (bit_i == 0) {
    if ((non_grave_cnt >= 2) || ((g4_supervisor_U.sensor_fault_mask & 96U) != 0U)
        || front_ok) {
      minor_fault = 1U;
      g4_supervisor_Y.degraded_level = 2U;
      if (g4_supervisor_Y.fault_code == 0) {
        if (g4_supervisor_DW.h7_iso_latch != 0) {
          g4_supervisor_Y.fault_code = 9U;
        } else if (sf_cnt >= 1) {
          g4_supervisor_Y.fault_code = 10U;
        } else if (g4_supervisor_DW.batt_low_latch != 0) {
          g4_supervisor_Y.fault_code = 11U;
        } else if (g4_supervisor_DW.temp_high_latch != 0) {
          g4_supervisor_Y.fault_code = 12U;
        } else {
          g4_supervisor_Y.fault_code = 13U;
        }
      }

      g4_supervisor_DW.deg_clear_cnt = 0U;
    } else if (g4_supervisor_DW.h7_iso_latch != 0) {
      minor_fault = 1U;
      g4_supervisor_Y.degraded_level = 1U;
      if (g4_supervisor_Y.fault_code == 0) {
        g4_supervisor_Y.fault_code = 9U;
      }

      g4_supervisor_DW.deg_clear_cnt = 0U;
    } else if (sf_cnt == 1) {
      minor_fault = 1U;
      g4_supervisor_Y.degraded_level = 1U;
      if (g4_supervisor_Y.fault_code == 0) {
        g4_supervisor_Y.fault_code = 10U;
      }

      g4_supervisor_DW.deg_clear_cnt = 0U;
    } else if (g4_supervisor_DW.batt_low_latch != 0) {
      minor_fault = 1U;
      g4_supervisor_Y.degraded_level = 1U;
      if (g4_supervisor_Y.fault_code == 0) {
        g4_supervisor_Y.fault_code = 11U;
      }

      g4_supervisor_DW.deg_clear_cnt = 0U;
    } else if (g4_supervisor_DW.temp_high_latch != 0) {
      minor_fault = 1U;
      g4_supervisor_Y.degraded_level = 1U;
      if (g4_supervisor_Y.fault_code == 0) {
        g4_supervisor_Y.fault_code = 12U;
      }

      g4_supervisor_DW.deg_clear_cnt = 0U;
    } else if (click_180 != 0) {
      minor_fault = 1U;
      g4_supervisor_Y.degraded_level = 1U;
      if (g4_supervisor_Y.fault_code == 0) {
        g4_supervisor_Y.fault_code = 13U;
      }

      g4_supervisor_DW.deg_clear_cnt = 0U;
    } else if (g4_supervisor_DW.deg_clear_cnt < 50) {
      g4_supervisor_DW.deg_clear_cnt++;
    }
  } else {
    g4_supervisor_DW.deg_clear_cnt = 0U;
  }

  sf_cnt = (uint8_t)(g4_supervisor_DW.deg_clear_cnt >= 50);

  /* Chart: '<Root>/g4_mode_chart' incorporates:
   *  MATLAB Function: '<Root>/g4_fault_classifier'
   */
  if (g4_supervisor_DW.is_active_c3_g4_supervisor == 0) {
    g4_supervisor_DW.is_active_c3_g4_supervisor = 1U;
    g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_INIT;
    g4_supervisor_Y.fsm_state = 0U;

    /* Outport: '<Root>/op_mode' */
    g4_supervisor_Y.op_mode = 0U;

    /* Outport: '<Root>/estop_req' */
    g4_supervisor_Y.estop_req = 0U;
  } else {
    switch (g4_supervisor_DW.is_c3_g4_supervisor) {
     case g4_supervisor_IN_DEGRADED_L1:
      g4_supervisor_Y.fsm_state = 2U;

      /* Outport: '<Root>/op_mode' */
      g4_supervisor_Y.op_mode = 2U;

      /* Outport: '<Root>/estop_req' */
      g4_supervisor_Y.estop_req = 0U;
      if (bit_i != 0) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_FAULT_STOP;
        g4_supervisor_Y.fsm_state = 3U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 4U;

        /* Outport: '<Root>/estop_req' */
        g4_supervisor_Y.estop_req = 1U;
      } else if ((minor_fault != 0) && (g4_supervisor_Y.degraded_level >= 2)) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_DEGRADED_L2;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 3U;
      } else if ((sf_cnt != 0) && (g4_supervisor_DW.h7_iso_latch == 0) &&
                 (minor_fault == 0)) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_OPERATIONAL;
        g4_supervisor_Y.fsm_state = 1U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 1U;
      }
      break;

     case g4_supervisor_IN_DEGRADED_L2:
      g4_supervisor_Y.fsm_state = 2U;

      /* Outport: '<Root>/op_mode' */
      g4_supervisor_Y.op_mode = 3U;

      /* Outport: '<Root>/estop_req' */
      g4_supervisor_Y.estop_req = 0U;
      if (bit_i != 0) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_FAULT_STOP;
        g4_supervisor_Y.fsm_state = 3U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 4U;

        /* Outport: '<Root>/estop_req' */
        g4_supervisor_Y.estop_req = 1U;
      } else if ((minor_fault != 0) && (g4_supervisor_Y.degraded_level < 2)) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_DEGRADED_L1;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 2U;
      } else if ((sf_cnt != 0) && (g4_supervisor_DW.h7_iso_latch == 0) &&
                 (minor_fault == 0)) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_OPERATIONAL;
        g4_supervisor_Y.fsm_state = 1U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 1U;
      }
      break;

     case g4_supervisor_IN_FAULT_STOP:
      g4_supervisor_Y.fsm_state = 3U;

      /* Outport: '<Root>/op_mode' */
      g4_supervisor_Y.op_mode = 4U;

      /* Outport: '<Root>/estop_req' */
      g4_supervisor_Y.estop_req = 1U;
      break;

     case g4_supervisor_IN_INIT:
      g4_supervisor_Y.fsm_state = 0U;

      /* Outport: '<Root>/op_mode' */
      g4_supervisor_Y.op_mode = 0U;

      /* Outport: '<Root>/estop_req' */
      g4_supervisor_Y.estop_req = 0U;
      if (bit_i != 0) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_FAULT_STOP;
        g4_supervisor_Y.fsm_state = 3U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 4U;

        /* Outport: '<Root>/estop_req' */
        g4_supervisor_Y.estop_req = 1U;
      } else if ((click_auto != 0) && (minor_fault == 0)) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_OPERATIONAL;
        g4_supervisor_Y.fsm_state = 1U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 1U;
      } else if (((click_180 != 0) || (click_auto != 0)) &&
                 (g4_supervisor_Y.degraded_level >= 2)) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_DEGRADED_L2;
        g4_supervisor_Y.fsm_state = 2U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 3U;
      } else if ((click_180 != 0) || ((click_auto != 0) && (minor_fault != 0)))
      {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_DEGRADED_L1;
        g4_supervisor_Y.fsm_state = 2U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 2U;
      }
      break;

     default:
      /* case IN_OPERATIONAL: */
      g4_supervisor_Y.fsm_state = 1U;

      /* Outport: '<Root>/op_mode' */
      g4_supervisor_Y.op_mode = 1U;

      /* Outport: '<Root>/estop_req' */
      g4_supervisor_Y.estop_req = 0U;
      if (bit_i != 0) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_FAULT_STOP;
        g4_supervisor_Y.fsm_state = 3U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 4U;

        /* Outport: '<Root>/estop_req' */
        g4_supervisor_Y.estop_req = 1U;
      } else if ((minor_fault != 0) && (g4_supervisor_Y.degraded_level >= 2)) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_DEGRADED_L2;
        g4_supervisor_Y.fsm_state = 2U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 3U;
      } else if ((minor_fault != 0) && (g4_supervisor_Y.degraded_level < 2)) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_DEGRADED_L1;
        g4_supervisor_Y.fsm_state = 2U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 2U;
      }
      break;
    }
  }

  /* End of Chart: '<Root>/g4_mode_chart' */

  /* MATLAB Function: '<Root>/g4_motion_controller' */
  g4_supervisor_Y.v_cmd_mms = 0;
  g4_supervisor_Y.w_cmd_mrads = 0;

  /* Outport: '<Root>/brake_mode' incorporates:
   *  MATLAB Function: '<Root>/g4_motion_controller'
   */
  g4_supervisor_Y.brake_mode = 0U;

  /* MATLAB Function: '<Root>/g4_motion_controller' incorporates:
   *  Inport: '<Root>/h7_alive'
   *  Inport: '<Root>/h7_cmd_v_mms'
   *  Inport: '<Root>/h7_cmd_w_mrads'
   *  Inport: '<Root>/h7_mode'
   *  Inport: '<Root>/joy_buttons'
   *  Inport: '<Root>/joy_health'
   *  Inport: '<Root>/joy_x'
   *  Inport: '<Root>/joy_y'
   *  Inport: '<Root>/pitch_cdeg'
   *  Inport: '<Root>/sensor_fault_mask'
   *  Inport: '<Root>/sonar_front_mm'
   *  Inport: '<Root>/sonar_left_mm'
   *  Inport: '<Root>/sonar_right_mm'
   *  Inport: '<Root>/sonar_valid_mask'
   *  Inport: '<Root>/tof_flags'
   *  Inport: '<Root>/tof_min_mm'
   *  Inport: '<Root>/v_left_mms'
   *  Inport: '<Root>/v_right_mms'
   *  MATLAB Function: '<Root>/g4_fault_classifier'
   */
  click_auto = (uint8_t)((g4_supervisor_U.joy_buttons & 8U) != 0U);
  click_180 = (uint8_t)((g4_supervisor_U.joy_buttons & 4U) != 0U);
  if (g4_supervisor_U.joy_health == 1) {
    g4_supervisor_DW.joy_ever_seen = 1U;
    if ((click_auto == 1) && (g4_supervisor_DW.prev_click_auto == 0)) {
      g4_supervisor_DW.drv_mode = (uint8_t)(g4_supervisor_DW.drv_mode == 0);
    }
  } else if (g4_supervisor_DW.joy_ever_seen != 0) {
    g4_supervisor_DW.drv_mode = 1U;
  }

  g4_supervisor_DW.prev_click_auto = click_auto;
  if (g4_supervisor_Y.fsm_state == 0) {
    g4_supervisor_DW.enc_int_acc = 0;
    g4_supervisor_DW.turn_180_cnt = 0U;
    g4_supervisor_DW.avoid_dir = 0;
    g4_supervisor_DW.sudden_pending = 0U;
    g4_supervisor_DW.mov_steer_cnt = 0U;
    g4_supervisor_DW.dis_cnt = 0U;

    /* Outport: '<Root>/h7_disagree_cnt' */
    g4_supervisor_Y.h7_disagree_cnt = 0U;
    g4_supervisor_DW.prev_click_180 = click_180;
  } else if (g4_supervisor_Y.fsm_state >= 3) {
    /* Outport: '<Root>/brake_mode' */
    g4_supervisor_Y.brake_mode = 2U;
    g4_supervisor_DW.enc_int_acc = 0;
    g4_supervisor_DW.turn_180_cnt = 0U;
    g4_supervisor_DW.avoid_dir = 0;
    g4_supervisor_DW.sudden_pending = 0U;
    g4_supervisor_DW.mov_steer_cnt = 0U;

    /* Outport: '<Root>/h7_disagree_cnt' */
    g4_supervisor_Y.h7_disagree_cnt = g4_supervisor_DW.dis_cnt;
    g4_supervisor_DW.prev_click_180 = click_180;
  } else {
    abs_vl = g4_supervisor_U.v_left_mms;
    if (g4_supervisor_U.v_left_mms < 0) {
      abs_vl = -g4_supervisor_U.v_left_mms;
    }

    abs_vr = g4_supervisor_U.v_right_mms;
    if (g4_supervisor_U.v_right_mms < 0) {
      abs_vr = -g4_supervisor_U.v_right_mms;
    }

    is_stopped = ((abs_vl <= 15) && (abs_vr <= 15));
    front_ok = ((g4_supervisor_U.sonar_valid_mask & 1U) != 0U);
    left_ok = ((g4_supervisor_U.sonar_valid_mask & 2U) != 0U);
    right_ok = ((g4_supervisor_U.sonar_valid_mask & 4U) != 0U);
    tof_ok = ((g4_supervisor_U.tof_flags & 1U) != 0U);
    run_normal_path = true;
    run_consensus = true;
    if ((tof_ok && (g4_supervisor_U.tof_min_mm <= 150)) ||
        ((g4_supervisor_U.tof_flags & 8U) != 0U) || ((g4_supervisor_U.pitch_cdeg
          > 2000) || (g4_supervisor_U.pitch_cdeg < -2000))) {
      /* Outport: '<Root>/brake_mode' */
      g4_supervisor_Y.brake_mode = 2U;
      g4_supervisor_DW.enc_int_acc = 0;
      g4_supervisor_DW.turn_180_cnt = 0U;
      g4_supervisor_DW.avoid_dir = 0;
      g4_supervisor_DW.sudden_pending = 0U;
      g4_supervisor_DW.mov_steer_cnt = 0U;
      run_normal_path = false;
    }

    if (g4_supervisor_Y.fsm_state == 2) {
      if (g4_supervisor_Y.degraded_level >= 2) {
        abs_vl = 100;
      } else {
        abs_vl = 120;
      }
    } else {
      abs_vl = 250;
    }

    abs_vr = 0;
    w_ref = 0;
    if (run_normal_path) {
      if (g4_supervisor_DW.drv_mode == 0) {
        if (g4_supervisor_U.joy_health == 1) {
          w_ref = g4_supervisor_U.joy_x;
          jy = g4_supervisor_U.joy_y;
          if (g4_supervisor_U.joy_x > 1000) {
            w_ref = 1000;
          } else if (g4_supervisor_U.joy_x < -1000) {
            w_ref = -1000;
          }

          if (g4_supervisor_U.joy_y > 1000) {
            jy = 1000;
          } else if (g4_supervisor_U.joy_y < -1000) {
            jy = -1000;
          }

          if (jy >= 0) {
            abs_vr = (int32_t)((uint32_t)(jy * abs_vl) / 1000U);
          } else if (g4_supervisor_Y.fsm_state == 1) {
            abs_vr = jy * 100 / 1000;
          }

          w_ref = -w_ref * 2000 / 1000;
        }
      } else if (abs_vl <= 180) {
        abs_vr = abs_vl;
      } else {
        abs_vr = 180;
      }

      if (g4_supervisor_Y.fsm_state == 2) {
        g4_supervisor_DW.turn_180_cnt = 0U;
        g4_supervisor_DW.mov_steer_cnt = 0U;
        if (abs_vr < 0) {
          abs_vr = 0;
        }

        deg_obs_front_tmp = ((!front_ok) && tof_ok);
        deg_obs_front = ((front_ok && (g4_supervisor_U.sonar_front_mm <= 1000)) ||
                         (deg_obs_front_tmp && (g4_supervisor_U.tof_min_mm <=
          1000)));
        if (g4_supervisor_DW.drv_mode == 0) {
          g4_supervisor_DW.avoid_dir = 0;
          g4_supervisor_DW.sudden_pending = 0U;
          if (deg_obs_front) {
            if ((g4_supervisor_U.v_left_mms + g4_supervisor_U.v_right_mms > 60) ||
                (w_ref == 0)) {
              /* Outport: '<Root>/brake_mode' */
              g4_supervisor_Y.brake_mode = 2U;
              g4_supervisor_DW.enc_int_acc = 0;
              run_normal_path = false;
            } else if (abs_vr > 0) {
              abs_vr = 0;
            }
          }
        } else {
          if (deg_obs_front) {
            g4_supervisor_DW.sudden_pending = 1U;
          }

          if (g4_supervisor_DW.sudden_pending != 0) {
            if ((!is_stopped) && (g4_supervisor_DW.avoid_dir == 0)) {
              /* Outport: '<Root>/brake_mode' */
              g4_supervisor_Y.brake_mode = 2U;
              g4_supervisor_DW.enc_int_acc = 0;
              run_normal_path = false;
            } else {
              guard1 = false;
              if (g4_supervisor_DW.avoid_dir == 0) {
                is_stopped = !right_ok;
                deg_obs_front = ((right_ok && (g4_supervisor_U.sonar_right_mm >
                  1000)) || (is_stopped && tof_ok && ((g4_supervisor_U.tof_flags
                  & 4U) == 0U)));
                if (((left_ok && (g4_supervisor_U.sonar_left_mm > 1000)) ||
                     ((!left_ok) && tof_ok && ((g4_supervisor_U.tof_flags & 2U) ==
                       0U))) && ((!deg_obs_front) || ((left_ok && is_stopped) ||
                      (left_ok && right_ok && (g4_supervisor_U.sonar_left_mm >
                        g4_supervisor_U.sonar_right_mm))))) {
                  g4_supervisor_DW.avoid_dir = 1;
                  guard1 = true;
                } else if (deg_obs_front) {
                  g4_supervisor_DW.avoid_dir = -1;
                  guard1 = true;
                } else {
                  /* Outport: '<Root>/brake_mode' */
                  g4_supervisor_Y.brake_mode = 2U;
                  g4_supervisor_DW.enc_int_acc = 0;
                  run_normal_path = false;
                }
              } else {
                guard1 = true;
              }

              if (guard1) {
                if ((front_ok && (g4_supervisor_U.sonar_front_mm > 1000)) ||
                    (deg_obs_front_tmp && (g4_supervisor_U.tof_min_mm > 1000)))
                {
                  g4_supervisor_DW.avoid_dir = 0;
                  g4_supervisor_DW.sudden_pending = 0U;
                } else {
                  jy = g4_supervisor_DW.avoid_dir * 1200;
                  if (jy > 32767) {
                    jy = 32767;
                  } else if (jy < -32768) {
                    jy = -32768;
                  }

                  g4_supervisor_Y.w_cmd_mrads = (int16_t)jy;

                  /* Outport: '<Root>/brake_mode' */
                  g4_supervisor_Y.brake_mode = 0U;
                  g4_supervisor_DW.enc_int_acc = 0;
                  run_normal_path = false;
                }
              }
            }
          }
        }
      } else {
        if ((g4_supervisor_DW.drv_mode == 0) && (g4_supervisor_U.joy_health == 1)
            && (click_180 == 1) && (g4_supervisor_DW.prev_click_180 == 0) &&
            (g4_supervisor_DW.turn_180_cnt == 0) && is_stopped &&
            (g4_supervisor_DW.avoid_dir == 0)) {
          g4_supervisor_DW.turn_180_cnt = 80U;
        }

        if (g4_supervisor_DW.mov_first_id != 0) {
          if (g4_supervisor_DW.mov_age < 200) {
            g4_supervisor_DW.mov_age++;
          }

          if (g4_supervisor_DW.mov_age > 100) {
            g4_supervisor_DW.mov_first_id = 0U;
            g4_supervisor_DW.mov_age = 0U;
          }
        }

        guard1 = false;
        if (left_ok && (g4_supervisor_U.sonar_left_mm >= 1500) &&
            (g4_supervisor_U.sonar_left_mm <= 3000)) {
          click_auto = 2U;
          guard1 = true;
        } else if (right_ok && (g4_supervisor_U.sonar_right_mm >= 1500) &&
                   (g4_supervisor_U.sonar_right_mm <= 3000)) {
          click_auto = 3U;
          guard1 = true;
        } else if (front_ok && (g4_supervisor_U.sonar_front_mm >= 1500) &&
                   (g4_supervisor_U.sonar_front_mm <= 3000)) {
          click_auto = 1U;
          guard1 = true;
        }

        if (guard1) {
          if (g4_supervisor_DW.mov_first_id == 0) {
            g4_supervisor_DW.mov_first_id = click_auto;
            g4_supervisor_DW.mov_age = 0U;
          } else if ((click_auto != g4_supervisor_DW.mov_first_id) &&
                     (g4_supervisor_DW.mov_age >= 8) &&
                     (g4_supervisor_DW.mov_age <= 100)) {
            switch (g4_supervisor_DW.mov_first_id) {
             case 2U:
              g4_supervisor_DW.mov_steer_dir = 1;
              break;

             case 3U:
              g4_supervisor_DW.mov_steer_dir = -1;
              break;

             default:
              if (click_auto == 2) {
                g4_supervisor_DW.mov_steer_dir = -1;
              } else {
                g4_supervisor_DW.mov_steer_dir = 1;
              }
              break;
            }

            g4_supervisor_DW.mov_steer_cnt = 25U;
            g4_supervisor_DW.mov_first_id = 0U;
            g4_supervisor_DW.mov_age = 0U;
          }
        }

        jy = g4_supervisor_U.v_left_mms + g4_supervisor_U.v_right_mms;
        if ((g4_supervisor_DW.drv_mode == 0) && (abs_vr < 0) && (jy <= 30)) {
          g4_supervisor_DW.sudden_pending = 0U;
          g4_supervisor_DW.avoid_dir = 0;
        } else if (front_ok && (g4_supervisor_U.sonar_front_mm < 700)) {
          g4_supervisor_DW.turn_180_cnt = 0U;
          g4_supervisor_DW.mov_steer_cnt = 0U;
          g4_supervisor_DW.sudden_pending = 1U;
        }

        guard1 = false;
        guard2 = false;
        if (g4_supervisor_DW.sudden_pending != 0) {
          if ((!is_stopped) && (g4_supervisor_DW.avoid_dir == 0)) {
            /* Outport: '<Root>/brake_mode' */
            g4_supervisor_Y.brake_mode = 2U;
            g4_supervisor_DW.enc_int_acc = 0;
            run_normal_path = false;
          } else if (g4_supervisor_DW.avoid_dir == 0) {
            right_ok = (right_ok && (g4_supervisor_U.sonar_right_mm > 1000));
            if (left_ok && (g4_supervisor_U.sonar_left_mm > 1000) && ((!right_ok)
                 || (g4_supervisor_U.sonar_left_mm >
                     g4_supervisor_U.sonar_right_mm))) {
              g4_supervisor_DW.avoid_dir = 1;
              guard2 = true;
            } else if (right_ok) {
              g4_supervisor_DW.avoid_dir = -1;
              guard2 = true;
            } else {
              /* Outport: '<Root>/brake_mode' */
              g4_supervisor_Y.brake_mode = 2U;
              g4_supervisor_DW.enc_int_acc = 0;
              run_normal_path = false;
            }
          } else {
            guard2 = true;
          }
        } else {
          guard1 = true;
        }

        if (guard2) {
          if (front_ok && (g4_supervisor_U.sonar_front_mm > 1000)) {
            g4_supervisor_DW.avoid_dir = 0;
            g4_supervisor_DW.sudden_pending = 0U;
            guard1 = true;
          } else {
            jy = g4_supervisor_DW.avoid_dir * 1200;
            if (jy > 32767) {
              jy = 32767;
            } else if (jy < -32768) {
              jy = -32768;
            }

            g4_supervisor_Y.w_cmd_mrads = (int16_t)jy;

            /* Outport: '<Root>/brake_mode' */
            g4_supervisor_Y.brake_mode = 0U;
            g4_supervisor_DW.enc_int_acc = 0;
            run_normal_path = false;
          }
        }

        if (guard1) {
          if (front_ok && (g4_supervisor_U.sonar_front_mm <= 750) && ((abs_vr >=
                0) || (jy > 30))) {
            /* Outport: '<Root>/brake_mode' */
            g4_supervisor_Y.brake_mode = 2U;
            g4_supervisor_DW.enc_int_acc = 0;
            g4_supervisor_DW.turn_180_cnt = 0U;
            run_normal_path = false;
          } else if (front_ok && (g4_supervisor_U.sonar_front_mm <= 1000) &&
                     (abs_vr > 0)) {
            /* Outport: '<Root>/brake_mode' */
            g4_supervisor_Y.brake_mode = 1U;
            g4_supervisor_DW.enc_int_acc = 0;
            run_normal_path = false;
          }
        }

        if (run_normal_path && (g4_supervisor_DW.turn_180_cnt > 0)) {
          qY = g4_supervisor_DW.turn_180_cnt -
            /*MW:operator MISRA2012:D4.1 CERT-C:INT30-C 'Justifying MISRA C rule violation'*/
            /*MW:OvSatOk*/ 1U;
          if (g4_supervisor_DW.turn_180_cnt - 1U > g4_supervisor_DW.turn_180_cnt)
          {
            qY = 0U;
          }

          g4_supervisor_DW.turn_180_cnt = (uint16_t)qY;
          g4_supervisor_Y.w_cmd_mrads = 2000;

          /* Outport: '<Root>/brake_mode' */
          g4_supervisor_Y.brake_mode = 0U;
          g4_supervisor_DW.enc_int_acc = 0;
          run_normal_path = false;
          run_consensus = false;
        }

        if (run_normal_path && (g4_supervisor_DW.mov_steer_cnt > 0)) {
          qY = g4_supervisor_DW.mov_steer_cnt -
            /*MW:operator MISRA2012:D4.1 CERT-C:INT30-C 'Justifying MISRA C rule violation'*/
            /*MW:OvSatOk*/ 1U;
          if (g4_supervisor_DW.mov_steer_cnt - 1U >
              g4_supervisor_DW.mov_steer_cnt) {
            qY = 0U;
          }

          g4_supervisor_DW.mov_steer_cnt = (uint16_t)qY;
          w_ref = g4_supervisor_DW.mov_steer_dir * 800;
        }
      }
    }

    if (run_normal_path) {
      jy = 0;
      if (((g4_supervisor_U.sensor_fault_mask & 96U) == 0U) && (abs_vr > 20)) {
        jy = w_ref - (g4_supervisor_U.v_right_mms - g4_supervisor_U.v_left_mms) *
          1000 / 135;
        if ((jy > 40) || (jy < -40)) {
          q1 = jy / 32;
          if ((g4_supervisor_DW.enc_int_acc < 0) && (q1 < INT32_MIN -
               g4_supervisor_DW.enc_int_acc)) {
            g4_supervisor_DW.enc_int_acc = INT32_MIN;
          } else if ((g4_supervisor_DW.enc_int_acc > 0) && (q1 > INT32_MAX -
                      g4_supervisor_DW.enc_int_acc)) {
            g4_supervisor_DW.enc_int_acc = INT32_MAX;
          } else {
            g4_supervisor_DW.enc_int_acc += q1;
          }

          if (g4_supervisor_DW.enc_int_acc > 400) {
            g4_supervisor_DW.enc_int_acc = 400;
          } else if (g4_supervisor_DW.enc_int_acc < -400) {
            g4_supervisor_DW.enc_int_acc = -400;
          }

          jy /= 4;
          if ((jy < 0) && (g4_supervisor_DW.enc_int_acc < INT32_MIN - jy)) {
            jy = INT32_MIN;
          } else if ((jy > 0) && (g4_supervisor_DW.enc_int_acc > INT32_MAX - jy))
          {
            jy = INT32_MAX;
          } else {
            jy += g4_supervisor_DW.enc_int_acc;
          }

          if (jy > 400) {
            jy = 400;
          } else if (jy < -400) {
            jy = -400;
          }
        } else {
          jy = g4_supervisor_DW.enc_int_acc;
        }
      } else {
        g4_supervisor_DW.enc_int_acc = 0;
      }

      if ((w_ref < 0) && (jy < INT32_MIN - w_ref)) {
        w_ref = INT32_MIN;
      } else if ((w_ref > 0) && (jy > INT32_MAX - w_ref)) {
        w_ref = INT32_MAX;
      } else {
        w_ref += jy;
      }

      if (w_ref > 2000) {
        w_ref = 2000;
      } else if (w_ref < -2000) {
        w_ref = -2000;
      }

      if (abs_vr > abs_vl) {
        abs_vr = abs_vl;
      } else if (abs_vr < -100) {
        abs_vr = -100;
      }

      g4_supervisor_Y.v_cmd_mms = (int16_t)abs_vr;
      g4_supervisor_Y.w_cmd_mrads = (int16_t)w_ref;
    }

    if (run_consensus && ((g4_supervisor_Y.fsm_state == 1) ||
                          (g4_supervisor_Y.fsm_state == 2)) &&
        (g4_supervisor_U.h7_alive != 0) && (g4_supervisor_DW.h7_iso_latch == 0))
    {
      abs_vl = g4_supervisor_Y.v_cmd_mms - g4_supervisor_U.h7_cmd_v_mms;
      if (abs_vl < 0) {
        abs_vl = -abs_vl;
      }

      abs_vr = g4_supervisor_Y.w_cmd_mrads - g4_supervisor_U.h7_cmd_w_mrads;
      if (abs_vr < 0) {
        abs_vr = -abs_vr;
      }

      if ((abs_vl > 30) || (abs_vr > 250) || (g4_supervisor_U.h7_mode !=
           g4_supervisor_Y.fsm_state)) {
        if (g4_supervisor_DW.dis_cnt < 255) {
          g4_supervisor_DW.dis_cnt++;
        }
      } else {
        g4_supervisor_DW.dis_cnt = 0U;
      }
    } else {
      g4_supervisor_DW.dis_cnt = 0U;
    }

    /* Outport: '<Root>/h7_disagree_cnt' incorporates:
     *  Inport: '<Root>/h7_alive'
     *  Inport: '<Root>/h7_cmd_v_mms'
     *  Inport: '<Root>/h7_cmd_w_mrads'
     *  Inport: '<Root>/h7_mode'
     *  Inport: '<Root>/joy_x'
     *  Inport: '<Root>/joy_y'
     *  Inport: '<Root>/pitch_cdeg'
     *  Inport: '<Root>/sensor_fault_mask'
     *  Inport: '<Root>/sonar_front_mm'
     *  Inport: '<Root>/sonar_left_mm'
     *  Inport: '<Root>/sonar_right_mm'
     *  Inport: '<Root>/sonar_valid_mask'
     *  Inport: '<Root>/tof_flags'
     *  Inport: '<Root>/tof_min_mm'
     *  Inport: '<Root>/v_left_mms'
     *  Inport: '<Root>/v_right_mms'
     *  MATLAB Function: '<Root>/g4_fault_classifier'
     */
    g4_supervisor_Y.h7_disagree_cnt = g4_supervisor_DW.dis_cnt;
    g4_supervisor_DW.prev_click_180 = click_180;
  }

  /* Outport: '<Root>/drive_mode' incorporates:
   *  MATLAB Function: '<Root>/g4_motion_controller'
   */
  g4_supervisor_Y.drive_mode = g4_supervisor_DW.drv_mode;

  /* Outport: '<Root>/h7_isolated' incorporates:
   *  MATLAB Function: '<Root>/g4_fault_classifier'
   */
  g4_supervisor_Y.h7_isolated = g4_supervisor_DW.h7_iso_latch;
}

/* Model initialize function */
void g4_supervisor_initialize(void)
{
  /* (no initialization code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
