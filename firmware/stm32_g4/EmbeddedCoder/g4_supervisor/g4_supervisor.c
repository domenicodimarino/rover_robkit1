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
 * C/C++ source code generated on : Mon Dec 28 18:45:34 2026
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
  int32_t mov_win_max_i;
  int32_t v_sum_cur;
  int32_t w_err;
  int32_t w_ref;
  uint32_t qY;
  uint32_t qY_tmp;
  uint32_t qY_tmp_0;
  uint32_t qY_tmp_1;
  uint16_t cur_enter_dist;
  uint16_t mov_win_max;
  uint8_t click_180;
  uint8_t click_auto;
  uint8_t grave_fault;
  uint8_t minor_fault;
  uint8_t non_grave_cnt;
  uint8_t sf_cnt;
  bool front_ok;
  bool guard1;
  bool guard2;
  bool guard3;
  bool guard4;
  bool guard5;
  bool is_rotating_meas;
  bool is_stopped;
  bool l_mov;
  bool left_ok;
  bool r_mov;
  bool right_ok;
  bool run_consensus;
  bool run_normal_path;
  bool sudden_l;
  bool sudden_r;
  bool tof_ok;

  /* MATLAB Function: '<Root>/g4_fault_classifier' incorporates:
   *  Inport: '<Root>/batt_pct'
   *  Inport: '<Root>/esp32_alive'
   *  Inport: '<Root>/estop_hw'
   *  Inport: '<Root>/g0_alive'
   *  Inport: '<Root>/g0_fault_flags'
   *  Inport: '<Root>/h7_alive'
   *  Inport: '<Root>/selftest_ok'
   *  Inport: '<Root>/sensor_fault_mask'
   *  Inport: '<Root>/sonar_valid_mask'
   *  Inport: '<Root>/temp_deci_c'
   *  Inport: '<Root>/tof_flags'
   */
  if (g4_supervisor_U.selftest_ok == ((uint8_t)0)) {
    if (g4_supervisor_DW.init_cnt < ((uint16_t)((uint8_t)100))) {
      g4_supervisor_DW.init_cnt = (uint16_t)((int32_t)(((int32_t)
        g4_supervisor_DW.init_cnt) + 1));
    }
  } else {
    g4_supervisor_DW.init_cnt = 0U;
  }

  click_180 = (uint8_t)((g4_supervisor_DW.init_cnt >= ((uint16_t)((uint8_t)100)))
                        ? ((uint8_t)1) : ((uint8_t)0));
  switch (g4_supervisor_DW.h7_mon_state) {
   case 0U:
    if (g4_supervisor_U.h7_alive != ((uint8_t)0)) {
      g4_supervisor_DW.h7_mon_state = 1U;
      g4_supervisor_DW.h7_mon_cnt = 0U;
    } else {
      if (g4_supervisor_DW.h7_mon_cnt < ((uint16_t)((uint8_t)100))) {
        g4_supervisor_DW.h7_mon_cnt = (uint16_t)((int32_t)(((int32_t)
          g4_supervisor_DW.h7_mon_cnt) + 1));
      }

      if (g4_supervisor_DW.h7_mon_cnt >= ((uint16_t)((uint8_t)100))) {
        g4_supervisor_DW.h7_mon_state = 2U;
      }
    }
    break;

   case 1U:
    if (g4_supervisor_U.h7_alive == ((uint8_t)0)) {
      if (g4_supervisor_DW.h7_mon_cnt < ((uint16_t)((uint8_t)5))) {
        g4_supervisor_DW.h7_mon_cnt = (uint16_t)((int32_t)(((int32_t)
          g4_supervisor_DW.h7_mon_cnt) + 1));
      }

      if (g4_supervisor_DW.h7_mon_cnt >= ((uint16_t)((uint8_t)5))) {
        g4_supervisor_DW.h7_mon_state = 2U;
      }
    } else {
      g4_supervisor_DW.h7_mon_cnt = 0U;
    }
    break;

   default:
    g4_supervisor_DW.h7_mon_state = 2U;
    break;
  }

  switch (g4_supervisor_DW.esp_mon_state) {
   case 0U:
    if (g4_supervisor_U.esp32_alive != ((uint8_t)0)) {
      g4_supervisor_DW.esp_mon_state = 1U;
      g4_supervisor_DW.esp_mon_cnt = 0U;
    } else {
      if (g4_supervisor_DW.esp_mon_cnt < ((uint16_t)((uint8_t)100))) {
        g4_supervisor_DW.esp_mon_cnt = (uint16_t)((int32_t)(((int32_t)
          g4_supervisor_DW.esp_mon_cnt) + 1));
      }

      if (g4_supervisor_DW.esp_mon_cnt >= ((uint16_t)((uint8_t)100))) {
        g4_supervisor_DW.esp_mon_state = 2U;
      }
    }
    break;

   case 1U:
    if (g4_supervisor_U.esp32_alive == ((uint8_t)0)) {
      if (g4_supervisor_DW.esp_mon_cnt < ((uint16_t)((uint8_t)5))) {
        g4_supervisor_DW.esp_mon_cnt = (uint16_t)((int32_t)(((int32_t)
          g4_supervisor_DW.esp_mon_cnt) + 1));
      }

      if (g4_supervisor_DW.esp_mon_cnt >= ((uint16_t)((uint8_t)5))) {
        g4_supervisor_DW.esp_mon_state = 2U;
      }
    } else {
      g4_supervisor_DW.esp_mon_cnt = 0U;
    }
    break;

   default:
    g4_supervisor_DW.esp_mon_state = 2U;
    break;
  }

  switch (g4_supervisor_DW.g0_mon_state) {
   case 0U:
    if (g4_supervisor_U.g0_alive != ((uint8_t)0)) {
      g4_supervisor_DW.g0_mon_state = 1U;
      g4_supervisor_DW.g0_mon_cnt = 0U;
    } else {
      if (g4_supervisor_DW.g0_mon_cnt < ((uint16_t)((uint8_t)100))) {
        g4_supervisor_DW.g0_mon_cnt = (uint16_t)((int32_t)(((int32_t)
          g4_supervisor_DW.g0_mon_cnt) + 1));
      }

      if (g4_supervisor_DW.g0_mon_cnt >= ((uint16_t)((uint8_t)100))) {
        g4_supervisor_DW.g0_mon_state = 2U;
      }
    }
    break;

   case 1U:
    if (g4_supervisor_U.g0_alive == ((uint8_t)0)) {
      if (g4_supervisor_DW.g0_mon_cnt < ((uint16_t)((uint8_t)13))) {
        g4_supervisor_DW.g0_mon_cnt = (uint16_t)((int32_t)(((int32_t)
          g4_supervisor_DW.g0_mon_cnt) + 1));
      }

      if (g4_supervisor_DW.g0_mon_cnt >= ((uint16_t)((uint8_t)13))) {
        g4_supervisor_DW.g0_mon_state = 2U;
      }
    } else {
      g4_supervisor_DW.g0_mon_cnt = 0U;
    }
    break;

   default:
    g4_supervisor_DW.g0_mon_state = 2U;
    break;
  }

  click_auto = (uint8_t)((((((g4_supervisor_U.selftest_ok != ((uint8_t)0)) ||
    (click_180 != ((uint8_t)0))) && (g4_supervisor_DW.h7_mon_state != ((uint8_t)
    0))) && (g4_supervisor_DW.esp_mon_state != ((uint8_t)0))) &&
    (g4_supervisor_DW.g0_mon_state != ((uint8_t)0))) ? ((uint8_t)1) : ((uint8_t)
    0));
  if (g4_supervisor_DW.temp_high_latch == ((uint8_t)0)) {
    g4_supervisor_DW.temp_clr_cnt = 0U;
    if (g4_supervisor_U.temp_deci_c >= ((int16_t)450)) {
      if (g4_supervisor_DW.temp_warn_cnt < ((uint16_t)((uint8_t)150))) {
        g4_supervisor_DW.temp_warn_cnt = (uint16_t)((int32_t)(((int32_t)
          g4_supervisor_DW.temp_warn_cnt) + 1));
      }

      if (g4_supervisor_DW.temp_warn_cnt >= ((uint16_t)((uint8_t)150))) {
        g4_supervisor_DW.temp_high_latch = 1U;
      }
    } else {
      g4_supervisor_DW.temp_warn_cnt = 0U;
    }
  } else {
    g4_supervisor_DW.temp_warn_cnt = 150U;
    if (g4_supervisor_U.temp_deci_c <= ((int16_t)400)) {
      if (g4_supervisor_DW.temp_clr_cnt < ((uint16_t)((uint8_t)150))) {
        g4_supervisor_DW.temp_clr_cnt = (uint16_t)((int32_t)(((int32_t)
          g4_supervisor_DW.temp_clr_cnt) + 1));
      }

      if (g4_supervisor_DW.temp_clr_cnt >= ((uint16_t)((uint8_t)150))) {
        g4_supervisor_DW.temp_high_latch = 0U;
        g4_supervisor_DW.temp_warn_cnt = 0U;
        g4_supervisor_DW.temp_clr_cnt = 0U;
      }
    } else {
      g4_supervisor_DW.temp_clr_cnt = 0U;
    }
  }

  if (g4_supervisor_U.temp_deci_c >= ((int16_t)550)) {
    if (g4_supervisor_DW.temp_crit_cnt < ((uint16_t)((uint8_t)250))) {
      g4_supervisor_DW.temp_crit_cnt = (uint16_t)((int32_t)(((int32_t)
        g4_supervisor_DW.temp_crit_cnt) + 1));
    }
  } else {
    g4_supervisor_DW.temp_crit_cnt = 0U;
  }

  if (g4_supervisor_DW.batt_low_latch == ((uint8_t)0)) {
    g4_supervisor_DW.batt_clr_cnt = 0U;
    if (g4_supervisor_U.batt_pct <= ((uint8_t)25)) {
      if (g4_supervisor_DW.batt_warn_cnt < ((uint16_t)((uint8_t)100))) {
        g4_supervisor_DW.batt_warn_cnt = (uint16_t)((int32_t)(((int32_t)
          g4_supervisor_DW.batt_warn_cnt) + 1));
      }

      if (g4_supervisor_DW.batt_warn_cnt >= ((uint16_t)((uint8_t)100))) {
        g4_supervisor_DW.batt_low_latch = 1U;
      }
    } else {
      g4_supervisor_DW.batt_warn_cnt = 0U;
    }
  } else {
    g4_supervisor_DW.batt_warn_cnt = 100U;
    if (g4_supervisor_U.batt_pct >= ((uint8_t)30)) {
      if (g4_supervisor_DW.batt_clr_cnt < ((uint16_t)((uint8_t)100))) {
        g4_supervisor_DW.batt_clr_cnt = (uint16_t)((int32_t)(((int32_t)
          g4_supervisor_DW.batt_clr_cnt) + 1));
      }

      if (g4_supervisor_DW.batt_clr_cnt >= ((uint16_t)((uint8_t)100))) {
        g4_supervisor_DW.batt_low_latch = 0U;
        g4_supervisor_DW.batt_warn_cnt = 0U;
        g4_supervisor_DW.batt_clr_cnt = 0U;
      }
    } else {
      g4_supervisor_DW.batt_clr_cnt = 0U;
    }
  }

  if (g4_supervisor_U.batt_pct <= ((uint8_t)10)) {
    if (g4_supervisor_DW.batt_crit_cnt < ((uint16_t)((uint8_t)100))) {
      g4_supervisor_DW.batt_crit_cnt = (uint16_t)((int32_t)(((int32_t)
        g4_supervisor_DW.batt_crit_cnt) + 1));
    }
  } else {
    g4_supervisor_DW.batt_crit_cnt = 0U;
  }

  if (g4_supervisor_DW.h7_mon_state == ((uint8_t)2)) {
    g4_supervisor_DW.h7_iso_latch = 1U;
  }

  left_ok = (((((uint32_t)g4_supervisor_U.sensor_fault_mask) & ((uint32_t)8U))
              != ((uint32_t)0U)) || ((((uint32_t)g4_supervisor_U.tof_flags) &
    ((uint32_t)32U)) != ((uint32_t)0U)));
  sf_cnt = 0U;
  qY = ((uint32_t)g4_supervisor_U.sensor_fault_mask) & ((uint32_t)7U);
  if (qY != ((uint32_t)0U)) {
    sf_cnt = 1U;
  }

  if (left_ok) {
    sf_cnt = (uint8_t)((int32_t)(((int32_t)sf_cnt) + 1));
  }

  if ((((uint32_t)g4_supervisor_U.sensor_fault_mask) & ((uint32_t)16U)) !=
      ((uint32_t)0U)) {
    sf_cnt = (uint8_t)((int32_t)(((int32_t)sf_cnt) + 1));
  }

  if ((((uint32_t)g4_supervisor_U.sensor_fault_mask) & ((uint32_t)32U)) !=
      ((uint32_t)0U)) {
    sf_cnt = (uint8_t)((int32_t)(((int32_t)sf_cnt) + 1));
  }

  if ((((uint32_t)g4_supervisor_U.sensor_fault_mask) & ((uint32_t)64U)) !=
      ((uint32_t)0U)) {
    sf_cnt = (uint8_t)((int32_t)(((int32_t)sf_cnt) + 1));
  }

  if ((((uint32_t)g4_supervisor_U.sensor_fault_mask) & ((uint32_t)128U)) !=
      ((uint32_t)0U)) {
    sf_cnt = (uint8_t)((int32_t)(((int32_t)sf_cnt) + 1));
  }

  if ((((uint32_t)g4_supervisor_U.sensor_fault_mask) & ((uint32_t)256U)) !=
      ((uint32_t)0U)) {
    sf_cnt = (uint8_t)((int32_t)(((int32_t)sf_cnt) + 1));
  }

  non_grave_cnt = sf_cnt;
  if (g4_supervisor_DW.batt_low_latch != ((uint8_t)0)) {
    non_grave_cnt = (uint8_t)((int32_t)(((int32_t)sf_cnt) + 1));
  }

  if (g4_supervisor_DW.temp_high_latch != ((uint8_t)0)) {
    non_grave_cnt = (uint8_t)((int32_t)(((int32_t)non_grave_cnt) + 1));
  }

  if (g4_supervisor_DW.h7_iso_latch != ((uint8_t)0)) {
    non_grave_cnt = (uint8_t)((int32_t)(((int32_t)non_grave_cnt) + 1));
  }

  if (click_180 != ((uint8_t)0)) {
    non_grave_cnt = (uint8_t)((int32_t)(((int32_t)non_grave_cnt) + 1));
  }

  g4_supervisor_Y.fault_code = 0U;
  if (g4_supervisor_U.estop_hw != ((uint8_t)0)) {
    grave_fault = 1U;
    g4_supervisor_Y.fault_code = 1U;
  } else if (g4_supervisor_DW.esp_mon_state == ((uint8_t)2)) {
    grave_fault = 1U;
    g4_supervisor_Y.fault_code = 2U;
  } else if (g4_supervisor_DW.batt_crit_cnt >= ((uint16_t)((uint8_t)100))) {
    grave_fault = 1U;
    g4_supervisor_Y.fault_code = 3U;
  } else if (g4_supervisor_DW.temp_crit_cnt >= ((uint16_t)((uint8_t)250))) {
    grave_fault = 1U;
    g4_supervisor_Y.fault_code = 4U;
  } else if (((((uint32_t)g4_supervisor_U.g0_fault_flags) & ((uint32_t)179U)) !=
              ((uint32_t)0U)) || (((((uint32_t)g4_supervisor_U.sensor_fault_mask)
    & ((uint32_t)96U)) == ((uint32_t)96U)) || ((((uint32_t)
      g4_supervisor_U.g0_fault_flags) & ((uint32_t)12U)) == ((uint32_t)12U)))) {
    grave_fault = 1U;
    g4_supervisor_Y.fault_code = 5U;
  } else if (((click_auto != ((uint8_t)0)) && ((qY != ((uint32_t)0U)) ||
               ((((uint32_t)g4_supervisor_U.sonar_valid_mask) & ((uint32_t)7U))
                != ((uint32_t)7U)))) && (left_ok ||
              (g4_supervisor_DW.h7_iso_latch != ((uint8_t)0)))) {
    grave_fault = 1U;
    g4_supervisor_Y.fault_code = 6U;
  } else if (non_grave_cnt >= ((uint8_t)3)) {
    grave_fault = 1U;
    g4_supervisor_Y.fault_code = 7U;
  } else if (g4_supervisor_DW.g0_mon_state == ((uint8_t)2)) {
    grave_fault = 1U;
    g4_supervisor_Y.fault_code = 8U;
  } else {
    grave_fault = 0U;
  }

  if ((grave_fault != ((uint8_t)0)) && (g4_supervisor_DW.grave_code_latch ==
       ((uint8_t)0))) {
    g4_supervisor_DW.grave_code_latch = g4_supervisor_Y.fault_code;
  }

  if (g4_supervisor_DW.grave_code_latch != ((uint8_t)0)) {
    grave_fault = 1U;
    g4_supervisor_Y.fault_code = g4_supervisor_DW.grave_code_latch;
  }

  minor_fault = 0U;
  g4_supervisor_Y.degraded_level = 0U;
  if (grave_fault == ((uint8_t)0)) {
    if (((non_grave_cnt >= ((uint8_t)2)) || ((((uint32_t)
            g4_supervisor_U.sensor_fault_mask) & ((uint32_t)96U)) != ((uint32_t)
           0U))) || left_ok) {
      minor_fault = 1U;
      g4_supervisor_Y.degraded_level = 2U;
      if (g4_supervisor_Y.fault_code == ((uint8_t)0)) {
        if (g4_supervisor_DW.h7_iso_latch != ((uint8_t)0)) {
          g4_supervisor_Y.fault_code = 9U;
        } else if (sf_cnt >= ((uint8_t)1)) {
          g4_supervisor_Y.fault_code = 10U;
        } else if (g4_supervisor_DW.batt_low_latch != ((uint8_t)0)) {
          g4_supervisor_Y.fault_code = 11U;
        } else if (g4_supervisor_DW.temp_high_latch != ((uint8_t)0)) {
          g4_supervisor_Y.fault_code = 12U;
        } else {
          g4_supervisor_Y.fault_code = 13U;
        }
      }

      g4_supervisor_DW.deg_clear_cnt = 0U;
    } else if (g4_supervisor_DW.h7_iso_latch != ((uint8_t)0)) {
      minor_fault = 1U;
      g4_supervisor_Y.degraded_level = 1U;
      if (g4_supervisor_Y.fault_code == ((uint8_t)0)) {
        g4_supervisor_Y.fault_code = 9U;
      }

      g4_supervisor_DW.deg_clear_cnt = 0U;
    } else if (sf_cnt == ((uint8_t)1)) {
      minor_fault = 1U;
      g4_supervisor_Y.degraded_level = 1U;
      if (g4_supervisor_Y.fault_code == ((uint8_t)0)) {
        g4_supervisor_Y.fault_code = 10U;
      }

      g4_supervisor_DW.deg_clear_cnt = 0U;
    } else if (g4_supervisor_DW.batt_low_latch != ((uint8_t)0)) {
      minor_fault = 1U;
      g4_supervisor_Y.degraded_level = 1U;
      if (g4_supervisor_Y.fault_code == ((uint8_t)0)) {
        g4_supervisor_Y.fault_code = 11U;
      }

      g4_supervisor_DW.deg_clear_cnt = 0U;
    } else if (g4_supervisor_DW.temp_high_latch != ((uint8_t)0)) {
      minor_fault = 1U;
      g4_supervisor_Y.degraded_level = 1U;
      if (g4_supervisor_Y.fault_code == ((uint8_t)0)) {
        g4_supervisor_Y.fault_code = 12U;
      }

      g4_supervisor_DW.deg_clear_cnt = 0U;
    } else if (click_180 != ((uint8_t)0)) {
      minor_fault = 1U;
      g4_supervisor_Y.degraded_level = 1U;
      if (g4_supervisor_Y.fault_code == ((uint8_t)0)) {
        g4_supervisor_Y.fault_code = 13U;
      }

      g4_supervisor_DW.deg_clear_cnt = 0U;
    } else if (g4_supervisor_DW.deg_clear_cnt < ((uint16_t)((uint8_t)50))) {
      g4_supervisor_DW.deg_clear_cnt = (uint16_t)((int32_t)(((int32_t)
        g4_supervisor_DW.deg_clear_cnt) + 1));
    } else {
      /* no actions */
    }
  } else {
    g4_supervisor_DW.deg_clear_cnt = 0U;
  }

  sf_cnt = (uint8_t)((g4_supervisor_DW.deg_clear_cnt >= ((uint16_t)((uint8_t)50)))
                     ? ((uint8_t)1) : ((uint8_t)0));

  /* Chart: '<Root>/g4_mode_chart' incorporates:
   *  MATLAB Function: '<Root>/g4_fault_classifier'
   */
  if (g4_supervisor_DW.is_active_c3_g4_supervisor == ((uint8_t)0)) {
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
      if (grave_fault != ((uint8_t)0)) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_FAULT_STOP;
        g4_supervisor_Y.fsm_state = 3U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 4U;

        /* Outport: '<Root>/estop_req' */
        g4_supervisor_Y.estop_req = 1U;
      } else if ((minor_fault != ((uint8_t)0)) &&
                 (g4_supervisor_Y.degraded_level >= ((uint8_t)2))) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_DEGRADED_L2;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 3U;
      } else if (((sf_cnt != ((uint8_t)0)) && (g4_supervisor_DW.h7_iso_latch ==
                   ((uint8_t)0))) && (minor_fault == ((uint8_t)0))) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_OPERATIONAL;
        g4_supervisor_Y.fsm_state = 1U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 1U;
      } else {
        /* no actions */
      }
      break;

     case g4_supervisor_IN_DEGRADED_L2:
      g4_supervisor_Y.fsm_state = 2U;

      /* Outport: '<Root>/op_mode' */
      g4_supervisor_Y.op_mode = 3U;

      /* Outport: '<Root>/estop_req' */
      g4_supervisor_Y.estop_req = 0U;
      if (grave_fault != ((uint8_t)0)) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_FAULT_STOP;
        g4_supervisor_Y.fsm_state = 3U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 4U;

        /* Outport: '<Root>/estop_req' */
        g4_supervisor_Y.estop_req = 1U;
      } else if ((minor_fault != ((uint8_t)0)) &&
                 (g4_supervisor_Y.degraded_level < ((uint8_t)2))) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_DEGRADED_L1;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 2U;
      } else if (((sf_cnt != ((uint8_t)0)) && (g4_supervisor_DW.h7_iso_latch ==
                   ((uint8_t)0))) && (minor_fault == ((uint8_t)0))) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_OPERATIONAL;
        g4_supervisor_Y.fsm_state = 1U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 1U;
      } else {
        /* no actions */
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
      if (grave_fault != ((uint8_t)0)) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_FAULT_STOP;
        g4_supervisor_Y.fsm_state = 3U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 4U;

        /* Outport: '<Root>/estop_req' */
        g4_supervisor_Y.estop_req = 1U;
      } else if ((click_auto != ((uint8_t)0)) && (minor_fault == ((uint8_t)0)))
      {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_OPERATIONAL;
        g4_supervisor_Y.fsm_state = 1U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 1U;
      } else if (((click_180 != ((uint8_t)0)) || (click_auto != ((uint8_t)0))) &&
                 (g4_supervisor_Y.degraded_level >= ((uint8_t)2))) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_DEGRADED_L2;
        g4_supervisor_Y.fsm_state = 2U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 3U;
      } else if ((click_180 != ((uint8_t)0)) || ((click_auto != ((uint8_t)0)) &&
                  (minor_fault != ((uint8_t)0)))) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_DEGRADED_L1;
        g4_supervisor_Y.fsm_state = 2U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 2U;
      } else {
        /* no actions */
      }
      break;

     default:
      /* case IN_OPERATIONAL: */
      g4_supervisor_Y.fsm_state = 1U;

      /* Outport: '<Root>/op_mode' */
      g4_supervisor_Y.op_mode = 1U;

      /* Outport: '<Root>/estop_req' */
      g4_supervisor_Y.estop_req = 0U;
      if (grave_fault != ((uint8_t)0)) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_FAULT_STOP;
        g4_supervisor_Y.fsm_state = 3U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 4U;

        /* Outport: '<Root>/estop_req' */
        g4_supervisor_Y.estop_req = 1U;
      } else if ((minor_fault != ((uint8_t)0)) &&
                 (g4_supervisor_Y.degraded_level >= ((uint8_t)2))) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_DEGRADED_L2;
        g4_supervisor_Y.fsm_state = 2U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 3U;
      } else if ((minor_fault != ((uint8_t)0)) &&
                 (g4_supervisor_Y.degraded_level < ((uint8_t)2))) {
        g4_supervisor_DW.is_c3_g4_supervisor = g4_supervisor_IN_DEGRADED_L1;
        g4_supervisor_Y.fsm_state = 2U;

        /* Outport: '<Root>/op_mode' */
        g4_supervisor_Y.op_mode = 2U;
      } else {
        /* no actions */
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
  click_auto = (uint8_t)(((((uint32_t)g4_supervisor_U.joy_buttons) & ((uint32_t)
    8U)) != ((uint32_t)0U)) ? ((uint8_t)1) : ((uint8_t)0));
  click_180 = (uint8_t)(((((uint32_t)g4_supervisor_U.joy_buttons) & ((uint32_t)
    4U)) != ((uint32_t)0U)) ? ((uint8_t)1) : ((uint8_t)0));
  if (g4_supervisor_Y.fsm_state < ((uint8_t)3)) {
    if (g4_supervisor_U.joy_health == ((uint8_t)1)) {
      g4_supervisor_DW.joy_ever_seen = 1U;
      if ((click_auto == ((uint8_t)1)) && (g4_supervisor_DW.prev_click_auto ==
           ((uint8_t)0))) {
        g4_supervisor_DW.drv_mode = (uint8_t)((g4_supervisor_DW.drv_mode ==
          ((uint8_t)0)) ? ((uint8_t)1) : ((uint8_t)0));
      }
    } else if (g4_supervisor_DW.joy_ever_seen != ((uint8_t)0)) {
      g4_supervisor_DW.drv_mode = 1U;
    } else {
      /* no actions */
    }
  }

  g4_supervisor_DW.prev_click_auto = click_auto;
  if (g4_supervisor_Y.fsm_state == ((uint8_t)0)) {
    g4_supervisor_DW.enc_int_acc = 0;
    g4_supervisor_DW.turn_180_cnt = 0U;
    g4_supervisor_DW.avoid_dir = 0;
    g4_supervisor_DW.avoid_min_cnt = 0U;
    g4_supervisor_DW.sudden_pending = 0U;
    g4_supervisor_DW.sudden_src_mask = 0U;
    g4_supervisor_DW.static_avoid_dir = 0;
    g4_supervisor_DW.static_avoid_min_cnt = 0U;
    g4_supervisor_DW.prev_f_ok = 0U;
    g4_supervisor_DW.prev_l_ok = 0U;
    g4_supervisor_DW.prev_r_ok = 0U;
    g4_supervisor_DW.prev_f_in_mov = 0U;
    g4_supervisor_DW.prev_l_in_mov = 0U;
    g4_supervisor_DW.prev_r_in_mov = 0U;
    g4_supervisor_DW.post_rot_rearm = 1U;
    g4_supervisor_DW.mov_first_id = 0U;
    g4_supervisor_DW.mov_age = 0U;
    g4_supervisor_DW.mov_steer_cnt = 0U;
    g4_supervisor_DW.dis_cnt = 0U;

    /* Outport: '<Root>/h7_disagree_cnt' */
    g4_supervisor_Y.h7_disagree_cnt = 0U;
    g4_supervisor_DW.prev_click_180 = click_180;
  } else if (g4_supervisor_Y.fsm_state >= ((uint8_t)3)) {
    /* Outport: '<Root>/brake_mode' */
    g4_supervisor_Y.brake_mode = 2U;
    g4_supervisor_DW.enc_int_acc = 0;
    g4_supervisor_DW.turn_180_cnt = 0U;
    g4_supervisor_DW.avoid_dir = 0;
    g4_supervisor_DW.avoid_min_cnt = 0U;
    g4_supervisor_DW.sudden_pending = 0U;
    g4_supervisor_DW.sudden_src_mask = 0U;
    g4_supervisor_DW.static_avoid_dir = 0;
    g4_supervisor_DW.static_avoid_min_cnt = 0U;
    g4_supervisor_DW.post_rot_rearm = 1U;
    g4_supervisor_DW.mov_first_id = 0U;
    g4_supervisor_DW.mov_age = 0U;
    g4_supervisor_DW.mov_steer_cnt = 0U;

    /* Outport: '<Root>/h7_disagree_cnt' */
    g4_supervisor_Y.h7_disagree_cnt = g4_supervisor_DW.dis_cnt;
    g4_supervisor_DW.prev_click_180 = click_180;
  } else {
    abs_vl = (int32_t)g4_supervisor_U.v_left_mms;
    if (g4_supervisor_U.v_left_mms < ((int16_t)((int8_t)0))) {
      abs_vl = -((int32_t)g4_supervisor_U.v_left_mms);
    }

    abs_vr = (int32_t)g4_supervisor_U.v_right_mms;
    if (g4_supervisor_U.v_right_mms < ((int16_t)((int8_t)0))) {
      abs_vr = -((int32_t)g4_supervisor_U.v_right_mms);
    }

    is_stopped = ((abs_vl <= ((int32_t)((int8_t)15))) && (abs_vr <= ((int32_t)
      ((int8_t)15))));
    v_sum_cur = ((int32_t)g4_supervisor_U.v_left_mms) + ((int32_t)
      g4_supervisor_U.v_right_mms);
    w_err = ((int32_t)g4_supervisor_U.v_right_mms) - ((int32_t)
      g4_supervisor_U.v_left_mms);
    abs_vl = w_err;
    if (w_err < ((int32_t)((int8_t)0))) {
      abs_vl = -w_err;
    }

    is_rotating_meas = (((((((g4_supervisor_U.v_left_mms > ((int16_t)((int8_t)15)))
      && (g4_supervisor_U.v_right_mms < ((int16_t)((int8_t)-15)))) ||
      ((g4_supervisor_U.v_left_mms < ((int16_t)((int8_t)-15))) &&
       (g4_supervisor_U.v_right_mms > ((int16_t)((int8_t)15))))) || (abs_vl >
      ((int32_t)((int16_t)135)))) || (g4_supervisor_DW.avoid_dir != ((int8_t)0)))
                         || (g4_supervisor_DW.static_avoid_dir != ((int8_t)0))) ||
                        (g4_supervisor_DW.turn_180_cnt > ((uint16_t)((uint8_t)0))));
    front_ok = ((((uint32_t)g4_supervisor_U.sonar_valid_mask) & ((uint32_t)1U))
                != ((uint32_t)0U));
    left_ok = ((((uint32_t)g4_supervisor_U.sonar_valid_mask) & ((uint32_t)2U))
               != ((uint32_t)0U));
    right_ok = ((((uint32_t)g4_supervisor_U.sonar_valid_mask) & ((uint32_t)4U))
                != ((uint32_t)0U));
    tof_ok = ((((uint32_t)g4_supervisor_U.tof_flags) & ((uint32_t)1U)) !=
              ((uint32_t)0U));
    run_normal_path = true;
    run_consensus = true;
    if (((((uint32_t)g4_supervisor_U.tof_flags) & ((uint32_t)8U)) != ((uint32_t)
          0U)) || ((g4_supervisor_U.pitch_cdeg > ((int16_t)2000)) ||
                   (g4_supervisor_U.pitch_cdeg < ((int16_t)-2000)))) {
      /* Outport: '<Root>/brake_mode' */
      g4_supervisor_Y.brake_mode = 2U;
      g4_supervisor_DW.enc_int_acc = 0;
      g4_supervisor_DW.turn_180_cnt = 0U;
      g4_supervisor_DW.avoid_dir = 0;
      g4_supervisor_DW.avoid_min_cnt = 0U;
      g4_supervisor_DW.sudden_pending = 0U;
      g4_supervisor_DW.sudden_src_mask = 0U;
      g4_supervisor_DW.static_avoid_dir = 0;
      g4_supervisor_DW.static_avoid_min_cnt = 0U;
      g4_supervisor_DW.mov_steer_cnt = 0U;
      run_normal_path = false;
    }

    if (g4_supervisor_Y.fsm_state == ((uint8_t)2)) {
      if (g4_supervisor_Y.degraded_level >= ((uint8_t)2)) {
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
      if (g4_supervisor_DW.drv_mode == ((uint8_t)0)) {
        if (g4_supervisor_U.joy_health == ((uint8_t)1)) {
          if (g4_supervisor_U.joy_y > ((int16_t)1000)) {
            w_ref = 1000;
          } else if (g4_supervisor_U.joy_y < ((int16_t)-1000)) {
            w_ref = -1000;
          } else {
            w_ref = (int32_t)g4_supervisor_U.joy_y;
          }

          if (w_ref >= ((int32_t)((int8_t)0))) {
            abs_vr = (int32_t)((uint32_t)(((uint32_t)((int32_t)(w_ref * abs_vl)))
              / 1000U));
          } else if (g4_supervisor_Y.fsm_state == ((uint8_t)1)) {
            abs_vr = (w_ref * 100) / 1000;
          } else {
            /* no actions */
          }

          if (g4_supervisor_U.joy_x > ((int16_t)1000)) {
            mov_win_max_i = 1000;
          } else if (g4_supervisor_U.joy_x < ((int16_t)-1000)) {
            mov_win_max_i = -1000;
          } else {
            mov_win_max_i = (int32_t)g4_supervisor_U.joy_x;
          }

          w_ref = ((-mov_win_max_i) * 2000) / 1000;
        }
      } else if (abs_vl <= ((int32_t)((int16_t)180))) {
        abs_vr = abs_vl;
      } else {
        abs_vr = 180;
      }

      guard1 = false;
      guard2 = false;
      guard3 = false;
      guard4 = false;
      if (tof_ok && (g4_supervisor_U.tof_min_mm <= ((uint16_t)((uint8_t)150))))
      {
        g4_supervisor_DW.turn_180_cnt = 0U;
        g4_supervisor_DW.mov_steer_cnt = 0U;
        if (((g4_supervisor_Y.fsm_state == ((uint8_t)1)) &&
             (g4_supervisor_DW.drv_mode == ((uint8_t)0))) && (((abs_vr <
               ((int32_t)((int8_t)0))) && (v_sum_cur <= ((int32_t)((int8_t)30))))
             || (((abs_vr == ((int32_t)((int8_t)0))) && (w_ref != ((int32_t)
                 ((int8_t)0)))) && (v_sum_cur <= ((int32_t)((int8_t)60)))))) {
          g4_supervisor_DW.static_avoid_dir = 0;
          g4_supervisor_DW.static_avoid_min_cnt = 0U;
          guard4 = true;
        } else if ((g4_supervisor_Y.fsm_state == ((uint8_t)2)) &&
                   (g4_supervisor_DW.drv_mode == ((uint8_t)1))) {
          g4_supervisor_DW.sudden_pending = 1U;
          if ((!is_stopped) && (g4_supervisor_DW.avoid_dir == ((int8_t)0))) {
            /* Outport: '<Root>/brake_mode' */
            g4_supervisor_Y.brake_mode = 2U;
            g4_supervisor_DW.enc_int_acc = 0;
            run_normal_path = false;
          } else if (g4_supervisor_DW.avoid_dir == ((int8_t)0)) {
            front_ok = !right_ok;
            run_normal_path = ((right_ok && (g4_supervisor_U.sonar_right_mm >
              ((uint16_t)1000))) || (front_ok && ((((uint32_t)
              g4_supervisor_U.tof_flags) & ((uint32_t)4U)) == ((uint32_t)0U))));
            if (((left_ok && (g4_supervisor_U.sonar_left_mm > ((uint16_t)1000)))
                 || ((!left_ok) && ((((uint32_t)g4_supervisor_U.tof_flags) &
                    ((uint32_t)2U)) == ((uint32_t)0U)))) && ((!run_normal_path) ||
                 ((left_ok && front_ok) || ((left_ok && right_ok) &&
                   (g4_supervisor_U.sonar_left_mm >
                    g4_supervisor_U.sonar_right_mm))))) {
              g4_supervisor_DW.avoid_dir = 1;
              g4_supervisor_DW.avoid_min_cnt = 33U;
              guard1 = true;
            } else if (run_normal_path) {
              g4_supervisor_DW.avoid_dir = -1;
              g4_supervisor_DW.avoid_min_cnt = 33U;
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
        } else if (((g4_supervisor_Y.fsm_state != ((uint8_t)1)) ||
                    ((g4_supervisor_DW.drv_mode != ((uint8_t)1)) && (abs_vr <=
                      ((int32_t)((int8_t)0))))) || ((!is_stopped) &&
                    (g4_supervisor_DW.static_avoid_dir == ((int8_t)0)))) {
          /* Outport: '<Root>/brake_mode' */
          g4_supervisor_Y.brake_mode = 2U;
          g4_supervisor_DW.enc_int_acc = 0;
          g4_supervisor_DW.static_avoid_dir = 0;
          g4_supervisor_DW.static_avoid_min_cnt = 0U;
          run_normal_path = false;
        } else if (g4_supervisor_DW.static_avoid_dir == ((int8_t)0)) {
          right_ok = (right_ok && (g4_supervisor_U.sonar_right_mm > ((uint16_t)
            1000)));
          if ((left_ok && (g4_supervisor_U.sonar_left_mm > ((uint16_t)1000))) &&
              ((!right_ok) || (g4_supervisor_U.sonar_left_mm >
                               g4_supervisor_U.sonar_right_mm))) {
            g4_supervisor_DW.static_avoid_dir = 1;
            g4_supervisor_DW.static_avoid_min_cnt = 33U;
            guard2 = true;
          } else if (right_ok) {
            g4_supervisor_DW.static_avoid_dir = -1;
            g4_supervisor_DW.static_avoid_min_cnt = 33U;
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
        guard4 = true;
      }

      if (guard4) {
        if (g4_supervisor_Y.fsm_state == ((uint8_t)2)) {
          g4_supervisor_DW.turn_180_cnt = 0U;
          g4_supervisor_DW.mov_steer_cnt = 0U;
          g4_supervisor_DW.static_avoid_dir = 0;
          g4_supervisor_DW.static_avoid_min_cnt = 0U;
          g4_supervisor_DW.post_rot_rearm = 1U;
          if (abs_vr < ((int32_t)((int8_t)0))) {
            abs_vr = 0;
          }

          l_mov = ((!front_ok) && tof_ok);
          r_mov = ((front_ok && (g4_supervisor_U.sonar_front_mm <= ((uint16_t)
                      1000))) || (l_mov && (g4_supervisor_U.tof_min_mm <=
                     ((uint16_t)1000))));
          if (g4_supervisor_DW.drv_mode == ((uint8_t)0)) {
            g4_supervisor_DW.avoid_dir = 0;
            g4_supervisor_DW.avoid_min_cnt = 0U;
            g4_supervisor_DW.sudden_pending = 0U;
            g4_supervisor_DW.sudden_src_mask = 0U;
            if (r_mov) {
              if ((v_sum_cur > ((int32_t)((int8_t)60))) || (w_ref == ((int32_t)
                    ((int8_t)0)))) {
                /* Outport: '<Root>/brake_mode' */
                g4_supervisor_Y.brake_mode = 2U;
                g4_supervisor_DW.enc_int_acc = 0;
                run_normal_path = false;
              } else if (abs_vr > ((int32_t)((int8_t)0))) {
                abs_vr = 0;
              } else {
                /* no actions */
              }
            }
          } else {
            if (r_mov) {
              g4_supervisor_DW.sudden_pending = 1U;
            }

            if (g4_supervisor_DW.sudden_pending != ((uint8_t)0)) {
              if ((!is_stopped) && (g4_supervisor_DW.avoid_dir == ((int8_t)0)))
              {
                /* Outport: '<Root>/brake_mode' */
                g4_supervisor_Y.brake_mode = 2U;
                g4_supervisor_DW.enc_int_acc = 0;
                run_normal_path = false;
              } else if (g4_supervisor_DW.avoid_dir == ((int8_t)0)) {
                is_stopped = !right_ok;
                r_mov = ((right_ok && (g4_supervisor_U.sonar_right_mm >
                           ((uint16_t)1000))) || ((is_stopped && tof_ok) &&
                          ((((uint32_t)g4_supervisor_U.tof_flags) & ((uint32_t)
                  4U)) == ((uint32_t)0U))));
                if (((left_ok && (g4_supervisor_U.sonar_left_mm > ((uint16_t)
                        1000))) || (((!left_ok) && tof_ok) && ((((uint32_t)
                         g4_supervisor_U.tof_flags) & ((uint32_t)2U)) ==
                       ((uint32_t)0U)))) && ((!r_mov) || ((left_ok && is_stopped)
                      || ((left_ok && right_ok) &&
                          (g4_supervisor_U.sonar_left_mm >
                           g4_supervisor_U.sonar_right_mm))))) {
                  g4_supervisor_DW.avoid_dir = 1;
                  g4_supervisor_DW.avoid_min_cnt = 33U;
                  guard3 = true;
                } else if (r_mov) {
                  g4_supervisor_DW.avoid_dir = -1;
                  g4_supervisor_DW.avoid_min_cnt = 33U;
                  guard3 = true;
                } else {
                  /* Outport: '<Root>/brake_mode' */
                  g4_supervisor_Y.brake_mode = 2U;
                  g4_supervisor_DW.enc_int_acc = 0;
                  run_normal_path = false;
                }
              } else {
                guard3 = true;
              }
            }
          }
        } else {
          tof_ok = ((front_ok && (g4_supervisor_U.sonar_front_mm >= ((uint16_t)
            1500))) && (g4_supervisor_U.sonar_front_mm <= ((uint16_t)3000)));
          l_mov = ((left_ok && (g4_supervisor_U.sonar_left_mm >= ((uint16_t)1500)))
                   && (g4_supervisor_U.sonar_left_mm <= ((uint16_t)3000)));
          r_mov = ((right_ok && (g4_supervisor_U.sonar_right_mm >= ((uint16_t)
                      1500))) && (g4_supervisor_U.sonar_right_mm <= ((uint16_t)
                     3000)));
          if (is_rotating_meas) {
            g4_supervisor_DW.mov_first_id = 0U;
            g4_supervisor_DW.mov_age = 0U;
            g4_supervisor_DW.post_rot_rearm = 1U;
          } else if (g4_supervisor_DW.post_rot_rearm != ((uint8_t)0)) {
            if (front_ok) {
              g4_supervisor_DW.prev_f_mm = g4_supervisor_U.sonar_front_mm;
              g4_supervisor_DW.prev_f_ok = 1U;
            } else {
              g4_supervisor_DW.prev_f_ok = 0U;
            }

            if (left_ok) {
              g4_supervisor_DW.prev_l_mm = g4_supervisor_U.sonar_left_mm;
              g4_supervisor_DW.prev_l_ok = 1U;
            } else {
              g4_supervisor_DW.prev_l_ok = 0U;
            }

            if (right_ok) {
              g4_supervisor_DW.prev_r_mm = g4_supervisor_U.sonar_right_mm;
              g4_supervisor_DW.prev_r_ok = 1U;
            } else {
              g4_supervisor_DW.prev_r_ok = 0U;
            }

            g4_supervisor_DW.prev_f_in_mov = tof_ok ? ((uint8_t)1) : ((uint8_t)0);
            g4_supervisor_DW.prev_l_in_mov = l_mov ? ((uint8_t)1) : ((uint8_t)0);
            g4_supervisor_DW.prev_r_in_mov = r_mov ? ((uint8_t)1) : ((uint8_t)0);
            g4_supervisor_DW.post_rot_rearm = 0U;
          } else {
            qY_tmp_1 = ((uint32_t)g4_supervisor_DW.prev_f_mm) -
              /*MW:operator MISRA2012:D4.1 CERT-C:INT30-C 'Justifying MISRA C rule violation'*/
              /*MW:OvSatOk*/ ((uint32_t)g4_supervisor_U.sonar_front_mm);
            qY = qY_tmp_1;
            if (qY_tmp_1 > ((uint32_t)g4_supervisor_DW.prev_f_mm)) {
              qY = 0U;
            }

            is_rotating_meas = ((front_ok && (g4_supervisor_U.sonar_front_mm <
              ((uint16_t)700))) && ((g4_supervisor_DW.prev_f_ok == ((uint8_t)0))
              || ((g4_supervisor_DW.prev_f_mm >= g4_supervisor_U.sonar_front_mm)
                  && (qY >= ((uint32_t)300U)))));
            qY_tmp = ((uint32_t)g4_supervisor_DW.prev_l_mm) -
              /*MW:operator MISRA2012:D4.1 CERT-C:INT30-C 'Justifying MISRA C rule violation'*/
              /*MW:OvSatOk*/ ((uint32_t)g4_supervisor_U.sonar_left_mm);
            qY = qY_tmp;
            if (qY_tmp > ((uint32_t)g4_supervisor_DW.prev_l_mm)) {
              qY = 0U;
            }

            sudden_l = ((left_ok && (g4_supervisor_U.sonar_left_mm < ((uint16_t)
              700))) && ((g4_supervisor_DW.prev_l_ok == ((uint8_t)0)) ||
                         ((g4_supervisor_DW.prev_l_mm >=
                           g4_supervisor_U.sonar_left_mm) && (qY >= ((uint32_t)
              300U)))));
            qY_tmp_0 = ((uint32_t)g4_supervisor_DW.prev_r_mm) -
              /*MW:operator MISRA2012:D4.1 CERT-C:INT30-C 'Justifying MISRA C rule violation'*/
              /*MW:OvSatOk*/ ((uint32_t)g4_supervisor_U.sonar_right_mm);
            qY = qY_tmp_0;
            if (qY_tmp_0 > ((uint32_t)g4_supervisor_DW.prev_r_mm)) {
              qY = 0U;
            }

            sudden_r = ((right_ok && (g4_supervisor_U.sonar_right_mm <
              ((uint16_t)700))) && ((g4_supervisor_DW.prev_r_ok == ((uint8_t)0))
              || ((g4_supervisor_DW.prev_r_mm >= g4_supervisor_U.sonar_right_mm)
                  && (qY >= ((uint32_t)300U)))));
            if ((is_rotating_meas || sudden_l) || sudden_r) {
              g4_supervisor_DW.turn_180_cnt = 0U;
              g4_supervisor_DW.mov_steer_cnt = 0U;
              g4_supervisor_DW.static_avoid_dir = 0;
              g4_supervisor_DW.static_avoid_min_cnt = 0U;
              g4_supervisor_DW.sudden_pending = 1U;
              if (is_rotating_meas) {
                g4_supervisor_DW.sudden_src_mask |= (uint8_t)1;
              }

              if (sudden_l) {
                g4_supervisor_DW.sudden_src_mask |= (uint8_t)2;
              }

              if (sudden_r) {
                g4_supervisor_DW.sudden_src_mask |= (uint8_t)4;
              }
            }

            if (g4_supervisor_DW.mov_steer_cnt == ((uint16_t)((uint8_t)0))) {
              if (g4_supervisor_DW.mov_first_id != ((uint8_t)0)) {
                mov_win_max_i = (int32_t)((uint32_t)(((uint32_t)
                  g4_supervisor_DW.mov_first_dist) / 20U));
                if (mov_win_max_i < ((int32_t)((int8_t)75))) {
                  mov_win_max = 75U;
                } else if (mov_win_max_i > ((int32_t)((int16_t)150))) {
                  mov_win_max = 150U;
                } else {
                  mov_win_max = (uint16_t)mov_win_max_i;
                }

                if (g4_supervisor_DW.mov_age < ((uint16_t)((uint8_t)200))) {
                  g4_supervisor_DW.mov_age = (uint16_t)((int32_t)(((int32_t)
                    g4_supervisor_DW.mov_age) + 1));
                }

                if (g4_supervisor_DW.mov_age > mov_win_max) {
                  g4_supervisor_DW.mov_first_id = 0U;
                  g4_supervisor_DW.mov_age = 0U;
                }
              } else {
                mov_win_max = 100U;
              }

              if (qY_tmp > ((uint32_t)g4_supervisor_DW.prev_l_mm)) {
                qY_tmp = 0U;
              }

              guard5 = false;
              if (l_mov && (((g4_supervisor_DW.prev_l_in_mov == ((uint8_t)0)) &&
                             ((g4_supervisor_DW.prev_l_ok == ((uint8_t)0)) ||
                              (g4_supervisor_DW.prev_l_mm > ((uint16_t)3000)))) ||
                            (((g4_supervisor_DW.prev_l_ok != ((uint8_t)0)) &&
                              (g4_supervisor_DW.prev_l_mm >=
                               g4_supervisor_U.sonar_left_mm)) && (qY_tmp >=
                     ((uint32_t)200U))))) {
                click_auto = 2U;
                cur_enter_dist = g4_supervisor_U.sonar_left_mm;
                guard5 = true;
              } else {
                if (qY_tmp_0 > ((uint32_t)g4_supervisor_DW.prev_r_mm)) {
                  qY_tmp_0 = 0U;
                }

                if (r_mov && (((g4_supervisor_DW.prev_r_in_mov == ((uint8_t)0)) &&
                               ((g4_supervisor_DW.prev_r_ok == ((uint8_t)0)) ||
                                (g4_supervisor_DW.prev_r_mm > ((uint16_t)3000))))
                              || (((g4_supervisor_DW.prev_r_ok != ((uint8_t)0)) &&
                                   (g4_supervisor_DW.prev_r_mm >=
                                    g4_supervisor_U.sonar_right_mm)) &&
                                  (qY_tmp_0 >= ((uint32_t)200U))))) {
                  click_auto = 3U;
                  cur_enter_dist = g4_supervisor_U.sonar_right_mm;
                  guard5 = true;
                } else {
                  if (qY_tmp_1 > ((uint32_t)g4_supervisor_DW.prev_f_mm)) {
                    qY_tmp_1 = 0U;
                  }

                  if (tof_ok && (((g4_supervisor_DW.prev_f_in_mov == ((uint8_t)0))
                                  && ((g4_supervisor_DW.prev_f_ok == ((uint8_t)0))
                                      || (g4_supervisor_DW.prev_f_mm >
                                          ((uint16_t)3000)))) ||
                                 (((g4_supervisor_DW.prev_f_ok != ((uint8_t)0)) &&
                                   (g4_supervisor_DW.prev_f_mm >=
                                    g4_supervisor_U.sonar_front_mm)) &&
                                  (qY_tmp_1 >= ((uint32_t)200U))))) {
                    click_auto = 1U;
                    cur_enter_dist = g4_supervisor_U.sonar_front_mm;
                    guard5 = true;
                  }
                }
              }

              if (guard5) {
                if (g4_supervisor_DW.mov_first_id == ((uint8_t)0)) {
                  g4_supervisor_DW.mov_first_id = click_auto;
                  g4_supervisor_DW.mov_first_dist = cur_enter_dist;
                  g4_supervisor_DW.mov_age = 0U;
                } else if (((click_auto != g4_supervisor_DW.mov_first_id) &&
                            (g4_supervisor_DW.mov_age >= ((uint16_t)((uint8_t)8))))
                           && (g4_supervisor_DW.mov_age <= mov_win_max)) {
                  switch (g4_supervisor_DW.mov_first_id) {
                   case 2U:
                    g4_supervisor_DW.mov_steer_dir = 1;
                    break;

                   case 3U:
                    g4_supervisor_DW.mov_steer_dir = -1;
                    break;

                   default:
                    if (click_auto == ((uint8_t)2)) {
                      g4_supervisor_DW.mov_steer_dir = -1;
                    } else {
                      g4_supervisor_DW.mov_steer_dir = 1;
                    }
                    break;
                  }

                  g4_supervisor_DW.mov_steer_cnt = 25U;
                  g4_supervisor_DW.mov_first_id = 0U;
                  g4_supervisor_DW.mov_age = 0U;
                } else {
                  /* no actions */
                }
              }
            }

            if (front_ok) {
              g4_supervisor_DW.prev_f_mm = g4_supervisor_U.sonar_front_mm;
              g4_supervisor_DW.prev_f_ok = 1U;
            } else {
              g4_supervisor_DW.prev_f_ok = 0U;
            }

            if (left_ok) {
              g4_supervisor_DW.prev_l_mm = g4_supervisor_U.sonar_left_mm;
              g4_supervisor_DW.prev_l_ok = 1U;
            } else {
              g4_supervisor_DW.prev_l_ok = 0U;
            }

            if (right_ok) {
              g4_supervisor_DW.prev_r_mm = g4_supervisor_U.sonar_right_mm;
              g4_supervisor_DW.prev_r_ok = 1U;
            } else {
              g4_supervisor_DW.prev_r_ok = 0U;
            }

            g4_supervisor_DW.prev_f_in_mov = tof_ok ? ((uint8_t)1) : ((uint8_t)0);
            g4_supervisor_DW.prev_l_in_mov = l_mov ? ((uint8_t)1) : ((uint8_t)0);
            g4_supervisor_DW.prev_r_in_mov = r_mov ? ((uint8_t)1) : ((uint8_t)0);
          }

          if (((((((((g4_supervisor_DW.drv_mode == ((uint8_t)0)) &&
                     (g4_supervisor_U.joy_health == ((uint8_t)1))) && (click_180
                     == ((uint8_t)1))) && (g4_supervisor_DW.prev_click_180 ==
                    ((uint8_t)0))) && (g4_supervisor_DW.turn_180_cnt ==
                   ((uint16_t)((uint8_t)0)))) && is_stopped) &&
                (g4_supervisor_DW.avoid_dir == ((int8_t)0))) &&
               (g4_supervisor_DW.sudden_pending == ((uint8_t)0))) &&
              (g4_supervisor_DW.static_avoid_dir == ((int8_t)0))) {
            g4_supervisor_DW.turn_180_cnt = 80U;
          }

          if (g4_supervisor_DW.sudden_pending != ((uint8_t)0)) {
            tof_ok = (left_ok && (g4_supervisor_U.sonar_left_mm > ((uint16_t)
                        1000)));
            l_mov = (right_ok && (g4_supervisor_U.sonar_right_mm > ((uint16_t)
                       1000)));
            r_mov = !tof_ok;
            is_rotating_meas = !l_mov;
            if (((((v_sum_cur <= ((int32_t)((int8_t)30))) &&
                   (g4_supervisor_DW.avoid_dir == ((int8_t)0))) && r_mov) &&
                 is_rotating_meas) && ((((((((uint32_t)
                       g4_supervisor_DW.sudden_src_mask) & ((uint32_t)1U)) ==
                     ((uint32_t)0U)) || (!front_ok)) ||
                   (g4_supervisor_U.sonar_front_mm >= ((uint16_t)700))) &&
                  ((((((uint32_t)g4_supervisor_DW.sudden_src_mask) & ((uint32_t)
                       2U)) == ((uint32_t)0U)) || (!left_ok)) ||
                   (g4_supervisor_U.sonar_left_mm >= ((uint16_t)700)))) &&
                 ((((((uint32_t)g4_supervisor_DW.sudden_src_mask) & ((uint32_t)
                      4U)) == ((uint32_t)0U)) || (!right_ok)) ||
                  (g4_supervisor_U.sonar_right_mm >= ((uint16_t)700))))) {
              g4_supervisor_DW.sudden_pending = 0U;
              g4_supervisor_DW.sudden_src_mask = 0U;
            } else if (((((g4_supervisor_DW.avoid_dir == ((int8_t)0)) && r_mov) &&
                         is_rotating_meas) && (g4_supervisor_DW.drv_mode ==
                         ((uint8_t)0))) && (((abs_vr < ((int32_t)((int8_t)0))) &&
              (v_sum_cur <= ((int32_t)((int8_t)30)))) || (((abs_vr == ((int32_t)
                ((int8_t)0))) && (w_ref != ((int32_t)((int8_t)0)))) &&
                         (v_sum_cur <= ((int32_t)((int8_t)60)))))) {
              g4_supervisor_DW.enc_int_acc = 0;
            } else if ((!is_stopped) && (g4_supervisor_DW.avoid_dir == ((int8_t)
                         0))) {
              /* Outport: '<Root>/brake_mode' */
              g4_supervisor_Y.brake_mode = 2U;
              g4_supervisor_DW.enc_int_acc = 0;
              run_normal_path = false;
            } else {
              if (g4_supervisor_DW.avoid_dir == ((int8_t)0)) {
                if (tof_ok && (is_rotating_meas ||
                               (g4_supervisor_U.sonar_left_mm >
                                g4_supervisor_U.sonar_right_mm))) {
                  g4_supervisor_DW.avoid_dir = 1;
                  g4_supervisor_DW.avoid_min_cnt = 33U;
                } else if (l_mov) {
                  g4_supervisor_DW.avoid_dir = -1;
                  g4_supervisor_DW.avoid_min_cnt = 33U;
                } else {
                  /* Outport: '<Root>/brake_mode' */
                  g4_supervisor_Y.brake_mode = 2U;
                  g4_supervisor_DW.enc_int_acc = 0;
                  run_normal_path = false;
                }
              }

              if (run_normal_path && (g4_supervisor_DW.avoid_dir != ((int8_t)0)))
              {
                if (((g4_supervisor_DW.avoid_min_cnt == ((uint16_t)((uint8_t)0)))
                     && front_ok) && (g4_supervisor_U.sonar_front_mm >
                                      ((uint16_t)1000))) {
                  g4_supervisor_DW.avoid_dir = 0;
                  g4_supervisor_DW.sudden_pending = 0U;
                  g4_supervisor_DW.sudden_src_mask = 0U;
                  g4_supervisor_DW.post_rot_rearm = 1U;
                } else {
                  if (g4_supervisor_DW.avoid_min_cnt > ((uint16_t)((uint8_t)0)))
                  {
                    qY = ((uint32_t)g4_supervisor_DW.avoid_min_cnt) -
                      /*MW:operator MISRA2012:D4.1 CERT-C:INT30-C 'Justifying MISRA C rule violation'*/
                      /*MW:OvSatOk*/ 1U;
                    if ((((uint32_t)g4_supervisor_DW.avoid_min_cnt) - 1U) >
                        ((uint32_t)g4_supervisor_DW.avoid_min_cnt)) {
                      qY = 0U;
                    }

                    g4_supervisor_DW.avoid_min_cnt = (uint16_t)qY;
                  }

                  mov_win_max_i = ((int32_t)g4_supervisor_DW.avoid_dir) * 1200;
                  if (mov_win_max_i > ((int32_t)((int16_t)32767))) {
                    mov_win_max_i = 32767;
                  } else if (mov_win_max_i < ((int32_t)((int16_t)-32768))) {
                    mov_win_max_i = -32768;
                  } else {
                    /* no actions */
                  }

                  g4_supervisor_Y.w_cmd_mrads = (int16_t)mov_win_max_i;

                  /* Outport: '<Root>/brake_mode' */
                  g4_supervisor_Y.brake_mode = 0U;
                  g4_supervisor_DW.enc_int_acc = 0;
                  g4_supervisor_DW.post_rot_rearm = 1U;
                  run_normal_path = false;
                }
              }
            }
          }

          if (run_normal_path) {
            if ((g4_supervisor_DW.mov_steer_cnt > ((uint16_t)((uint8_t)0))) &&
                (((front_ok && (g4_supervisor_U.sonar_front_mm <= ((uint16_t)750)))
                  || (left_ok && (g4_supervisor_U.sonar_left_mm <= ((uint16_t)
                     750)))) || (right_ok && (g4_supervisor_U.sonar_right_mm <=
                   ((uint16_t)750))))) {
              g4_supervisor_Y.w_cmd_mrads = 0;

              /* Outport: '<Root>/brake_mode' */
              g4_supervisor_Y.brake_mode = 2U;
              g4_supervisor_DW.enc_int_acc = 0;
              g4_supervisor_DW.mov_steer_cnt = 0U;
              run_normal_path = false;
            } else if ((front_ok && (g4_supervisor_U.sonar_front_mm <=
                         ((uint16_t)750))) && ((v_sum_cur > ((int32_t)((int8_t)
                60))) || ((v_sum_cur > ((int32_t)((int8_t)30))) && ((abs_vr !=
                ((int32_t)((int8_t)0))) || (w_ref == ((int32_t)((int8_t)0)))))))
            {
              g4_supervisor_Y.w_cmd_mrads = 0;

              /* Outport: '<Root>/brake_mode' */
              g4_supervisor_Y.brake_mode = 2U;
              g4_supervisor_DW.enc_int_acc = 0;
              g4_supervisor_DW.turn_180_cnt = 0U;
              g4_supervisor_DW.static_avoid_dir = 0;
              g4_supervisor_DW.static_avoid_min_cnt = 0U;
              run_normal_path = false;
            } else {
              if (((g4_supervisor_DW.drv_mode == ((uint8_t)0)) &&
                   (g4_supervisor_DW.static_avoid_dir != ((int8_t)0))) &&
                  (abs_vr <= ((int32_t)((int8_t)0)))) {
                g4_supervisor_DW.static_avoid_dir = 0;
                g4_supervisor_DW.static_avoid_min_cnt = 0U;
                g4_supervisor_DW.post_rot_rearm = 1U;
              }

              r_mov = ((front_ok && (g4_supervisor_U.sonar_front_mm <=
                         ((uint16_t)1000))) ||
                       (g4_supervisor_DW.static_avoid_dir != ((int8_t)0)));
              if (((g4_supervisor_DW.drv_mode == ((uint8_t)1)) && r_mov) ||
                  (((g4_supervisor_DW.drv_mode == ((uint8_t)0)) && (abs_vr >
                     ((int32_t)((int8_t)0)))) && r_mov)) {
                g4_supervisor_DW.mov_steer_cnt = 0U;
                g4_supervisor_DW.mov_first_id = 0U;
                g4_supervisor_DW.mov_age = 0U;
                if ((!is_stopped) && (g4_supervisor_DW.static_avoid_dir ==
                                      ((int8_t)0))) {
                  g4_supervisor_Y.w_cmd_mrads = 0;
                  if (front_ok && (g4_supervisor_U.sonar_front_mm <= ((uint16_t)
                        750))) {
                    /* Outport: '<Root>/brake_mode' */
                    g4_supervisor_Y.brake_mode = 2U;
                  } else {
                    /* Outport: '<Root>/brake_mode' */
                    g4_supervisor_Y.brake_mode = 1U;
                  }

                  g4_supervisor_DW.enc_int_acc = 0;
                  run_normal_path = false;
                } else {
                  if (g4_supervisor_DW.static_avoid_dir == ((int8_t)0)) {
                    is_stopped = (right_ok && (g4_supervisor_U.sonar_right_mm >
                      ((uint16_t)1000)));
                    if ((left_ok && (g4_supervisor_U.sonar_left_mm > ((uint16_t)
                           1000))) && ((!is_stopped) ||
                                       (g4_supervisor_U.sonar_left_mm >
                                        g4_supervisor_U.sonar_right_mm))) {
                      g4_supervisor_DW.static_avoid_dir = 1;
                      g4_supervisor_DW.static_avoid_min_cnt = 33U;
                    } else if (is_stopped) {
                      g4_supervisor_DW.static_avoid_dir = -1;
                      g4_supervisor_DW.static_avoid_min_cnt = 33U;
                    } else {
                      g4_supervisor_Y.w_cmd_mrads = 0;
                      if (front_ok && (g4_supervisor_U.sonar_front_mm <=
                                       ((uint16_t)750))) {
                        /* Outport: '<Root>/brake_mode' */
                        g4_supervisor_Y.brake_mode = 2U;
                      } else {
                        /* Outport: '<Root>/brake_mode' */
                        g4_supervisor_Y.brake_mode = 1U;
                      }

                      g4_supervisor_DW.enc_int_acc = 0;
                      run_normal_path = false;
                    }
                  }

                  if (run_normal_path && (g4_supervisor_DW.static_avoid_dir !=
                                          ((int8_t)0))) {
                    if (((g4_supervisor_DW.static_avoid_min_cnt == ((uint16_t)
                           ((uint8_t)0))) && front_ok) &&
                        (g4_supervisor_U.sonar_front_mm > ((uint16_t)1000))) {
                      g4_supervisor_DW.static_avoid_dir = 0;
                      g4_supervisor_DW.post_rot_rearm = 1U;
                    } else {
                      if (g4_supervisor_DW.static_avoid_min_cnt > ((uint16_t)
                           ((uint8_t)0))) {
                        qY = ((uint32_t)g4_supervisor_DW.static_avoid_min_cnt) -
                          /*MW:operator MISRA2012:D4.1 CERT-C:INT30-C 'Justifying MISRA C rule violation'*/
                          /*MW:OvSatOk*/ 1U;
                        if ((((uint32_t)g4_supervisor_DW.static_avoid_min_cnt) -
                             1U) > ((uint32_t)
                                    g4_supervisor_DW.static_avoid_min_cnt)) {
                          qY = 0U;
                        }

                        g4_supervisor_DW.static_avoid_min_cnt = (uint16_t)qY;
                      }

                      mov_win_max_i = ((int32_t)
                                       g4_supervisor_DW.static_avoid_dir) * 1200;
                      if (mov_win_max_i > ((int32_t)((int16_t)32767))) {
                        mov_win_max_i = 32767;
                      } else if (mov_win_max_i < ((int32_t)((int16_t)-32768))) {
                        mov_win_max_i = -32768;
                      } else {
                        /* no actions */
                      }

                      g4_supervisor_Y.w_cmd_mrads = (int16_t)mov_win_max_i;

                      /* Outport: '<Root>/brake_mode' */
                      g4_supervisor_Y.brake_mode = 0U;
                      g4_supervisor_DW.enc_int_acc = 0;
                      g4_supervisor_DW.post_rot_rearm = 1U;
                      run_normal_path = false;
                    }
                  }
                }
              }
            }
          }

          if (run_normal_path && (g4_supervisor_DW.drv_mode == ((uint8_t)0))) {
            if (((w_ref > ((int32_t)((int8_t)0))) && left_ok) &&
                (g4_supervisor_U.sonar_left_mm < ((uint16_t)500))) {
              w_ref = 0;
            } else if (((w_ref < ((int32_t)((int8_t)0))) && right_ok) &&
                       (g4_supervisor_U.sonar_right_mm < ((uint16_t)500))) {
              w_ref = 0;
            } else {
              /* no actions */
            }
          }

          if (run_normal_path && (g4_supervisor_DW.turn_180_cnt > ((uint16_t)
                ((uint8_t)0)))) {
            qY = ((uint32_t)g4_supervisor_DW.turn_180_cnt) -
              /*MW:operator MISRA2012:D4.1 CERT-C:INT30-C 'Justifying MISRA C rule violation'*/
              /*MW:OvSatOk*/ 1U;
            if ((((uint32_t)g4_supervisor_DW.turn_180_cnt) - 1U) > ((uint32_t)
                 g4_supervisor_DW.turn_180_cnt)) {
              qY = 0U;
            }

            g4_supervisor_DW.turn_180_cnt = (uint16_t)qY;
            g4_supervisor_Y.w_cmd_mrads = 2000;

            /* Outport: '<Root>/brake_mode' */
            g4_supervisor_Y.brake_mode = 0U;
            g4_supervisor_DW.enc_int_acc = 0;
            g4_supervisor_DW.post_rot_rearm = 1U;
            run_normal_path = false;
            run_consensus = false;
          }

          if (run_normal_path && (g4_supervisor_DW.mov_steer_cnt > ((uint16_t)
                ((uint8_t)0)))) {
            qY = ((uint32_t)g4_supervisor_DW.mov_steer_cnt) -
              /*MW:operator MISRA2012:D4.1 CERT-C:INT30-C 'Justifying MISRA C rule violation'*/
              /*MW:OvSatOk*/ 1U;
            if ((((uint32_t)g4_supervisor_DW.mov_steer_cnt) - 1U) > ((uint32_t)
                 g4_supervisor_DW.mov_steer_cnt)) {
              qY = 0U;
            }

            g4_supervisor_DW.mov_steer_cnt = (uint16_t)qY;
            w_ref = ((int32_t)g4_supervisor_DW.mov_steer_dir) * 800;
          }
        }
      }

      if (guard3) {
        if ((g4_supervisor_DW.avoid_min_cnt == ((uint16_t)((uint8_t)0))) &&
            ((front_ok && (g4_supervisor_U.sonar_front_mm > ((uint16_t)1000))) ||
             (l_mov && (g4_supervisor_U.tof_min_mm > ((uint16_t)1000))))) {
          g4_supervisor_DW.avoid_dir = 0;
          g4_supervisor_DW.sudden_pending = 0U;
        } else {
          if (g4_supervisor_DW.avoid_min_cnt > ((uint16_t)((uint8_t)0))) {
            qY = ((uint32_t)g4_supervisor_DW.avoid_min_cnt) -
              /*MW:operator MISRA2012:D4.1 CERT-C:INT30-C 'Justifying MISRA C rule violation'*/
              /*MW:OvSatOk*/ 1U;
            if ((((uint32_t)g4_supervisor_DW.avoid_min_cnt) - 1U) > ((uint32_t)
                 g4_supervisor_DW.avoid_min_cnt)) {
              qY = 0U;
            }

            g4_supervisor_DW.avoid_min_cnt = (uint16_t)qY;
          }

          mov_win_max_i = ((int32_t)g4_supervisor_DW.avoid_dir) * 1200;
          if (mov_win_max_i > ((int32_t)((int16_t)32767))) {
            mov_win_max_i = 32767;
          } else if (mov_win_max_i < ((int32_t)((int16_t)-32768))) {
            mov_win_max_i = -32768;
          } else {
            /* no actions */
          }

          g4_supervisor_Y.w_cmd_mrads = (int16_t)mov_win_max_i;

          /* Outport: '<Root>/brake_mode' */
          g4_supervisor_Y.brake_mode = 0U;
          g4_supervisor_DW.enc_int_acc = 0;
          run_normal_path = false;
        }
      }

      if (guard2) {
        if (g4_supervisor_DW.static_avoid_min_cnt > ((uint16_t)((uint8_t)0))) {
          qY = ((uint32_t)g4_supervisor_DW.static_avoid_min_cnt) -
            /*MW:operator MISRA2012:D4.1 CERT-C:INT30-C 'Justifying MISRA C rule violation'*/
            /*MW:OvSatOk*/ 1U;
          if ((((uint32_t)g4_supervisor_DW.static_avoid_min_cnt) - 1U) >
              ((uint32_t)g4_supervisor_DW.static_avoid_min_cnt)) {
            qY = 0U;
          }

          g4_supervisor_DW.static_avoid_min_cnt = (uint16_t)qY;
        }

        mov_win_max_i = ((int32_t)g4_supervisor_DW.static_avoid_dir) * 1200;
        if (mov_win_max_i > ((int32_t)((int16_t)32767))) {
          mov_win_max_i = 32767;
        } else if (mov_win_max_i < ((int32_t)((int16_t)-32768))) {
          mov_win_max_i = -32768;
        } else {
          /* no actions */
        }

        g4_supervisor_Y.w_cmd_mrads = (int16_t)mov_win_max_i;

        /* Outport: '<Root>/brake_mode' */
        g4_supervisor_Y.brake_mode = 0U;
        g4_supervisor_DW.enc_int_acc = 0;
        g4_supervisor_DW.post_rot_rearm = 1U;
        run_normal_path = false;
      }

      if (guard1) {
        if (g4_supervisor_DW.avoid_min_cnt > ((uint16_t)((uint8_t)0))) {
          qY = ((uint32_t)g4_supervisor_DW.avoid_min_cnt) -
            /*MW:operator MISRA2012:D4.1 CERT-C:INT30-C 'Justifying MISRA C rule violation'*/
            /*MW:OvSatOk*/ 1U;
          if ((((uint32_t)g4_supervisor_DW.avoid_min_cnt) - 1U) > ((uint32_t)
               g4_supervisor_DW.avoid_min_cnt)) {
            qY = 0U;
          }

          g4_supervisor_DW.avoid_min_cnt = (uint16_t)qY;
        }

        mov_win_max_i = ((int32_t)g4_supervisor_DW.avoid_dir) * 1200;
        if (mov_win_max_i > ((int32_t)((int16_t)32767))) {
          mov_win_max_i = 32767;
        } else if (mov_win_max_i < ((int32_t)((int16_t)-32768))) {
          mov_win_max_i = -32768;
        } else {
          /* no actions */
        }

        g4_supervisor_Y.w_cmd_mrads = (int16_t)mov_win_max_i;

        /* Outport: '<Root>/brake_mode' */
        g4_supervisor_Y.brake_mode = 0U;
        g4_supervisor_DW.enc_int_acc = 0;
        g4_supervisor_DW.post_rot_rearm = 1U;
        run_normal_path = false;
      }
    }

    if (run_normal_path) {
      v_sum_cur = 0;
      if (((((uint32_t)g4_supervisor_U.sensor_fault_mask) & ((uint32_t)96U)) ==
           ((uint32_t)0U)) && (abs_vr > ((int32_t)((int8_t)20)))) {
        w_err = w_ref - ((w_err * 1000) / 135);
        if ((w_err > ((int32_t)((int8_t)40))) || (w_err < ((int32_t)((int8_t)-40))))
        {
          v_sum_cur = w_err / 32;
          if ((g4_supervisor_DW.enc_int_acc < ((int32_t)((int8_t)0))) &&
              (v_sum_cur < (INT32_MIN - g4_supervisor_DW.enc_int_acc))) {
            g4_supervisor_DW.enc_int_acc = INT32_MIN;
          } else if ((g4_supervisor_DW.enc_int_acc > ((int32_t)((int8_t)0))) &&
                     (v_sum_cur > (INT32_MAX - g4_supervisor_DW.enc_int_acc))) {
            g4_supervisor_DW.enc_int_acc = INT32_MAX;
          } else {
            g4_supervisor_DW.enc_int_acc += v_sum_cur;
          }

          if (g4_supervisor_DW.enc_int_acc > ((int32_t)((int16_t)400))) {
            g4_supervisor_DW.enc_int_acc = 400;
          } else if (g4_supervisor_DW.enc_int_acc < ((int32_t)((int16_t)-400)))
          {
            g4_supervisor_DW.enc_int_acc = -400;
          } else {
            /* no actions */
          }

          w_err /= 4;
          if ((w_err < ((int32_t)((int8_t)0))) && (g4_supervisor_DW.enc_int_acc <
               (INT32_MIN - w_err))) {
            v_sum_cur = INT32_MIN;
          } else if ((w_err > ((int32_t)((int8_t)0))) &&
                     (g4_supervisor_DW.enc_int_acc > (INT32_MAX - w_err))) {
            v_sum_cur = INT32_MAX;
          } else {
            v_sum_cur = w_err + g4_supervisor_DW.enc_int_acc;
          }

          if (v_sum_cur > ((int32_t)((int16_t)400))) {
            v_sum_cur = 400;
          } else if (v_sum_cur < ((int32_t)((int16_t)-400))) {
            v_sum_cur = -400;
          } else {
            /* no actions */
          }
        } else {
          v_sum_cur = g4_supervisor_DW.enc_int_acc;
        }
      } else {
        g4_supervisor_DW.enc_int_acc = 0;
      }

      if ((w_ref < ((int32_t)((int8_t)0))) && (v_sum_cur < (INT32_MIN - w_ref)))
      {
        w_ref = INT32_MIN;
      } else if ((w_ref > ((int32_t)((int8_t)0))) && (v_sum_cur > (INT32_MAX -
                   w_ref))) {
        w_ref = INT32_MAX;
      } else {
        w_ref += v_sum_cur;
      }

      if (w_ref > ((int32_t)((int16_t)2000))) {
        w_ref = 2000;
      } else if (w_ref < ((int32_t)((int16_t)-2000))) {
        w_ref = -2000;
      } else {
        /* no actions */
      }

      if (abs_vr > abs_vl) {
        abs_vr = abs_vl;
      } else if (abs_vr < ((int32_t)((int8_t)-100))) {
        abs_vr = -100;
      } else {
        /* no actions */
      }

      g4_supervisor_Y.v_cmd_mms = (int16_t)abs_vr;
      g4_supervisor_Y.w_cmd_mrads = (int16_t)w_ref;
    }

    if (((run_consensus && ((g4_supervisor_Y.fsm_state == ((uint8_t)1)) ||
                            (g4_supervisor_Y.fsm_state == ((uint8_t)2)))) &&
         (g4_supervisor_U.h7_alive != ((uint8_t)0))) &&
        (g4_supervisor_DW.h7_iso_latch == ((uint8_t)0))) {
      abs_vl = ((int32_t)g4_supervisor_Y.v_cmd_mms) - ((int32_t)
        g4_supervisor_U.h7_cmd_v_mms);
      if (abs_vl < ((int32_t)((int8_t)0))) {
        abs_vl = -abs_vl;
      }

      abs_vr = ((int32_t)g4_supervisor_Y.w_cmd_mrads) - ((int32_t)
        g4_supervisor_U.h7_cmd_w_mrads);
      if (abs_vr < ((int32_t)((int8_t)0))) {
        abs_vr = -abs_vr;
      }

      if (((abs_vl > ((int32_t)((int8_t)30))) || (abs_vr > ((int32_t)((int16_t)
              250)))) || (g4_supervisor_U.h7_mode != g4_supervisor_Y.fsm_state))
      {
        if (g4_supervisor_DW.dis_cnt < ((uint8_t)255)) {
          g4_supervisor_DW.dis_cnt = (uint8_t)((int32_t)(((int32_t)
            g4_supervisor_DW.dis_cnt) + 1));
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
  /* SystemInitialize for MATLAB Function: '<Root>/g4_motion_controller' */
  g4_supervisor_DW.post_rot_rearm = 1U;
  g4_supervisor_DW.mov_first_dist = 2000U;
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
