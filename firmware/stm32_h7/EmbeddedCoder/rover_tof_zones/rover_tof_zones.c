/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: rover_tof_zones.c
 *
 * Code generated for Simulink model 'rover_tof_zones'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Mon Dec 14 09:30:17 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "rover_tof_zones.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

/* Model step function */
void rover_tof_zones_step(RT_MODEL_rover_tof_zones_T *const rover_tof_zones_M,
  uint16_t rover_tof_zones_U_z_mm[64], uint32_t rover_tof_zones_U_valid_mask_lo,
  uint32_t rover_tof_zones_U_valid_mask_hi, uint16_t
  *rover_tof_zones_Y_tof_front_mm, uint16_t *rover_tof_zones_Y_tof_left_mm,
  uint16_t *rover_tof_zones_Y_tof_right_mm, uint16_t
  *rover_tof_zones_Y_tof_cliff_max_mm, uint8_t *rover_tof_zones_Y_tof_flags,
  uint8_t *rover_tof_zones_Y_tof_action, uint8_t
  *rover_tof_zones_Y_tof_brake_mode)
{
  uint32_t tmp;
  uint32_t tmp_0;
  uint16_t cliff_max2;
  uint16_t d_clamped;
  uint16_t front_min2;
  uint16_t left_min2;
  uint16_t right_min2;
  uint16_t z_mm;
  uint8_t cliff_val_cnt;
  uint8_t cliff_votes;
  uint8_t col;
  uint8_t front_cnt;
  uint8_t idx0;
  uint8_t left_cnt;
  uint8_t right_cnt;
  uint8_t row;
  uint8_t total_valid;
  bool obs_left;
  bool obs_right;
  bool sensor_fault;
  bool stop_front;
  bool stop_front_tmp;

  /* MATLAB Function: '<Root>/tof_3zones_processor' incorporates:
   *  Inport: '<Root>/valid_mask_hi'
   *  Inport: '<Root>/valid_mask_lo'
   *  Inport: '<Root>/z_mm'
   */
  *rover_tof_zones_Y_tof_front_mm = 4000U;
  front_min2 = 4000U;
  front_cnt = 0U;
  *rover_tof_zones_Y_tof_left_mm = 4000U;
  left_min2 = 4000U;
  left_cnt = 0U;
  *rover_tof_zones_Y_tof_right_mm = 4000U;
  right_min2 = 4000U;
  right_cnt = 0U;
  cliff_votes = 0U;
  *rover_tof_zones_Y_tof_cliff_max_mm = 0U;
  cliff_max2 = 0U;
  cliff_val_cnt = 0U;
  total_valid = 0U;
  for (row = 0; row < 8; row++) {
    for (col = 0; col < 8; col++) {
      idx0 = (uint8_t)((row << 3) + col);
      if (-idx0 >= 0) {
        tmp = rover_tof_zones_U_valid_mask_lo;
      } else {
        tmp = rover_tof_zones_U_valid_mask_lo >> idx0;
      }

      if (32 - idx0 >= 0) {
        tmp_0 = rover_tof_zones_U_valid_mask_hi;
      } else {
        tmp_0 = rover_tof_zones_U_valid_mask_hi >> (idx0 - 32);
      }

      if (idx0 < 32) {
        tmp &= 1U;
      } else {
        tmp = tmp_0 & 1U;
      }

      if (tmp != 0U) {
        z_mm = rover_tof_zones_U_z_mm[idx0];
        sensor_fault = ((z_mm != 65535) && (z_mm >= 10));
      } else {
        sensor_fault = false;
      }

      d_clamped = 4000U;
      if (sensor_fault) {
        tmp = total_valid + 1U;
        if (total_valid + 1U > 255U) {
          tmp = 255U;
        }

        total_valid = (uint8_t)tmp;
        z_mm = rover_tof_zones_U_z_mm[idx0];
        if (z_mm < 4000) {
          d_clamped = z_mm;
        }
      }

      if (row <= 5) {
        if (sensor_fault) {
          if (col <= 1) {
            tmp = left_cnt + 1U;
            if (left_cnt + 1U > 255U) {
              tmp = 255U;
            }

            left_cnt = (uint8_t)tmp;
            if (d_clamped < *rover_tof_zones_Y_tof_left_mm) {
              left_min2 = *rover_tof_zones_Y_tof_left_mm;
              *rover_tof_zones_Y_tof_left_mm = d_clamped;
            } else if (d_clamped < left_min2) {
              left_min2 = d_clamped;
            }
          } else if (col <= 5) {
            tmp = front_cnt + 1U;
            if (front_cnt + 1U > 255U) {
              tmp = 255U;
            }

            front_cnt = (uint8_t)tmp;
            if (d_clamped < *rover_tof_zones_Y_tof_front_mm) {
              front_min2 = *rover_tof_zones_Y_tof_front_mm;
              *rover_tof_zones_Y_tof_front_mm = d_clamped;
            } else if (d_clamped < front_min2) {
              front_min2 = d_clamped;
            }
          } else {
            tmp = right_cnt + 1U;
            if (right_cnt + 1U > 255U) {
              tmp = 255U;
            }

            right_cnt = (uint8_t)tmp;
            if (d_clamped < *rover_tof_zones_Y_tof_right_mm) {
              right_min2 = *rover_tof_zones_Y_tof_right_mm;
              *rover_tof_zones_Y_tof_right_mm = d_clamped;
            } else if (d_clamped < right_min2) {
              right_min2 = d_clamped;
            }
          }
        }
      } else if ((col >= 2) && (col <= 5)) {
        if ((!sensor_fault) || (d_clamped > 250)) {
          tmp = cliff_votes + 1U;
          if (cliff_votes + 1U > 255U) {
            tmp = 255U;
          }

          cliff_votes = (uint8_t)tmp;
        }

        if (sensor_fault) {
          tmp = cliff_val_cnt + 1U;
          if (cliff_val_cnt + 1U > 255U) {
            tmp = 255U;
          }

          cliff_val_cnt = (uint8_t)tmp;
          if (d_clamped > *rover_tof_zones_Y_tof_cliff_max_mm) {
            cliff_max2 = *rover_tof_zones_Y_tof_cliff_max_mm;
            *rover_tof_zones_Y_tof_cliff_max_mm = d_clamped;
          } else if (d_clamped > cliff_max2) {
            cliff_max2 = d_clamped;
          }
        }
      }
    }
  }

  if (front_cnt >= 2) {
    *rover_tof_zones_Y_tof_front_mm = front_min2;
  } else if (front_cnt != 1) {
    *rover_tof_zones_Y_tof_front_mm = 4000U;
  }

  if (left_cnt >= 2) {
    *rover_tof_zones_Y_tof_left_mm = left_min2;
  } else if (left_cnt != 1) {
    *rover_tof_zones_Y_tof_left_mm = 4000U;
  }

  if (right_cnt >= 2) {
    *rover_tof_zones_Y_tof_right_mm = right_min2;
  } else if (right_cnt != 1) {
    *rover_tof_zones_Y_tof_right_mm = 4000U;
  }

  sensor_fault = (total_valid < 4);
  stop_front_tmp = !sensor_fault;
  stop_front = (stop_front_tmp && (*rover_tof_zones_Y_tof_front_mm <= 150));
  obs_left = (stop_front_tmp && (*rover_tof_zones_Y_tof_left_mm <= 150));
  obs_right = (stop_front_tmp && (*rover_tof_zones_Y_tof_right_mm <= 150));
  stop_front_tmp = (stop_front_tmp && (cliff_votes >= 4));
  *rover_tof_zones_Y_tof_flags = 0U;
  if (stop_front) {
    *rover_tof_zones_Y_tof_flags = 1U;
  }

  if (obs_left) {
    *rover_tof_zones_Y_tof_flags = (uint8_t)(*rover_tof_zones_Y_tof_flags | 2);
  }

  if (obs_right) {
    *rover_tof_zones_Y_tof_flags = (uint8_t)(*rover_tof_zones_Y_tof_flags | 4);
  }

  if (stop_front_tmp) {
    *rover_tof_zones_Y_tof_flags = (uint8_t)(*rover_tof_zones_Y_tof_flags | 8);
  }

  if (sensor_fault) {
    *rover_tof_zones_Y_tof_flags = (uint8_t)(*rover_tof_zones_Y_tof_flags | 16);
  }

  if (sensor_fault || stop_front_tmp) {
    /* Outport: '<Root>/tof_action' */
    *rover_tof_zones_Y_tof_action = 3U;

    /* Outport: '<Root>/tof_brake_mode' */
    *rover_tof_zones_Y_tof_brake_mode = 2U;
  } else if (stop_front) {
    /* Outport: '<Root>/tof_brake_mode' */
    *rover_tof_zones_Y_tof_brake_mode = 2U;
    if (obs_left && obs_right) {
      /* Outport: '<Root>/tof_action' */
      *rover_tof_zones_Y_tof_action = 3U;
    } else if ((!obs_left) && (obs_right || (*rover_tof_zones_Y_tof_left_mm >=
                 *rover_tof_zones_Y_tof_right_mm))) {
      /* Outport: '<Root>/tof_action' */
      *rover_tof_zones_Y_tof_action = 1U;
    } else {
      /* Outport: '<Root>/tof_action' */
      *rover_tof_zones_Y_tof_action = 2U;
    }
  } else {
    /* Outport: '<Root>/tof_action' */
    *rover_tof_zones_Y_tof_action = 0U;

    /* Outport: '<Root>/tof_brake_mode' */
    *rover_tof_zones_Y_tof_brake_mode = 0U;
  }

  if (cliff_val_cnt >= 2) {
    /* Outport: '<Root>/tof_cliff_max_mm' */
    *rover_tof_zones_Y_tof_cliff_max_mm = cliff_max2;
  } else if (cliff_val_cnt != 1) {
    /* Outport: '<Root>/tof_cliff_max_mm' */
    *rover_tof_zones_Y_tof_cliff_max_mm = 4000U;
  }

  /* End of MATLAB Function: '<Root>/tof_3zones_processor' */
  UNUSED_PARAMETER(rover_tof_zones_M);
}

/* Model initialize function */
void rover_tof_zones_initialize(RT_MODEL_rover_tof_zones_T *const
  rover_tof_zones_M, uint16_t rover_tof_zones_U_z_mm[64], uint32_t
  *rover_tof_zones_U_valid_mask_lo, uint32_t *rover_tof_zones_U_valid_mask_hi,
  uint16_t *rover_tof_zones_Y_tof_front_mm, uint16_t
  *rover_tof_zones_Y_tof_left_mm, uint16_t *rover_tof_zones_Y_tof_right_mm,
  uint16_t *rover_tof_zones_Y_tof_cliff_max_mm, uint8_t
  *rover_tof_zones_Y_tof_flags, uint8_t *rover_tof_zones_Y_tof_action, uint8_t
  *rover_tof_zones_Y_tof_brake_mode)
{
  /* Registration code */

  /* initialize error status */
  rtmSetErrorStatus(rover_tof_zones_M, (NULL));

  /* external inputs */
  (void)memset(&rover_tof_zones_U_z_mm[0], 0, sizeof(uint16_t) << 6U);
  *rover_tof_zones_U_valid_mask_lo = 0U;
  *rover_tof_zones_U_valid_mask_hi = 0U;

  /* external outputs */
  *rover_tof_zones_Y_tof_front_mm = 0U;
  *rover_tof_zones_Y_tof_left_mm = 0U;
  *rover_tof_zones_Y_tof_right_mm = 0U;
  *rover_tof_zones_Y_tof_cliff_max_mm = 0U;
  *rover_tof_zones_Y_tof_flags = 0U;
  *rover_tof_zones_Y_tof_action = 0U;
  *rover_tof_zones_Y_tof_brake_mode = 0U;
  UNUSED_PARAMETER(rover_tof_zones_M);
}

/* Model terminate function */
void rover_tof_zones_terminate(RT_MODEL_rover_tof_zones_T *const
  rover_tof_zones_M)
{
  /* (no terminate code required) */
  UNUSED_PARAMETER(rover_tof_zones_M);
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
