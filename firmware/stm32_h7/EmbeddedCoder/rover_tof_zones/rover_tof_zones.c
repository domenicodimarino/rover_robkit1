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
 * C/C++ source code generated on : Fri Dec 18 14:14:37 2026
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
  DW_rover_tof_zones_T *rover_tof_zones_DW = rover_tof_zones_M->dwork;
  uint32_t tmp;
  uint32_t tmp_0;
  uint16_t cliff_max2;
  uint16_t d_clamped;
  uint16_t front_min2;
  uint16_t left_min2;
  uint16_t low_front_min1;
  uint16_t low_front_min2;
  uint16_t low_left_min1;
  uint16_t low_left_min2;
  uint16_t low_right_min1;
  uint16_t low_right_min2;
  uint16_t right_min2;
  uint16_t z_mm;
  uint8_t cliff_val_cnt;
  uint8_t cliff_votes;
  uint8_t col;
  uint8_t front_cnt;
  uint8_t idx0;
  uint8_t idx_shift;
  uint8_t left_cnt;
  uint8_t low_front_cnt;
  uint8_t low_left_cnt;
  uint8_t low_right_cnt;
  uint8_t right_cnt;
  uint8_t row;
  uint8_t total_valid;
  bool frame_ok;
  bool obs_left;
  bool same_as_prev;
  bool stop_front;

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
  low_front_min1 = 4000U;
  low_front_min2 = 4000U;
  low_front_cnt = 0U;
  low_left_min1 = 4000U;
  low_left_min2 = 4000U;
  low_left_cnt = 0U;
  low_right_min1 = 4000U;
  low_right_min2 = 4000U;
  low_right_cnt = 0U;
  cliff_votes = 0U;
  *rover_tof_zones_Y_tof_cliff_max_mm = 0U;
  cliff_max2 = 0U;
  cliff_val_cnt = 0U;
  total_valid = 0U;
  same_as_prev = ((rover_tof_zones_DW->has_prev != 0) &&
                  (rover_tof_zones_U_valid_mask_lo ==
                   rover_tof_zones_DW->prev_mlo) &&
                  (rover_tof_zones_U_valid_mask_hi ==
                   rover_tof_zones_DW->prev_mhi));
  for (row = 0; row < 8; row++) {
    for (col = 0; col < 8; col++) {
      idx0 = (uint8_t)((row << 3) + col);
      idx_shift = (uint8_t)(idx0 & 31);
      z_mm = rover_tof_zones_U_z_mm[idx0];
      same_as_prev = ((z_mm == rover_tof_zones_DW->prev_z[idx0]) && same_as_prev);
      rover_tof_zones_DW->prev_z[idx0] = z_mm;
      if (-idx_shift >= 0) {
        tmp = rover_tof_zones_U_valid_mask_lo;
        tmp_0 = rover_tof_zones_U_valid_mask_hi;
      } else {
        tmp = rover_tof_zones_U_valid_mask_lo >> idx_shift;
        tmp_0 = rover_tof_zones_U_valid_mask_hi >> idx_shift;
      }

      if (idx0 < 32) {
        tmp &= 1U;
      } else {
        tmp = tmp_0 & 1U;
      }

      if (tmp != 0U) {
        frame_ok = (z_mm != 65535);
      } else {
        frame_ok = false;
      }

      d_clamped = 4000U;
      if (frame_ok) {
        tmp = total_valid + 1U;
        if (total_valid + 1U > 255U) {
          tmp = 255U;
        }

        total_valid = (uint8_t)tmp;
        if (z_mm < 4000) {
          d_clamped = z_mm;
        }
      }

      if (row <= 5) {
        if (frame_ok) {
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
      } else {
        if (frame_ok && (d_clamped <= 150)) {
          if (col <= 1) {
            tmp = low_left_cnt + 1U;
            if (low_left_cnt + 1U > 255U) {
              tmp = 255U;
            }

            low_left_cnt = (uint8_t)tmp;
            if (d_clamped < low_left_min1) {
              low_left_min2 = low_left_min1;
              low_left_min1 = d_clamped;
            } else if (d_clamped < low_left_min2) {
              low_left_min2 = d_clamped;
            }
          } else if (col <= 5) {
            tmp = low_front_cnt + 1U;
            if (low_front_cnt + 1U > 255U) {
              tmp = 255U;
            }

            low_front_cnt = (uint8_t)tmp;
            if (d_clamped < low_front_min1) {
              low_front_min2 = low_front_min1;
              low_front_min1 = d_clamped;
            } else if (d_clamped < low_front_min2) {
              low_front_min2 = d_clamped;
            }
          } else {
            tmp = low_right_cnt + 1U;
            if (low_right_cnt + 1U > 255U) {
              tmp = 255U;
            }

            low_right_cnt = (uint8_t)tmp;
            if (d_clamped < low_right_min1) {
              low_right_min2 = low_right_min1;
              low_right_min1 = d_clamped;
            } else if (d_clamped < low_right_min2) {
              low_right_min2 = d_clamped;
            }
          }
        }

        if ((col >= 2) && (col <= 5)) {
          if ((!frame_ok) || (d_clamped > 250)) {
            tmp = cliff_votes + 1U;
            if (cliff_votes + 1U > 255U) {
              tmp = 255U;
            }

            cliff_votes = (uint8_t)tmp;
          }

          if (frame_ok) {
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
  }

  rover_tof_zones_DW->prev_mlo = rover_tof_zones_U_valid_mask_lo;
  rover_tof_zones_DW->prev_mhi = rover_tof_zones_U_valid_mask_hi;
  rover_tof_zones_DW->has_prev = 1U;
  if (front_cnt >= 2) {
    *rover_tof_zones_Y_tof_front_mm = front_min2;
  } else if (front_cnt != 1) {
    *rover_tof_zones_Y_tof_front_mm = 4000U;
  }

  if ((low_front_cnt >= 2) && (low_front_min2 < *rover_tof_zones_Y_tof_front_mm))
  {
    *rover_tof_zones_Y_tof_front_mm = low_front_min2;
  }

  if (left_cnt >= 2) {
    *rover_tof_zones_Y_tof_left_mm = left_min2;
  } else if (left_cnt != 1) {
    *rover_tof_zones_Y_tof_left_mm = 4000U;
  }

  if ((low_left_cnt >= 2) && (low_left_min2 < *rover_tof_zones_Y_tof_left_mm)) {
    *rover_tof_zones_Y_tof_left_mm = low_left_min2;
  }

  if (right_cnt >= 2) {
    *rover_tof_zones_Y_tof_right_mm = right_min2;
  } else if (right_cnt != 1) {
    *rover_tof_zones_Y_tof_right_mm = 4000U;
  }

  if ((low_right_cnt >= 2) && (low_right_min2 < *rover_tof_zones_Y_tof_right_mm))
  {
    *rover_tof_zones_Y_tof_right_mm = low_right_min2;
  }

  if (cliff_val_cnt >= 2) {
    *rover_tof_zones_Y_tof_cliff_max_mm = cliff_max2;
  } else if (cliff_val_cnt != 1) {
    *rover_tof_zones_Y_tof_cliff_max_mm = 4000U;
  }

  frame_ok = (total_valid >= 4);
  if (!frame_ok) {
    if (rover_tof_zones_DW->consec_invalid < 3) {
      rover_tof_zones_DW->consec_invalid++;
    }

    rover_tof_zones_DW->stuck_cnt = 0U;
  } else {
    rover_tof_zones_DW->consec_invalid = 0U;
    if (same_as_prev) {
      if (rover_tof_zones_DW->stuck_cnt < 15) {
        rover_tof_zones_DW->stuck_cnt++;
      }
    } else {
      rover_tof_zones_DW->stuck_cnt = 0U;
    }
  }

  same_as_prev = (cliff_votes >= 4);
  stop_front = ((rover_tof_zones_DW->consec_invalid < 3) &&
                (rover_tof_zones_DW->stuck_cnt < 15));
  if (frame_ok && stop_front) {
    stop_front = (*rover_tof_zones_Y_tof_front_mm <= 150);
    obs_left = (*rover_tof_zones_Y_tof_left_mm <= 150);
    frame_ok = (*rover_tof_zones_Y_tof_right_mm <= 150);
    *rover_tof_zones_Y_tof_flags = 1U;
    if (obs_left) {
      *rover_tof_zones_Y_tof_flags = 3U;
    }

    if (frame_ok) {
      *rover_tof_zones_Y_tof_flags = (uint8_t)(*rover_tof_zones_Y_tof_flags | 4);
    }

    if (same_as_prev) {
      *rover_tof_zones_Y_tof_flags = (uint8_t)(*rover_tof_zones_Y_tof_flags | 8);
    }

    if (stop_front) {
      *rover_tof_zones_Y_tof_flags = (uint8_t)(*rover_tof_zones_Y_tof_flags | 16);
    }

    if (same_as_prev) {
      *rover_tof_zones_Y_tof_action = 3U;
      *rover_tof_zones_Y_tof_brake_mode = 2U;
    } else if (stop_front) {
      *rover_tof_zones_Y_tof_brake_mode = 2U;
      same_as_prev = ((!obs_left) && (left_cnt > 0));
      stop_front = (frame_ok || (right_cnt <= 0));
      if ((!same_as_prev) && stop_front) {
        *rover_tof_zones_Y_tof_action = 3U;
      } else if (same_as_prev && (stop_front || (*rover_tof_zones_Y_tof_left_mm >
        *rover_tof_zones_Y_tof_right_mm))) {
        *rover_tof_zones_Y_tof_action = 1U;
      } else {
        *rover_tof_zones_Y_tof_action = 2U;
      }
    } else {
      *rover_tof_zones_Y_tof_action = 0U;
      *rover_tof_zones_Y_tof_brake_mode = 0U;
    }

    rover_tof_zones_DW->last_front = *rover_tof_zones_Y_tof_front_mm;
    rover_tof_zones_DW->last_left = *rover_tof_zones_Y_tof_left_mm;
    rover_tof_zones_DW->last_right = *rover_tof_zones_Y_tof_right_mm;
    rover_tof_zones_DW->last_cliff = *rover_tof_zones_Y_tof_cliff_max_mm;
    rover_tof_zones_DW->last_flags = *rover_tof_zones_Y_tof_flags;
    rover_tof_zones_DW->last_act = *rover_tof_zones_Y_tof_action;
    rover_tof_zones_DW->last_brk = *rover_tof_zones_Y_tof_brake_mode;
    rover_tof_zones_DW->has_valid_out = 1U;
  } else if (stop_front) {
    if (rover_tof_zones_DW->has_valid_out != 0) {
      *rover_tof_zones_Y_tof_front_mm = rover_tof_zones_DW->last_front;
      *rover_tof_zones_Y_tof_left_mm = rover_tof_zones_DW->last_left;
      *rover_tof_zones_Y_tof_right_mm = rover_tof_zones_DW->last_right;
      *rover_tof_zones_Y_tof_cliff_max_mm = rover_tof_zones_DW->last_cliff;

      /* Outport: '<Root>/tof_flags' */
      *rover_tof_zones_Y_tof_flags = rover_tof_zones_DW->last_flags;
      *rover_tof_zones_Y_tof_action = rover_tof_zones_DW->last_act;
      *rover_tof_zones_Y_tof_brake_mode = rover_tof_zones_DW->last_brk;
      if (same_as_prev) {
        *rover_tof_zones_Y_tof_cliff_max_mm = 4000U;

        /* Outport: '<Root>/tof_flags' */
        *rover_tof_zones_Y_tof_flags = (uint8_t)(rover_tof_zones_DW->last_flags |
          8);
        *rover_tof_zones_Y_tof_action = 3U;
        *rover_tof_zones_Y_tof_brake_mode = 2U;
      }
    } else if (same_as_prev) {
      /* Outport: '<Root>/tof_flags' */
      *rover_tof_zones_Y_tof_flags = 8U;
      *rover_tof_zones_Y_tof_action = 3U;
      *rover_tof_zones_Y_tof_brake_mode = 2U;
    } else {
      /* Outport: '<Root>/tof_flags' */
      *rover_tof_zones_Y_tof_flags = 0U;
      *rover_tof_zones_Y_tof_action = 0U;
      *rover_tof_zones_Y_tof_brake_mode = 0U;
    }
  } else if ((rover_tof_zones_DW->consec_invalid >= 3) && same_as_prev) {
    /* Outport: '<Root>/tof_flags' */
    *rover_tof_zones_Y_tof_flags = 40U;
    *rover_tof_zones_Y_tof_action = 3U;
    *rover_tof_zones_Y_tof_brake_mode = 2U;
  } else {
    /* Outport: '<Root>/tof_flags' */
    *rover_tof_zones_Y_tof_flags = 32U;
    *rover_tof_zones_Y_tof_action = 0U;
    *rover_tof_zones_Y_tof_brake_mode = 0U;
  }

  /* End of MATLAB Function: '<Root>/tof_3zones_processor' */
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
  DW_rover_tof_zones_T *rover_tof_zones_DW = rover_tof_zones_M->dwork;

  /* Registration code */

  /* states (dwork) */
  (void) memset((void *)rover_tof_zones_DW, 0,
                sizeof(DW_rover_tof_zones_T));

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

  /* SystemInitialize for MATLAB Function: '<Root>/tof_3zones_processor' */
  rover_tof_zones_DW->consec_invalid = 0U;
  rover_tof_zones_DW->stuck_cnt = 0U;
  rover_tof_zones_DW->has_prev = 0U;
  memset(&rover_tof_zones_DW->prev_z[0], 0, sizeof(uint16_t) << 6U);
  rover_tof_zones_DW->prev_mlo = 0U;
  rover_tof_zones_DW->prev_mhi = 0U;
  rover_tof_zones_DW->has_valid_out = 0U;
  rover_tof_zones_DW->last_front = 4000U;
  rover_tof_zones_DW->last_left = 4000U;
  rover_tof_zones_DW->last_right = 4000U;
  rover_tof_zones_DW->last_cliff = 4000U;
  rover_tof_zones_DW->last_flags = 0U;
  rover_tof_zones_DW->last_act = 0U;
  rover_tof_zones_DW->last_brk = 0U;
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
