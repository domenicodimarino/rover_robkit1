/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: H7_Rover_Controller.c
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

#include "H7_Rover_Controller.h"
#include <stdint.h>
#include <stdbool.h>
#include "H7_Rover_Controller_types.h"
#include <string.h>

/* Named constants for Chart: '<S1>/Autotest' */
#define H7_Rover_Co_IN_AUTOTEST_FALLITO ((uint8_t)2U)
#define H7_Rover_Con_IN_AUTOTEST_ATTESA ((uint8_t)1U)
#define H7_Rover_Con_IN_NO_ACTIVE_CHILD ((uint8_t)0U)
#define H7_Rover_Control_IN_AUTOTEST_OK ((uint8_t)3U)

/* Named constants for Chart: '<S1>/Batteria' */
#define H7_Rover_Co_IN_BATT_NON_CRITICA ((uint8_t)2U)
#define H7_Rover_Contro_IN_BATT_CRITICA ((uint8_t)1U)
#define H7_Rover_Controll_IN_BATT_BASSA ((uint8_t)1U)
#define H7_Rover_Controller_IN_BATT_OK ((uint8_t)2U)

/* Named constants for Chart: '<S1>/ESP32' */
#define H7_Rover_Contro_IN_ESP32_ATTESA ((uint8_t)1U)
#define H7_Rover_Control_IN_ESP32_PERSA ((uint8_t)3U)
#define H7_Rover_Controller_IN_ESP32_OK ((uint8_t)2U)

/* Named constants for Chart: '<S1>/G4' */
#define H7_Rover_Controlle_IN_G4_ATTESA ((uint8_t)1U)
#define H7_Rover_Controller_IN_G4_OK   ((uint8_t)2U)
#define H7_Rover_Controller_IN_G4_PERSA ((uint8_t)3U)

/* Named constants for Chart: '<S1>/Temperatura' */
#define H7_Rover_Co_IN_TEMP_NON_CRITICA ((uint8_t)2U)
#define H7_Rover_Contro_IN_TEMP_CRITICA ((uint8_t)1U)
#define H7_Rover_Controlle_IN_TEMP_ALTA ((uint8_t)1U)
#define H7_Rover_Controller_IN_TEMP_OK ((uint8_t)2U)

/* Named constants for Chart: '<Root>/Guida' */
#define H7_Rover_Cont_IN_GUIDA_BLOCCATA ((uint8_t)2U)
#define H7_Rover_Contr_IN_ATTESA_JOYPAD ((uint8_t)1U)
#define H7_Rover_Contro_IN_GUIDA_ATTIVA ((uint8_t)1U)
#define H7_Rover_Controll_IN_AUTONOMOUS ((uint8_t)2U)
#define H7_Rover_Controller_IN_MANUAL  ((uint8_t)3U)

/* Named constants for Chart: '<Root>/H7Supervisor' */
#define H7_Rover_Control_IN_OPERATIONAL ((uint8_t)4U)
#define H7_Rover_Controll_IN_FAULT_STOP ((uint8_t)2U)
#define H7_Rover_Controller_IN_DEGRADED ((uint8_t)1U)
#define H7_Rover_Controller_IN_INIT    ((uint8_t)3U)

/* Model step function */
void H7_Rover_Controller_step(RT_MODEL_H7_Rover_Controller_T *const
  H7_Rover_Controller_M, ExtU_H7_Rover_Controller_T *H7_Rover_Controller_U,
  ExtY_H7_Rover_Controller_T *H7_Rover_Controller_Y)
{
  DW_H7_Rover_Controller_T *H7_Rover_Controller_DW =
    H7_Rover_Controller_M->dwork;
  uint8_t n_non_gravi;
  bool rtb_batt_critical;
  bool rtb_batt_low;
  bool rtb_esp_lost;
  bool rtb_esp_ready;
  bool rtb_g4_ready;
  bool rtb_selftest_failed;
  bool rtb_selftest_ready;
  bool rtb_temp_critical;
  bool rtb_temp_high;

  /* Chart: '<S1>/G4' */
  if (H7_Rover_Controller_DW->temporalCounter_i1_d < ((uint8_t)127)) {
    H7_Rover_Controller_DW->temporalCounter_i1_d = (uint8_t)((int32_t)(((int32_t)
      H7_Rover_Controller_DW->temporalCounter_i1_d) + 1));
  }

  if (H7_Rover_Controller_DW->is_active_c6_H7_Rover_Controlle == ((uint8_t)0)) {
    H7_Rover_Controller_DW->is_active_c6_H7_Rover_Controlle = 1U;
    H7_Rover_Controller_DW->temporalCounter_i1_d = 0U;
    H7_Rover_Controller_DW->is_c6_H7_Rover_Controller =
      H7_Rover_Controlle_IN_G4_ATTESA;
    H7_Rover_Controller_Y->g4_lost = false;
    rtb_g4_ready = false;
  } else {
    switch (H7_Rover_Controller_DW->is_c6_H7_Rover_Controller) {
     case H7_Rover_Controlle_IN_G4_ATTESA:
      H7_Rover_Controller_Y->g4_lost = false;
      rtb_g4_ready = false;
      if (H7_Rover_Controller_U->g4_msg_valid) {
        H7_Rover_Controller_DW->durationCounter_1_ed = 0U;
        H7_Rover_Controller_DW->is_c6_H7_Rover_Controller =
          H7_Rover_Controller_IN_G4_OK;
        rtb_g4_ready = true;
      } else if (H7_Rover_Controller_DW->temporalCounter_i1_d >= ((uint8_t)100))
      {
        H7_Rover_Controller_DW->is_c6_H7_Rover_Controller =
          H7_Rover_Controller_IN_G4_PERSA;
        H7_Rover_Controller_Y->g4_lost = true;
        rtb_g4_ready = true;
      } else {
        /* no actions */
      }
      break;

     case H7_Rover_Controller_IN_G4_OK:
      H7_Rover_Controller_Y->g4_lost = false;
      rtb_g4_ready = true;
      if (H7_Rover_Controller_U->g4_msg_valid) {
        H7_Rover_Controller_DW->durationCounter_1_ed = 0U;
      }

      if (H7_Rover_Controller_DW->durationCounter_1_ed >= ((uint32_t)5U)) {
        H7_Rover_Controller_DW->is_c6_H7_Rover_Controller =
          H7_Rover_Controller_IN_G4_PERSA;
        H7_Rover_Controller_Y->g4_lost = true;
      }
      break;

     default:
      /* case IN_G4_PERSA: */
      H7_Rover_Controller_Y->g4_lost = true;
      rtb_g4_ready = true;
      break;
    }
  }

  if (!H7_Rover_Controller_U->g4_msg_valid) {
    H7_Rover_Controller_DW->durationCounter_1_ed++;
  } else {
    H7_Rover_Controller_DW->durationCounter_1_ed = 0U;
  }

  /* End of Chart: '<S1>/G4' */

  /* Chart: '<S1>/ESP32' */
  if (H7_Rover_Controller_DW->temporalCounter_i1_j < ((uint8_t)127)) {
    H7_Rover_Controller_DW->temporalCounter_i1_j = (uint8_t)((int32_t)(((int32_t)
      H7_Rover_Controller_DW->temporalCounter_i1_j) + 1));
  }

  if (H7_Rover_Controller_DW->is_active_c7_H7_Rover_Controlle == ((uint8_t)0)) {
    H7_Rover_Controller_DW->is_active_c7_H7_Rover_Controlle = 1U;
    H7_Rover_Controller_DW->temporalCounter_i1_j = 0U;
    H7_Rover_Controller_DW->is_c7_H7_Rover_Controller =
      H7_Rover_Contro_IN_ESP32_ATTESA;
    rtb_esp_lost = false;
    rtb_esp_ready = false;
  } else {
    switch (H7_Rover_Controller_DW->is_c7_H7_Rover_Controller) {
     case H7_Rover_Contro_IN_ESP32_ATTESA:
      rtb_esp_lost = false;
      rtb_esp_ready = false;
      if (H7_Rover_Controller_U->esp_msg_valid) {
        H7_Rover_Controller_DW->durationCounter_1_d = 0U;
        H7_Rover_Controller_DW->is_c7_H7_Rover_Controller =
          H7_Rover_Controller_IN_ESP32_OK;
        rtb_esp_ready = true;
      } else if (H7_Rover_Controller_DW->temporalCounter_i1_j >= ((uint8_t)100))
      {
        H7_Rover_Controller_DW->is_c7_H7_Rover_Controller =
          H7_Rover_Control_IN_ESP32_PERSA;
        rtb_esp_lost = true;
        rtb_esp_ready = true;
      } else {
        /* no actions */
      }
      break;

     case H7_Rover_Controller_IN_ESP32_OK:
      rtb_esp_lost = false;
      rtb_esp_ready = true;
      if (H7_Rover_Controller_U->esp_msg_valid) {
        H7_Rover_Controller_DW->durationCounter_1_d = 0U;
      }

      if (H7_Rover_Controller_DW->durationCounter_1_d >= ((uint32_t)5U)) {
        H7_Rover_Controller_DW->is_c7_H7_Rover_Controller =
          H7_Rover_Control_IN_ESP32_PERSA;
        rtb_esp_lost = true;
      }
      break;

     default:
      /* case IN_ESP32_PERSA: */
      rtb_esp_lost = true;
      rtb_esp_ready = true;
      break;
    }
  }

  if (!H7_Rover_Controller_U->esp_msg_valid) {
    H7_Rover_Controller_DW->durationCounter_1_d++;
  } else {
    H7_Rover_Controller_DW->durationCounter_1_d = 0U;
  }

  /* End of Chart: '<S1>/ESP32' */

  /* Chart: '<S1>/Batteria' */
  if (H7_Rover_Controller_DW->is_active_c2_H7_Rover_Controlle == ((uint8_t)0)) {
    H7_Rover_Controller_DW->is_active_c2_H7_Rover_Controlle = 1U;
    H7_Rover_Controller_DW->durationCounter_1_f = 0U;
    H7_Rover_Controller_DW->is_c2_H7_Rover_Controller =
      H7_Rover_Co_IN_BATT_NON_CRITICA;
    H7_Rover_Controller_DW->durationCounter_1_b = 0U;
    H7_Rover_Controller_DW->is_BATT_NON_CRITICA = H7_Rover_Controller_IN_BATT_OK;
    rtb_batt_low = false;
    rtb_batt_critical = false;
  } else if (H7_Rover_Controller_DW->is_c2_H7_Rover_Controller == ((uint8_t)
              H7_Rover_Contro_IN_BATT_CRITICA)) {
    rtb_batt_low = true;
    rtb_batt_critical = true;
  } else {
    /* case IN_BATT_NON_CRITICA: */
    if (H7_Rover_Controller_U->batt_pct > ((uint8_t)10)) {
      H7_Rover_Controller_DW->durationCounter_1_f = 0U;
    }

    if (H7_Rover_Controller_DW->durationCounter_1_f >= ((uint32_t)100U)) {
      H7_Rover_Controller_DW->is_BATT_NON_CRITICA =
        H7_Rover_Con_IN_NO_ACTIVE_CHILD;
      H7_Rover_Controller_DW->is_c2_H7_Rover_Controller =
        H7_Rover_Contro_IN_BATT_CRITICA;
      rtb_batt_low = true;
      rtb_batt_critical = true;
    } else if (H7_Rover_Controller_DW->is_BATT_NON_CRITICA == ((uint8_t)
                H7_Rover_Controll_IN_BATT_BASSA)) {
      rtb_batt_low = true;
      rtb_batt_critical = false;
      if (H7_Rover_Controller_U->batt_pct < ((uint8_t)30)) {
        H7_Rover_Controller_DW->durationCounter_1_b2 = 0U;
      }

      if (H7_Rover_Controller_DW->durationCounter_1_b2 >= ((uint32_t)100U)) {
        H7_Rover_Controller_DW->durationCounter_1_b = 0U;
        H7_Rover_Controller_DW->is_BATT_NON_CRITICA =
          H7_Rover_Controller_IN_BATT_OK;
        rtb_batt_low = false;
      }
    } else {
      /* case IN_BATT_OK: */
      rtb_batt_low = false;
      rtb_batt_critical = false;
      if (H7_Rover_Controller_U->batt_pct > ((uint8_t)25)) {
        H7_Rover_Controller_DW->durationCounter_1_b = 0U;
      }

      if (H7_Rover_Controller_DW->durationCounter_1_b >= ((uint32_t)100U)) {
        H7_Rover_Controller_DW->durationCounter_1_b2 = 0U;
        H7_Rover_Controller_DW->is_BATT_NON_CRITICA =
          H7_Rover_Controll_IN_BATT_BASSA;
        rtb_batt_low = true;
      }
    }
  }

  if (H7_Rover_Controller_U->batt_pct <= ((uint8_t)25)) {
    H7_Rover_Controller_DW->durationCounter_1_b++;
  } else {
    H7_Rover_Controller_DW->durationCounter_1_b = 0U;
  }

  if (H7_Rover_Controller_U->batt_pct >= ((uint8_t)30)) {
    H7_Rover_Controller_DW->durationCounter_1_b2++;
  } else {
    H7_Rover_Controller_DW->durationCounter_1_b2 = 0U;
  }

  if (H7_Rover_Controller_U->batt_pct <= ((uint8_t)10)) {
    H7_Rover_Controller_DW->durationCounter_1_f++;
  } else {
    H7_Rover_Controller_DW->durationCounter_1_f = 0U;
  }

  /* End of Chart: '<S1>/Batteria' */

  /* Chart: '<S1>/Temperatura' */
  if (H7_Rover_Controller_DW->is_active_c4_H7_Rover_Controlle == ((uint8_t)0)) {
    H7_Rover_Controller_DW->is_active_c4_H7_Rover_Controlle = 1U;
    H7_Rover_Controller_DW->durationCounter_1_e = 0U;
    H7_Rover_Controller_DW->is_c4_H7_Rover_Controller =
      H7_Rover_Co_IN_TEMP_NON_CRITICA;
    H7_Rover_Controller_DW->durationCounter_1_j = 0U;
    H7_Rover_Controller_DW->is_TEMP_NON_CRITICA = H7_Rover_Controller_IN_TEMP_OK;
    rtb_temp_high = false;
    rtb_temp_critical = false;
  } else if (H7_Rover_Controller_DW->is_c4_H7_Rover_Controller == ((uint8_t)
              H7_Rover_Contro_IN_TEMP_CRITICA)) {
    rtb_temp_high = true;
    rtb_temp_critical = true;
  } else {
    /* case IN_TEMP_NON_CRITICA: */
    if (H7_Rover_Controller_U->temp_c < 55.0F) {
      H7_Rover_Controller_DW->durationCounter_1_e = 0U;
    }

    if (H7_Rover_Controller_DW->durationCounter_1_e >= ((uint32_t)250U)) {
      H7_Rover_Controller_DW->is_TEMP_NON_CRITICA =
        H7_Rover_Con_IN_NO_ACTIVE_CHILD;
      H7_Rover_Controller_DW->is_c4_H7_Rover_Controller =
        H7_Rover_Contro_IN_TEMP_CRITICA;
      rtb_temp_high = true;
      rtb_temp_critical = true;
    } else if (H7_Rover_Controller_DW->is_TEMP_NON_CRITICA == ((uint8_t)
                H7_Rover_Controlle_IN_TEMP_ALTA)) {
      rtb_temp_high = true;
      rtb_temp_critical = false;
      if (H7_Rover_Controller_U->temp_c > 40.0F) {
        H7_Rover_Controller_DW->durationCounter_1_g = 0U;
      }

      if (H7_Rover_Controller_DW->durationCounter_1_g >= ((uint32_t)150U)) {
        H7_Rover_Controller_DW->durationCounter_1_j = 0U;
        H7_Rover_Controller_DW->is_TEMP_NON_CRITICA =
          H7_Rover_Controller_IN_TEMP_OK;
        rtb_temp_high = false;
      }
    } else {
      /* case IN_TEMP_OK: */
      rtb_temp_high = false;
      rtb_temp_critical = false;
      if (H7_Rover_Controller_U->temp_c < 45.0F) {
        H7_Rover_Controller_DW->durationCounter_1_j = 0U;
      }

      if (H7_Rover_Controller_DW->durationCounter_1_j >= ((uint32_t)150U)) {
        H7_Rover_Controller_DW->durationCounter_1_g = 0U;
        H7_Rover_Controller_DW->is_TEMP_NON_CRITICA =
          H7_Rover_Controlle_IN_TEMP_ALTA;
        rtb_temp_high = true;
      }
    }
  }

  if (H7_Rover_Controller_U->temp_c >= 45.0F) {
    H7_Rover_Controller_DW->durationCounter_1_j++;
  } else {
    H7_Rover_Controller_DW->durationCounter_1_j = 0U;
  }

  if (H7_Rover_Controller_U->temp_c <= 40.0F) {
    H7_Rover_Controller_DW->durationCounter_1_g++;
  } else {
    H7_Rover_Controller_DW->durationCounter_1_g = 0U;
  }

  if (H7_Rover_Controller_U->temp_c >= 55.0F) {
    H7_Rover_Controller_DW->durationCounter_1_e++;
  } else {
    H7_Rover_Controller_DW->durationCounter_1_e = 0U;
  }

  /* End of Chart: '<S1>/Temperatura' */

  /* Chart: '<S1>/Autotest' */
  if (H7_Rover_Controller_DW->temporalCounter_i1_a < ((uint8_t)127)) {
    H7_Rover_Controller_DW->temporalCounter_i1_a = (uint8_t)((int32_t)(((int32_t)
      H7_Rover_Controller_DW->temporalCounter_i1_a) + 1));
  }

  if (H7_Rover_Controller_DW->is_active_c9_H7_Rover_Controlle == ((uint8_t)0)) {
    H7_Rover_Controller_DW->is_active_c9_H7_Rover_Controlle = 1U;
    H7_Rover_Controller_DW->temporalCounter_i1_a = 0U;
    H7_Rover_Controller_DW->is_c9_H7_Rover_Controller =
      H7_Rover_Con_IN_AUTOTEST_ATTESA;
    rtb_selftest_failed = false;
    rtb_selftest_ready = false;
  } else {
    switch (H7_Rover_Controller_DW->is_c9_H7_Rover_Controller) {
     case H7_Rover_Con_IN_AUTOTEST_ATTESA:
      rtb_selftest_failed = false;
      rtb_selftest_ready = false;
      if (H7_Rover_Controller_U->selftest_done) {
        H7_Rover_Controller_DW->is_c9_H7_Rover_Controller =
          H7_Rover_Control_IN_AUTOTEST_OK;
        rtb_selftest_ready = true;
      } else if (H7_Rover_Controller_DW->temporalCounter_i1_a >= ((uint8_t)100))
      {
        H7_Rover_Controller_DW->is_c9_H7_Rover_Controller =
          H7_Rover_Co_IN_AUTOTEST_FALLITO;
        rtb_selftest_failed = true;
        rtb_selftest_ready = true;
      } else {
        /* no actions */
      }
      break;

     case H7_Rover_Co_IN_AUTOTEST_FALLITO:
      rtb_selftest_failed = true;
      rtb_selftest_ready = true;
      if (H7_Rover_Controller_U->selftest_done) {
        H7_Rover_Controller_DW->is_c9_H7_Rover_Controller =
          H7_Rover_Control_IN_AUTOTEST_OK;
        rtb_selftest_failed = false;
      }
      break;

     default:
      /* case IN_AUTOTEST_OK: */
      rtb_selftest_failed = false;
      rtb_selftest_ready = true;
      break;
    }
  }

  /* End of Chart: '<S1>/Autotest' */

  /* MATLAB Function: '<S1>/Regole' */
  rtb_esp_ready = ((rtb_selftest_ready && rtb_g4_ready) && rtb_esp_ready);
  H7_Rover_Controller_Y->n_sensor_faults = (uint8_t)((int32_t)
    ((((H7_Rover_Controller_U->tof_fault ? ((int32_t)1) : ((int32_t)0)) +
       (H7_Rover_Controller_U->mag_fault ? ((int32_t)1) : ((int32_t)0))) +
      (H7_Rover_Controller_U->imu_fault ? ((int32_t)1) : ((int32_t)0))) +
     (H7_Rover_Controller_U->enc_fault ? ((int32_t)1) : ((int32_t)0))));
  rtb_g4_ready = ((rtb_g4_ready && (!H7_Rover_Controller_Y->g4_lost)) &&
                  (!H7_Rover_Controller_U->g4_sonar_ok));
  n_non_gravi = (uint8_t)(((((H7_Rover_Controller_Y->n_sensor_faults +
    (rtb_g4_ready ? ((uint8_t)1) : ((uint8_t)0))) + (rtb_batt_low ? ((uint8_t)1)
    : ((uint8_t)0))) + (rtb_temp_high ? ((uint8_t)1) : ((uint8_t)0))) +
    (H7_Rover_Controller_Y->g4_lost ? ((uint8_t)1) : ((uint8_t)0))) +
    (rtb_selftest_failed ? ((uint8_t)1) : ((uint8_t)0)));
  rtb_esp_lost = ((((((rtb_batt_critical || rtb_temp_critical) || rtb_esp_lost) ||
                     (H7_Rover_Controller_U->motor_fault)) ||
                    (H7_Rover_Controller_U->driver_fault)) ||
                   ((H7_Rover_Controller_U->tof_fault) && (rtb_g4_ready ||
    (H7_Rover_Controller_Y->g4_lost)))) || (n_non_gravi >= ((uint8_t)3)));
  rtb_batt_low = (n_non_gravi > ((uint8_t)0));

  /* Chart: '<Root>/H7Supervisor' */
  if (H7_Rover_Controller_DW->temporalCounter_i1 < ((uint8_t)127)) {
    H7_Rover_Controller_DW->temporalCounter_i1 = (uint8_t)((int32_t)(((int32_t)
      H7_Rover_Controller_DW->temporalCounter_i1) + 1));
  }

  if (H7_Rover_Controller_DW->is_active_c1_H7_Rover_Controlle == ((uint8_t)0)) {
    H7_Rover_Controller_DW->is_active_c1_H7_Rover_Controlle = 1U;
    H7_Rover_Controller_DW->temporalCounter_i1 = 0U;
    H7_Rover_Controller_DW->is_c1_H7_Rover_Controller =
      H7_Rover_Controller_IN_INIT;
    H7_Rover_Controller_Y->h7_mode = H7Mode_INIT;
  } else {
    switch (H7_Rover_Controller_DW->is_c1_H7_Rover_Controller) {
     case H7_Rover_Controller_IN_DEGRADED:
      H7_Rover_Controller_Y->h7_mode = H7Mode_DEGRADED;
      if (rtb_esp_lost) {
        H7_Rover_Controller_DW->is_c1_H7_Rover_Controller =
          H7_Rover_Controll_IN_FAULT_STOP;
        H7_Rover_Controller_Y->h7_mode = H7Mode_FAULT_STOP;
      } else {
        if (rtb_batt_low) {
          H7_Rover_Controller_DW->durationCounter_1 = 0U;
        }

        if (H7_Rover_Controller_DW->durationCounter_1 >= ((uint32_t)50U)) {
          H7_Rover_Controller_DW->is_c1_H7_Rover_Controller =
            H7_Rover_Control_IN_OPERATIONAL;
          H7_Rover_Controller_Y->h7_mode = H7Mode_OPERATIONAL;
        }
      }
      break;

     case H7_Rover_Controll_IN_FAULT_STOP:
      H7_Rover_Controller_Y->h7_mode = H7Mode_FAULT_STOP;
      break;

     case H7_Rover_Controller_IN_INIT:
      H7_Rover_Controller_Y->h7_mode = H7Mode_INIT;
      if (rtb_esp_lost) {
        H7_Rover_Controller_DW->is_c1_H7_Rover_Controller =
          H7_Rover_Controll_IN_FAULT_STOP;
        H7_Rover_Controller_Y->h7_mode = H7Mode_FAULT_STOP;
      } else if ((rtb_esp_ready || (H7_Rover_Controller_DW->temporalCounter_i1 >=
        ((uint8_t)100))) && rtb_batt_low) {
        H7_Rover_Controller_DW->durationCounter_1 = 0U;
        H7_Rover_Controller_DW->is_c1_H7_Rover_Controller =
          H7_Rover_Controller_IN_DEGRADED;
        H7_Rover_Controller_Y->h7_mode = H7Mode_DEGRADED;
      } else if (rtb_esp_ready || (H7_Rover_Controller_DW->temporalCounter_i1 >=
                  ((uint8_t)100))) {
        H7_Rover_Controller_DW->is_c1_H7_Rover_Controller =
          H7_Rover_Control_IN_OPERATIONAL;
        H7_Rover_Controller_Y->h7_mode = H7Mode_OPERATIONAL;
      } else {
        /* no actions */
      }
      break;

     default:
      /* case IN_OPERATIONAL: */
      H7_Rover_Controller_Y->h7_mode = H7Mode_OPERATIONAL;
      if (rtb_esp_lost) {
        H7_Rover_Controller_DW->is_c1_H7_Rover_Controller =
          H7_Rover_Controll_IN_FAULT_STOP;
        H7_Rover_Controller_Y->h7_mode = H7Mode_FAULT_STOP;
      } else if (rtb_batt_low) {
        H7_Rover_Controller_DW->durationCounter_1 = 0U;
        H7_Rover_Controller_DW->is_c1_H7_Rover_Controller =
          H7_Rover_Controller_IN_DEGRADED;
        H7_Rover_Controller_Y->h7_mode = H7Mode_DEGRADED;
      } else {
        /* no actions */
      }
      break;
    }
  }

  if (!rtb_batt_low) {
    H7_Rover_Controller_DW->durationCounter_1++;
  } else {
    H7_Rover_Controller_DW->durationCounter_1 = 0U;
  }

  /* End of Chart: '<Root>/H7Supervisor' */

  /* MATLAB Function: '<Root>/LivelloVelocita' incorporates:
   *  MATLAB Function: '<S1>/Regole'
   */
  switch (H7_Rover_Controller_Y->h7_mode) {
   case H7Mode_OPERATIONAL:
    /* Outport: '<Root>/speed_level' */
    H7_Rover_Controller_Y->speed_level = 0U;
    break;

   case H7Mode_DEGRADED:
    if (((H7_Rover_Controller_U->tof_fault) || (H7_Rover_Controller_U->enc_fault))
        || (n_non_gravi >= ((uint8_t)2))) {
      /* Outport: '<Root>/speed_level' */
      H7_Rover_Controller_Y->speed_level = 2U;
    } else {
      /* Outport: '<Root>/speed_level' */
      H7_Rover_Controller_Y->speed_level = 1U;
    }
    break;

   default:
    /* Outport: '<Root>/speed_level' */
    H7_Rover_Controller_Y->speed_level = 3U;
    break;
  }

  /* End of MATLAB Function: '<Root>/LivelloVelocita' */

  /* Chart: '<Root>/Guida' */
  rtb_esp_lost = H7_Rover_Controller_DW->double_click_start;
  H7_Rover_Controller_DW->double_click_start =
    H7_Rover_Controller_U->double_click;
  if (H7_Rover_Controller_DW->is_active_c3_H7_Rover_Controlle == ((uint8_t)0)) {
    H7_Rover_Controller_DW->is_active_c3_H7_Rover_Controlle = 1U;
    H7_Rover_Controller_DW->is_c3_H7_Rover_Controller =
      H7_Rover_Contro_IN_GUIDA_ATTIVA;
    H7_Rover_Controller_DW->is_GUIDA_ATTIVA = H7_Rover_Contr_IN_ATTESA_JOYPAD;

    /* Outport: '<Root>/drive_mode' */
    H7_Rover_Controller_Y->drive_mode = DriveMode_MANUAL;
  } else if (H7_Rover_Controller_DW->is_c3_H7_Rover_Controller == ((uint8_t)
              H7_Rover_Contro_IN_GUIDA_ATTIVA)) {
    if (H7_Rover_Controller_Y->h7_mode == H7Mode_FAULT_STOP) {
      H7_Rover_Controller_DW->is_GUIDA_ATTIVA = H7_Rover_Con_IN_NO_ACTIVE_CHILD;
      H7_Rover_Controller_DW->is_c3_H7_Rover_Controller =
        H7_Rover_Cont_IN_GUIDA_BLOCCATA;
    } else {
      switch (H7_Rover_Controller_DW->is_GUIDA_ATTIVA) {
       case H7_Rover_Contr_IN_ATTESA_JOYPAD:
        /* Outport: '<Root>/drive_mode' */
        H7_Rover_Controller_Y->drive_mode = DriveMode_MANUAL;
        if (H7_Rover_Controller_U->joypad_ok) {
          H7_Rover_Controller_DW->is_GUIDA_ATTIVA =
            H7_Rover_Controller_IN_MANUAL;

          /* Outport: '<Root>/drive_mode' */
          H7_Rover_Controller_Y->drive_mode = DriveMode_MANUAL;
        }
        break;

       case H7_Rover_Controll_IN_AUTONOMOUS:
        /* Outport: '<Root>/drive_mode' */
        H7_Rover_Controller_Y->drive_mode = DriveMode_AUTONOMOUS;
        if (((rtb_esp_lost != H7_Rover_Controller_DW->double_click_start) &&
             (H7_Rover_Controller_DW->double_click_start)) &&
            (H7_Rover_Controller_U->joypad_ok)) {
          H7_Rover_Controller_DW->is_GUIDA_ATTIVA =
            H7_Rover_Controller_IN_MANUAL;

          /* Outport: '<Root>/drive_mode' */
          H7_Rover_Controller_Y->drive_mode = DriveMode_MANUAL;
        }
        break;

       default:
        /* Outport: '<Root>/drive_mode' */
        /* case IN_MANUAL: */
        H7_Rover_Controller_Y->drive_mode = DriveMode_MANUAL;
        if (((rtb_esp_lost != H7_Rover_Controller_DW->double_click_start) &&
             (H7_Rover_Controller_DW->double_click_start)) ||
            (!H7_Rover_Controller_U->joypad_ok)) {
          H7_Rover_Controller_DW->is_GUIDA_ATTIVA =
            H7_Rover_Controll_IN_AUTONOMOUS;

          /* Outport: '<Root>/drive_mode' */
          H7_Rover_Controller_Y->drive_mode = DriveMode_AUTONOMOUS;
        }
        break;
      }
    }
  } else {
    /* case IN_GUIDA_BLOCCATA: */
  }

  /* End of Chart: '<Root>/Guida' */
}

/* Model initialize function */
void H7_Rover_Controller_initialize(RT_MODEL_H7_Rover_Controller_T *const
  H7_Rover_Controller_M, ExtU_H7_Rover_Controller_T *H7_Rover_Controller_U,
  ExtY_H7_Rover_Controller_T *H7_Rover_Controller_Y)
{
  DW_H7_Rover_Controller_T *H7_Rover_Controller_DW =
    H7_Rover_Controller_M->dwork;

  /* Registration code */

  /* states (dwork) */
  (void) memset((void *)H7_Rover_Controller_DW, 0,
                sizeof(DW_H7_Rover_Controller_T));

  /* external inputs */
  (void)memset(H7_Rover_Controller_U, 0, sizeof(ExtU_H7_Rover_Controller_T));

  /* external outputs */
  (void)memset(H7_Rover_Controller_Y, 0, sizeof(ExtY_H7_Rover_Controller_T));

  /* SystemInitialize for Chart: '<S1>/G4' */
  H7_Rover_Controller_DW->temporalCounter_i1_d = 0U;
  H7_Rover_Controller_DW->is_active_c6_H7_Rover_Controlle = 0U;
  H7_Rover_Controller_DW->is_c6_H7_Rover_Controller =
    H7_Rover_Con_IN_NO_ACTIVE_CHILD;

  /* SystemInitialize for Chart: '<S1>/ESP32' */
  H7_Rover_Controller_DW->temporalCounter_i1_j = 0U;
  H7_Rover_Controller_DW->is_active_c7_H7_Rover_Controlle = 0U;
  H7_Rover_Controller_DW->is_c7_H7_Rover_Controller =
    H7_Rover_Con_IN_NO_ACTIVE_CHILD;

  /* SystemInitialize for Chart: '<S1>/Batteria' */
  H7_Rover_Controller_DW->is_active_c2_H7_Rover_Controlle = 0U;
  H7_Rover_Controller_DW->is_c2_H7_Rover_Controller =
    H7_Rover_Con_IN_NO_ACTIVE_CHILD;
  H7_Rover_Controller_DW->is_BATT_NON_CRITICA = H7_Rover_Con_IN_NO_ACTIVE_CHILD;

  /* SystemInitialize for Chart: '<S1>/Temperatura' */
  H7_Rover_Controller_DW->is_active_c4_H7_Rover_Controlle = 0U;
  H7_Rover_Controller_DW->is_c4_H7_Rover_Controller =
    H7_Rover_Con_IN_NO_ACTIVE_CHILD;
  H7_Rover_Controller_DW->is_TEMP_NON_CRITICA = H7_Rover_Con_IN_NO_ACTIVE_CHILD;

  /* SystemInitialize for Chart: '<S1>/Autotest' */
  H7_Rover_Controller_DW->temporalCounter_i1_a = 0U;
  H7_Rover_Controller_DW->is_active_c9_H7_Rover_Controlle = 0U;
  H7_Rover_Controller_DW->is_c9_H7_Rover_Controller =
    H7_Rover_Con_IN_NO_ACTIVE_CHILD;

  /* SystemInitialize for Chart: '<Root>/H7Supervisor' */
  H7_Rover_Controller_DW->temporalCounter_i1 = 0U;
  H7_Rover_Controller_DW->is_active_c1_H7_Rover_Controlle = 0U;
  H7_Rover_Controller_DW->is_c1_H7_Rover_Controller =
    H7_Rover_Con_IN_NO_ACTIVE_CHILD;

  /* SystemInitialize for Chart: '<Root>/Guida' */
  H7_Rover_Controller_DW->double_click_start = false;

  /* SystemInitialize for Outport: '<Root>/drive_mode' incorporates:
   *  Chart: '<Root>/Guida'
   */
  H7_Rover_Controller_Y->drive_mode = DriveMode_MANUAL;

  /* SystemInitialize for Chart: '<Root>/Guida' */
  H7_Rover_Controller_DW->is_active_c3_H7_Rover_Controlle = 0U;
  H7_Rover_Controller_DW->is_c3_H7_Rover_Controller =
    H7_Rover_Con_IN_NO_ACTIVE_CHILD;
  H7_Rover_Controller_DW->is_GUIDA_ATTIVA = H7_Rover_Con_IN_NO_ACTIVE_CHILD;
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
