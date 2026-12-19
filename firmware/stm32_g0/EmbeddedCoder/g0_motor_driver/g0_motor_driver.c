/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_motor_driver.c
 *
 * Code generated for Simulink model 'g0_motor_driver'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Thu Dec 17 14:56:20 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "g0_motor_driver.h"
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>

/* Named constants for Chart: '<Root>/Stati' */
#define g0_motor_driver_IN_Attivo      ((uint8_t)1U)
#define g0_motor_driver_IN_Avvio       ((uint8_t)2U)
#define g0_motor_driver_IN_Spento      ((uint8_t)3U)

/* Block states (default storage) */
DW_g0_motor_driver_T g0_motor_driver_DW;

/* External inputs (root inport signals with default storage) */
ExtU_g0_motor_driver_T g0_motor_driver_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_g0_motor_driver_T g0_motor_driver_Y;

/* Real-time model */
static RT_MODEL_g0_motor_driver_T g0_motor_driver_M_;
RT_MODEL_g0_motor_driver_T *const g0_motor_driver_M = &g0_motor_driver_M_;

/* Model step function */
void g0_motor_driver_step(void)
{
  float d_vel;
  float dl;
  float dr;
  int32_t d_0[10];
  int32_t b_d;
  int32_t d;
  int32_t k;
  int32_t n;
  int32_t q1;
  int32_t somma;
  uint32_t a;
  uint32_t b_a;
  bool attivo;
  bool exitg1;

  /* Chart: '<Root>/Stati' incorporates:
   *  Inport: '<Root>/enable'
   */
  switch (g0_motor_driver_DW.is_c3_g0_motor_driver) {
   case g0_motor_driver_IN_Attivo:
    attivo = true;
    if (!g0_motor_driver_U.enable) {
      g0_motor_driver_DW.is_c3_g0_motor_driver = g0_motor_driver_IN_Spento;

      /* Outport: '<Root>/stby' */
      g0_motor_driver_Y.stby = false;

      /* Outport: '<Root>/ref' */
      g0_motor_driver_Y.ref = false;
      attivo = false;
    }
    break;

   case g0_motor_driver_IN_Avvio:
    /* Outport: '<Root>/stby' */
    g0_motor_driver_Y.stby = true;

    /* Outport: '<Root>/ref' */
    g0_motor_driver_Y.ref = true;
    if (!g0_motor_driver_U.enable) {
      g0_motor_driver_DW.is_c3_g0_motor_driver = g0_motor_driver_IN_Spento;

      /* Outport: '<Root>/stby' */
      g0_motor_driver_Y.stby = false;

      /* Outport: '<Root>/ref' */
      g0_motor_driver_Y.ref = false;
      attivo = false;
    } else {
      g0_motor_driver_DW.is_c3_g0_motor_driver = g0_motor_driver_IN_Attivo;
      attivo = true;
    }
    break;

   default:
    /* Outport: '<Root>/stby' */
    /* case IN_Spento: */
    g0_motor_driver_Y.stby = false;

    /* Outport: '<Root>/ref' */
    g0_motor_driver_Y.ref = false;
    attivo = false;
    if (g0_motor_driver_U.enable) {
      g0_motor_driver_DW.is_c3_g0_motor_driver = g0_motor_driver_IN_Avvio;

      /* Outport: '<Root>/stby' */
      g0_motor_driver_Y.stby = true;

      /* Outport: '<Root>/ref' */
      g0_motor_driver_Y.ref = true;
    }
    break;
  }

  /* End of Chart: '<Root>/Stati' */

  /* MATLAB Function: '<Root>/Encoder' incorporates:
   *  Inport: '<Root>/enc_l'
   *  Inport: '<Root>/enc_r'
   */
  if (g0_motor_driver_DW.primo) {
    g0_motor_driver_DW.prec_r = g0_motor_driver_U.enc_r;
    g0_motor_driver_DW.prec_l = g0_motor_driver_U.enc_l;
    g0_motor_driver_DW.primo = false;
  }

  d = g0_motor_driver_U.enc_r - g0_motor_driver_DW.prec_r;
  if (d > 32767) {
    d -= 65536;
  } else if (d < -32768) {
    d += 65536;
  }

  b_d = g0_motor_driver_U.enc_l - g0_motor_driver_DW.prec_l;
  if (b_d > 32767) {
    b_d -= 65536;
  } else if (b_d < -32768) {
    b_d += 65536;
  }

  g0_motor_driver_DW.prec_r = g0_motor_driver_U.enc_r;
  g0_motor_driver_DW.prec_l = g0_motor_driver_U.enc_l;
  d_0[0] = -d;
  for (q1 = 0; q1 < 9; q1++) {
    d_0[q1 + 1] = g0_motor_driver_DW.buf_r[q1];
  }

  for (q1 = 0; q1 < 10; q1++) {
    g0_motor_driver_DW.buf_r[q1] = d_0[q1];
  }

  d_0[0] = -b_d;
  for (q1 = 0; q1 < 9; q1++) {
    d_0[q1 + 1] = g0_motor_driver_DW.buf_l[q1];
  }

  for (q1 = 0; q1 < 10; q1++) {
    g0_motor_driver_DW.buf_l[q1] = d_0[q1];
  }

  somma = 0;
  n = 0;
  k = 0;
  exitg1 = false;
  while ((!exitg1) && (k < 10)) {
    q1 = g0_motor_driver_DW.buf_r[k];
    if ((somma < 0) && (q1 < INT32_MIN - somma)) {
      somma = INT32_MIN;
    } else if ((somma > 0) && (q1 > INT32_MAX - somma)) {
      somma = INT32_MAX;
    } else {
      somma += q1;
    }

    n = k + 1;
    if (somma < 0) {
      if (somma <= INT32_MIN) {
        q1 = INT32_MAX;
      } else {
        q1 = -somma;
      }
    } else {
      q1 = somma;
    }

    if (q1 >= 20) {
      exitg1 = true;
    } else {
      k++;
    }
  }

  g0_motor_driver_Y.vel_r = (float)somma / ((float)n * 0.01F);
  somma = 0;
  n = 0;
  k = 0;
  exitg1 = false;
  while ((!exitg1) && (k < 10)) {
    q1 = g0_motor_driver_DW.buf_l[k];
    if ((somma < 0) && (q1 < INT32_MIN - somma)) {
      somma = INT32_MIN;
    } else if ((somma > 0) && (q1 > INT32_MAX - somma)) {
      somma = INT32_MAX;
    } else {
      somma += q1;
    }

    n = k + 1;
    if (somma < 0) {
      if (somma <= INT32_MIN) {
        q1 = INT32_MAX;
      } else {
        q1 = -somma;
      }
    } else {
      q1 = somma;
    }

    if (q1 >= 20) {
      exitg1 = true;
    } else {
      k++;
    }
  }

  /* MATLAB Function: '<Root>/Uscite' incorporates:
   *  Inport: '<Root>/cmd_seq'
   */
  if (!g0_motor_driver_DW.eta_not_empty) {
    g0_motor_driver_DW.seq_prec = g0_motor_driver_U.cmd_seq;
    g0_motor_driver_DW.eta = 25U;
    g0_motor_driver_DW.eta_not_empty = true;
  }

  if (g0_motor_driver_U.cmd_seq != g0_motor_driver_DW.seq_prec) {
    g0_motor_driver_DW.eta = 0U;
  } else if (g0_motor_driver_DW.eta < 25) {
    g0_motor_driver_DW.eta++;
  }

  g0_motor_driver_DW.seq_prec = g0_motor_driver_U.cmd_seq;

  /* Outport: '<Root>/ccr_a' incorporates:
   *  MATLAB Function: '<Root>/Uscite'
   */
  g0_motor_driver_Y.ccr_a = 0U;

  /* Outport: '<Root>/ccr_ph_a' incorporates:
   *  MATLAB Function: '<Root>/Uscite'
   */
  g0_motor_driver_Y.ccr_ph_a = 0U;

  /* Outport: '<Root>/mod_a' incorporates:
   *  MATLAB Function: '<Root>/Uscite'
   */
  g0_motor_driver_Y.mod_a = false;

  /* Outport: '<Root>/ph_a' incorporates:
   *  MATLAB Function: '<Root>/Uscite'
   */
  g0_motor_driver_Y.ph_a = false;

  /* Outport: '<Root>/ccr_b' incorporates:
   *  MATLAB Function: '<Root>/Uscite'
   */
  g0_motor_driver_Y.ccr_b = 0U;

  /* Outport: '<Root>/ph_b' incorporates:
   *  MATLAB Function: '<Root>/Uscite'
   */
  g0_motor_driver_Y.ph_b = false;

  /* MATLAB Function: '<Root>/Uscite' incorporates:
   *  Inport: '<Root>/a_modulato'
   *  Inport: '<Root>/duty_l'
   *  Inport: '<Root>/duty_r'
   */
  if (attivo && (g0_motor_driver_DW.eta < 25)) {
    dr = g0_motor_driver_U.duty_r;
    memcpy((void *)&a, (void *)&g0_motor_driver_U.duty_r, (size_t)1 * sizeof
           (uint32_t));
    if (((a & 2139095040U) == 2139095040U) || (fabsf(g0_motor_driver_U.duty_r) >
         1.0F)) {
      dr = 0.0F;
    }

    dl = g0_motor_driver_U.duty_l;
    memcpy((void *)&b_a, (void *)&g0_motor_driver_U.duty_l, (size_t)1 * sizeof
           (uint32_t));
    if (((b_a & 2139095040U) == 2139095040U) || (fabsf(g0_motor_driver_U.duty_l)
         > 1.0F)) {
      dl = 0.0F;
    }

    dr = fminf(fmaxf(dr, -0.9F), 0.9F);
    dl = fminf(fmaxf(dl, -0.9F), 0.9F);
    d_vel = fabsf(dr);
    if (d_vel >= 0.01F) {
      if (g0_motor_driver_U.a_modulato) {
        d_vel = g0_motor_driver_Y.vel_r / 1570.0F;

        /* Outport: '<Root>/ccr_a' */
        g0_motor_driver_Y.ccr_a = 49957U;

        /* Outport: '<Root>/ccr_ph_a' */
        g0_motor_driver_Y.ccr_ph_a = (uint16_t)roundf((fminf(fmaxf(fminf(fmaxf
          (dr, d_vel - 0.4F), d_vel + 0.4F), -0.9F), 0.9F) + 1.0F) * 0.5F *
          6400.0F);

        /* Outport: '<Root>/mod_a' */
        g0_motor_driver_Y.mod_a = true;
      } else {
        /* Outport: '<Root>/ccr_a' */
        g0_motor_driver_Y.ccr_a = (uint16_t)roundf(d_vel * 49960.0F);

        /* Outport: '<Root>/ph_a' */
        g0_motor_driver_Y.ph_a = (dr > 0.0F);
      }
    }

    d_vel = fabsf(dl);
    if (d_vel >= 0.01F) {
      /* Outport: '<Root>/ccr_b' */
      g0_motor_driver_Y.ccr_b = (uint16_t)roundf(d_vel * 49960.0F);

      /* Outport: '<Root>/ph_b' */
      g0_motor_driver_Y.ph_b = (dl <= 0.0F);
    }
  }

  /* MATLAB Function: '<Root>/Encoder' */
  q1 = -d;
  if (-d > 32767) {
    q1 = 32767;
  }

  /* Outport: '<Root>/ticks_r' incorporates:
   *  MATLAB Function: '<Root>/Encoder'
   */
  g0_motor_driver_Y.ticks_r = (int16_t)q1;

  /* MATLAB Function: '<Root>/Encoder' */
  q1 = -b_d;
  if (-b_d > 32767) {
    q1 = 32767;
  }

  /* Outport: '<Root>/ticks_l' incorporates:
   *  MATLAB Function: '<Root>/Encoder'
   */
  g0_motor_driver_Y.ticks_l = (int16_t)q1;

  /* Outport: '<Root>/vel_l' incorporates:
   *  MATLAB Function: '<Root>/Encoder'
   */
  g0_motor_driver_Y.vel_l = (float)somma / ((float)n * 0.01F);
}

/* Model initialize function */
void g0_motor_driver_initialize(void)
{
  /* Chart: '<Root>/Stati' */
  g0_motor_driver_DW.is_c3_g0_motor_driver = g0_motor_driver_IN_Spento;

  /* SystemInitialize for MATLAB Function: '<Root>/Encoder' */
  g0_motor_driver_DW.primo = true;
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
