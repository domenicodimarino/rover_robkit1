/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_motor_ctrl.c
 *
 * Code generated for Simulink model 'g0_motor_ctrl'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Tue Dec 22 18:12:31 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "g0_motor_ctrl.h"
#include <stdbool.h>
#include "g0_motor_ctrl_private.h"
#include <math.h>
#include <stdint.h>

/* Block states (default storage) */
DW_g0_motor_ctrl_T g0_motor_ctrl_DW;

/* External inputs (root inport signals with default storage) */
ExtU_g0_motor_ctrl_T g0_motor_ctrl_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_g0_motor_ctrl_T g0_motor_ctrl_Y;

/* Real-time model */
static RT_MODEL_g0_motor_ctrl_T g0_motor_ctrl_M_;
RT_MODEL_g0_motor_ctrl_T *const g0_motor_ctrl_M = &g0_motor_ctrl_M_;

/*
 * Output and update for atomic system:
 *    '<Root>/Destra'
 *    '<Root>/Sinistra'
 */
void g0_motor_ctrl_Destra(bool rtu_attivo, float rtu_w_rif, float rtu_vel, bool
  rtu_altra_bloccata, bool rtu_esame, float *rty_duty, bool *rty_saturo, bool
  *rty_bloccata, DW_Destra_g0_motor_ctrl_T *localDW)
{
  float rif;
  bool saturo;
  *rty_duty = 0.0F;
  saturo = false;
  localDW->w_prec = rtu_vel * 0.00575383287F;
  rif = 0.0F;
  if (fabsf(rtu_w_rif) <= 6.21538448F) {
    rif = rtu_w_rif;
  }

  if ((!rtu_attivo) || (fabsf(rif) < 0.5F)) {
    localDW->integ = 0.0F;
    localDW->n_fermo = 0U;
    localDW->stop = false;
    localDW->rif_fil = 0.0F;
    localDW->rif_prec = 0.0F;
  } else if (!localDW->stop) {
    if (rtu_altra_bloccata) {
      localDW->integ = 0.0F;
      localDW->n_fermo = 0U;
      localDW->rif_fil = 0.0F;
      localDW->rif_prec = 0.0F;
    } else {
      float d_vel;
      float err;
      float spinta;
      int32_t verso;
      bool fermo;
      verso = 1;
      if (rif < 0.0F) {
        verso = -1;
      }

      if ((localDW->rif_prec * ((float)verso)) < 0.0F) {
        localDW->integ = 0.0F;
      }

      spinta = fmaxf(rif - localDW->rif_prec, -0.307692319F);
      localDW->rif_prec = rif;
      localDW->rif_fil += (rif - localDW->rif_fil) * 0.117503099F;
      err = localDW->rif_fil - localDW->w_prec;
      rif = ((((0.111111112F * rif) + (0.095F * ((float)verso))) + (0.333333343F
               * fminf(spinta, 0.307692319F))) + (0.04F * err)) + localDW->integ;
      fermo = (fabsf(rtu_vel) < 50.0F);
      if (fermo) {
        spinta = fminf((0.005F * ((float)localDW->n_fermo)) + 0.35F, 0.4F);
        if ((rif * ((float)verso)) < spinta) {
          rif = spinta * ((float)verso);
        }

        if (!rtu_esame) {
          uint32_t tmp;
          tmp = ((uint32_t)localDW->n_fermo) + 1U;
          if ((((uint32_t)localDW->n_fermo) + 1U) > ((uint32_t)255U)) {
            tmp = 255U;
          }

          localDW->n_fermo = (uint8_t)tmp;
        }

        localDW->stop = (localDW->n_fermo >= ((uint8_t)30));
      } else {
        localDW->n_fermo = 0U;
      }

      spinta = rif;
      if ((rif * ((float)verso)) < 0.0F) {
        spinta = 0.0F;
      }

      d_vel = rtu_vel * 0.000636942685F;
      spinta = fminf(fmaxf(fminf(fmaxf(spinta, d_vel - 0.4F), d_vel + 0.4F),
                           -0.9F), 0.9F);
      saturo = (spinta != rif);
      if ((!fermo) && ((!saturo) || (((rif - spinta) * err) < 0.0F))) {
        localDW->integ = fminf(fmaxf((0.008F * err) + localDW->integ, -0.35F),
          0.35F);
      }

      if (!localDW->stop) {
        *rty_duty = spinta;
      }
    }
  } else {
    /* no actions */
  }

  *rty_bloccata = localDW->stop;
  *rty_saturo = saturo;
}

/* Model step function */
void g0_motor_ctrl_step(void)
{
  float m;
  float rtb_w_l;
  float rtb_w_r;

  /* MATLAB Function: '<Root>/Limite' incorporates:
   *  Inport: '<Root>/w_rif_l'
   *  Inport: '<Root>/w_rif_r'
   */
  rtb_w_r = g0_motor_ctrl_U.w_rif_r;
  rtb_w_l = g0_motor_ctrl_U.w_rif_l;
  m = fmaxf(fabsf(g0_motor_ctrl_U.w_rif_r), fabsf(g0_motor_ctrl_U.w_rif_l));
  if (m > 6.15384626F) {
    rtb_w_l = 6.15384626F / m;
    rtb_w_r = g0_motor_ctrl_U.w_rif_r * rtb_w_l;
    rtb_w_l *= g0_motor_ctrl_U.w_rif_l;
  }

  /* End of MATLAB Function: '<Root>/Limite' */

  /* Outport: '<Root>/duty_r' incorporates:
   *  Inport: '<Root>/attivo'
   *  Inport: '<Root>/esame_r'
   *  Inport: '<Root>/vel_r'
   *  MATLAB Function: '<Root>/Arresto'
   *  MATLAB Function: '<Root>/Destra'
   *  Outport: '<Root>/bloccata_r'
   *  Outport: '<Root>/saturo_r'
   *  UnitDelay: '<Root>/Ritardo_l'
   */
  g0_motor_ctrl_Destra(g0_motor_ctrl_U.attivo, rtb_w_r, g0_motor_ctrl_U.vel_r,
                       g0_motor_ctrl_DW.Ritardo_l_DSTATE,
                       g0_motor_ctrl_U.esame_r, &g0_motor_ctrl_Y.duty_r,
                       &g0_motor_ctrl_Y.saturo_r, &g0_motor_ctrl_Y.bloccata_r,
                       &g0_motor_ctrl_DW.sf_Destra);

  /* Outport: '<Root>/duty_l' incorporates:
   *  Inport: '<Root>/attivo'
   *  Inport: '<Root>/esame_l'
   *  Inport: '<Root>/vel_l'
   *  MATLAB Function: '<Root>/Arresto'
   *  MATLAB Function: '<Root>/Sinistra'
   *  Outport: '<Root>/bloccata_l'
   *  Outport: '<Root>/saturo_l'
   *  UnitDelay: '<Root>/Ritardo_r'
   */
  g0_motor_ctrl_Destra(g0_motor_ctrl_U.attivo, rtb_w_l, g0_motor_ctrl_U.vel_l,
                       g0_motor_ctrl_DW.Ritardo_r_DSTATE,
                       g0_motor_ctrl_U.esame_l, &g0_motor_ctrl_Y.duty_l,
                       &g0_motor_ctrl_Y.saturo_l, &g0_motor_ctrl_Y.bloccata_l,
                       &g0_motor_ctrl_DW.sf_Sinistra);

  /* MATLAB Function: '<Root>/Arresto' incorporates:
   *  Outport: '<Root>/bloccata_l'
   *  Outport: '<Root>/bloccata_r'
   */
  if ((g0_motor_ctrl_Y.bloccata_r) || (g0_motor_ctrl_Y.bloccata_l)) {
    /* Outport: '<Root>/duty_r' */
    g0_motor_ctrl_Y.duty_r = 0.0F;

    /* Outport: '<Root>/duty_l' */
    g0_motor_ctrl_Y.duty_l = 0.0F;
  }

  /* Update for UnitDelay: '<Root>/Ritardo_l' incorporates:
   *  Outport: '<Root>/bloccata_l'
   */
  g0_motor_ctrl_DW.Ritardo_l_DSTATE = g0_motor_ctrl_Y.bloccata_l;

  /* Update for UnitDelay: '<Root>/Ritardo_r' incorporates:
   *  Outport: '<Root>/bloccata_r'
   */
  g0_motor_ctrl_DW.Ritardo_r_DSTATE = g0_motor_ctrl_Y.bloccata_r;
}

/* Model initialize function */
void g0_motor_ctrl_initialize(void)
{
  /* (no initialization code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
