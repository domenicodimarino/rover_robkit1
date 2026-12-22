/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_fdir.c
 *
 * Code generated for Simulink model 'g0_fdir'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Tue Dec 22 18:14:00 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "g0_fdir.h"
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/* Named constants for Chart: '<Root>/Driver' */
#define g0_fdir_IN_Guasto              ((uint8_t)1U)
#define g0_fdir_IN_Regolare            ((uint8_t)2U)

/* Named constants for Chart: '<Root>/Encoder' */
#define g0_fdir_IN_Destro              ((uint8_t)1U)
#define g0_fdir_IN_Regolari            ((uint8_t)2U)
#define g0_fdir_IN_Sinistro            ((uint8_t)3U)

/* Named constants for Chart: '<Root>/Tensione' */
#define g0_fdir_IN_Avvio               ((uint8_t)1U)
#define g0_fdir_IN_Fuori               ((uint8_t)2U)
#define g0_fdir_IN_Regolare_o          ((uint8_t)3U)

/* Block signals (default storage) */
B_g0_fdir_T g0_fdir_B;

/* Block states (default storage) */
DW_g0_fdir_T g0_fdir_DW;

/* External inputs (root inport signals with default storage) */
ExtU_g0_fdir_T g0_fdir_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_g0_fdir_T g0_fdir_Y;

/* Real-time model */
static RT_MODEL_g0_fdir_T g0_fdir_M_;
RT_MODEL_g0_fdir_T *const g0_fdir_M = &g0_fdir_M_;

/* Forward declaration for local functions */
static bool g0_fdir_non_conta(float vel, float altra, float stima, float rif);

/* Function for MATLAB Function: '<Root>/Stima' */
static bool g0_fdir_non_conta(float vel, float altra, float stima, float rif)
{
  return (((rif >= 0.5F) && (stima >= 75.0F)) || ((rif <= -0.5F) && (stima <=
            -75.0F))) && ((fabsf(vel) < 50.0F) && (fabsf(altra) >= 50.0F));
}

/* Model step function */
void g0_fdir_step(void)
{
  float diff;
  float m;
  float stima_r;
  int32_t i;
  uint32_t qY;
  bool driver;
  bool fuori;
  bool ignota_l;
  bool rientro;
  bool tensione;

  /* MATLAB Function: '<Root>/Limiti' incorporates:
   *  Inport: '<Root>/vbatt_mv'
   */
  fuori = ((g0_fdir_U.vbatt_mv < ((uint16_t)4000)) || (g0_fdir_U.vbatt_mv >
            ((uint16_t)7000)));
  rientro = ((g0_fdir_U.vbatt_mv >= ((uint16_t)4500)) && (g0_fdir_U.vbatt_mv <=
              ((uint16_t)6800)));

  /* MATLAB Function: '<Root>/Linea' incorporates:
   *  Inport: '<Root>/linea_alta'
   *  Inport: '<Root>/stby'
   */
  if ((!g0_fdir_U.stby) || fuori) {
    for (i = 0; i < 50; i++) {
      g0_fdir_DW.basse[i] = false;
    }

    g0_fdir_DW.pos = 1U;
    g0_fdir_DW.conta = 0U;
    g0_fdir_DW.attesa = 0U;
  } else if (g0_fdir_DW.attesa < ((uint8_t)10)) {
    g0_fdir_DW.attesa = (uint8_t)((int32_t)(((int32_t)g0_fdir_DW.attesa) + 1));
  } else {
    if (g0_fdir_DW.basse[((int32_t)g0_fdir_DW.pos) - 1]) {
      qY = ((uint32_t)g0_fdir_DW.conta) -
        /*MW:operator MISRA2012:D4.1 CERT-C:INT30-C 'Justifying MISRA C rule violation'*/
        /*MW:OvSatOk*/ 1U;
      if ((((uint32_t)g0_fdir_DW.conta) - 1U) > ((uint32_t)g0_fdir_DW.conta)) {
        qY = 0U;
      }

      g0_fdir_DW.conta = (uint8_t)qY;
    }

    driver = !g0_fdir_U.linea_alta;
    g0_fdir_DW.basse[((int32_t)g0_fdir_DW.pos) - 1] = driver;
    if (driver) {
      qY = ((uint32_t)g0_fdir_DW.conta) + 1U;
      if ((((uint32_t)g0_fdir_DW.conta) + 1U) > ((uint32_t)255U)) {
        qY = 255U;
      }

      g0_fdir_DW.conta = (uint8_t)qY;
    }

    if (g0_fdir_DW.pos >= ((uint8_t)50)) {
      g0_fdir_DW.pos = 1U;
    } else {
      g0_fdir_DW.pos = (uint8_t)((int32_t)(((int32_t)g0_fdir_DW.pos) + 1));
    }
  }

  /* Chart: '<Root>/Driver' incorporates:
   *  MATLAB Function: '<Root>/Linea'
   */
  if (g0_fdir_DW.is_c5_g0_fdir == ((uint8_t)g0_fdir_IN_Guasto)) {
    driver = true;
  } else {
    /* case IN_Regolare: */
    driver = false;
    if (g0_fdir_DW.conta >= ((uint8_t)15)) {
      g0_fdir_DW.is_c5_g0_fdir = g0_fdir_IN_Guasto;
      driver = true;
    }
  }

  /* End of Chart: '<Root>/Driver' */

  /* Chart: '<Root>/Tensione' */
  switch (g0_fdir_DW.is_c6_g0_fdir) {
   case g0_fdir_IN_Avvio:
    tensione = false;
    qY = ((uint32_t)g0_fdir_DW.n) + 1U;
    if ((((uint32_t)g0_fdir_DW.n) + 1U) > ((uint32_t)255U)) {
      qY = 255U;
    }

    if ((!fuori) || (qY >= ((uint32_t)200U))) {
      g0_fdir_DW.is_c6_g0_fdir = g0_fdir_IN_Regolare_o;
      g0_fdir_DW.n = 0U;
    } else {
      qY = ((uint32_t)g0_fdir_DW.n) + 1U;
      if ((((uint32_t)g0_fdir_DW.n) + 1U) > ((uint32_t)255U)) {
        qY = 255U;
      }

      g0_fdir_DW.n = (uint8_t)qY;
    }
    break;

   case g0_fdir_IN_Fuori:
    tensione = true;
    qY = ((uint32_t)g0_fdir_DW.n) + 1U;
    if ((((uint32_t)g0_fdir_DW.n) + 1U) > ((uint32_t)255U)) {
      qY = 255U;
    }

    if (rientro && (qY >= ((uint32_t)200U))) {
      g0_fdir_DW.is_c6_g0_fdir = g0_fdir_IN_Regolare_o;
      tensione = false;
      g0_fdir_DW.n = 0U;
    } else if (rientro) {
      qY = ((uint32_t)g0_fdir_DW.n) + 1U;
      if ((((uint32_t)g0_fdir_DW.n) + 1U) > ((uint32_t)255U)) {
        qY = 255U;
      }

      g0_fdir_DW.n = (uint8_t)qY;
    } else {
      g0_fdir_DW.n = 0U;
    }
    break;

   default:
    /* case IN_Regolare: */
    tensione = false;
    qY = ((uint32_t)g0_fdir_DW.n) + 1U;
    if ((((uint32_t)g0_fdir_DW.n) + 1U) > ((uint32_t)255U)) {
      qY = 255U;
    }

    if (fuori && (qY >= ((uint32_t)50U))) {
      g0_fdir_DW.is_c6_g0_fdir = g0_fdir_IN_Fuori;
      tensione = true;
      g0_fdir_DW.n = 0U;
    } else if (fuori) {
      qY = ((uint32_t)g0_fdir_DW.n) + 1U;
      if ((((uint32_t)g0_fdir_DW.n) + 1U) > ((uint32_t)255U)) {
        qY = 255U;
      }

      g0_fdir_DW.n = (uint8_t)qY;
    } else {
      g0_fdir_DW.n = 0U;
    }
    break;
  }

  /* End of Chart: '<Root>/Tensione' */

  /* MATLAB Function: '<Root>/Stima' incorporates:
   *  Inport: '<Root>/bloccata_l'
   *  Inport: '<Root>/bloccata_r'
   *  Inport: '<Root>/gyro_z'
   *  Inport: '<Root>/imu_guasta'
   *  Inport: '<Root>/vel_l'
   *  Inport: '<Root>/vel_r'
   *  MATLAB Function: '<Root>/Uscite'
   */
  diff = g0_fdir_U.gyro_z * 721.926819F;
  stima_r = g0_fdir_U.vel_l + diff;
  diff = g0_fdir_U.vel_r - diff;
  if ((fabsf(stima_r) < 50.0F) && (fabsf(g0_fdir_U.vel_l) < 50.0F)) {
    stima_r = 0.0F;
  }

  if ((fabsf(diff) < 50.0F) && (fabsf(g0_fdir_U.vel_r) < 50.0F)) {
    diff = 0.0F;
  }

  fuori = !g0_fdir_U.imu_guasta;
  if ((fuori && (!g0_fdir_U.bloccata_r)) && (!g0_fdir_U.bloccata_l)) {
    /* Outport: '<Root>/esame_r' incorporates:
     *  Inport: '<Root>/w_rif_r'
     */
    g0_fdir_Y.esame_r = g0_fdir_non_conta(g0_fdir_U.vel_r, g0_fdir_U.vel_l,
      stima_r, g0_fdir_U.w_rif_r);

    /* Outport: '<Root>/esame_l' incorporates:
     *  Inport: '<Root>/w_rif_l'
     */
    g0_fdir_Y.esame_l = g0_fdir_non_conta(g0_fdir_U.vel_l, g0_fdir_U.vel_r, diff,
      g0_fdir_U.w_rif_l);
  } else {
    /* Outport: '<Root>/esame_r' */
    g0_fdir_Y.esame_r = false;

    /* Outport: '<Root>/esame_l' */
    g0_fdir_Y.esame_l = false;
  }

  /* Chart: '<Root>/Encoder' incorporates:
   *  Outport: '<Root>/esame_l'
   *  Outport: '<Root>/esame_r'
   */
  switch (g0_fdir_DW.is_c7_g0_fdir) {
   case g0_fdir_IN_Destro:
    g0_fdir_B.encoder_r = true;
    break;

   case g0_fdir_IN_Regolari:
    g0_fdir_B.encoder_r = false;
    g0_fdir_B.encoder_l = false;
    qY = ((uint32_t)g0_fdir_DW.n_r) + 1U;
    if ((((uint32_t)g0_fdir_DW.n_r) + 1U) > ((uint32_t)255U)) {
      qY = 255U;
    }

    if ((g0_fdir_Y.esame_r) && (qY >= ((uint32_t)15U))) {
      g0_fdir_DW.is_c7_g0_fdir = g0_fdir_IN_Destro;
      g0_fdir_B.encoder_r = true;
    } else {
      qY = ((uint32_t)g0_fdir_DW.n_l) + 1U;
      if ((((uint32_t)g0_fdir_DW.n_l) + 1U) > ((uint32_t)255U)) {
        qY = 255U;
      }

      if ((g0_fdir_Y.esame_l) && (qY >= ((uint32_t)15U))) {
        g0_fdir_DW.is_c7_g0_fdir = g0_fdir_IN_Sinistro;
        g0_fdir_B.encoder_l = true;
      } else {
        if (g0_fdir_Y.esame_r) {
          qY = ((uint32_t)g0_fdir_DW.n_r) + 1U;
          if ((((uint32_t)g0_fdir_DW.n_r) + 1U) > ((uint32_t)255U)) {
            qY = 255U;
          }

          g0_fdir_DW.n_r = (uint8_t)qY;
        } else {
          g0_fdir_DW.n_r = 0U;
        }

        if (g0_fdir_Y.esame_l) {
          qY = ((uint32_t)g0_fdir_DW.n_l) + 1U;
          if ((((uint32_t)g0_fdir_DW.n_l) + 1U) > ((uint32_t)255U)) {
            qY = 255U;
          }

          g0_fdir_DW.n_l = (uint8_t)qY;
        } else {
          g0_fdir_DW.n_l = 0U;
        }
      }
    }
    break;

   default:
    /* case IN_Sinistro: */
    g0_fdir_B.encoder_l = true;
    break;
  }

  /* End of Chart: '<Root>/Encoder' */

  /* Outport: '<Root>/vel_ruota_r' incorporates:
   *  Inport: '<Root>/vel_r'
   *  MATLAB Function: '<Root>/Uscite'
   */
  g0_fdir_Y.vel_ruota_r = g0_fdir_U.vel_r;

  /* Outport: '<Root>/vel_ruota_l' incorporates:
   *  Inport: '<Root>/vel_l'
   *  MATLAB Function: '<Root>/Uscite'
   */
  g0_fdir_Y.vel_ruota_l = g0_fdir_U.vel_l;

  /* MATLAB Function: '<Root>/Uscite' incorporates:
   *  Inport: '<Root>/bloccata_l'
   *  Inport: '<Root>/bloccata_r'
   *  Inport: '<Root>/imu_guasta'
   *  Inport: '<Root>/ticks_l'
   *  Inport: '<Root>/ticks_r'
   *  Outport: '<Root>/conteggi_l'
   *  Outport: '<Root>/conteggi_r'
   */
  g0_fdir_Y.conteggi_r = g0_fdir_U.ticks_r;
  g0_fdir_Y.conteggi_l = g0_fdir_U.ticks_l;
  rientro = ((g0_fdir_B.encoder_r) && (g0_fdir_U.imu_guasta));
  ignota_l = ((g0_fdir_B.encoder_l) && (g0_fdir_U.imu_guasta));
  g0_fdir_Y.guasti = 0U;
  if (driver) {
    g0_fdir_Y.guasti = 3U;
  }

  if (g0_fdir_B.encoder_r) {
    g0_fdir_Y.guasti |= (uint8_t)8;
  }

  if (g0_fdir_B.encoder_l) {
    g0_fdir_Y.guasti |= (uint8_t)4;
  }

  if ((g0_fdir_U.bloccata_r) || rientro) {
    g0_fdir_Y.guasti |= (uint8_t)32;
  }

  if ((g0_fdir_U.bloccata_l) || ignota_l) {
    g0_fdir_Y.guasti |= (uint8_t)16;
  }

  if (g0_fdir_U.imu_guasta) {
    g0_fdir_Y.guasti |= (uint8_t)64;
  }

  if (tensione) {
    g0_fdir_Y.guasti |= (uint8_t)128;
  }

  /* Outport: '<Root>/v_rif' incorporates:
   *  Inport: '<Root>/v_cmd'
   *  MATLAB Function: '<Root>/Uscite'
   */
  g0_fdir_Y.v_rif = g0_fdir_U.v_cmd;

  /* Outport: '<Root>/omega_rif' incorporates:
   *  Inport: '<Root>/omega_cmd'
   *  MATLAB Function: '<Root>/Uscite'
   */
  g0_fdir_Y.omega_rif = g0_fdir_U.omega_cmd;

  /* MATLAB Function: '<Root>/Uscite' incorporates:
   *  Inport: '<Root>/omega_cmd'
   *  Inport: '<Root>/v_cmd'
   *  MATLAB Function: '<Root>/Stima'
   */
  if ((g0_fdir_B.encoder_r) || (g0_fdir_B.encoder_l)) {
    m = (0.0675F * fabsf(g0_fdir_U.omega_cmd)) + fabsf(g0_fdir_U.v_cmd);
    if (m > 0.06F) {
      m = 0.06F / m;

      /* Outport: '<Root>/v_rif' */
      g0_fdir_Y.v_rif = g0_fdir_U.v_cmd * m;

      /* Outport: '<Root>/omega_rif' */
      g0_fdir_Y.omega_rif = g0_fdir_U.omega_cmd * m;
    }
  }

  if ((g0_fdir_B.encoder_r) && fuori) {
    /* Outport: '<Root>/vel_ruota_r' incorporates:
     *  MATLAB Function: '<Root>/Stima'
     */
    g0_fdir_Y.vel_ruota_r = stima_r;
    g0_fdir_DW.resto += stima_r * 0.01F;
    stima_r = truncf(g0_fdir_DW.resto);
    if (stima_r < 32768.0F) {
      if (stima_r >= -32768.0F) {
        g0_fdir_Y.conteggi_r = (int16_t)stima_r;
      } else {
        g0_fdir_Y.conteggi_r = INT16_MIN;
      }
    } else {
      g0_fdir_Y.conteggi_r = INT16_MAX;
    }

    g0_fdir_DW.resto -= (float)g0_fdir_Y.conteggi_r;
  } else if ((g0_fdir_B.encoder_l) && fuori) {
    /* Outport: '<Root>/vel_ruota_l' incorporates:
     *  MATLAB Function: '<Root>/Stima'
     */
    g0_fdir_Y.vel_ruota_l = diff;
    g0_fdir_DW.resto += diff * 0.01F;
    stima_r = truncf(g0_fdir_DW.resto);
    if (stima_r < 32768.0F) {
      if (stima_r >= -32768.0F) {
        g0_fdir_Y.conteggi_l = (int16_t)stima_r;
      } else {
        g0_fdir_Y.conteggi_l = INT16_MIN;
      }
    } else {
      g0_fdir_Y.conteggi_l = INT16_MAX;
    }

    g0_fdir_DW.resto -= (float)g0_fdir_Y.conteggi_l;
  } else {
    /* no actions */
  }

  /* Outport: '<Root>/ferma' incorporates:
   *  MATLAB Function: '<Root>/Uscite'
   */
  g0_fdir_Y.ferma = (((driver || tensione) || rientro) || ignota_l);
}

/* Model initialize function */
void g0_fdir_initialize(void)
{
  /* SystemInitialize for MATLAB Function: '<Root>/Linea' */
  g0_fdir_DW.pos = 1U;

  /* Chart: '<Root>/Driver' */
  g0_fdir_DW.is_c5_g0_fdir = g0_fdir_IN_Regolare;

  /* Chart: '<Root>/Tensione' */
  g0_fdir_DW.is_c6_g0_fdir = g0_fdir_IN_Avvio;

  /* Chart: '<Root>/Encoder' */
  g0_fdir_DW.is_c7_g0_fdir = g0_fdir_IN_Regolari;
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
