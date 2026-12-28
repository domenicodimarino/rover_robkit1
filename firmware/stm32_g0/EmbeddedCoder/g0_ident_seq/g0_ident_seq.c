/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: g0_ident_seq.c
 *
 * Code generated for Simulink model 'g0_ident_seq'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Mon Dec 28 16:30:57 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "g0_ident_seq.h"
#include <stdint.h>
#include <stdbool.h>

/* Named constants for Chart: '<Root>/Pulsante' */
#define g0_ident_seq_IN_Bloccato       ((uint8_t)1U)
#define g0_ident_seq_IN_Premuto        ((uint8_t)2U)
#define g0_ident_seq_IN_Rilasciato     ((uint8_t)3U)
#define g0_ident_seq_IN_Scelta         ((uint8_t)4U)
#define g0_ident_seq_MAX_PROVA         ((uint8_t)3U)
#define g0_ident_seq_PAUSA             ((uint8_t)200U)
#define g0_ident_seq_RIMBALZO          ((uint8_t)5U)

/* Named constants for Chart: '<Root>/Sequenza' */
#define g0_ident_seq_IN_Attesa         ((uint8_t)1U)
#define g0_ident_seq_IN_Corsa          ((uint8_t)2U)
#define g0_ident_seq_IN_Fine           ((uint8_t)3U)

/* Block signals (default storage) */
B_g0_ident_seq_T g0_ident_seq_B;

/* Block states (default storage) */
DW_g0_ident_seq_T g0_ident_seq_DW;

/* External inputs (root inport signals with default storage) */
ExtU_g0_ident_seq_T g0_ident_seq_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_g0_ident_seq_T g0_ident_seq_Y;

/* Real-time model */
static RT_MODEL_g0_ident_seq_T g0_ident_seq_M_;
RT_MODEL_g0_ident_seq_T *const g0_ident_seq_M = &g0_ident_seq_M_;

/* Forward declaration for local functions */
static uint8_t g0_ident_seq_richiesta(void);
static void g0_ident_se_enter_atomic_Attesa(void);
static void g0_ident_seq_dimensioni(uint8_t p, uint8_t *l, uint16_t *q);
static float g0_ident_seq_valore_livello(uint8_t p, uint8_t n);
static float g0_ident_seq_omega_livello(uint8_t p, uint8_t n);
static uint8_t g0_ident_seq_freno_livello(uint8_t p, uint8_t n);

/* Function for Chart: '<Root>/Sequenza' */
static uint8_t g0_ident_seq_richiesta(void)
{
  uint8_t p;
  p = 0U;

  /* Inport: '<Root>/prova_dbg' incorporates:
   *  Inport: '<Root>/pulsante_ctrl'
   */
  if ((g0_ident_seq_U.prova_dbg >= ((uint8_t)1)) && (g0_ident_seq_U.prova_dbg <=
       ((uint8_t)9))) {
    p = g0_ident_seq_U.prova_dbg;
  } else if (g0_ident_seq_U.pulsante_ctrl) {
    if ((g0_ident_seq_B.scelta >= ((uint8_t)1)) && (g0_ident_seq_B.scelta <=
         ((uint8_t)2))) {
      p = (uint8_t)((int32_t)(((int32_t)g0_ident_seq_B.scelta) + 3));
    }
  } else if ((g0_ident_seq_B.scelta >= ((uint8_t)1)) && (g0_ident_seq_B.scelta <=
              ((uint8_t)3))) {
    p = g0_ident_seq_B.scelta;
  } else {
    /* no actions */
  }

  /* End of Inport: '<Root>/prova_dbg' */
  return p;
}

/* Function for Chart: '<Root>/Sequenza' */
static void g0_ident_se_enter_atomic_Attesa(void)
{
  /* Outport: '<Root>/duty_r' */
  g0_ident_seq_Y.duty_r = 0.0F;

  /* Outport: '<Root>/duty_l' */
  g0_ident_seq_Y.duty_l = 0.0F;

  /* Outport: '<Root>/v_rif' */
  g0_ident_seq_Y.v_rif = 0.0F;

  /* Outport: '<Root>/omega_rif' */
  g0_ident_seq_Y.omega_rif = 0.0F;

  /* Outport: '<Root>/freno_rif' */
  g0_ident_seq_Y.freno_rif = 0U;

  /* Outport: '<Root>/registra' */
  g0_ident_seq_Y.registra = false;

  /* Outport: '<Root>/livello' */
  g0_ident_seq_Y.livello = 0U;

  /* Outport: '<Root>/prova' */
  g0_ident_seq_Y.prova = 0U;

  /* Outport: '<Root>/livelli' */
  g0_ident_seq_Y.livelli = 0U;

  /* Outport: '<Root>/periodi' */
  g0_ident_seq_Y.periodi = 0U;

  /* Outport: '<Root>/fine' */
  g0_ident_seq_Y.fine = false;
}

/* Function for Chart: '<Root>/Sequenza' */
static void g0_ident_seq_dimensioni(uint8_t p, uint8_t *l, uint16_t *q)
{
  static const uint8_t b[9] = { 13U, 30U, 13U, 10U, 10U, 30U, 30U, 30U, 30U };

  static const uint8_t c[9] = { 150U, 65U, 150U, 195U, 195U, 65U, 65U, 65U, 65U
  };

  *l = 0U;
  *q = 0U;
  if ((p >= ((uint8_t)1)) && (p <= ((uint8_t)9))) {
    *l = b[((int32_t)p) - 1];
    *q = (uint16_t)c[((int32_t)p) - 1];
  }
}

/* Function for Chart: '<Root>/Sequenza' */
static float g0_ident_seq_valore_livello(uint8_t p, uint8_t n)
{
  int8_t c;
  static const int8_t b[13] = { 0, 40, 60, 80, 60, 40, 0, -40, -60, -80, -60,
    -40, 0 };

  static const int8_t e[30] = { 0, 15, 20, 25, 30, 35, 40, 45, 50, 40, 30, 25,
    20, 15, 10, 0, -15, -20, -25, -30, -35, -40, -45, -50, -40, -30, -25, -20,
    -15, -10 };

  static const int8_t f[13] = { 0, 40, 70, 90, 90, 60, 0, -40, -70, -90, -90,
    -60, 0 };

  static const int8_t g[10] = { 0, 5, 10, 15, 20, 10, 0, -10, -20, 0 };

  static const int8_t h[10] = { 0, 10, -10, 0, 0, 20, 20, 0, 20, 0 };

  static const int8_t i[30] = { 0, 40, 0, 40, 0, 40, 0, 40, 0, 40, 0, 45, 0, 45,
    0, 45, 0, 45, 0, 45, 0, 50, 0, 50, 0, 50, 0, 50, 0, 50 };

  static const int8_t j[30] = { 0, -40, 0, -40, 0, -40, 0, -40, 0, -40, 0, -45,
    0, -45, 0, -45, 0, -45, 0, -45, 0, -50, 0, -50, 0, -50, 0, -50, 0, -50 };

  c = 0;
  if (((p == ((uint8_t)1)) && (n >= ((uint8_t)1))) && (n <= ((uint8_t)13))) {
    c = b[((int32_t)n) - 1];
  } else if (((p == ((uint8_t)2)) && (n >= ((uint8_t)1))) && (n <= ((uint8_t)30)))
  {
    c = e[((int32_t)n) - 1];
  } else if (((p == ((uint8_t)3)) && (n >= ((uint8_t)1))) && (n <= ((uint8_t)13)))
  {
    c = f[((int32_t)n) - 1];
  } else if (((p == ((uint8_t)4)) && (n >= ((uint8_t)1))) && (n <= ((uint8_t)10)))
  {
    c = g[((int32_t)n) - 1];
  } else if (((p == ((uint8_t)5)) && (n >= ((uint8_t)1))) && (n <= ((uint8_t)10)))
  {
    c = h[((int32_t)n) - 1];
  } else if (((p == ((uint8_t)6)) && (n >= ((uint8_t)1))) && (n <= ((uint8_t)30)))
  {
    c = i[((int32_t)n) - 1];
  } else if (((p == ((uint8_t)7)) && (n >= ((uint8_t)1))) && (n <= ((uint8_t)30)))
  {
    c = j[((int32_t)n) - 1];
  } else if (((p == ((uint8_t)8)) && (n >= ((uint8_t)1))) && (n <= ((uint8_t)30)))
  {
    c = i[((int32_t)n) - 1];
  } else if (((p == ((uint8_t)9)) && (n >= ((uint8_t)1))) && (n <= ((uint8_t)30)))
  {
    c = j[((int32_t)n) - 1];
  } else {
    /* no actions */
  }

  return ((float)c) / 100.0F;
}

/* Function for Chart: '<Root>/Sequenza' */
static float g0_ident_seq_omega_livello(uint8_t p, uint8_t n)
{
  float w;
  static const int8_t b[10] = { 0, 0, 0, 20, -20, 20, 0, 0, 0, 0 };

  w = 0.0F;
  if (((p == ((uint8_t)5)) && (n >= ((uint8_t)1))) && (n <= ((uint8_t)10))) {
    w = ((float)b[((int32_t)n) - 1]) / 10.0F;
  }

  return w;
}

/* Function for Chart: '<Root>/Sequenza' */
static uint8_t g0_ident_seq_freno_livello(uint8_t p, uint8_t n)
{
  uint8_t f;
  static const uint8_t b[10] = { 0U, 0U, 0U, 0U, 0U, 0U, 0U, 1U, 0U, 2U };

  f = 0U;
  if (((p == ((uint8_t)5)) && (n >= ((uint8_t)1))) && (n <= ((uint8_t)10))) {
    f = b[((int32_t)n) - 1];
  }

  return f;
}

/* Model step function */
void g0_ident_seq_step(void)
{
  uint32_t tmp;
  bool d;
  bool guard1;

  /* Chart: '<Root>/Pulsante' incorporates:
   *  Inport: '<Root>/abilita'
   *  Inport: '<Root>/sw2'
   *  Outport: '<Root>/pressioni'
   */
  guard1 = false;
  switch (g0_ident_seq_DW.is_c3_g0_ident_seq) {
   case g0_ident_seq_IN_Bloccato:
    if ((g0_ident_seq_U.abilita) && (!g0_ident_seq_U.sw2)) {
      g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Rilasciato;
      g0_ident_seq_DW.n_rimb = 0U;
      g0_ident_seq_DW.n_pausa = 0U;
    }
    break;

   case g0_ident_seq_IN_Premuto:
    if (!g0_ident_seq_U.abilita) {
      g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Bloccato;
      g0_ident_seq_B.scelta = 0U;

      /* Outport: '<Root>/pressioni' */
      g0_ident_seq_Y.pressioni = 0U;
    } else if (g0_ident_seq_DW.n_rimb >= ((uint8_t)g0_ident_seq_RIMBALZO)) {
      g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Rilasciato;
      g0_ident_seq_DW.n_rimb = 0U;
      g0_ident_seq_DW.n_pausa = 0U;
    } else if (g0_ident_seq_U.sw2) {
      g0_ident_seq_DW.n_rimb = 0U;
    } else {
      g0_ident_seq_DW.n_rimb = (uint8_t)((int32_t)(((int32_t)
        g0_ident_seq_DW.n_rimb) + 1));
    }
    break;

   case g0_ident_seq_IN_Rilasciato:
    if (!g0_ident_seq_U.abilita) {
      guard1 = true;
    } else if ((g0_ident_seq_DW.n_rimb >= ((uint8_t)g0_ident_seq_RIMBALZO)) &&
               (g0_ident_seq_Y.pressioni <= ((uint8_t)g0_ident_seq_MAX_PROVA)))
    {
      /* Outport: '<Root>/pressioni' */
      g0_ident_seq_Y.pressioni = (uint8_t)((int32_t)(((int32_t)
        g0_ident_seq_Y.pressioni) + 1));
      g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Premuto;
      g0_ident_seq_DW.n_rimb = 0U;
    } else if ((g0_ident_seq_DW.n_pausa >= ((uint8_t)g0_ident_seq_PAUSA)) &&
               (g0_ident_seq_Y.pressioni > ((uint8_t)g0_ident_seq_MAX_PROVA))) {
      guard1 = true;
    } else if (((g0_ident_seq_DW.n_pausa >= ((uint8_t)g0_ident_seq_PAUSA)) &&
                (!g0_ident_seq_U.sw2)) && (g0_ident_seq_Y.pressioni > ((uint8_t)
                 0))) {
      g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Scelta;
      g0_ident_seq_B.scelta = g0_ident_seq_Y.pressioni;
    } else {
      if (g0_ident_seq_U.sw2) {
        tmp = ((uint32_t)g0_ident_seq_DW.n_rimb) + 1U;
        if ((((uint32_t)g0_ident_seq_DW.n_rimb) + 1U) > ((uint32_t)255U)) {
          tmp = 255U;
        }

        g0_ident_seq_DW.n_rimb = (uint8_t)tmp;
      } else {
        g0_ident_seq_DW.n_rimb = 0U;
      }

      if ((g0_ident_seq_U.sw2) && (g0_ident_seq_Y.pressioni > ((uint8_t)
            g0_ident_seq_MAX_PROVA))) {
        g0_ident_seq_DW.n_pausa = 0U;
      } else if (g0_ident_seq_DW.n_pausa < ((uint8_t)g0_ident_seq_PAUSA)) {
        g0_ident_seq_DW.n_pausa = (uint8_t)((int32_t)(((int32_t)
          g0_ident_seq_DW.n_pausa) + 1));
      } else {
        /* no actions */
      }
    }
    break;

   default:
    /* case IN_Scelta: */
    g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Bloccato;
    g0_ident_seq_B.scelta = 0U;

    /* Outport: '<Root>/pressioni' */
    g0_ident_seq_Y.pressioni = 0U;
    break;
  }

  if (guard1) {
    g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Bloccato;
    g0_ident_seq_B.scelta = 0U;

    /* Outport: '<Root>/pressioni' */
    g0_ident_seq_Y.pressioni = 0U;
  }

  /* End of Chart: '<Root>/Pulsante' */

  /* Chart: '<Root>/Sequenza' incorporates:
   *  Inport: '<Root>/ferma'
   *  Outport: '<Root>/livelli'
   *  Outport: '<Root>/livello'
   *  Outport: '<Root>/periodi'
   *  Outport: '<Root>/prova'
   */
  switch (g0_ident_seq_DW.is_c1_g0_ident_seq) {
   case g0_ident_seq_IN_Attesa:
    /* Outport: '<Root>/fine' */
    g0_ident_seq_Y.fine = false;
    d = ((g0_ident_seq_richiesta() > ((uint8_t)0)) && (!g0_ident_seq_U.ferma));
    if (d) {
      g0_ident_seq_DW.is_c1_g0_ident_seq = g0_ident_seq_IN_Corsa;

      /* Outport: '<Root>/prova' */
      g0_ident_seq_Y.prova = g0_ident_seq_richiesta();
      g0_ident_seq_dimensioni(g0_ident_seq_Y.prova, &g0_ident_seq_Y.livelli,
        &g0_ident_seq_Y.periodi);

      /* Outport: '<Root>/livello' incorporates:
       *  Outport: '<Root>/livelli'
       *  Outport: '<Root>/periodi'
       *  Outport: '<Root>/prova'
       */
      g0_ident_seq_Y.livello = 1U;
      g0_ident_seq_DW.n_per = 1U;
      if ((g0_ident_seq_Y.prova == ((uint8_t)4)) || (g0_ident_seq_Y.prova ==
           ((uint8_t)5))) {
        /* Outport: '<Root>/v_rif' incorporates:
         *  Outport: '<Root>/livello'
         */
        g0_ident_seq_Y.v_rif = g0_ident_seq_valore_livello(g0_ident_seq_Y.prova,
          1);

        /* Outport: '<Root>/omega_rif' incorporates:
         *  Outport: '<Root>/livello'
         */
        g0_ident_seq_Y.omega_rif = g0_ident_seq_omega_livello
          (g0_ident_seq_Y.prova, 1);

        /* Outport: '<Root>/freno_rif' incorporates:
         *  Outport: '<Root>/livello'
         */
        g0_ident_seq_Y.freno_rif = g0_ident_seq_freno_livello
          (g0_ident_seq_Y.prova, 1);
      } else {
        /* Outport: '<Root>/duty_r' incorporates:
         *  Outport: '<Root>/livello'
         */
        g0_ident_seq_Y.duty_r = g0_ident_seq_valore_livello(g0_ident_seq_Y.prova,
          1);

        /* Outport: '<Root>/duty_l' incorporates:
         *  Outport: '<Root>/duty_r'
         */
        g0_ident_seq_Y.duty_l = g0_ident_seq_Y.duty_r;
        if ((g0_ident_seq_Y.prova == ((uint8_t)6)) || (g0_ident_seq_Y.prova ==
             ((uint8_t)7))) {
          /* Outport: '<Root>/duty_l' */
          g0_ident_seq_Y.duty_l = 0.0F;
        }
      }

      /* Outport: '<Root>/registra' incorporates:
       *  Outport: '<Root>/prova'
       */
      g0_ident_seq_Y.registra = true;
    }
    break;

   case g0_ident_seq_IN_Corsa:
    if ((g0_ident_seq_U.ferma) || ((g0_ident_seq_Y.livello >=
          g0_ident_seq_Y.livelli) && (g0_ident_seq_DW.n_per >=
          g0_ident_seq_Y.periodi))) {
      g0_ident_seq_DW.is_c1_g0_ident_seq = g0_ident_seq_IN_Fine;

      /* Outport: '<Root>/duty_r' */
      g0_ident_seq_Y.duty_r = 0.0F;

      /* Outport: '<Root>/duty_l' */
      g0_ident_seq_Y.duty_l = 0.0F;

      /* Outport: '<Root>/v_rif' */
      g0_ident_seq_Y.v_rif = 0.0F;

      /* Outport: '<Root>/omega_rif' */
      g0_ident_seq_Y.omega_rif = 0.0F;

      /* Outport: '<Root>/freno_rif' */
      g0_ident_seq_Y.freno_rif = 0U;

      /* Outport: '<Root>/registra' */
      g0_ident_seq_Y.registra = false;

      /* Outport: '<Root>/livello' */
      g0_ident_seq_Y.livello = 0U;

      /* Outport: '<Root>/prova' */
      g0_ident_seq_Y.prova = 0U;

      /* Outport: '<Root>/livelli' */
      g0_ident_seq_Y.livelli = 0U;

      /* Outport: '<Root>/periodi' */
      g0_ident_seq_Y.periodi = 0U;

      /* Outport: '<Root>/fine' */
      g0_ident_seq_Y.fine = true;
    } else if (g0_ident_seq_DW.n_per >= g0_ident_seq_Y.periodi) {
      tmp = ((uint32_t)g0_ident_seq_Y.livello) + 1U;
      if ((((uint32_t)g0_ident_seq_Y.livello) + 1U) > ((uint32_t)255U)) {
        tmp = 255U;
      }

      /* Outport: '<Root>/livello' */
      g0_ident_seq_Y.livello = (uint8_t)tmp;
      g0_ident_seq_DW.n_per = 1U;
      if ((g0_ident_seq_Y.prova == ((uint8_t)4)) || (g0_ident_seq_Y.prova ==
           ((uint8_t)5))) {
        /* Outport: '<Root>/v_rif' incorporates:
         *  Outport: '<Root>/livello'
         */
        g0_ident_seq_Y.v_rif = g0_ident_seq_valore_livello(g0_ident_seq_Y.prova,
          g0_ident_seq_Y.livello);

        /* Outport: '<Root>/omega_rif' incorporates:
         *  Outport: '<Root>/livello'
         */
        g0_ident_seq_Y.omega_rif = g0_ident_seq_omega_livello
          (g0_ident_seq_Y.prova, g0_ident_seq_Y.livello);

        /* Outport: '<Root>/freno_rif' incorporates:
         *  Outport: '<Root>/livello'
         */
        g0_ident_seq_Y.freno_rif = g0_ident_seq_freno_livello
          (g0_ident_seq_Y.prova, g0_ident_seq_Y.livello);
      } else {
        /* Outport: '<Root>/duty_r' incorporates:
         *  Outport: '<Root>/livello'
         */
        g0_ident_seq_Y.duty_r = g0_ident_seq_valore_livello(g0_ident_seq_Y.prova,
          g0_ident_seq_Y.livello);

        /* Outport: '<Root>/duty_l' incorporates:
         *  Outport: '<Root>/duty_r'
         */
        g0_ident_seq_Y.duty_l = g0_ident_seq_Y.duty_r;
        if ((g0_ident_seq_Y.prova == ((uint8_t)6)) || (g0_ident_seq_Y.prova ==
             ((uint8_t)7))) {
          /* Outport: '<Root>/duty_l' */
          g0_ident_seq_Y.duty_l = 0.0F;
        }
      }
    } else {
      g0_ident_seq_DW.n_per = (uint16_t)((int32_t)(((int32_t)
        g0_ident_seq_DW.n_per) + 1));
    }
    break;

   default:
    /* Outport: '<Root>/fine' */
    /* case IN_Fine: */
    g0_ident_seq_Y.fine = true;
    d = ((g0_ident_seq_richiesta() == ((uint8_t)0)) && (!g0_ident_seq_U.ferma));
    if (d) {
      g0_ident_seq_DW.is_c1_g0_ident_seq = g0_ident_seq_IN_Attesa;
      g0_ident_se_enter_atomic_Attesa();
    }
    break;
  }

  /* End of Chart: '<Root>/Sequenza' */
}

/* Model initialize function */
void g0_ident_seq_initialize(void)
{
  /* Chart: '<Root>/Pulsante' */
  g0_ident_seq_DW.is_c3_g0_ident_seq = g0_ident_seq_IN_Bloccato;

  /* Chart: '<Root>/Sequenza' */
  g0_ident_seq_DW.is_c1_g0_ident_seq = g0_ident_seq_IN_Attesa;
  g0_ident_se_enter_atomic_Attesa();
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
