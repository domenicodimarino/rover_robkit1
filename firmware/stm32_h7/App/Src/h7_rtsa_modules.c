/**
 * @file    h7_rtsa_modules.c
 * @author  Edmondo Battipaglia (P1 - STM32H7)
 * @brief   Moduli veri al posto dei carichi finti dello stub RTSA, con la loro durata.
 *
 * La durata e' il massimo osservato su ingressi casuali: non e' un WCET dimostrato.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "h7_rtsa_modules.h"

#if (H7_RTSA_STUB == 1) && (H7_RTSA_REAL >= 1)

#include <stdbool.h>

#include "H7_Rover_Controller/H7_Rover_Controller.h"
#include "main.h"
#include "rover_tof_zones/rover_tof_zones.h"

#define SUP_STEPS       200000U
#define SUP_STOP_STEPS      50U   /* FAULT_STOP non si lascia: dopo un po' si riparte da capo. */
#define SUP_INPUTS          14U
#define TOF_FRAMES       20000U
#define COLD_EVERY           4U   /* Una misura ogni 4 a I-Cache vuota. */
#define ZONES               64U
#define ALL_VALID   0xFFFFFFFFU

volatile h7_modules_result_t g_h7_modules;

static RT_MODEL_H7_Rover_Controller_T s_sup;
static ExtU_H7_Rover_Controller_T     s_sup_u;
static ExtY_H7_Rover_Controller_T     s_sup_y;

static RT_MODEL_rover_tof_zones_T s_tof;
static uint16_t s_zones[ZONES];
static uint32_t s_mask_lo = ALL_VALID;
static uint32_t s_mask_hi = ALL_VALID;
static uint16_t s_front;
static uint16_t s_left;
static uint16_t s_right;
static uint16_t s_cliff;
static uint8_t  s_flags;
static uint8_t  s_action;
static uint8_t  s_brake;

static uint32_t random_next(void)
{
  static uint32_t s_random = 0x1234ABCDU;

  s_random ^= s_random << 13U;
  s_random ^= s_random >> 17U;
  s_random ^= s_random << 5U;
  return s_random;
}

static uint32_t random_below(uint32_t limit)
{
  return (random_next() >> 8U) % limit;
}

static void time_add(volatile h7_module_time_t *time, uint32_t cyc, bool cold)
{
  time->runs++;
  if (cyc < time->min_cyc)
  {
    time->min_cyc = cyc;
  }
  if (cold)
  {
    if (cyc > time->max_cold_cyc)
    {
      time->max_cold_cyc = cyc;
    }
  }
  else
  {
    if (cyc > time->max_warm_cyc)
    {
      time->max_warm_cyc = cyc;
    }
  }
}

/* --- Supervisore --------------------------------------------------------------------------- */

static void sup_start(void)
{
  static DW_H7_Rover_Controller_T s_sup_dw;

  s_sup.dwork = &s_sup_dw;
  H7_Rover_Controller_initialize(&s_sup, &s_sup_u, &s_sup_y);
}

static void sup_inputs_ok(void)
{
  s_sup_u.tof_fault = false;
  s_sup_u.mag_fault = false;
  s_sup_u.imu_fault = false;
  s_sup_u.enc_fault = false;
  s_sup_u.motor_fault = false;
  s_sup_u.driver_fault = false;
  s_sup_u.g4_msg_valid = true;
  s_sup_u.g4_sonar_ok = true;
  s_sup_u.esp_msg_valid = true;
  s_sup_u.batt_pct = 80U;
  s_sup_u.temp_c = 25.0F;
  s_sup_u.selftest_done = true;
  s_sup_u.double_click = false;
  s_sup_u.joypad_ok = true;
}

/* Cambia un ingresso. I guasti sono rari, cosi' si visitano anche i modi non bloccati. */
static void sup_input_random(uint32_t input)
{
  const bool rare = (random_below(12U) == 0U);
  const bool often = (random_below(2U) == 0U);

  switch (input)
  {
    case 0U:  s_sup_u.tof_fault = rare;                              break;
    case 1U:  s_sup_u.mag_fault = rare;                              break;
    case 2U:  s_sup_u.imu_fault = rare;                              break;
    case 3U:  s_sup_u.enc_fault = rare;                              break;
    case 4U:  s_sup_u.motor_fault = (random_below(60U) == 0U);       break;
    case 5U:  s_sup_u.driver_fault = (random_below(60U) == 0U);      break;
    case 6U:  s_sup_u.g4_msg_valid = !rare;                          break;
    case 7U:  s_sup_u.g4_sonar_ok = !rare;                           break;
    case 8U:  s_sup_u.esp_msg_valid = !rare;                         break;
    case 9U:  s_sup_u.batt_pct = (uint8_t)random_below(101U);        break;
    case 10U: s_sup_u.temp_c = (float)random_below(100U);            break;
    case 11U: s_sup_u.selftest_done = !rare;                         break;
    case 12U: s_sup_u.double_click = often;                          break;
    default:  s_sup_u.joypad_ok = !rare;                             break;
  }
}

static void sup_measure(void)
{
  uint32_t hold = 0U;
  uint32_t stopped = SUP_STOP_STEPS;

  for (uint32_t i = 0U; i < SUP_STEPS; i++)
  {
    const bool cold = ((i % COLD_EVERY) == 0U);
    uint32_t start;
    uint32_t end;

    if (stopped >= SUP_STOP_STEPS)
    {
      stopped = 0U;
      sup_start();
      sup_inputs_ok(); /* Dopo: l'inizializzazione azzera anche gli ingressi. */
      hold = random_below(8U);
    }
    if (hold == 0U)
    {
      sup_input_random(random_below(SUP_INPUTS));
      /* A volte tutto fermo per piu' di 100 passi, la conferma piu' lunga del modello. */
      hold = (random_below(20U) == 0U) ? 130U : random_below(8U);
    }
    else
    {
      hold--;
    }

    __disable_irq();
    if (cold)
    {
      SCB_InvalidateICache();
    }
    start = DWT->CYCCNT;
    H7_Rover_Controller_step(&s_sup, &s_sup_u, &s_sup_y);
    end = DWT->CYCCNT;
    __enable_irq();

    time_add(&g_h7_modules.supervisor, end - start, cold);
    g_h7_modules.mode_runs[(uint32_t)s_sup_y.h7_mode & 3U]++;
    if (s_sup_y.h7_mode == H7Mode_FAULT_STOP)
    {
      stopped++;
    }
  }
}

void h7_rtsa_modules_supervision(uint32_t phase)
{
  sup_inputs_ok();
  if (phase == 1U)
  {
    s_sup_u.g4_msg_valid = false;
  }
  else if (phase >= 2U)
  {
    s_sup_u.esp_msg_valid = false;
  }
  else
  {
    /* Fase NORMAL: tutto a posto. */
  }
  H7_Rover_Controller_step(&s_sup, &s_sup_u, &s_sup_y);
  if (phase < 4U)
  {
    g_h7_modules.last_mode[phase] = (uint32_t)s_sup_y.h7_mode;
  }
  g_h7_modules.task_supervisor_runs++;
}

/* --- Zone del ToF ---------------------------------------------------------------------------- */

static void tof_step(void)
{
  rover_tof_zones_step(&s_tof, s_zones, s_mask_lo, s_mask_hi, &s_front, &s_left, &s_right,
                       &s_cliff, &s_flags, &s_action, &s_brake);
}

/* Fotogrammi di tipo diverso: lontano, misto, vicino, quasi vuoto e in discesa. */
static void tof_frame_random(void)
{
  const uint32_t kind = random_below(5U);

  for (uint32_t i = 0U; i < ZONES; i++)
  {
    uint32_t z;

    if (kind == 0U)
    {
      z = 1000U + random_below(3500U);
    }
    else if (kind == 1U)
    {
      z = random_below(4500U);
    }
    else if (kind == 4U)
    {
      z = 4000U - (i * 60U); /* Ogni zona aggiorna il minimo. */
    }
    else
    {
      z = 20U + random_below(200U);
    }
    s_zones[i] = (uint16_t)z;
  }
  s_mask_lo = ALL_VALID;
  s_mask_hi = ALL_VALID;
  if (kind == 1U)
  {
    s_mask_lo = random_next();
    s_mask_hi = random_next();
  }
  else if (kind == 3U)
  {
    s_mask_lo = random_next() & random_next() & random_next();
    s_mask_hi = random_next() & random_next() & random_next();
  }
  else
  {
    /* Tutte le zone valide. */
  }
}

static void tof_measure(void)
{
  static DW_rover_tof_zones_T s_tof_dw;

  s_tof.dwork = &s_tof_dw;
  rover_tof_zones_initialize(&s_tof, s_zones, &s_mask_lo, &s_mask_hi, &s_front, &s_left,
                             &s_right, &s_cliff, &s_flags, &s_action, &s_brake);
  for (uint32_t i = 0U; i < TOF_FRAMES; i++)
  {
    const bool cold = ((i % COLD_EVERY) == 0U);
    uint32_t start;
    uint32_t end;

    tof_frame_random();
    __disable_irq();
    if (cold)
    {
      SCB_InvalidateICache();
    }
    start = DWT->CYCCNT;
    tof_step();
    end = DWT->CYCCNT;
    __enable_irq();
    time_add(&g_h7_modules.tof_zones, end - start, cold);
  }
}

void h7_rtsa_modules_tof(void)
{
  /* Un valore che cambia: fotogrammi tutti uguali sarebbero un sensore bloccato. */
  s_zones[0] = (uint16_t)(1000U + (g_h7_modules.task_tof_runs % 100U));
  tof_step();
  g_h7_modules.task_tof_runs++;
}

/* --- Avvio ----------------------------------------------------------------------------------- */

void h7_rtsa_modules_init(void)
{
  uint32_t start;

  g_h7_modules.level = (uint32_t)H7_RTSA_REAL;
  g_h7_modules.supervisor.min_cyc = UINT32_MAX;
  g_h7_modules.tof_zones.min_cyc = UINT32_MAX;
  start = DWT->CYCCNT;
  g_h7_modules.overhead_cyc = DWT->CYCCNT - start;

  sup_measure();
  tof_measure();

  /* Stato pulito per i task. */
  sup_inputs_ok();
  sup_start();
  for (uint32_t i = 0U; i < ZONES; i++)
  {
    s_zones[i] = 2000U;
  }
  s_mask_lo = ALL_VALID;
  s_mask_hi = ALL_VALID;
  g_h7_modules.magic = H7_MODULES_MAGIC;
}

#endif /* H7_RTSA_STUB == 1 && H7_RTSA_REAL >= 1 */
