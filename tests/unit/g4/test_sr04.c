/**
 * @file    test_sr04.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Unit test host per sr04.c + integrazione con g4_sonar_sched.c (zona cieca, spazio aperto, guasto HW).
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Mini Rover Team
 */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "sr04.h"
#include "g4_sonar_sched.h"

uint32_t SystemCoreClock = 1000000U;
stub_coredebug_t g_stub_coredebug;
stub_dwt_t g_stub_dwt;
uint32_t g_stub_trig_high_cnt = 0U;
uint32_t g_stub_trig_low_cnt = 0U;

static int g_pass = 0;
static int g_fail = 0;

static void check(int cond, const char *msg)
{
    if (cond) {
        g_pass++;
    } else {
        g_fail++;
        (void)printf("[FAIL] %s\n", msg);
    }
}

static g4_sonar_read_status_t map_sr04_status(sr04_status_t st)
{
    g4_sonar_read_status_t out = G4_SONAR_READ_HW_FAULT;

    if (st == SR04_STATUS_VALID) {
        out = G4_SONAR_READ_VALID;
    } else if (st == SR04_STATUS_OPEN_SPACE) {
        out = G4_SONAR_READ_OPEN_SPACE;
    } else {
        out = G4_SONAR_READ_HW_FAULT;
    }

    return out;
}

static void sim_echo_pulse(sr04_t *dev, TIM_HandleTypeDef *htim, uint32_t t_rise, uint32_t width_us)
{
    sr04_trigger(dev);
    htim->captured_value = t_rise;
    sr04_read_distance(dev);
    htim->captured_value = (t_rise + width_us) & 0xFFFFU;
    sr04_read_distance(dev);
}

static void test_sr04_nominal_open_space_and_fault(void)
{
    GPIO_TypeDef gpio = {0U};
    TIM_HandleTypeDef htim = {0};
    sr04_t dev = {0};
    g4_sonar_sched_t sched;

    htim.Init.Period = 0xFFFFU;
    dev.trig_port = &gpio;
    dev.trig_pin = 1U;
    dev.echo_htim = &htim;
    dev.echo_channel = TIM_CHANNEL_1;
    dev.offset_mm = 0;

    sr04_init(&dev);
    g4_sonar_sched_init(&sched);

    check(htim.ic_started == 1U, "sr04_init avvia Input Capture");
    check((g_stub_coredebug.DEMCR & CoreDebug_DEMCR_TRCENA_Msk) != 0U, "sr04_init abilita TRCENA");
    check(sr04_get_slot_status(NULL) == SR04_STATUS_HW_FAULT, "sr04_get_slot_status(NULL) -> HW_FAULT");

    /* 1. Ostacolo nominale (~1000 mm -> width_us = 5831 us) con wraparound TIM16 */
    sim_echo_pulse(&dev, &htim, 64000U, 5831U);
    check(sr04_get_slot_status(&dev) == SR04_STATUS_VALID, "ostacolo 1 m -> VALID");
    check((dev.distance >= 995U) && (dev.distance <= 1005U), "distanza ~1000 mm con wrap TIM16");

    /* 2. Spazio aperto: eco completata oltre 4000 mm (38000 us) -> OPEN_SPACE, sensore sano */
    sim_echo_pulse(&dev, &htim, 100U, 38000U);
    check(sr04_get_slot_status(&dev) == SR04_STATUS_OPEN_SPACE, "eco 38 ms da lontano -> OPEN_SPACE");
    check(dev.distance == G4_SONAR_MAX_VALID_MM, "eco 38 ms clamped a 4000 mm");

    /* 3. Spazio aperto: fronte salita visto ma eco non rientra entro slot 40 ms -> OPEN_SPACE */
    sr04_trigger(&dev);
    htim.captured_value = 500U;
    sr04_read_distance(&dev);
    check(sr04_get_slot_status(&dev) == SR04_STATUS_OPEN_SPACE, "impulso > 40 ms da lontano -> OPEN_SPACE");

    /* 4. Nessun fronte ECHO dopo trigger (sensore scollegato) -> HW_FAULT -> 5x fault */
    for (uint8_t i = 0U; i < G4_SONAR_FAULT_CONSEC_TO; i++) {
        sr04_trigger(&dev);
        sr04_status_t st = sr04_get_slot_status(&dev);
        check(st == SR04_STATUS_HW_FAULT, "nessun fronte ECHO -> HW_FAULT");
        g4_sonar_sched_record_status(&sched, G4_SONAR_ID_FRONT, map_sr04_status(st),
                                     (uint16_t)dev.distance, false, 100U + (uint32_t)i * 40U);
    }
    check((sched.sonar_health & G4_SONAR_HEALTH_FRONT_BIT) == 0U, "5x HW_FAULT -> sonar_health FRONT = 0");
}

static void test_sr04_blind_zone_contact_obstacle(void)
{
    GPIO_TypeDef gpio = {0U};
    TIM_HandleTypeDef htim = {0};
    sr04_t dev = {0};
    g4_sonar_sched_t sched;

    htim.Init.Period = 0xFFFFU;
    dev.trig_port = &gpio;
    dev.trig_pin = 1U;
    dev.echo_htim = &htim;
    dev.echo_channel = TIM_CHANNEL_2;
    dev.offset_mm = 0;

    sr04_init(&dev);
    g4_sonar_sched_init(&sched);

    /* Ostacolo vicino a ~60 mm (width_us = 350 us -> 350*343/2000 = 60 mm < 80 mm zona cieca) */
    sim_echo_pulse(&dev, &htim, 1000U, 350U);
    check(dev.distance == 60U, "ostacolo a 60 mm misurato correttamente");
    check(sr04_get_slot_status(&dev) == SR04_STATUS_VALID, "ostacolo 60 mm -> VALID");
    g4_sonar_sched_record_status(&sched, G4_SONAR_ID_FRONT, map_sr04_status(sr04_get_slot_status(&dev)),
                                 (uint16_t)dev.distance, false, 100U);

    /* Caso A (review #34): eco di 38 ms completa entro lo slot in zona cieca -> resta 60 mm VALID */
    sim_echo_pulse(&dev, &htim, 1000U, 38000U);
    check(dev.distance == 60U, "zona cieca + eco 38 ms mantiene 60 mm");
    check(sr04_get_slot_status(&dev) == SR04_STATUS_VALID, "zona cieca + eco 38 ms -> VALID");

    /* Caso B (review #34): eco > 40 ms (solo fronte salita visto nello slot) in zona cieca -> resta 60 mm VALID! */
    for (uint8_t i = 0U; i < 20U; i++) {
        sr04_trigger(&dev);
        htim.captured_value = 2000U;
        sr04_read_distance(&dev);
        sr04_status_t st = sr04_get_slot_status(&dev);
        check(st == SR04_STATUS_VALID, "zona cieca + impulso > 40 ms -> VALID (non OPEN_SPACE)");
        g4_sonar_sched_record_status(&sched, G4_SONAR_ID_FRONT, map_sr04_status(st),
                                     (uint16_t)dev.distance, false, 200U + (uint32_t)i * 40U);
        check(g4_sonar_sched_get_can_mm(&sched, G4_SONAR_ID_FRONT) == 60U,
              "zona cieca + impulso > 40 ms mantiene 60 mm in scheduler");
        check((sched.sonar_health & G4_SONAR_HEALTH_FRONT_BIT) != 0U,
              "zona cieca mantiene sonar sano");
    }
}

int main(void)
{
    test_sr04_nominal_open_space_and_fault();
    test_sr04_blind_zone_contact_obstacle();

    (void)printf("Unit test sr04 host: %d asserzioni eseguite, %d fallite.\n", g_pass, g_fail);
    return (g_fail == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}
