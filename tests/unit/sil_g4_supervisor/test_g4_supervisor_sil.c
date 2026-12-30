/**
 * @file    test_g4_supervisor_sil.c
 * @author  Giovanni Adinolfi (P2 - STM32G4)
 * @brief   Test SIL (Software-in-the-Loop) bit-exact per g4_supervisor (T32).
 *
 * Verifica la corrispondenza bit-a-bit su tutte le 11 uscite tra il modello
 * Simulink/Stateflow (g4_supervisor.slx) e il codice C intero puro generato da
 * Embedded Coder (firmware/stm32_g4/EmbeddedCoder/g4_supervisor/).
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "g4_supervisor.h"
#include "sil_vectors.h"

/**
 * @brief Esegue il confronto bit-exact su un singolo campione SIL.
 *
 * @param idx Indice del campione nel vettore di riferimento.
 * @param vec Puntatore al vettore di ingresso e uscite attese.
 * @return 0U se tutte le 11 uscite coincidono, 1U in caso di discrepanza.
 */
static uint8_t check_vector(uint32_t idx, const g4_sil_vec_t *vec)
{
    uint8_t fail = 0U;

    if (vec->reset_before != 0U) {
        (void)memset(&g4_supervisor_DW, 0, sizeof(g4_supervisor_DW));
        (void)memset(&g4_supervisor_U, 0, sizeof(g4_supervisor_U));
        (void)memset(&g4_supervisor_Y, 0, sizeof(g4_supervisor_Y));
        g4_supervisor_initialize();
    }

    g4_supervisor_U.selftest_ok       = vec->selftest_ok;
    g4_supervisor_U.estop_hw          = vec->estop_hw;
    g4_supervisor_U.esp32_alive       = vec->esp32_alive;
    g4_supervisor_U.h7_alive          = vec->h7_alive;
    g4_supervisor_U.joy_x             = vec->joy_x;
    g4_supervisor_U.joy_y             = vec->joy_y;
    g4_supervisor_U.joy_buttons       = vec->joy_buttons;
    g4_supervisor_U.joy_health        = vec->joy_health;
    g4_supervisor_U.sonar_front_mm    = vec->sonar_front_mm;
    g4_supervisor_U.sonar_left_mm     = vec->sonar_left_mm;
    g4_supervisor_U.sonar_right_mm    = vec->sonar_right_mm;
    g4_supervisor_U.sonar_valid_mask  = vec->sonar_valid_mask;
    g4_supervisor_U.tof_min_mm        = vec->tof_min_mm;
    g4_supervisor_U.tof_flags         = vec->tof_flags;
    g4_supervisor_U.pitch_cdeg        = vec->pitch_cdeg;
    g4_supervisor_U.v_left_mms        = vec->v_left_mms;
    g4_supervisor_U.v_right_mms       = vec->v_right_mms;
    g4_supervisor_U.batt_pct          = vec->batt_pct;
    g4_supervisor_U.temp_deci_c       = vec->temp_deci_c;
    g4_supervisor_U.sensor_fault_mask = vec->sensor_fault_mask;
    g4_supervisor_U.g0_fault_flags    = vec->g0_fault_flags;
    g4_supervisor_U.h7_cmd_v_mms      = vec->h7_cmd_v_mms;
    g4_supervisor_U.h7_cmd_w_mrads    = vec->h7_cmd_w_mrads;
    g4_supervisor_U.h7_mode           = vec->h7_mode;
    g4_supervisor_U.g0_alive          = vec->g0_alive;

    g4_supervisor_step();

    if (g4_supervisor_Y.v_cmd_mms != vec->exp_v_cmd_mms) {
        (void)printf("[FAIL] idx=%lu v_cmd_mms: got=%d exp=%d\n",
                     (unsigned long)idx, (int)g4_supervisor_Y.v_cmd_mms, (int)vec->exp_v_cmd_mms);
        fail = 1U;
    }
    if (g4_supervisor_Y.w_cmd_mrads != vec->exp_w_cmd_mrads) {
        (void)printf("[FAIL] idx=%lu w_cmd_mrads: got=%d exp=%d\n",
                     (unsigned long)idx, (int)g4_supervisor_Y.w_cmd_mrads, (int)vec->exp_w_cmd_mrads);
        fail = 1U;
    }
    if (g4_supervisor_Y.brake_mode != vec->exp_brake_mode) {
        (void)printf("[FAIL] idx=%lu brake_mode: got=%u exp=%u\n",
                     (unsigned long)idx, (unsigned)g4_supervisor_Y.brake_mode, (unsigned)vec->exp_brake_mode);
        fail = 1U;
    }
    if (g4_supervisor_Y.fsm_state != vec->exp_fsm_state) {
        (void)printf("[FAIL] idx=%lu fsm_state: got=%u exp=%u\n",
                     (unsigned long)idx, (unsigned)g4_supervisor_Y.fsm_state, (unsigned)vec->exp_fsm_state);
        fail = 1U;
    }
    if (g4_supervisor_Y.op_mode != vec->exp_op_mode) {
        (void)printf("[FAIL] idx=%lu op_mode: got=%u exp=%u\n",
                     (unsigned long)idx, (unsigned)g4_supervisor_Y.op_mode, (unsigned)vec->exp_op_mode);
        fail = 1U;
    }
    if (g4_supervisor_Y.drive_mode != vec->exp_drive_mode) {
        (void)printf("[FAIL] idx=%lu drive_mode: got=%u exp=%u\n",
                     (unsigned long)idx, (unsigned)g4_supervisor_Y.drive_mode, (unsigned)vec->exp_drive_mode);
        fail = 1U;
    }
    if (g4_supervisor_Y.degraded_level != vec->exp_degraded_level) {
        (void)printf("[FAIL] idx=%lu degraded_level: got=%u exp=%u\n",
                     (unsigned long)idx, (unsigned)g4_supervisor_Y.degraded_level, (unsigned)vec->exp_degraded_level);
        fail = 1U;
    }
    if (g4_supervisor_Y.h7_isolated != vec->exp_h7_isolated) {
        (void)printf("[FAIL] idx=%lu h7_isolated: got=%u exp=%u\n",
                     (unsigned long)idx, (unsigned)g4_supervisor_Y.h7_isolated, (unsigned)vec->exp_h7_isolated);
        fail = 1U;
    }
    if (g4_supervisor_Y.h7_disagree_cnt != vec->exp_h7_disagree_cnt) {
        (void)printf("[FAIL] idx=%lu h7_disagree_cnt: got=%u exp=%u\n",
                     (unsigned long)idx, (unsigned)g4_supervisor_Y.h7_disagree_cnt, (unsigned)vec->exp_h7_disagree_cnt);
        fail = 1U;
    }
    if (g4_supervisor_Y.estop_req != vec->exp_estop_req) {
        (void)printf("[FAIL] idx=%lu estop_req: got=%u exp=%u\n",
                     (unsigned long)idx, (unsigned)g4_supervisor_Y.estop_req, (unsigned)vec->exp_estop_req);
        fail = 1U;
    }
    if (g4_supervisor_Y.fault_code != vec->exp_fault_code) {
        (void)printf("[FAIL] idx=%lu fault_code: got=%u exp=%u\n",
                     (unsigned long)idx, (unsigned)g4_supervisor_Y.fault_code, (unsigned)vec->exp_fault_code);
        fail = 1U;
    }

    return fail;
}

/**
 * @brief Entry point della suite SIL g4_supervisor.
 *
 * @return EXIT_SUCCESS se tutti i vettori passano bit-exact, EXIT_FAILURE altrimenti.
 */
int main(void)
{
    uint32_t i;
    uint32_t failures = 0U;
    int rc = EXIT_FAILURE;

    for (i = 0U; i < G4_SIL_VECTOR_COUNT; i++) {
        if (check_vector(i, &g4_sil_vectors[i]) != 0U) {
            failures++;
        }
    }

    if (failures == 0U) {
        (void)printf("SIL g4_supervisor: %u/%u PASS (bit-exact su 11 uscite, 0 errori)\n",
                     (unsigned)G4_SIL_VECTOR_COUNT, (unsigned)G4_SIL_VECTOR_COUNT);
        rc = EXIT_SUCCESS;
    } else {
        (void)printf("SIL g4_supervisor: %lu/%u FAIL\n",
                     (unsigned long)failures, (unsigned)G4_SIL_VECTOR_COUNT);
    }

    return rc;
}
