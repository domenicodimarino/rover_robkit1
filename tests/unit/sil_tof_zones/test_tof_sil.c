/**
 * @file test_tof_sil.c
 * @author Giovanni Adinolfi (P2 - STM32G4)
 * @brief Verifica Software-in-the-Loop (SIL) del codice C rientrante auto-generato
 *        da Embedded Coder per rover_tof_zones.slx (T24 – STM32H7).
 *
 * Confronta bit-a-bit tutte e 7 le uscite del modello Simulink (260 frame
 * estratti dai 6 scenari CSV conformi a docs/specs/log_format.md Sez. 3.2)
 * contro l'esecuzione del codice C generato in firmware/stm32_h7/EmbeddedCoder/rover_tof_zones/.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "rover_tof_zones.h"
#include "sil_vectors.h"

/**
 * @brief Reinizializza lo stato rientrante del modello tra episodi SIL indipendenti.
 * @param rtm Puntatore alla struttura RT_MODEL rientrante.
 * @param dw  Puntatore allo stato DWork rientrante associato a rtm.
 */
static void reset_tof_instance(RT_MODEL_rover_tof_zones_T *rtm,
                               DW_rover_tof_zones_T *dw)
{
    uint16_t init_z[SIL_TOF_CELLS];
    uint32_t init_mlo = 0U;
    uint32_t init_mhi = 0U;
    uint16_t out_front = 0U;
    uint16_t out_left = 0U;
    uint16_t out_right = 0U;
    uint16_t out_cliff = 0U;
    uint8_t out_flags = 0U;
    uint8_t out_action = 0U;
    uint8_t out_brake = 0U;

    (void)memset(rtm, 0, sizeof(*rtm));
    (void)memset(dw, 0, sizeof(*dw));
    (void)memset(init_z, 0, sizeof(init_z));
    rtm->dwork = dw;

    rover_tof_zones_initialize(rtm,
                               init_z,
                               &init_mlo,
                               &init_mhi,
                               &out_front,
                               &out_left,
                               &out_right,
                               &out_cliff,
                               &out_flags,
                               &out_action,
                               &out_brake);
}

/**
 * @brief Entry point della verifica SIL per rover_tof_zones.
 * @return 0 se tutti i 260 frame coincidono bit-a-bit con Simulink, 1 altrimenti.
 */
int main(void)
{
    RT_MODEL_rover_tof_zones_T rtm;
    DW_rover_tof_zones_T dw;
    uint16_t out_front = 0U;
    uint16_t out_left = 0U;
    uint16_t out_right = 0U;
    uint16_t out_cliff = 0U;
    uint8_t out_flags = 0U;
    uint8_t out_action = 0U;
    uint8_t out_brake = 0U;
    uint32_t pass_cnt = 0U;
    uint32_t fail_cnt = 0U;
    uint32_t idx = 0U;
    int exit_code = 1;

    reset_tof_instance(&rtm, &dw);

    for (idx = 0U; idx < SIL_TOF_LEN; idx++) {
        uint16_t z_buf[SIL_TOF_CELLS];
        const sil_tof_vec_t *vec = &k_sil_tof[idx];

        if (vec->reset_before != 0U) {
            reset_tof_instance(&rtm, &dw);
        }

        (void)memcpy(z_buf, vec->z_mm, sizeof(z_buf));

        rover_tof_zones_step(&rtm,
                             z_buf,
                             vec->valid_mask_lo,
                             vec->valid_mask_hi,
                             &out_front,
                             &out_left,
                             &out_right,
                             &out_cliff,
                             &out_flags,
                             &out_action,
                             &out_brake);

        if ((out_front == vec->exp_front_mm) &&
            (out_left == vec->exp_left_mm) &&
            (out_right == vec->exp_right_mm) &&
            (out_cliff == vec->exp_cliff_max_mm) &&
            (out_flags == vec->exp_flags) &&
            (out_action == vec->exp_action) &&
            (out_brake == vec->exp_brake_mode)) {
            pass_cnt++;
        } else {
            fail_cnt++;
            (void)printf("[FAIL] frame %u: got (F=%u L=%u R=%u C=%u fl=0x%02X act=%u brk=%u) "
                         "exp (F=%u L=%u R=%u C=%u fl=0x%02X act=%u brk=%u)\n",
                         (unsigned int)idx,
                         (unsigned int)out_front,
                         (unsigned int)out_left,
                         (unsigned int)out_right,
                         (unsigned int)out_cliff,
                         (unsigned int)out_flags,
                         (unsigned int)out_action,
                         (unsigned int)out_brake,
                         (unsigned int)vec->exp_front_mm,
                         (unsigned int)vec->exp_left_mm,
                         (unsigned int)vec->exp_right_mm,
                         (unsigned int)vec->exp_cliff_max_mm,
                         (unsigned int)vec->exp_flags,
                         (unsigned int)vec->exp_action,
                         (unsigned int)vec->exp_brake_mode);
        }
    }

    rover_tof_zones_terminate(&rtm);

    (void)printf("[SIL] rover_tof_zones : %u/%u PASS (bit-exact su 7 uscite)\n",
                 (unsigned int)pass_cnt,
                 (unsigned int)SIL_TOF_LEN);

    if (fail_cnt == 0U) {
        (void)printf("[SIL] ESITO GLOBALE: PASS (codice C rientrante equivalente a Simulink)\n");
        exit_code = 0;
    } else {
        (void)printf("[SIL] ESITO GLOBALE: FAIL (%u mismatch)\n", (unsigned int)fail_cnt);
    }

    return exit_code;
}
