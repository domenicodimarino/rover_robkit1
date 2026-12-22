function p = g4_supervisor_params()
% G4_SUPERVISOR_PARAMS Parametri interi del supervisore STM32G4 (T32 - ESD).
%
% Tutti i parametri sono definiti in aritmetica intera pura (mm, mm/s, mrad/s,
% cdeg, 0.1 C, tick da 20 ms) allineati a firmware/common/inc/rover_params.h,
% firmware/common/rover.dbc e ai contratti esterni di H7Mode/DriveMode.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    % Periodo del task supervisore G4 [s] (20 ms = 50 Hz, ROVER_PERIOD_SUPERVISOR_MS)
    p.ts_s = 0.02;

    % Geometria cinematica (rover_params.h: ROVER_WHEEL_BASE_MM = 135 mm)
    p.wheel_base_mm       = int32(135);   % Carreggiata congelata T23 / rover_params.h

    % Velocita [mm/s] e rotazione [mrad/s] (rover_params.h)
    p.v_max_mms           = int16(250);   % ROVER_V_MAX_MMS
    p.v_deg_l1_mms        = int16(120);   % ROVER_V_DEGRADED_L1_MMS
    p.v_deg_l2_mms        = int16(100);   % ROVER_V_DEGRADED_L2_MMS
    p.v_rev_combo_mms     = int16(100);   % Retromarcia diretta max 0.10 m/s
    p.v_auto_mms          = int16(180);   % Velocita crociera guida autonoma
    p.w_max_mrads         = int16(2000);  % ROVER_OMEGA_MAX_MRADS
    p.w_turn_mrads        = int16(1200);  % Velocita rotazione evitamento/svolta
    p.w_auto_avoid_mrads  = int16(800);   % Sterzata evitamento ostacolo in movimento
    p.v_stop_eps_mms      = int16(15);    % Soglia ruote ferme [mm/s]

    % Soglie ostacoli [mm] (rover_params.h + Spec v1.7 Sez. 4.3)
    p.sonar_smooth_mm     = uint16(1000); % ROVER_SONAR_SMOOTH_STOP_MM
    p.sonar_emerg_mm      = uint16(750);  % ROVER_SONAR_EMERG_STOP_MM
    p.sonar_sudden_mm     = uint16(700);  % ROVER_SONAR_SUDDEN_MM
    p.sonar_sudden_dmm    = uint16(300);  % ROVER_SONAR_SUDDEN_DELTA_MM (calo >= 30 cm)
    p.sonar_side_block_mm = uint16(500);  % Blocco sterzata manuale verso lato < 50 cm
    p.sonar_mov_min_mm    = uint16(1500); % ROVER_SONAR_MOVING_MIN_MM
    p.sonar_mov_max_mm    = uint16(3000); % ROVER_SONAR_MOVING_MAX_MM
    p.tof_stop_mm         = uint16(150);  % ROVER_TOF_STOP_MM

    % Assetto, temperatura e batteria (rover_params.h + isteresi allineata a H7 PR #21)
    p.pitch_limit_cdeg    = int16(2000);  % ROVER_PITCH_LIMIT_CDEG (+/-20.0 deg)
    p.temp_warn_dc        = int16(450);   % ROVER_TEMP_WARN_DECI_C (45.0 C)
    p.temp_warn_clear_dc  = int16(400);   % Isteresi rientro temp (40.0 C per 3 s)
    p.temp_crit_dc        = int16(550);   % ROVER_TEMP_CRIT_DECI_C (55.0 C)
    p.batt_warn_pct       = uint8(25);    % ROVER_BATT_WARN_PCT
    p.batt_warn_clear_pct = uint8(30);    % Isteresi rientro batt (30% per 2 s)
    p.batt_crit_pct       = uint8(10);    % ROVER_BATT_CRIT_PCT

    % Contatori temporali in cicli da 20 ms (50 Hz)
    p.init_timeout_ticks  = uint16(100);  % 2.0 s
    p.hb_loss_ticks       = uint16(5);    % 100 ms (5 cicli) perdita heartbeat H7/ESP32
    p.g0_loss_ticks       = uint16(13);   % 260 ms (>= 250 ms) assenza 0x040 G0 muto (Spec v1.7 Sez. 4.6)
    p.deg_recover_ticks   = uint16(50);   % 1.0 s senza guasti -> OPERATIONAL
    p.temp_warn_ticks     = uint16(150);  % 3.0 s
    p.temp_crit_ticks     = uint16(250);  % 5.0 s
    p.batt_hold_ticks     = uint16(100);  % 2.0 s
    p.turn_180_ticks      = uint16(80);   % ~1.6 s a 2000 mrad/s (~pi rad)
    p.avoid_min_45_ticks  = uint16(33);   % 0.66 s a 1200 mrad/s (~792 mrad = 45.4 deg >= 45 deg)
    p.mov_win_min_ticks   = uint16(8);    % 160 ms (1 giro completo F-L-F-R)
    p.mov_win_max_ticks   = uint16(150);  % 3.0 s max a 3 m (scalato: d_mm / 20 -> 1.5 s a 1.5 m .. 3.0 s a 3 m)
    p.disagree_max_cycles = uint8(3);     % ROVER_MAX_BAD_CYCLES (Spec. Sez. 4.5)

    % Consenso H7 <-> G4 (rover_params.h)
    p.cons_dv_mms         = int16(30);    % ROVER_CONSENSUS_DV_MMS
    p.cons_dw_mrads       = int16(250);   % ROVER_CONSENSUS_DW_MRADS

    % Enum op_mode (rover_op_mode_t)
    p.op_init             = uint8(0);
    p.op_normal           = uint8(1);
    p.op_deg_l1           = uint8(2);
    p.op_deg_l2           = uint8(3);
    p.op_stop             = uint8(4);

    % Enum fsm_state (allineato a H7Mode PR #21)
    p.fsm_init            = uint8(0);
    p.fsm_operational     = uint8(1);
    p.fsm_degraded        = uint8(2);
    p.fsm_fault_stop      = uint8(3);

    % Enum drive_mode (allineato a DriveMode PR #21)
    p.drive_manual        = uint8(0);
    p.drive_autonomous    = uint8(1);

    % Enum brake_mode (rover_brake_mode_t)
    p.brake_none          = uint8(0);
    p.brake_smooth        = uint8(1);
    p.brake_emergency     = uint8(2);
end
