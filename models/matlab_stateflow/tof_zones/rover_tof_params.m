function p = rover_tof_params()
% ROVER_TOF_PARAMS Parametri del modulo percezione ToF 8x8 a 3 zone + cliff (T24 – STM32H7).
%
% Tutti i parametri sono allineati a:
%   - firmware/common/inc/rover_params.h (ROVER_TOF_STOP_MM, ROVER_TOF_CLIFF_MM, rover_brake_mode_t)
%   - firmware/common/rover.dbc (H7_TOF_DIST 0x030, H7_ATTITUDE_TOF 0x031)
%   - docs/specs/log_format.md Sez. 3.2 (matrice 8x8 row-major, valid_mask_lo/hi)
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    % Periodo nominale VL53L8CX in modalita 8x8 (~15 Hz -> 67 ms, come in log_format.md)
    p.ts_s               = 0.067;

    % Dimensioni matrice VL53L8CX (row-major: idx = row * 8 + col)
    p.grid_rows          = uint8(8);
    p.grid_cols          = uint8(8);
    p.grid_cells         = uint8(64);

    % Partizione spaziale (0-based):
    %   - Righe 0..5: campo ostacoli frontali/laterali (Left col 0..1, Front col 2..5, Right col 6..7)
    %   - Righe 6..7, col 2..5: fascia pavimento frontale per rilevamento vuoto/scalino (cliff)
    p.obs_row_end        = uint8(5);
    p.left_col_end       = uint8(1);
    p.front_col_start    = uint8(2);
    p.front_col_end      = uint8(5);
    p.right_col_start    = uint8(6);
    p.cliff_row_start    = uint8(6);

    % Soglie fisiche di sicurezza [mm] (rover_params.h)
    p.tof_stop_mm        = uint16(150);   % ROVER_TOF_STOP_MM (arresto ostacolo frontale/laterale)
    p.tof_low_obs_mm     = uint16(150);   % Soglia ostacolo basso su fascia righe 6..7 (tarabile su log reali H7)
    p.tof_cliff_mm       = uint16(250);   % ROVER_TOF_CLIFF_MM (rilevamento vuoto/scalino)
    p.tof_max_range_mm   = uint16(4000);  % Range massimo H7_TOF_DIST in rover.dbc [0..4000]
    p.tof_invalid_mm     = uint16(65535); % Sentinella log_format.md Sez. 3.2

    % Robustezza spaziale e temporale (anti-speckle + debounce fault Sez. 4.6)
    p.cliff_min_cells     = uint8(4);     % Almeno 4 celle su 8 nella fascia pavimento (>250 mm o invalide)
    p.min_valid_total     = uint8(4);     % Sotto 4 celle valide su 64 -> frame non valido
    p.fault_consec_frames = uint8(3);     % Frame invalidi consecutivi per confermare guasto ToF
    p.stuck_max_frames    = uint8(15);    % Frame identici consecutivi (~1 s @ 15 Hz) -> valori bloccati (Sez. 4.6)

    % Bitmask H7_ATTITUDE_TOF.tof_flags (uint8, allineato a g4_supervisor e H7)
    % Nota: 0x00 significa "ToF non affidabile" (bit 0 = 0)
    p.flag_valid         = uint8(1);      % Bit 0 (0x01): ToF funzionante e frame valido
    p.flag_obs_left      = uint8(2);      % Bit 1 (0x02): ostacolo Left  <= 150 mm
    p.flag_obs_right     = uint8(4);      % Bit 2 (0x04): ostacolo Right <= 150 mm
    p.flag_cliff         = uint8(8);      % Bit 3 (0x08): vuoto/scalino > 250 mm
    p.flag_stop_front    = uint8(16);     % Bit 4 (0x10): ostacolo Front (o basso righe 6..7) <= 150 mm
    p.flag_sensor_fault  = uint8(32);     % Bit 5 (0x20): guasto confermato (3 frame invalidi o valori bloccati)

    % Enum azione suggerita per supervisione H7 (uint8)
    p.act_clear          = uint8(0);      % Nessun ostacolo critico (o fault demandato a H7 DEGRADED_L2)
    p.act_turn_left      = uint8(1);      % Ostacolo frontale, ruota a sinistra (lato valido piu libero)
    p.act_turn_right     = uint8(2);      % Ostacolo frontale, ruota a destra (lato valido piu libero)
    p.act_emerg_stop     = uint8(3);      % Cliff oppure tutti i lati validi bloccati

    % Enum rover_brake_mode_t (allineato a rover.dbc / rover_params.h)
    p.brake_none         = uint8(0);      % ROVER_BRAKE_NONE
    p.brake_smooth       = uint8(1);      % ROVER_BRAKE_SMOOTH
    p.brake_emergency    = uint8(2);      % ROVER_BRAKE_EMERGENCY
end
