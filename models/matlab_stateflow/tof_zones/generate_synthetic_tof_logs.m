function out_dir = generate_synthetic_tof_logs(out_dir)
% GENERATE_SYNTHETIC_TOF_LOGS Genera 5 file CSV sintetici realistici nel formato
% esatto docs/specs/log_format.md Sez. 3.2 (VL53L8CX 8x8 @ 15 Hz) per validare
% rover_tof_zones.slx prima della disponibilita dei log reali H7 (T21).
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    if nargin < 1 || isempty(out_dir)
        out_dir = fullfile(fileparts(mfilename('fullpath')), 'sample_logs');
    end
    if ~exist(out_dir, 'dir')
        mkdir(out_dir);
    end

    dt_ms = 67; % ~15 Hz

    % -------------------------------------------------------------------------
    % Sequenza 1: Corridoio libero + 1 singolo pixel spurio (test anti-speckle)
    % -------------------------------------------------------------------------
    N1 = 30;
    [z1, mlo1, mhi1] = init_scene(N1, 1400, 1100, 1100, 175);
    % Inserisci singolo pixel spurio a 90 mm nella zona Front su frame 10..20
    % (il 2o minimo deve ignorarlo -> nessun falso arresto!)
    for k = 10:20
        z1(k, 2*8 + 3 + 1) = uint16(90);
    end
    % Inserisci singolo pixel spurio sul pavimento (320 mm) -> 1/8 voti < 4 (no falso cliff)
    for k = 15:25
        z1(k, 6*8 + 3 + 1) = uint16(320);
    end
    write_tof_csv(fullfile(out_dir, 'tof_seq1_clear_corridor.csv'), dt_ms, z1, mlo1, mhi1);

    % -------------------------------------------------------------------------
    % Sequenza 2: Avvicinamento frontale da 900 mm -> 110 mm (sinistra libera, destra occupata)
    % -------------------------------------------------------------------------
    N2 = 40;
    [z2, mlo2, mhi2] = init_scene(N2, 900, 1600, 320, 170);
    for k = 1:N2
        d_front = uint16(max(110, round(900 - (k - 1) * 24)));
        for r = 0:5
            for c = 2:5
                % Lieve gradiente realistico +/- 5 mm tra celle
                z2(k, r*8 + c + 1) = uint16(double(d_front) + mod(r + c, 3) * 3);
            end
        end
    end
    write_tof_csv(fullfile(out_dir, 'tof_seq2_front_obstacle_15cm.csv'), dt_ms, z2, mlo2, mhi2);

    % -------------------------------------------------------------------------
    % Sequenza 3: Ostacoli laterali e corridoio completamente bloccato
    % -------------------------------------------------------------------------
    N3 = 45;
    [z3, mlo3, mhi3] = init_scene(N3, 1200, 1200, 1200, 175);
    % Frame 1..15: ostacolo solo a sinistra (120 mm), front libero -> CLEAR ma OBS_LEFT=1
    for k = 1:15
        z3(k, :) = set_zone(z3(k, :), 0:5, 0:1, 120);
    end
    % Frame 16..30: ostacolo front (130 mm) + sinistra bloccata (120 mm), destra libera (1400 mm) -> TURN_RIGHT
    for k = 16:30
        z3(k, :) = set_zone(z3(k, :), 0:5, 0:1, 120);
        z3(k, :) = set_zone(z3(k, :), 0:5, 2:5, 130);
        z3(k, :) = set_zone(z3(k, :), 0:5, 6:7, 1400);
    end
    % Frame 31..45: tutti e 3 i settori <= 150 mm -> EMERGENCY_STOP
    for k = 31:45
        z3(k, :) = set_zone(z3(k, :), 0:5, 0:1, 120);
        z3(k, :) = set_zone(z3(k, :), 0:5, 2:5, 125);
        z3(k, :) = set_zone(z3(k, :), 0:5, 6:7, 130);
    end
    write_tof_csv(fullfile(out_dir, 'tof_seq3_lateral_and_blocked.csv'), dt_ms, z3, mlo3, mhi3);

    % -------------------------------------------------------------------------
    % Sequenza 4: Scalino / vuoto improvviso (cliff > 250 mm su fascia pavimento)
    % -------------------------------------------------------------------------
    N4 = 35;
    [z4, mlo4, mhi4] = init_scene(N4, 1500, 1300, 1300, 170);
    % Frame 15..25: bordo tavolo, fascia pavimento righe 6..7 col 2..5 salta a 480 mm (> 250 mm)
    for k = 15:25
        z4(k, :) = set_zone(z4(k, :), 6:7, 2:5, 480);
    end
    % Frame 26..35: vuoto profondo (nessun ritorno = 65535 + valid_mask bit 0 su righe 6..7 col 2..5)
    for k = 26:35
        for r = 6:7
            for c = 2:5
                idx0 = r * 8 + c;
                z4(k, idx0 + 1) = uint16(65535);
                if idx0 < 32
                    mlo4(k) = bitand(mlo4(k), bitcmp(bitshift(uint32(1), idx0)));
                else
                    mhi4(k) = bitand(mhi4(k), bitcmp(bitshift(uint32(1), idx0 - 32)));
                end
            end
        end
    end
    write_tof_csv(fullfile(out_dir, 'tof_seq4_cliff_step_25cm.csv'), dt_ms, z4, mlo4, mhi4);

    % -------------------------------------------------------------------------
    % Sequenza 5: Guasto sensore / lente coperta (valid_mask = 0) e recovery
    % -------------------------------------------------------------------------
    N5 = 30;
    [z5, mlo5, mhi5] = init_scene(N5, 1300, 1200, 1200, 175);
    % Frame 11..20: sensore muto (tutte le celle non valide) -> SENSOR_FAULT + EMERGENCY_STOP
    for k = 11:20
        z5(k, :) = uint16(65535);
        mlo5(k)  = uint32(0);
        mhi5(k)  = uint32(0);
    end
    write_tof_csv(fullfile(out_dir, 'tof_seq5_sensor_fault_recovery.csv'), dt_ms, z5, mlo5, mhi5);

    fprintf('[generate_synthetic_tof_logs] Generati 5 CSV conformi a log_format.md in %s\n', out_dir);
end

function [z, mlo, mhi] = init_scene(N, d_front, d_left, d_right, d_floor)
    z   = uint16(zeros(N, 64));
    mlo = repmat(uint32(hex2dec('FFFFFFFF')), N, 1);
    mhi = repmat(uint32(hex2dec('FFFFFFFF')), N, 1);
    for k = 1:N
        row_vec = uint16(zeros(1, 64));
        row_vec = set_zone(row_vec, 0:5, 0:1, d_left);
        row_vec = set_zone(row_vec, 0:5, 2:5, d_front);
        row_vec = set_zone(row_vec, 0:5, 6:7, d_right);
        row_vec = set_zone(row_vec, 6:7, 0:7, d_floor);
        z(k, :) = row_vec;
    end
end

function v = set_zone(v, rows, cols, val_mm)
    for r = rows
        for c = cols
            v(r * 8 + c + 1) = uint16(val_mm);
        end
    end
end

function write_tof_csv(filepath, dt_ms, z, mlo, mhi)
    N = size(z, 1);
    fid = fopen(filepath, 'w');
    fprintf(fid, 't_ms,frame_id,valid_mask_lo,valid_mask_hi');
    for i = 0:63
        fprintf(fid, ',z%02d', i);
    end
    fprintf(fid, '\n');

    for k = 1:N
        fprintf(fid, '%u,%u,%u,%u', uint32((k - 1) * dt_ms), uint32(k - 1), mlo(k), mhi(k));
        for i = 1:64
            fprintf(fid, ',%u', z(k, i));
        end
        fprintf(fid, '\n');
    end
    fclose(fid);
end
