function out_dir = generate_synthetic_tof_logs(out_dir)
% GENERATE_SYNTHETIC_TOF_LOGS Genera 6 file CSV sintetici realistici nel formato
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
    % Singolo pixel spurio a 90 mm nella zona Front su frame 10..20 (ignorato dal 2o minimo)
    for k = 10:20
        z1(k, 2*8 + 3 + 1) = uint16(90);
    end
    % Singolo pixel spurio sul pavimento (320 mm) -> 1/8 voti < 4 (no falso cliff)
    for k = 15:25
        z1(k, 6*8 + 3 + 1) = uint16(320);
    end
    write_tof_csv(fullfile(out_dir, 'tof_seq1_clear_corridor.csv'), dt_ms, z1, mlo1, mhi1);

    % -------------------------------------------------------------------------
    % Sequenza 2: Avvicinamento frontale da 900 mm -> 110 mm (SX libera, DX occupata)
    % -------------------------------------------------------------------------
    N2 = 40;
    [z2, mlo2, mhi2] = init_scene(N2, 900, 1600, 320, 170);
    for k = 1:N2
        d_front = uint16(max(110, round(900 - (k - 1) * 24)));
        for r = 0:5
            for c = 2:5
                z2(k, r*8 + c + 1) = uint16(double(d_front) + mod(r + c, 3) * 3 + mod(k, 2));
            end
        end
    end
    write_tof_csv(fullfile(out_dir, 'tof_seq2_front_obstacle_15cm.csv'), dt_ms, z2, mlo2, mhi2);

    % -------------------------------------------------------------------------
    % Sequenza 3: Ostacoli laterali e corridoio completamente bloccato
    % -------------------------------------------------------------------------
    N3 = 45;
    [z3, mlo3, mhi3] = init_scene(N3, 1200, 1200, 1200, 175);
    % Frame 1..15: ostacolo solo a sinistra (120 mm), front libero -> CLEAR + OBS_LEFT
    for k = 1:15
        z3(k, :) = set_zone(z3(k, :), 0:5, 0:1, 120 + mod(k, 3));
    end
    % Frame 16..30: ostacolo front (130 mm) + SX bloccata (120 mm), DX libera (1400 mm) -> TURN_RIGHT
    for k = 16:30
        z3(k, :) = set_zone(z3(k, :), 0:5, 0:1, 120 + mod(k, 3));
        z3(k, :) = set_zone(z3(k, :), 0:5, 2:5, 130 + mod(k, 3));
        z3(k, :) = set_zone(z3(k, :), 0:5, 6:7, 1400 + mod(k, 3));
    end
    % Frame 31..45: tutti e 3 i settori <= 150 mm -> EMERGENCY_STOP
    for k = 31:45
        z3(k, :) = set_zone(z3(k, :), 0:5, 0:1, 120 + mod(k, 3));
        z3(k, :) = set_zone(z3(k, :), 0:5, 2:5, 125 + mod(k, 3));
        z3(k, :) = set_zone(z3(k, :), 0:5, 6:7, 130 + mod(k, 3));
    end
    write_tof_csv(fullfile(out_dir, 'tof_seq3_lateral_and_blocked.csv'), dt_ms, z3, mlo3, mhi3);

    % -------------------------------------------------------------------------
    % Sequenza 4: Scalino / vuoto improvviso (cliff > 250 mm su fascia pavimento)
    % -------------------------------------------------------------------------
    N4 = 35;
    [z4, mlo4, mhi4] = init_scene(N4, 1500, 1300, 1300, 170);
    % Frame 15..25: bordo tavolo, fascia pavimento righe 6..7 col 2..5 salta a 480 mm (> 250 mm)
    for k = 15:25
        z4(k, :) = set_zone(z4(k, :), 6:7, 2:5, 480 + mod(k, 3));
    end
    % Frame 26..35: vuoto profondo (nessun ritorno = 65535 + valid_mask bit 0 su righe 6..7 col 2..5)
    for k = 26:35
        [z4(k, :), mlo4(k), mhi4(k)] = invalidate_zone(z4(k, :), mlo4(k), mhi4(k), 6:7, 2:5);
    end
    write_tof_csv(fullfile(out_dir, 'tof_seq4_cliff_step_25cm.csv'), dt_ms, z4, mlo4, mhi4);

    % -------------------------------------------------------------------------
    % Sequenza 5: Hold sui primi 2 frame invalidi, debounce >=3 -> 0x20, stuck e recovery
    % -------------------------------------------------------------------------
    N5 = 60;
    [z5, mlo5, mhi5] = init_scene(N5, 1300, 1200, 1200, 175);
    % Frame 9..10: 2 frame sparsi con < 4 celle valide (solo 3 celle pavimento a 175 mm)
    % -> deve ripetere ultima uscita valida (flags=0x01, bit0=1, CLEAR), NO falso FAULT_STOP ne falso cliff
    for k = 9:10
        z5(k, :) = uint16(65535);
        mlo5(k)  = uint32(0);
        mhi5(k)  = uint32(0);
        for c = 2:4
            idx0 = 6 * 8 + c; % riga 6 col 2..4 -> 3 celle pavimento valide a 175 mm
            z5(k, idx0 + 1) = uint16(175);
            mhi5(k) = bitor(mhi5(k), bitshift(uint32(1), idx0 - 32));
        end
    end
    % Frame 16..24: 9 frame completamente vuoti (valid_mask=0):
    % - frame 16..17: hold bit0=1 + CLIFF (0x09, EMERG_STOP) per proteggere bordo tavolo aperto
    % - frame 18..24: guasto confermato SENSOR_FAULT (0x20, bit0=0, CLEAR, BRAKE_NONE -> decide H7)
    for k = 16:24
        z5(k, :) = uint16(65535);
        mlo5(k)  = uint32(0);
        mhi5(k)  = uint32(0);
    end
    % Frame 33..52: 20 frame identici bit-a-bit (sensore bloccato, Sez. 4.6)
    % Frame 33 = primo frame, frame 34..47 = 14 ripetizioni, frame 48..52 = stuck_cnt>=15 -> SENSOR_FAULT (0x20)
    frozen_row = z5(33, :);
    for k = 34:52
        z5(k, :) = frozen_row;
        mlo5(k)  = mlo5(33);
        mhi5(k)  = mhi5(33);
    end
    write_tof_csv(fullfile(out_dir, 'tof_seq5_sensor_fault_recovery.csv'), dt_ms, z5, mlo5, mhi5);

    % -------------------------------------------------------------------------
    % Sequenza 6: Ostacoli bassi righe 6..7, contatto < 10 mm, lato vuoto, parita->DX e cliff <4 celle
    % -------------------------------------------------------------------------
    N6 = 45;
    [z6, mlo6, mhi6] = init_scene(N6, 1400, 1600, 300, 172);
    % Frame 1..2: singolo pixel basso a 100 mm su riga 6 col 3 -> ignorato (anti-speckle >= 2 celle)
    for k = 1:2
        z6(k, 6*8 + 3 + 1) = uint16(100);
    end
    % Frame 3..10: ostacolo basso reale a 100 mm SOLO su righe 6..7 col 2..5 (righe 0..5 libere) -> STOP_FRONT + TURN_LEFT
    for k = 3:10
        z6(k, :) = set_zone(z6(k, :), 6:7, 2:5, 100 + mod(k, 3));
    end
    % Frame 11..20: ostacolo a contatto (< 10 mm -> 5 mm) su zona Front -> NON scartato -> STOP_FRONT + TURN_LEFT
    for k = 11:20
        z6(k, :) = set_zone(z6(k, :), 0:5, 2:5, 5 + mod(k, 2));
    end
    % Frame 21..30: Front bloccato (120 mm), Right bloccato (120 mm), Left con 0 celle valide (valid_mask=0)
    % -> Left NON deve essere scelto come lato libero -> EMERGENCY_STOP!
    for k = 21:30
        z6(k, :) = set_zone(z6(k, :), 0:5, 2:5, 120 + mod(k, 3));
        z6(k, :) = set_zone(z6(k, :), 0:5, 6:7, 120 + mod(k, 3));
        [z6(k, :), mlo6(k), mhi6(k)] = invalidate_zone(z6(k, :), mlo6(k), mhi6(k), 0:5, 0:1);
    end
    % Frame 31..38: Parita di spazio Left == Right (1200 mm) con Front bloccato (120 mm) -> sceglie DESTRA (Sez. 4.3)!
    for k = 31:38
        z6(k, :) = set_zone(z6(k, :), 0:5, 0:1, 1200 + mod(k, 3));
        z6(k, :) = set_zone(z6(k, :), 0:5, 2:5, 120  + mod(k, 3));
        z6(k, :) = set_zone(z6(k, :), 0:5, 6:7, 1200 + mod(k, 3));
    end
    % Frame 39..40: Ritorno corridoio valido -> Frame 41..42: bordo tavolo con campo aperto (< 4 celle valide:
    % solo 2 celle alte lontane, 0 ritorni sul pavimento) -> deve segnalare CLIFF (bit3) + EMERGENCY_STOP!
    for k = 41:42
        z6(k, :) = uint16(65535);
        mlo6(k)  = uint32(0);
        mhi6(k)  = uint32(0);
        z6(k, 1) = uint16(2500);
        z6(k, 2) = uint16(2500);
        mlo6(k)  = uint32(3); % solo 2 celle valide su riga 0, 0 celle sul pavimento
    end
    write_tof_csv(fullfile(out_dir, 'tof_seq6_low_contact_and_empty_side.csv'), dt_ms, z6, mlo6, mhi6);

    fprintf('[generate_synthetic_tof_logs] Generati 6 CSV conformi a log_format.md in %s\n', out_dir);
end

function [z, mlo, mhi] = init_scene(N, d_front, d_left, d_right, d_floor)
    z   = uint16(zeros(N, 64));
    mlo = repmat(uint32(hex2dec('FFFFFFFF')), N, 1);
    mhi = repmat(uint32(hex2dec('FFFFFFFF')), N, 1);
    for k = 1:N
        % Micro-rumore realistico 0..2 mm per frame (evita falsi stuck su scene stazionarie)
        j = mod(k, 3);
        row_vec = uint16(zeros(1, 64));
        row_vec = set_zone(row_vec, 0:5, 0:1, d_left  + j);
        row_vec = set_zone(row_vec, 0:5, 2:5, d_front + j);
        row_vec = set_zone(row_vec, 0:5, 6:7, d_right + j);
        row_vec = set_zone(row_vec, 6:7, 0:7, d_floor + j);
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

function [v, mlo, mhi] = invalidate_zone(v, mlo, mhi, rows, cols)
    for r = rows
        for c = cols
            idx0 = r * 8 + c;
            v(idx0 + 1) = uint16(65535);
            if idx0 < 32
                mlo = bitand(mlo, bitcmp(bitshift(uint32(1), idx0)));
            else
                mhi = bitand(mhi, bitcmp(bitshift(uint32(1), idx0 - 32)));
            end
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
