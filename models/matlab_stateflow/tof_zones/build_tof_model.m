function build_tof_model()
% BUILD_TOF_MODEL Costruisce programmaticamente il modello Simulink
% rover_tof_zones.slx (Ts = 1/15 s, ERT ARM Cortex-M, funzioni rientranti,
% CDataTypesFixedWidth, zero double) per la percezione ToF 8x8 a 3 zone + cliff
% su STM32H725 (T24 – EDC).
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    base_dir = fileparts(mfilename('fullpath'));
    p = rover_tof_params();
    mdl = 'rover_tof_zones';
    mdl_path = fullfile(base_dir, [mdl '.slx']);

    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end
    if exist(mdl_path, 'file')
        delete(mdl_path);
    end

    new_system(mdl);
    load_system(mdl);

    % Configurazione solver discreto e Embedded Coder per STM32H7 (Sez. 4.5: rientrante)
    configure_ert_h7_model(mdl, p.ts_s);

    % Popolamento Model Workspace (zero magic numbers)
    mws = get_param(mdl, 'ModelWorkspace');
    fn = fieldnames(p);
    for i = 1:numel(fn)
        mws.assignin(fn{i}, p.(fn{i}));
    end

    % =========================================================================
    % 1. INGRESSI (allineati a docs/specs/log_format.md Sez. 3.2)
    % =========================================================================
    add_block('simulink/Sources/In1', [mdl '/z_mm'], ...
        'Port', '1', 'OutDataTypeStr', 'uint16', ...
        'PortDimensions', '64', 'SampleTime', 'ts_s', ...
        'Position', [30 80 65 94]);
    add_block('simulink/Sources/In1', [mdl '/valid_mask_lo'], ...
        'Port', '2', 'OutDataTypeStr', 'uint32', ...
        'PortDimensions', '1', 'SampleTime', 'ts_s', ...
        'Position', [30 150 65 164]);
    add_block('simulink/Sources/In1', [mdl '/valid_mask_hi'], ...
        'Port', '3', 'OutDataTypeStr', 'uint32', ...
        'PortDimensions', '1', 'SampleTime', 'ts_s', ...
        'Position', [30 220 65 234]);

    % =========================================================================
    % 2. BLOCCO DI ELABORAZIONE SPAZIALE 8x8 -> 3 ZONE + CLIFF (MATLAB Function)
    % =========================================================================
    mf_path = [mdl '/tof_3zones_processor'];
    add_block('simulink/User-Defined Functions/MATLAB Function', mf_path, ...
        'Position', [200 65 440 250]);

    rt = sfroot;
    chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', mf_path);
    chart.Script = build_tof_processor_script(p);

    % Imposta dimensioni e tipi espliciti sulle porte del MATLAB Function
    set_chart_port(chart, 'z_mm',             'Input',  'uint16', '64');
    set_chart_port(chart, 'valid_mask_lo',    'Input',  'uint32', '1');
    set_chart_port(chart, 'valid_mask_hi',    'Input',  'uint32', '1');
    set_chart_port(chart, 'tof_front_mm',     'Output', 'uint16', '1');
    set_chart_port(chart, 'tof_left_mm',      'Output', 'uint16', '1');
    set_chart_port(chart, 'tof_right_mm',     'Output', 'uint16', '1');
    set_chart_port(chart, 'tof_cliff_max_mm', 'Output', 'uint16', '1');
    set_chart_port(chart, 'tof_flags',        'Output', 'uint8',  '1');
    set_chart_port(chart, 'tof_action',       'Output', 'uint8',  '1');
    set_chart_port(chart, 'tof_brake_mode',   'Output', 'uint8',  '1');

    % =========================================================================
    % 3. USCITE (allineate a H7_TOF_DIST 0x030 e H7_ATTITUDE_TOF 0x031)
    % =========================================================================
    out_defs = {
        'tof_front_mm',     '1', 'uint16', [570  60 605  74];
        'tof_left_mm',      '2', 'uint16', [570  95 605 109];
        'tof_right_mm',     '3', 'uint16', [570 130 605 144];
        'tof_cliff_max_mm', '4', 'uint16', [570 165 605 179];
        'tof_flags',        '5', 'uint8',  [570 200 605 214];
        'tof_action',       '6', 'uint8',  [570 235 605 249];
        'tof_brake_mode',   '7', 'uint8',  [570 270 605 284];
    };
    for i = 1:size(out_defs, 1)
        add_block('simulink/Sinks/Out1', [mdl '/' out_defs{i,1}], ...
            'Port', out_defs{i,2}, 'OutDataTypeStr', out_defs{i,3}, ...
            'Position', out_defs{i,4});
    end

    % =========================================================================
    % 4. COLLEGAMENTI
    % =========================================================================
    add_line(mdl, 'z_mm/1',          'tof_3zones_processor/1', 'autorouting', 'on');
    add_line(mdl, 'valid_mask_lo/1', 'tof_3zones_processor/2', 'autorouting', 'on');
    add_line(mdl, 'valid_mask_hi/1', 'tof_3zones_processor/3', 'autorouting', 'on');

    for i = 1:size(out_defs, 1)
        add_line(mdl, sprintf('tof_3zones_processor/%d', i), [out_defs{i,1} '/1'], 'autorouting', 'on');
    end

    Simulink.BlockDiagram.arrangeSystem(mdl);
    save_system(mdl, mdl_path);

    % Esporta diagramma blocchi PNG per documento EDC
    fig_dir = fullfile(base_dir, 'figures');
    if ~exist(fig_dir, 'dir')
        mkdir(fig_dir);
    end
    print(['-s' mdl], '-dpng', '-r200', fullfile(fig_dir, ['diagram_' mdl '.png']));

    fprintf('[build_tof_model] Salvato %s e diagramma PNG.\n', mdl_path);
    close_system(mdl, 0);
end

function set_chart_port(chart, name, scope, dtype, dims)
    d = chart.find('-isa', 'Stateflow.Data', 'Name', name);
    if ~isempty(d)
        d.Scope = scope;
        d.DataType = dtype;
        d.Props.Array.Size = dims;
    end
end

function code = build_tof_processor_script(p)
    lines = {
        'function [tof_front_mm, tof_left_mm, tof_right_mm, tof_cliff_max_mm, tof_flags, tof_action, tof_brake_mode] = tof_3zones_processor(z_mm, valid_mask_lo, valid_mask_hi)'
        '% Elaborazione spaziale matrice ToF VL53L8CX 8x8 -> 3 zone + ostacoli bassi + cliff + diagnosi fault (T24).'
        '% Aritmetica intera pura (uint8/uint16/uint32), complessita O(64) = O(1), zero divisioni, 100% rientrante.'
        ''
        'persistent consec_invalid stuck_cnt has_prev prev_z prev_mlo prev_mhi ...'
        '           has_valid_out last_front last_left last_right last_cliff last_flags last_act last_brk'
        'if isempty(consec_invalid)'
        '    consec_invalid = uint8(0);'
        '    stuck_cnt      = uint8(0);'
        '    has_prev       = uint8(0);'
        '    prev_z         = zeros(64, 1, ''uint16'');'
        '    prev_mlo       = uint32(0);'
        '    prev_mhi       = uint32(0);'
        '    has_valid_out  = uint8(0);'
        '    last_front     = uint16(4000);'
        '    last_left      = uint16(4000);'
        '    last_right     = uint16(4000);'
        '    last_cliff     = uint16(4000);'
        '    last_flags     = uint8(0);'
        '    last_act       = uint8(0);'
        '    last_brk       = uint8(0);'
        'end'
        ''
        sprintf('OBS_ROW_END         = uint8(%u);',  p.obs_row_end)
        sprintf('LEFT_COL_END        = uint8(%u);',  p.left_col_end)
        sprintf('FRONT_COL_START     = uint8(%u);',  p.front_col_start)
        sprintf('FRONT_COL_END       = uint8(%u);',  p.front_col_end)
        sprintf('TOF_STOP_MM         = uint16(%u);', p.tof_stop_mm)
        sprintf('TOF_LOW_OBS_MM      = uint16(%u);', p.tof_low_obs_mm)
        sprintf('TOF_CLIFF_MM        = uint16(%u);', p.tof_cliff_mm)
        sprintf('TOF_MAX_MM          = uint16(%u);', p.tof_max_range_mm)
        sprintf('TOF_INVALID_MM      = uint16(%u);', p.tof_invalid_mm)
        sprintf('CLIFF_MIN_CELLS     = uint8(%u);',  p.cliff_min_cells)
        sprintf('MIN_VALID_TOTAL     = uint8(%u);',  p.min_valid_total)
        sprintf('FAULT_CONSEC_FRAMES = uint8(%u);',  p.fault_consec_frames)
        sprintf('STUCK_MAX_FRAMES    = uint8(%u);',  p.stuck_max_frames)
        ''
        sprintf('FLAG_VALID          = uint8(%u);',  p.flag_valid)
        sprintf('FLAG_OBS_LEFT       = uint8(%u);',  p.flag_obs_left)
        sprintf('FLAG_OBS_RIGHT      = uint8(%u);',  p.flag_obs_right)
        sprintf('FLAG_CLIFF          = uint8(%u);',  p.flag_cliff)
        sprintf('FLAG_STOP_FRONT     = uint8(%u);',  p.flag_stop_front)
        sprintf('FLAG_FAULT          = uint8(%u);',  p.flag_sensor_fault)
        ''
        sprintf('ACT_CLEAR           = uint8(%u);',  p.act_clear)
        sprintf('ACT_TURN_LEFT       = uint8(%u);',  p.act_turn_left)
        sprintf('ACT_TURN_RIGHT      = uint8(%u);',  p.act_turn_right)
        sprintf('ACT_EMERG_STOP      = uint8(%u);',  p.act_emerg_stop)
        ''
        sprintf('BRAKE_NONE          = uint8(%u);',  p.brake_none)
        sprintf('BRAKE_EMERGENCY     = uint8(%u);',  p.brake_emergency)
        ''
        '% Order-statistic robusto (1o e 2o minimo per zona) anti-speckle singolo pixel'
        'front_min1 = TOF_MAX_MM; front_min2 = TOF_MAX_MM; front_cnt = uint8(0);'
        'left_min1  = TOF_MAX_MM; left_min2  = TOF_MAX_MM; left_cnt  = uint8(0);'
        'right_min1 = TOF_MAX_MM; right_min2 = TOF_MAX_MM; right_cnt = uint8(0);'
        ''
        '% Ostacoli bassi su fascia righe 6..7 (<= TOF_LOW_OBS_MM, separati dal pavimento)'
        'low_front_min1 = TOF_MAX_MM; low_front_min2 = TOF_MAX_MM; low_front_cnt = uint8(0);'
        'low_left_min1  = TOF_MAX_MM; low_left_min2  = TOF_MAX_MM; low_left_cnt  = uint8(0);'
        'low_right_min1 = TOF_MAX_MM; low_right_min2 = TOF_MAX_MM; low_right_cnt = uint8(0);'
        ''
        'cliff_votes    = uint8(0);'
        'cliff_max1     = uint16(0);'
        'cliff_max2     = uint16(0);'
        'cliff_val_cnt  = uint8(0);'
        'total_valid    = uint8(0);'
        'same_as_prev   = (has_prev ~= uint8(0)) && (valid_mask_lo == prev_mlo) && (valid_mask_hi == prev_mhi);'
        ''
        'for r = uint32(0):uint32(7)'
        '    row = uint8(r);'
        '    for c = uint32(0):uint32(7)'
        '        col = uint8(c);'
        '        idx0 = uint8(r * uint32(8) + c);'
        '        % Shift sempre in [0..31] (evita UB C shift >= 32)'
        '        idx_shift = bitand(idx0, uint8(31));'
        '        if idx0 < uint8(32)'
        '            mask_bit = bitand(bitshift(valid_mask_lo, -int32(idx_shift)), uint32(1));'
        '        else'
        '            mask_bit = bitand(bitshift(valid_mask_hi, -int32(idx_shift)), uint32(1));'
        '        end'
        '        idx1  = int32(idx0) + int32(1);'
        '        raw_d = z_mm(idx1);'
        '        if raw_d ~= prev_z(idx1)'
        '            same_as_prev = false;'
        '        end'
        '        prev_z(idx1) = raw_d;'
        ''
        '        % Celle a contatto (< 10 mm) sono valide: non scartare ostacoli vicinissimi!'
        '        is_valid = (mask_bit ~= uint32(0)) && (raw_d ~= TOF_INVALID_MM);'
        ''
        '        d_clamped = TOF_MAX_MM;'
        '        if is_valid'
        '            total_valid = uint8(total_valid + uint8(1));'
        '            if raw_d < TOF_MAX_MM'
        '                d_clamped = raw_d;'
        '            end'
        '        end'
        ''
        '        if row <= OBS_ROW_END'
        '            if is_valid'
        '                if col <= LEFT_COL_END'
        '                    left_cnt = uint8(left_cnt + uint8(1));'
        '                    if d_clamped < left_min1'
        '                        left_min2 = left_min1;'
        '                        left_min1 = d_clamped;'
        '                    elseif d_clamped < left_min2'
        '                        left_min2 = d_clamped;'
        '                    end'
        '                elseif col <= FRONT_COL_END'
        '                    front_cnt = uint8(front_cnt + uint8(1));'
        '                    if d_clamped < front_min1'
        '                        front_min2 = front_min1;'
        '                        front_min1 = d_clamped;'
        '                    elseif d_clamped < front_min2'
        '                        front_min2 = d_clamped;'
        '                    end'
        '                else'
        '                    right_cnt = uint8(right_cnt + uint8(1));'
        '                    if d_clamped < right_min1'
        '                        right_min2 = right_min1;'
        '                        right_min1 = d_clamped;'
        '                    elseif d_clamped < right_min2'
        '                        right_min2 = d_clamped;'
        '                    end'
        '                end'
        '            end'
        '        else'
        '            % Righe 6..7: controllo sia ostacoli bassi (<= TOF_LOW_OBS_MM) sia cliff (> TOF_CLIFF_MM)'
        '            if is_valid && (d_clamped <= TOF_LOW_OBS_MM)'
        '                if col <= LEFT_COL_END'
        '                    low_left_cnt = uint8(low_left_cnt + uint8(1));'
        '                    if d_clamped < low_left_min1'
        '                        low_left_min2 = low_left_min1;'
        '                        low_left_min1 = d_clamped;'
        '                    elseif d_clamped < low_left_min2'
        '                        low_left_min2 = d_clamped;'
        '                    end'
        '                elseif col <= FRONT_COL_END'
        '                    low_front_cnt = uint8(low_front_cnt + uint8(1));'
        '                    if d_clamped < low_front_min1'
        '                        low_front_min2 = low_front_min1;'
        '                        low_front_min1 = d_clamped;'
        '                    elseif d_clamped < low_front_min2'
        '                        low_front_min2 = d_clamped;'
        '                    end'
        '                else'
        '                    low_right_cnt = uint8(low_right_cnt + uint8(1));'
        '                    if d_clamped < low_right_min1'
        '                        low_right_min2 = low_right_min1;'
        '                        low_right_min1 = d_clamped;'
        '                    elseif d_clamped < low_right_min2'
        '                        low_right_min2 = d_clamped;'
        '                    end'
        '                end'
        '            end'
        '            if (col >= FRONT_COL_START) && (col <= FRONT_COL_END)'
        '                if (~is_valid) || (d_clamped > TOF_CLIFF_MM)'
        '                    cliff_votes = uint8(cliff_votes + uint8(1));'
        '                end'
        '                if is_valid'
        '                    cliff_val_cnt = uint8(cliff_val_cnt + uint8(1));'
        '                    if d_clamped > cliff_max1'
        '                        cliff_max2 = cliff_max1;'
        '                        cliff_max1 = d_clamped;'
        '                    elseif d_clamped > cliff_max2'
        '                        cliff_max2 = d_clamped;'
        '                    end'
        '                end'
        '            end'
        '        end'
        '    end'
        'end'
        'prev_mlo = valid_mask_lo;'
        'prev_mhi = valid_mask_hi;'
        'has_prev = uint8(1);'
        ''
        '% Distanze robuste per zona (righe 0..5) + fusione con ostacoli bassi righe 6..7 (>=2 celle)'
        'if front_cnt >= uint8(2)'
        '    tof_front_mm = front_min2;'
        'elseif front_cnt == uint8(1)'
        '    tof_front_mm = front_min1;'
        'else'
        '    tof_front_mm = TOF_MAX_MM;'
        'end'
        'if (low_front_cnt >= uint8(2)) && (low_front_min2 < tof_front_mm)'
        '    tof_front_mm = low_front_min2;'
        'end'
        ''
        'if left_cnt >= uint8(2)'
        '    tof_left_mm = left_min2;'
        'elseif left_cnt == uint8(1)'
        '    tof_left_mm = left_min1;'
        'else'
        '    tof_left_mm = TOF_MAX_MM;'
        'end'
        'if (low_left_cnt >= uint8(2)) && (low_left_min2 < tof_left_mm)'
        '    tof_left_mm = low_left_min2;'
        'end'
        ''
        'if right_cnt >= uint8(2)'
        '    tof_right_mm = right_min2;'
        'elseif right_cnt == uint8(1)'
        '    tof_right_mm = right_min1;'
        'else'
        '    tof_right_mm = TOF_MAX_MM;'
        'end'
        'if (low_right_cnt >= uint8(2)) && (low_right_min2 < tof_right_mm)'
        '    tof_right_mm = low_right_min2;'
        'end'
        ''
        'if cliff_val_cnt >= uint8(2)'
        '    tof_cliff_max_mm = cliff_max2;'
        'elseif cliff_val_cnt == uint8(1)'
        '    tof_cliff_max_mm = cliff_max1;'
        'else'
        '    tof_cliff_max_mm = TOF_MAX_MM;'
        'end'
        ''
        '% Diagnosi guasto ToF (Sez. 4.6): >= 3 frame invalidi consecutivi o valori bloccati'
        'frame_ok = (total_valid >= MIN_VALID_TOTAL);'
        'if ~frame_ok'
        '    if consec_invalid < FAULT_CONSEC_FRAMES'
        '        consec_invalid = uint8(consec_invalid + uint8(1));'
        '    end'
        '    stuck_cnt = uint8(0);'
        'else'
        '    consec_invalid = uint8(0);'
        '    if same_as_prev'
        '        if stuck_cnt < STUCK_MAX_FRAMES'
        '            stuck_cnt = uint8(stuck_cnt + uint8(1));'
        '        end'
        '    else'
        '        stuck_cnt = uint8(0);'
        '    end'
        'end'
        ''
        'sensor_fault = (consec_invalid >= FAULT_CONSEC_FRAMES) || (stuck_cnt >= STUCK_MAX_FRAMES);'
        'tof_valid    = frame_ok && (~sensor_fault);'
        'cliff_det    = (cliff_votes >= CLIFF_MIN_CELLS);'
        ''
        'if tof_valid'
        '    stop_front = (tof_front_mm <= TOF_STOP_MM);'
        '    obs_left   = (tof_left_mm  <= TOF_STOP_MM);'
        '    obs_right  = (tof_right_mm <= TOF_STOP_MM);'
        ''
        '    % Bitmask tof_flags (bit0=valid, 1=L, 2=R, 3=cliff, 4=front, 5=fault)'
        '    flags = FLAG_VALID;'
        '    if obs_left'
        '        flags = bitor(flags, FLAG_OBS_LEFT);'
        '    end'
        '    if obs_right'
        '        flags = bitor(flags, FLAG_OBS_RIGHT);'
        '    end'
        '    if cliff_det'
        '        flags = bitor(flags, FLAG_CLIFF);'
        '    end'
        '    if stop_front'
        '        flags = bitor(flags, FLAG_STOP_FRONT);'
        '    end'
        '    tof_flags = flags;'
        ''
        '    % Decisione azione e frenata (a parita di spazio sceglie DESTRA, Spec. Sez. 4.3;'
        '    % una zona senza celle valide non viene mai scelta come lato libero)'
        '    if cliff_det'
        '        tof_action     = ACT_EMERG_STOP;'
        '        tof_brake_mode = BRAKE_EMERGENCY;'
        '    elseif stop_front'
        '        tof_brake_mode = BRAKE_EMERGENCY;'
        '        left_free  = (~obs_left)  && (left_cnt  > uint8(0));'
        '        right_free = (~obs_right) && (right_cnt > uint8(0));'
        '        if (~left_free) && (~right_free)'
        '            tof_action = ACT_EMERG_STOP;'
        '        elseif left_free && ((~right_free) || (tof_left_mm > tof_right_mm))'
        '            tof_action = ACT_TURN_LEFT;'
        '        else'
        '            tof_action = ACT_TURN_RIGHT;'
        '        end'
        '    else'
        '        tof_action     = ACT_CLEAR;'
        '        tof_brake_mode = BRAKE_NONE;'
        '    end'
        ''
        '    % Memorizza ultima uscita valida per hold nei primi 2 frame invalidi'
        '    last_front    = tof_front_mm;'
        '    last_left     = tof_left_mm;'
        '    last_right    = tof_right_mm;'
        '    last_cliff    = tof_cliff_max_mm;'
        '    last_flags    = tof_flags;'
        '    last_act      = tof_action;'
        '    last_brk      = tof_brake_mode;'
        '    has_valid_out = uint8(1);'
        'elseif (~sensor_fault)'
        '    % Primi 2 frame con < 4 celle valide: ripete ultima uscita valida mantenendo bit0=1'
        '    % (evita falso FAULT_STOP su G4 per glitch), ma segnala subito CLIFF con la stessa'
        '    % condizione cliff_det (cliff_votes >= 4) se la fascia pavimento non ha ritorno'
        '    if has_valid_out ~= uint8(0)'
        '        tof_front_mm     = last_front;'
        '        tof_left_mm      = last_left;'
        '        tof_right_mm     = last_right;'
        '        tof_cliff_max_mm = last_cliff;'
        '        tof_flags        = last_flags;'
        '        tof_action       = last_act;'
        '        tof_brake_mode   = last_brk;'
        '        if cliff_det'
        '            tof_cliff_max_mm = TOF_MAX_MM;'
        '            tof_flags        = bitor(last_flags, FLAG_CLIFF);'
        '            tof_action       = ACT_EMERG_STOP;'
        '            tof_brake_mode   = BRAKE_EMERGENCY;'
        '        end'
        '    else'
        '        if cliff_det'
        '            tof_flags      = FLAG_CLIFF;'
        '            tof_action     = ACT_EMERG_STOP;'
        '            tof_brake_mode = BRAKE_EMERGENCY;'
        '        else'
        '            tof_flags      = uint8(0);'
        '            tof_action     = ACT_CLEAR;'
        '            tof_brake_mode = BRAKE_NONE;'
        '        end'
        '    end'
        'else'
        '    % Guasto confermato:'
        '    % - Se frame vuoti (>= 3) con fascia pavimento senza ritorno -> 0x28 (FAULT|CLIFF) + EMERGENCY_STOP'
        '    %   (mantiene fermo il rover sul bordo tavolo finche il ToF non torna a vedere)'
        '    % - Se valori bloccati (>= 15 identici) -> 0x20 (FAULT), CLEAR/NONE (decide H7 -> DEGRADED_L2)'
        '    if (consec_invalid >= FAULT_CONSEC_FRAMES) && cliff_det'
        '        tof_flags      = bitor(FLAG_FAULT, FLAG_CLIFF);'
        '        tof_action     = ACT_EMERG_STOP;'
        '        tof_brake_mode = BRAKE_EMERGENCY;'
        '    else'
        '        tof_flags      = FLAG_FAULT;'
        '        tof_action     = ACT_CLEAR;'
        '        tof_brake_mode = BRAKE_NONE;'
        '    end'
        'end'
        'end'
    };
    code = strjoin(lines, newline);
end

function configure_ert_h7_model(mdl, ts_s)
    cs = getActiveConfigSet(mdl);
    cs.switchTarget('ert.tlc', []);

    set_param(cs, 'SolverType', 'Fixed-step');
    set_param(cs, 'Solver', 'FixedStepDiscrete');
    set_param(cs, 'FixedStep', 'ts_s');
    set_param(cs, 'StartTime', '0.0');
    set_param(cs, 'StopTime', '1.0');

    set_param(cs, 'ProdHWDeviceType', 'ARM Compatible->ARM Cortex-M');
    set_param(cs, 'TargetLang', 'C');
    set_param(cs, 'TargetLangStandard', 'C99 (ISO)');
    set_param(cs, 'DataTypeReplacement', 'CDataTypesFixedWidth');
    % MISRA C:2012: cast espliciti e parentesi complete nel codice generato
    set_param(cs, 'CastingMode', 'Standards', 'ParenthesesLevel', 'Maximum');
    set_param(cs, 'CodeInterfacePackaging', 'Reusable function');
    set_param(cs, 'SupportNonFinite', 'off');
    set_param(cs, 'SupportComplex', 'off');
    set_param(cs, 'SupportAbsoluteTime', 'off');
    set_param(cs, 'SupportContinuousTime', 'off');
    set_param(cs, 'MatFileLogging', 'off');
    set_param(cs, 'GenerateSampleERTMain', 'off');
    set_param(cs, 'GenerateReport', 'off');
    set_param(cs, 'GenCodeOnly', 'on');
    set_param(cs, 'DefaultParameterBehavior', 'Inlined');
    set_param(cs, 'InlineParams', 'on');
end
