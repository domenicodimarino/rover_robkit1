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
    chart.Script = build_tof_processor_script();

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

function code = build_tof_processor_script()
    lines = {
        'function [tof_front_mm, tof_left_mm, tof_right_mm, tof_cliff_max_mm, tof_flags, tof_action, tof_brake_mode] = tof_3zones_processor(z_mm, valid_mask_lo, valid_mask_hi)'
        '% Elaborazione spaziale matrice ToF VL53L8CX 8x8 -> 3 zone + cliff + azione (T24).'
        '% Aritmetica intera pura (uint8/uint16/uint32), complessita O(64) = O(1), zero divisioni.'
        ''
        'TOF_STOP_MM      = uint16(150);'
        'TOF_CLIFF_MM     = uint16(250);'
        'TOF_MAX_MM       = uint16(4000);'
        'TOF_MIN_VALID_MM = uint16(10);'
        'TOF_INVALID_MM   = uint16(65535);'
        'CLIFF_MIN_CELLS  = uint8(4);'
        'MIN_VALID_TOTAL  = uint8(4);'
        ''
        'FLAG_STOP_FRONT  = uint8(1);'
        'FLAG_OBS_LEFT    = uint8(2);'
        'FLAG_OBS_RIGHT   = uint8(4);'
        'FLAG_CLIFF       = uint8(8);'
        'FLAG_FAULT       = uint8(16);'
        ''
        'ACT_CLEAR        = uint8(0);'
        'ACT_TURN_LEFT    = uint8(1);'
        'ACT_TURN_RIGHT   = uint8(2);'
        'ACT_EMERG_STOP   = uint8(3);'
        ''
        'BRAKE_NONE       = uint8(0);'
        'BRAKE_EMERGENCY  = uint8(2);'
        ''
        '% Order-statistic robusto (1o e 2o minimo per zona) anti-speckle singolo pixel'
        'front_min1 = TOF_MAX_MM; front_min2 = TOF_MAX_MM; front_cnt = uint8(0);'
        'left_min1  = TOF_MAX_MM; left_min2  = TOF_MAX_MM; left_cnt  = uint8(0);'
        'right_min1 = TOF_MAX_MM; right_min2 = TOF_MAX_MM; right_cnt = uint8(0);'
        ''
        'cliff_votes    = uint8(0);'
        'cliff_max1     = uint16(0);'
        'cliff_max2     = uint16(0);'
        'cliff_val_cnt  = uint8(0);'
        'total_valid    = uint8(0);'
        ''
        'for row = uint8(0):uint8(7)'
        '    for col = uint8(0):uint8(7)'
        '        idx0 = uint8(row * uint8(8) + col);'
        '        if idx0 < uint8(32)'
        '            mask_bit = bitand(bitshift(valid_mask_lo, -int32(idx0)), uint32(1));'
        '        else'
        '            mask_bit = bitand(bitshift(valid_mask_hi, -int32(idx0 - uint8(32))), uint32(1));'
        '        end'
        '        raw_d = z_mm(int32(idx0) + int32(1));'
        '        is_valid = (mask_bit ~= uint32(0)) && (raw_d ~= TOF_INVALID_MM) && (raw_d >= TOF_MIN_VALID_MM);'
        ''
        '        d_clamped = TOF_MAX_MM;'
        '        if is_valid'
        '            total_valid = uint8(total_valid + uint8(1));'
        '            if raw_d < TOF_MAX_MM'
        '                d_clamped = raw_d;'
        '            end'
        '        end'
        ''
        '        if row <= uint8(5)'
        '            if is_valid'
        '                if col <= uint8(1)'
        '                    left_cnt = uint8(left_cnt + uint8(1));'
        '                    if d_clamped < left_min1'
        '                        left_min2 = left_min1;'
        '                        left_min1 = d_clamped;'
        '                    elseif d_clamped < left_min2'
        '                        left_min2 = d_clamped;'
        '                    end'
        '                elseif col <= uint8(5)'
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
        '            % Righe 6..7, colonne 2..5: fascia pavimento frontale (cliff > 250 mm)'
        '            if (col >= uint8(2)) && (col <= uint8(5))'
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
        ''
        '% Distanze robuste per zona: 2o minimo se >= 2 celle valide, altrimenti 1o minimo'
        'if front_cnt >= uint8(2)'
        '    tof_front_mm = front_min2;'
        'elseif front_cnt == uint8(1)'
        '    tof_front_mm = front_min1;'
        'else'
        '    tof_front_mm = TOF_MAX_MM;'
        'end'
        ''
        'if left_cnt >= uint8(2)'
        '    tof_left_mm = left_min2;'
        'elseif left_cnt == uint8(1)'
        '    tof_left_mm = left_min1;'
        'else'
        '    tof_left_mm = TOF_MAX_MM;'
        'end'
        ''
        'if right_cnt >= uint8(2)'
        '    tof_right_mm = right_min2;'
        'elseif right_cnt == uint8(1)'
        '    tof_right_mm = right_min1;'
        'else'
        '    tof_right_mm = TOF_MAX_MM;'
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
        '% Calcolo bitmask tof_flags'
        'sensor_fault = (total_valid < MIN_VALID_TOTAL);'
        'stop_front   = (~sensor_fault) && (tof_front_mm <= TOF_STOP_MM);'
        'obs_left     = (~sensor_fault) && (tof_left_mm  <= TOF_STOP_MM);'
        'obs_right    = (~sensor_fault) && (tof_right_mm <= TOF_STOP_MM);'
        'cliff_det    = (~sensor_fault) && (cliff_votes  >= CLIFF_MIN_CELLS);'
        ''
        'flags = uint8(0);'
        'if stop_front'
        '    flags = bitor(flags, FLAG_STOP_FRONT);'
        'end'
        'if obs_left'
        '    flags = bitor(flags, FLAG_OBS_LEFT);'
        'end'
        'if obs_right'
        '    flags = bitor(flags, FLAG_OBS_RIGHT);'
        'end'
        'if cliff_det'
        '    flags = bitor(flags, FLAG_CLIFF);'
        'end'
        'if sensor_fault'
        '    flags = bitor(flags, FLAG_FAULT);'
        'end'
        'tof_flags = flags;'
        ''
        '% Decisione azione e frenata (fail-safe: cliff o fault -> EMERGENCY_STOP)'
        'if sensor_fault || cliff_det'
        '    tof_action     = ACT_EMERG_STOP;'
        '    tof_brake_mode = BRAKE_EMERGENCY;'
        'elseif stop_front'
        '    tof_brake_mode = BRAKE_EMERGENCY;'
        '    if obs_left && obs_right'
        '        tof_action = ACT_EMERG_STOP;'
        '    elseif (~obs_left) && (obs_right || (tof_left_mm >= tof_right_mm))'
        '        tof_action = ACT_TURN_LEFT;'
        '    else'
        '        tof_action = ACT_TURN_RIGHT;'
        '    end'
        'else'
        '    tof_action     = ACT_CLEAR;'
        '    tof_brake_mode = BRAKE_NONE;'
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
