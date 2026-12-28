function build_braking_model()
% BUILD_BRAKING_MODEL Costruisce programmaticamente il modello Simulink
% rover_braking_ramps.slx (Ts = 10 ms, single, ERT ARM Cortex-M, CDataTypesFixedWidth)
% per le rampe di accelerazione e frenata del Mini Rover STEVAL-ROBKIT1 (T26).
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    base_dir = fileparts(mfilename('fullpath'));
    p = rover_braking_params();
    mdl = 'rover_braking_ramps';
    mdl_path = fullfile(base_dir, [mdl '.slx']);

    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end
    if exist(mdl_path, 'file')
        delete(mdl_path);
    end

    new_system(mdl);
    load_system(mdl);

    % Configurazione solver discreto e Embedded Coder (allineata a G0 / T23)
    configure_ert_model(mdl, p.ts_s);

    % Popolamento Model Workspace (zero magic numbers nei blocchi)
    mws = get_param(mdl, 'ModelWorkspace');
    fn = fieldnames(p);
    for i = 1:numel(fn)
        mws.assignin(fn{i}, p.(fn{i}));
    end

    % =========================================================================
    % 1. INGRESSI
    % =========================================================================
    add_block('simulink/Sources/In1', [mdl '/v_target_ms'], ...
        'Port', '1', 'OutDataTypeStr', 'single', 'SampleTime', 'ts_s', ...
        'Position', [30 80 60 94]);
    add_block('simulink/Sources/In1', [mdl '/omega_target_rads'], ...
        'Port', '2', 'OutDataTypeStr', 'single', 'SampleTime', 'ts_s', ...
        'Position', [30 330 60 344]);
    add_block('simulink/Sources/In1', [mdl '/brake_mode'], ...
        'Port', '3', 'OutDataTypeStr', 'uint8', 'SampleTime', 'ts_s', ...
        'Position', [30 200 60 214]);
    add_block('simulink/Sources/In1', [mdl '/reset_ramp'], ...
        'Port', '4', 'OutDataTypeStr', 'boolean', 'SampleTime', 'ts_s', ...
        'Position', [30 460 60 474]);

    % =========================================================================
    % 2. SATURAZIONE INGRESSI E LOGICA MODALITA FRENATA
    % =========================================================================
    add_block('simulink/Discontinuities/Saturation', [mdl '/sat_v'], ...
        'UpperLimit', 'v_max_ms', 'LowerLimit', '-v_max_ms', ...
        'OutDataTypeStr', 'single', 'Position', [130 72 175 102]);
    add_block('simulink/Discontinuities/Saturation', [mdl '/sat_omega'], ...
        'UpperLimit', 'omega_max_rads', 'LowerLimit', '-omega_max_rads', ...
        'OutDataTypeStr', 'single', 'Position', [130 322 175 352]);

    add_block('simulink/Sources/Constant', [mdl '/const_zero_f'], ...
        'Value', 'single(0)', 'OutDataTypeStr', 'single', 'SampleTime', 'ts_s', ...
        'Position', [130 135 175 160]);
    add_block('simulink/Sources/Constant', [mdl '/const_mode_none'], ...
        'Value', 'brake_mode_none', 'OutDataTypeStr', 'uint8', 'SampleTime', 'ts_s', ...
        'Position', [130 225 175 245]);
    add_block('simulink/Sources/Constant', [mdl '/const_mode_emerg'], ...
        'Value', 'brake_mode_emerg', 'OutDataTypeStr', 'uint8', 'SampleTime', 'ts_s', ...
        'Position', [130 265 175 285]);

    % is_normal = (brake_mode == 0), is_emerg = (brake_mode >= 2)
    add_block('simulink/Logic and Bit Operations/Relational Operator', [mdl '/cmp_is_normal'], ...
        'Operator', '==', 'OutDataTypeStr', 'boolean', 'Position', [225 198 260 232]);
    add_block('simulink/Logic and Bit Operations/Relational Operator', [mdl '/cmp_is_emerg'], ...
        'Operator', '>=', 'OutDataTypeStr', 'boolean', 'Position', [225 253 260 287]);

    % Target effettivi: se normale -> sat(target), se frenata (smooth o emerg) -> 0
    add_block('simulink/Signal Routing/Switch', [mdl '/sw_v_eff'], ...
        'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [320 78 360 128]);
    add_block('simulink/Signal Routing/Switch', [mdl '/sw_w_eff'], ...
        'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [320 328 360 378]);

    % =========================================================================
    % 3. SELEZIONE PASSO MASSIMO dv_max E dw_max (ZERO DIVISIONI A RUNTIME)
    % =========================================================================
    add_block('simulink/Sources/Constant', [mdl '/const_dv_acc'], ...
        'Value', 'dv_acc_step', 'OutDataTypeStr', 'single', 'SampleTime', 'ts_s', ...
        'Position', [220 140 270 160]);
    add_block('simulink/Sources/Constant', [mdl '/const_dv_smooth'], ...
        'Value', 'dv_smooth_step', 'OutDataTypeStr', 'single', 'SampleTime', 'ts_s', ...
        'Position', [220 170 270 190]);
    add_block('simulink/Sources/Constant', [mdl '/const_dv_emerg'], ...
        'Value', 'dv_emerg_step', 'OutDataTypeStr', 'single', 'SampleTime', 'ts_s', ...
        'Position', [220 295 270 315]);

    add_block('simulink/Signal Routing/Switch', [mdl '/sw_dv_norm_or_smooth'], ...
        'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [320 155 360 205]);
    add_block('simulink/Signal Routing/Switch', [mdl '/sw_dv_max'], ...
        'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [405 185 445 235]);

    add_block('simulink/Sources/Constant', [mdl '/const_dw_norm'], ...
        'Value', 'dw_norm_step', 'OutDataTypeStr', 'single', 'SampleTime', 'ts_s', ...
        'Position', [220 390 270 410]);
    add_block('simulink/Sources/Constant', [mdl '/const_dw_smooth'], ...
        'Value', 'dw_smooth_step', 'OutDataTypeStr', 'single', 'SampleTime', 'ts_s', ...
        'Position', [220 420 270 440]);
    add_block('simulink/Sources/Constant', [mdl '/const_dw_emerg'], ...
        'Value', 'dw_emerg_step', 'OutDataTypeStr', 'single', 'SampleTime', 'ts_s', ...
        'Position', [220 495 270 515]);

    add_block('simulink/Signal Routing/Switch', [mdl '/sw_dw_norm_or_smooth'], ...
        'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [320 400 360 450]);
    add_block('simulink/Signal Routing/Switch', [mdl '/sw_dw_max'], ...
        'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [405 430 445 480]);

    % =========================================================================
    % 4. SLEW-RATE LIMITER DISCRETO LINEARE (v_next = v_prev + clamp(err, -dv_max, +dv_max))
    % =========================================================================
    add_block('simulink/Discrete/Unit Delay', [mdl '/delay_v'], ...
        'InitialCondition', 'single(0)', 'SampleTime', 'ts_s', ...
        'Position', [790 150 825 185]);
    add_block('simulink/Math Operations/Sum', [mdl '/sum_err_v'], ...
        'Inputs', '+-', 'OutDataTypeStr', 'single', 'Position', [500 95 525 125]);
    add_block('simulink/Math Operations/Unary Minus', [mdl '/neg_dv_max'], ...
        'Position', [500 220 530 245]);
    % Clamp con coppia MinMax (max(err, -dv_max) poi min(., +dv_max)) per evitare
    % catene if/else if prive di else finale in Embedded Coder (MISRA C:2012 15.7)
    add_block('simulink/Math Operations/MinMax', [mdl '/clamp_dv_lo'], ...
        'Function', 'max', 'Inputs', '2', 'OutDataTypeStr', 'single', ...
        'Position', [565 120 600 155]);
    add_block('simulink/Math Operations/MinMax', [mdl '/clamp_dv_hi'], ...
        'Function', 'min', 'Inputs', '2', 'OutDataTypeStr', 'single', ...
        'Position', [620 128 655 163]);
    add_block('simulink/Math Operations/Sum', [mdl '/sum_v_next'], ...
        'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [675 130 700 160]);
    add_block('simulink/Signal Routing/Switch', [mdl '/sw_reset_v'], ...
        'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [735 95 775 145]);

    % =========================================================================
    % 5. SLEW-RATE LIMITER DISCRETO ANGOLARE (w_next = w_prev + clamp(err, -dw_max, +dw_max))
    % =========================================================================
    add_block('simulink/Discrete/Unit Delay', [mdl '/delay_w'], ...
        'InitialCondition', 'single(0)', 'SampleTime', 'ts_s', ...
        'Position', [790 400 825 435]);
    add_block('simulink/Math Operations/Sum', [mdl '/sum_err_w'], ...
        'Inputs', '+-', 'OutDataTypeStr', 'single', 'Position', [500 345 525 375]);
    add_block('simulink/Math Operations/Unary Minus', [mdl '/neg_dw_max'], ...
        'Position', [500 470 530 495]);
    % Clamp con coppia MinMax (max(err, -dw_max) poi min(., +dw_max)) per MISRA 15.7
    add_block('simulink/Math Operations/MinMax', [mdl '/clamp_dw_lo'], ...
        'Function', 'max', 'Inputs', '2', 'OutDataTypeStr', 'single', ...
        'Position', [565 370 600 405]);
    add_block('simulink/Math Operations/MinMax', [mdl '/clamp_dw_hi'], ...
        'Function', 'min', 'Inputs', '2', 'OutDataTypeStr', 'single', ...
        'Position', [620 378 655 413]);
    add_block('simulink/Math Operations/Sum', [mdl '/sum_w_next'], ...
        'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [675 380 700 410]);
    add_block('simulink/Signal Routing/Switch', [mdl '/sw_reset_w'], ...
        'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [735 345 775 395]);

    % =========================================================================
    % 6. RILEVAZIONE VEICOLO FERMO (|v_ramp| <= v_stop_eps && |w_ramp| <= w_stop_eps)
    % =========================================================================
    add_block('simulink/Math Operations/Abs', [mdl '/abs_v'], ...
        'OutDataTypeStr', 'single', 'Position', [870 210 900 235]);
    add_block('simulink/Math Operations/Abs', [mdl '/abs_w'], ...
        'OutDataTypeStr', 'single', 'Position', [870 285 900 310]);
    add_block('simulink/Sources/Constant', [mdl '/const_v_eps'], ...
        'Value', 'v_stop_eps_ms', 'OutDataTypeStr', 'single', 'SampleTime', 'ts_s', ...
        'Position', [855 245 905 265]);
    add_block('simulink/Sources/Constant', [mdl '/const_w_eps'], ...
        'Value', 'w_stop_eps_rads', 'OutDataTypeStr', 'single', 'SampleTime', 'ts_s', ...
        'Position', [855 320 905 340]);
    add_block('simulink/Logic and Bit Operations/Relational Operator', [mdl '/cmp_v_stop'], ...
        'Operator', '<=', 'OutDataTypeStr', 'boolean', 'Position', [945 218 980 252]);
    add_block('simulink/Logic and Bit Operations/Relational Operator', [mdl '/cmp_w_stop'], ...
        'Operator', '<=', 'OutDataTypeStr', 'boolean', 'Position', [945 293 980 327]);
    add_block('simulink/Logic and Bit Operations/Logical Operator', [mdl '/and_stopped'], ...
        'Operator', 'AND', 'OutDataTypeStr', 'boolean', 'Position', [1025 253 1060 287]);

    % =========================================================================
    % 7. USCITE
    % =========================================================================
    add_block('simulink/Sinks/Out1', [mdl '/v_ramp_ms'], ...
        'Port', '1', 'OutDataTypeStr', 'single', 'Position', [1120 113 1150 127]);
    add_block('simulink/Sinks/Out1', [mdl '/omega_ramp_rads'], ...
        'Port', '2', 'OutDataTypeStr', 'single', 'Position', [1120 363 1150 377]);
    add_block('simulink/Sinks/Out1', [mdl '/is_stopped'], ...
        'Port', '3', 'OutDataTypeStr', 'boolean', 'Position', [1120 263 1150 277]);

    % =========================================================================
    % 8. COLLEGAMENTI
    % =========================================================================
    add_line(mdl, 'v_target_ms/1',       'sat_v/1',               'autorouting', 'on');
    add_line(mdl, 'omega_target_rads/1', 'sat_omega/1',           'autorouting', 'on');

    add_line(mdl, 'brake_mode/1',      'cmp_is_normal/1', 'autorouting', 'on');
    add_line(mdl, 'const_mode_none/1', 'cmp_is_normal/2', 'autorouting', 'on');
    add_line(mdl, 'brake_mode/1',      'cmp_is_emerg/1',  'autorouting', 'on');
    add_line(mdl, 'const_mode_emerg/1','cmp_is_emerg/2',  'autorouting', 'on');

    % Target effettivi
    add_line(mdl, 'sat_v/1',         'sw_v_eff/1', 'autorouting', 'on');
    add_line(mdl, 'cmp_is_normal/1', 'sw_v_eff/2', 'autorouting', 'on');
    add_line(mdl, 'const_zero_f/1',  'sw_v_eff/3', 'autorouting', 'on');

    add_line(mdl, 'sat_omega/1',     'sw_w_eff/1', 'autorouting', 'on');
    add_line(mdl, 'cmp_is_normal/1', 'sw_w_eff/2', 'autorouting', 'on');
    add_line(mdl, 'const_zero_f/1',  'sw_w_eff/3', 'autorouting', 'on');

    % Selezione dv_max
    add_line(mdl, 'const_dv_acc/1',          'sw_dv_norm_or_smooth/1', 'autorouting', 'on');
    add_line(mdl, 'cmp_is_normal/1',         'sw_dv_norm_or_smooth/2', 'autorouting', 'on');
    add_line(mdl, 'const_dv_smooth/1',       'sw_dv_norm_or_smooth/3', 'autorouting', 'on');
    add_line(mdl, 'const_dv_emerg/1',        'sw_dv_max/1',            'autorouting', 'on');
    add_line(mdl, 'cmp_is_emerg/1',          'sw_dv_max/2',            'autorouting', 'on');
    add_line(mdl, 'sw_dv_norm_or_smooth/1',  'sw_dv_max/3',            'autorouting', 'on');

    % Selezione dw_max
    add_line(mdl, 'const_dw_norm/1',         'sw_dw_norm_or_smooth/1', 'autorouting', 'on');
    add_line(mdl, 'cmp_is_normal/1',         'sw_dw_norm_or_smooth/2', 'autorouting', 'on');
    add_line(mdl, 'const_dw_smooth/1',       'sw_dw_norm_or_smooth/3', 'autorouting', 'on');
    add_line(mdl, 'const_dw_emerg/1',        'sw_dw_max/1',            'autorouting', 'on');
    add_line(mdl, 'cmp_is_emerg/1',          'sw_dw_max/2',            'autorouting', 'on');
    add_line(mdl, 'sw_dw_norm_or_smooth/1',  'sw_dw_max/3',            'autorouting', 'on');

    % Catena lineare v
    add_line(mdl, 'sw_v_eff/1',     'sum_err_v/1',   'autorouting', 'on');
    add_line(mdl, 'delay_v/1',      'sum_err_v/2',   'autorouting', 'on');
    add_line(mdl, 'sw_dv_max/1',    'neg_dv_max/1',  'autorouting', 'on');
    add_line(mdl, 'sum_err_v/1',    'clamp_dv_lo/1', 'autorouting', 'on');
    add_line(mdl, 'neg_dv_max/1',   'clamp_dv_lo/2', 'autorouting', 'on');
    add_line(mdl, 'clamp_dv_lo/1',  'clamp_dv_hi/1', 'autorouting', 'on');
    add_line(mdl, 'sw_dv_max/1',    'clamp_dv_hi/2', 'autorouting', 'on');
    add_line(mdl, 'delay_v/1',      'sum_v_next/1',  'autorouting', 'on');
    add_line(mdl, 'clamp_dv_hi/1',  'sum_v_next/2',  'autorouting', 'on');
    add_line(mdl, 'const_zero_f/1', 'sw_reset_v/1',  'autorouting', 'on');
    add_line(mdl, 'reset_ramp/1',   'sw_reset_v/2',  'autorouting', 'on');
    add_line(mdl, 'sum_v_next/1',   'sw_reset_v/3',  'autorouting', 'on');
    add_line(mdl, 'sw_reset_v/1',   'delay_v/1',     'autorouting', 'on');
    add_line(mdl, 'sw_reset_v/1',   'v_ramp_ms/1',   'autorouting', 'on');

    % Catena angolare omega
    add_line(mdl, 'sw_w_eff/1',     'sum_err_w/1',   'autorouting', 'on');
    add_line(mdl, 'delay_w/1',      'sum_err_w/2',   'autorouting', 'on');
    add_line(mdl, 'sw_dw_max/1',    'neg_dw_max/1',  'autorouting', 'on');
    add_line(mdl, 'sum_err_w/1',    'clamp_dw_lo/1', 'autorouting', 'on');
    add_line(mdl, 'neg_dw_max/1',   'clamp_dw_lo/2', 'autorouting', 'on');
    add_line(mdl, 'clamp_dw_lo/1',  'clamp_dw_hi/1', 'autorouting', 'on');
    add_line(mdl, 'sw_dw_max/1',    'clamp_dw_hi/2', 'autorouting', 'on');
    add_line(mdl, 'delay_w/1',      'sum_w_next/1',  'autorouting', 'on');
    add_line(mdl, 'clamp_dw_hi/1',  'sum_w_next/2',  'autorouting', 'on');
    add_line(mdl, 'const_zero_f/1', 'sw_reset_w/1', 'autorouting', 'on');
    add_line(mdl, 'reset_ramp/1',   'sw_reset_w/2', 'autorouting', 'on');
    add_line(mdl, 'sum_w_next/1',   'sw_reset_w/3', 'autorouting', 'on');
    add_line(mdl, 'sw_reset_w/1',   'delay_w/1',    'autorouting', 'on');
    add_line(mdl, 'sw_reset_w/1',   'omega_ramp_rads/1', 'autorouting', 'on');

    % Flag is_stopped
    add_line(mdl, 'sw_reset_v/1', 'abs_v/1',       'autorouting', 'on');
    add_line(mdl, 'sw_reset_w/1', 'abs_w/1',       'autorouting', 'on');
    add_line(mdl, 'abs_v/1',      'cmp_v_stop/1',  'autorouting', 'on');
    add_line(mdl, 'const_v_eps/1','cmp_v_stop/2',  'autorouting', 'on');
    add_line(mdl, 'abs_w/1',      'cmp_w_stop/1',  'autorouting', 'on');
    add_line(mdl, 'const_w_eps/1','cmp_w_stop/2',  'autorouting', 'on');
    add_line(mdl, 'cmp_v_stop/1', 'and_stopped/1', 'autorouting', 'on');
    add_line(mdl, 'cmp_w_stop/1', 'and_stopped/2', 'autorouting', 'on');
    add_line(mdl, 'and_stopped/1','is_stopped/1',  'autorouting', 'on');

    Simulink.BlockDiagram.arrangeSystem(mdl);
    save_system(mdl, mdl_path);

    % Esporta diagramma blocchi in PNG per il documento EDC
    fig_dir = fullfile(base_dir, 'figures');
    if ~exist(fig_dir, 'dir')
        mkdir(fig_dir);
    end
    print(['-s' mdl], '-dpng', '-r200', fullfile(fig_dir, ['diagram_' mdl '.png']));

    fprintf('[build_braking_model] Salvato %s e diagramma PNG.\n', mdl_path);
    close_system(mdl, 0);
end

function configure_ert_model(mdl, ts_s)
    cs = getActiveConfigSet(mdl);
    cs.switchTarget('ert.tlc', []);

    set_param(cs, 'SolverType', 'Fixed-step');
    set_param(cs, 'Solver', 'FixedStepDiscrete');
    set_param(cs, 'FixedStep', sprintf('%.6g', ts_s));
    set_param(cs, 'StartTime', '0.0');
    set_param(cs, 'StopTime', '1.0');

    set_param(cs, 'ProdHWDeviceType', 'ARM Compatible->ARM Cortex-M');
    set_param(cs, 'TargetLang', 'C');
    set_param(cs, 'TargetLangStandard', 'C99 (ISO)');
    set_param(cs, 'DataTypeReplacement', 'CDataTypesFixedWidth');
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
    set_param(cs, 'CastingMode', 'Standards');
    set_param(cs, 'ParenthesesLevel', 'Maximum');
end
