function build_kinematics_models()
% BUILD_KINEMATICS_MODELS Costruisce e salva i modelli Simulink rover_unicycle.slx
% e rover_odometry.slx pronti per simulazione e generazione codice Embedded Coder (G0).
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    out_dir = fileparts(mfilename('fullpath'));
    p = rover_kinematics_params();

    fprintf('[build_kinematics_models] Costruzione rover_unicycle.slx (Ts = %.3f s)...\n', p.ts_kin_s);
    build_unicycle_model(out_dir, p);

    fprintf('[build_kinematics_models] Costruzione rover_odometry.slx (Ts = %.3f s)...\n', p.ts_odom_s);
    build_odometry_model(out_dir, p);

    fprintf('[build_kinematics_models] Completato con successo in: %s\n', out_dir);
end

function configure_ert_single_model(mdl, ts_s)
% CONFIGURE_ERT_SINGLE_MODEL Applica la configurazione standard ERT Cortex-M (solo single).
    set_param(mdl, ...
        'SolverType',                   'Fixed-step', ...
        'Solver',                       'FixedStepDiscrete', ...
        'FixedStep',                    sprintf('%.6g', ts_s), ...
        'StartTime',                    '0.0', ...
        'StopTime',                     '10.0', ...
        'EnableMultiTasking',           'off', ...
        'DefaultUnderspecifiedDataType','single', ...
        'SystemTargetFile',             'ert.tlc', ...
        'TargetLang',                   'C', ...
        'TargetLangStandard',           'C99 (ISO)', ...
        'DataTypeReplacement',          'CDataTypesFixedWidth', ...
        'CastingMode',                  'Standards', ...
        'ParenthesesLevel',             'Maximum', ...
        'ProdHWDeviceType',             'ARM Compatible->ARM Cortex-M', ...
        'GenCodeOnly',                  'on', ...
        'GenerateSampleERTMain',        'off', ...
        'CombineOutputUpdateFcns',      'on', ...
        'SupportNonFinite',             'off', ...
        'SupportAbsoluteTime',          'off', ...
        'SupportContinuousTime',        'off', ...
        'SupportComplex',               'off', ...
        'PurelyIntegerCode',            'off', ...
        'MatFileLogging',               'off', ...
        'GenerateReport',               'off', ...
        'GenerateComments',             'on', ...
        'SimulinkBlockComments',        'on', ...
        'MATLABSourceComments',         'off');
end

function add_typed_inport(mdl, name, port_num, dtype, ts_s, pos)
    blk = [mdl '/' name];
    add_block('simulink/Sources/In1', blk, ...
        'Port',                  num2str(port_num), ...
        'OutDataTypeStr',        dtype, ...
        'PortDimensions',        '1', ...
        'SampleTime',            sprintf('%.6g', ts_s), ...
        'Position',              pos);
end

function add_typed_outport(mdl, name, port_num, dtype, pos)
    blk = [mdl '/' name];
    add_block('simulink/Sinks/Out1', blk, ...
        'Port',                  num2str(port_num), ...
        'OutDataTypeStr',        dtype, ...
        'Position',              pos);
end

function add_single_gain(mdl, name, gain_expr, pos)
    blk = [mdl '/' name];
    add_block('simulink/Math Operations/Gain', blk, ...
        'Gain',                  gain_expr, ...
        'ParamDataTypeStr',      'single', ...
        'OutDataTypeStr',        'single', ...
        'Position',              pos);
end

function build_unicycle_model(out_dir, p)
% BUILD_UNICYCLE_MODEL Crea rover_unicycle.slx (cinematica inversa e diretta, 10 ms).
    mdl = 'rover_unicycle';
    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end

    new_system(mdl);
    configure_ert_single_model(mdl, p.ts_kin_s);

    % Parametri nel Model Workspace (modello auto-contenuto, zero magic numbers)
    mws = get_param(mdl, 'ModelWorkspace');
    assignin(mws, 'ROVER_R_RIGHT_M',    p.r_right_m);
    assignin(mws, 'ROVER_R_LEFT_M',     p.r_left_m);
    assignin(mws, 'ROVER_WHEEL_BASE_M', p.wheel_base_m);
    assignin(mws, 'ROVER_V_MAX_MS',     p.v_max_ms);
    assignin(mws, 'ROVER_OMEGA_MAX_RADS', p.omega_max_rads);

    % -------------------- Sezione 1: Cinematica Inversa --------------------
    add_typed_inport(mdl, 'v_cmd',     1, 'single', p.ts_kin_s, [40  60  70  74]);
    add_typed_inport(mdl, 'omega_cmd', 2, 'single', p.ts_kin_s, [40 150  70 164]);

    add_block('simulink/Discontinuities/Saturation', [mdl '/sat_v'], ...
        'UpperLimit',     'ROVER_V_MAX_MS', ...
        'LowerLimit',     '-ROVER_V_MAX_MS', ...
        'OutDataTypeStr', 'single', ...
        'Position',       [140 52 175 82]);

    add_block('simulink/Discontinuities/Saturation', [mdl '/sat_omega'], ...
        'UpperLimit',     'ROVER_OMEGA_MAX_RADS', ...
        'LowerLimit',     '-ROVER_OMEGA_MAX_RADS', ...
        'OutDataTypeStr', 'single', ...
        'Position',       [140 142 175 172]);

    add_single_gain(mdl, 'gain_half_b', 'single(0.5) * ROVER_WHEEL_BASE_M', [240 140 315 174]);

    add_block('simulink/Math Operations/Add', [mdl '/sum_vR'], ...
        'Inputs',         '++', ...
        'OutDataTypeStr', 'single', ...
        'Position',       [380 56 410 89]);

    add_block('simulink/Math Operations/Add', [mdl '/sum_vL'], ...
        'Inputs',         '+-', ...
        'OutDataTypeStr', 'single', ...
        'Position',       [380 146 410 179]);

    add_single_gain(mdl, 'gain_inv_rR', 'single(1.0) / ROVER_R_RIGHT_M', [480  56 560  90]);
    add_single_gain(mdl, 'gain_inv_rL', 'single(1.0) / ROVER_R_LEFT_M',  [480 146 560 180]);

    add_typed_outport(mdl, 'omega_R_ref', 1, 'single', [640  66 670  80]);
    add_typed_outport(mdl, 'omega_L_ref', 2, 'single', [640 156 670 170]);
    add_typed_outport(mdl, 'v_R_ref',     3, 'single', [640 106 670 120]);
    add_typed_outport(mdl, 'v_L_ref',     4, 'single', [640 196 670 210]);

    add_line(mdl, 'v_cmd/1',       'sat_v/1',       'autorouting', 'on');
    add_line(mdl, 'omega_cmd/1',   'sat_omega/1',   'autorouting', 'on');
    add_line(mdl, 'sat_omega/1',   'gain_half_b/1', 'autorouting', 'on');

    add_line(mdl, 'sat_v/1',       'sum_vR/1',      'autorouting', 'on');
    add_line(mdl, 'gain_half_b/1', 'sum_vR/2',      'autorouting', 'on');
    add_line(mdl, 'sat_v/1',       'sum_vL/1',      'autorouting', 'on');
    add_line(mdl, 'gain_half_b/1', 'sum_vL/2',      'autorouting', 'on');

    add_line(mdl, 'sum_vR/1',      'gain_inv_rR/1', 'autorouting', 'on');
    add_line(mdl, 'sum_vL/1',      'gain_inv_rL/1', 'autorouting', 'on');
    add_line(mdl, 'gain_inv_rR/1', 'omega_R_ref/1', 'autorouting', 'on');
    add_line(mdl, 'gain_inv_rL/1', 'omega_L_ref/1', 'autorouting', 'on');
    add_line(mdl, 'sum_vR/1',      'v_R_ref/1',     'autorouting', 'on');
    add_line(mdl, 'sum_vL/1',      'v_L_ref/1',     'autorouting', 'on');

    % -------------------- Sezione 2: Cinematica Diretta --------------------
    add_typed_inport(mdl, 'omega_R_meas', 3, 'single', p.ts_kin_s, [40 290  70 304]);
    add_typed_inport(mdl, 'omega_L_meas', 4, 'single', p.ts_kin_s, [40 370  70 384]);

    add_single_gain(mdl, 'gain_rR', 'ROVER_R_RIGHT_M', [150 280 225 314]);
    add_single_gain(mdl, 'gain_rL', 'ROVER_R_LEFT_M',  [150 360 225 394]);

    add_block('simulink/Math Operations/Add', [mdl '/sum_v_meas'], ...
        'Inputs',         '++', ...
        'OutDataTypeStr', 'single', ...
        'Position',       [310 286 340 319]);

    add_block('simulink/Math Operations/Add', [mdl '/diff_v_meas'], ...
        'Inputs',         '+-', ...
        'OutDataTypeStr', 'single', ...
        'Position',       [310 366 340 399]);

    add_single_gain(mdl, 'gain_half_v', 'single(0.5)',                    [410 286 485 320]);
    add_single_gain(mdl, 'gain_inv_b',  'single(1.0) / ROVER_WHEEL_BASE_M',[410 366 495 400]);

    add_typed_outport(mdl, 'v_meas',     5, 'single', [580 296 610 310]);
    add_typed_outport(mdl, 'omega_meas', 6, 'single', [580 376 610 390]);

    add_line(mdl, 'omega_R_meas/1', 'gain_rR/1',      'autorouting', 'on');
    add_line(mdl, 'omega_L_meas/1', 'gain_rL/1',      'autorouting', 'on');
    add_line(mdl, 'gain_rR/1',      'sum_v_meas/1',   'autorouting', 'on');
    add_line(mdl, 'gain_rL/1',      'sum_v_meas/2',   'autorouting', 'on');
    add_line(mdl, 'gain_rR/1',      'diff_v_meas/1',  'autorouting', 'on');
    add_line(mdl, 'gain_rL/1',      'diff_v_meas/2',  'autorouting', 'on');
    add_line(mdl, 'sum_v_meas/1',   'gain_half_v/1',  'autorouting', 'on');
    add_line(mdl, 'diff_v_meas/1',  'gain_inv_b/1',   'autorouting', 'on');
    add_line(mdl, 'gain_half_v/1',  'v_meas/1',       'autorouting', 'on');
    add_line(mdl, 'gain_inv_b/1',   'omega_meas/1',   'autorouting', 'on');

    save_system(mdl, fullfile(out_dir, [mdl '.slx']));
    close_system(mdl, 0);
end

function build_normalize_angle_subsystem(parent_mdl, sub_name, pos)
% BUILD_NORMALIZE_ANGLE_SUBSYSTEM Sottosistema grafico O(1) per wrap in [-pi, pi).
% Con Ts = 20 ms e |omega| <= 2 rad/s, |d_theta| <= 0.04 rad << 2*pi,
% quindi un passo di wrap sopra/sotto garantisce WCET costante O(1) senza loop.
    sub = [parent_mdl '/' sub_name];
    add_block('simulink/Ports & Subsystems/Subsystem', sub, 'Position', pos);

    % Rimuovi blocchi di default del Subsystem
    delete_line(sub, 'In1/1', 'Out1/1');
    delete_block([sub '/In1']);
    delete_block([sub '/Out1']);

    add_block('simulink/Sources/In1', [sub '/angle_in'], ...
        'Port', '1', 'OutDataTypeStr', 'single', 'Position', [30 100 60 114]);
    add_block('simulink/Sinks/Out1', [sub '/angle_out'], ...
        'Port', '1', 'OutDataTypeStr', 'single', 'Position', [620 100 650 114]);

    add_block('simulink/Sources/Constant', [sub '/const_pi'], ...
        'Value', 'ROVER_PI_F', 'OutDataTypeStr', 'single', 'Position', [30 30 90 54]);
    add_block('simulink/Sources/Constant', [sub '/const_neg_pi'], ...
        'Value', '-ROVER_PI_F', 'OutDataTypeStr', 'single', 'Position', [280 210 350 234]);
    add_block('simulink/Sources/Constant', [sub '/const_two_pi'], ...
        'Value', 'ROVER_TWO_PI_F', 'OutDataTypeStr', 'single', 'Position', [30 175 100 199]);

    % Passo 1: se angle_in >= pi -> angle_in - 2*pi
    add_block('simulink/Logic and Bit Operations/Relational Operator', [sub '/cmp_ge_pi'], ...
        'Operator', '>=', 'OutDataTypeStr', 'boolean', 'Position', [160 65 190 95]);
    add_block('simulink/Math Operations/Add', [sub '/sub_2pi'], ...
        'Inputs', '+-', 'OutDataTypeStr', 'single', 'Position', [160 130 190 160]);
    add_block('simulink/Signal Routing/Switch', [sub '/sw_high'], ...
        'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [260 70 295 125]);

    % Passo 2: se step1 < -pi -> step1 + 2*pi
    add_block('simulink/Logic and Bit Operations/Relational Operator', [sub '/cmp_lt_npi'], ...
        'Operator', '<', 'OutDataTypeStr', 'boolean', 'Position', [390 165 420 195]);
    add_block('simulink/Math Operations/Add', [sub '/add_2pi'], ...
        'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [390 45 420 75]);
    add_block('simulink/Signal Routing/Switch', [sub '/sw_low'], ...
        'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [510 80 545 135]);

    add_line(sub, 'angle_in/1',     'cmp_ge_pi/1',  'autorouting', 'on');
    add_line(sub, 'const_pi/1',     'cmp_ge_pi/2',  'autorouting', 'on');
    add_line(sub, 'angle_in/1',     'sub_2pi/1',    'autorouting', 'on');
    add_line(sub, 'const_two_pi/1', 'sub_2pi/2',    'autorouting', 'on');
    add_line(sub, 'sub_2pi/1',      'sw_high/1',    'autorouting', 'on');
    add_line(sub, 'cmp_ge_pi/1',    'sw_high/2',    'autorouting', 'on');
    add_line(sub, 'angle_in/1',     'sw_high/3',    'autorouting', 'on');

    add_line(sub, 'sw_high/1',      'cmp_lt_npi/1', 'autorouting', 'on');
    add_line(sub, 'const_neg_pi/1', 'cmp_lt_npi/2', 'autorouting', 'on');
    add_line(sub, 'sw_high/1',      'add_2pi/1',    'autorouting', 'on');
    add_line(sub, 'const_two_pi/1', 'add_2pi/2',    'autorouting', 'on');
    add_line(sub, 'add_2pi/1',      'sw_low/1',     'autorouting', 'on');
    add_line(sub, 'cmp_lt_npi/1',   'sw_low/2',     'autorouting', 'on');
    add_line(sub, 'sw_high/1',      'sw_low/3',     'autorouting', 'on');
    add_line(sub, 'sw_low/1',       'angle_out/1',  'autorouting', 'on');
end

function build_odometry_model(out_dir, p)
% BUILD_ODOMETRY_MODEL Crea rover_odometry.slx (integrazione Midpoint, 20 ms).
    mdl = 'rover_odometry';
    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end

    new_system(mdl);
    configure_ert_single_model(mdl, p.ts_odom_s);

    % Parametri nel Model Workspace
    mws = get_param(mdl, 'ModelWorkspace');
    assignin(mws, 'ROVER_K_ENC_R',      p.k_enc_right_m);
    assignin(mws, 'ROVER_K_ENC_L',      p.k_enc_left_m);
    assignin(mws, 'ROVER_WHEEL_BASE_M', p.wheel_base_m);
    assignin(mws, 'ROVER_PI_F',         p.pi_f);
    assignin(mws, 'ROVER_TWO_PI_F',     p.two_pi_f);

    % Ingressi
    add_typed_inport(mdl, 'delta_ticks_R', 1, 'int32',   p.ts_odom_s, [30  60 60  74]);
    add_typed_inport(mdl, 'delta_ticks_L', 2, 'int32',   p.ts_odom_s, [30 140 60 154]);
    add_typed_inport(mdl, 'reset_pose',    3, 'boolean', p.ts_odom_s, [30 430 60 444]);

    % Conversione tick int32 -> single
    add_block('simulink/Signal Attributes/Data Type Conversion', [mdl '/cast_ticks_R'], ...
        'OutDataTypeStr', 'single', 'Position', [110 55 160 80]);
    add_block('simulink/Signal Attributes/Data Type Conversion', [mdl '/cast_ticks_L'], ...
        'OutDataTypeStr', 'single', 'Position', [110 135 160 160]);

    % Spostamenti lineari singole ruote: ds_R, ds_L
    add_single_gain(mdl, 'gain_k_enc_R', 'ROVER_K_ENC_R', [210  52 290  84]);
    add_single_gain(mdl, 'gain_k_enc_L', 'ROVER_K_ENC_L', [210 132 290 164]);

    % Spostamento medio ds e incremento angolare d_theta
    add_block('simulink/Math Operations/Add', [mdl '/sum_ds'], ...
        'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [350 56 380 89]);
    add_single_gain(mdl, 'gain_half_ds', 'single(0.5)', [425 56 490 90]);

    add_block('simulink/Math Operations/Add', [mdl '/diff_ds'], ...
        'Inputs', '+-', 'OutDataTypeStr', 'single', 'Position', [350 146 380 179]);
    add_single_gain(mdl, 'gain_inv_b', 'single(1.0) / ROVER_WHEEL_BASE_M', [425 146 510 180]);

    % Angolo medio theta_mid = theta_prev + d_theta / 2
    add_single_gain(mdl, 'gain_half_dtheta', 'single(0.5)', [555 146 620 180]);
    add_block('simulink/Math Operations/Add', [mdl '/sum_theta_mid'], ...
        'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [675 150 705 185]);

    % Proiezioni cos(theta_mid) e sin(theta_mid)
    add_block('simulink/Math Operations/Trigonometric Function', [mdl '/cos_mid'], ...
        'Operator', 'cos', 'Position', [760 105 795 135]);
    add_block('simulink/Math Operations/Trigonometric Function', [mdl '/sin_mid'], ...
        'Operator', 'sin', 'Position', [760 195 795 225]);

    % dx = ds * cos(theta_mid), dy = ds * sin(theta_mid)
    add_block('simulink/Math Operations/Product', [mdl '/prod_dx'], ...
        'OutDataTypeStr', 'single', 'Position', [850  95 880 125]);
    add_block('simulink/Math Operations/Product', [mdl '/prod_dy'], ...
        'OutDataTypeStr', 'single', 'Position', [850 185 880 215]);

    % Integrazione: x_raw, y_raw, theta_raw -> Normalize_Angle
    add_block('simulink/Math Operations/Add', [mdl '/sum_x'], ...
        'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [935  95 965 128]);
    add_block('simulink/Math Operations/Add', [mdl '/sum_y'], ...
        'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [935 185 965 218]);
    add_block('simulink/Math Operations/Add', [mdl '/sum_theta'], ...
        'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [760 295 790 328]);

    build_normalize_angle_subsystem(mdl, 'normalize_angle', [845 290 950 335]);

    % Costante zero e Switch di reset posa (se reset_pose == true -> (0,0,0))
    add_block('simulink/Sources/Constant', [mdl '/const_zero'], ...
        'Value', 'single(0.0)', 'OutDataTypeStr', 'single', 'Position', [930 390 980 414]);

    add_block('simulink/Signal Routing/Switch', [mdl '/sw_reset_x'], ...
        'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [1040  90 1075 145]);
    add_block('simulink/Signal Routing/Switch', [mdl '/sw_reset_y'], ...
        'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [1040 180 1075 235]);
    add_block('simulink/Signal Routing/Switch', [mdl '/sw_reset_theta'], ...
        'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [1040 290 1075 345]);

    % Stati persistenti Unit Delay (1 passo = 20 ms)
    add_block('simulink/Discrete/Unit Delay', [mdl '/delay_x'], ...
        'InitialCondition', 'single(0.0)', 'SampleTime', sprintf('%.6g', p.ts_odom_s), ...
        'Position', [935 30 970 64]);
    add_block('simulink/Discrete/Unit Delay', [mdl '/delay_y'], ...
        'InitialCondition', 'single(0.0)', 'SampleTime', sprintf('%.6g', p.ts_odom_s), ...
        'Position', [935 240 970 274]);
    add_block('simulink/Discrete/Unit Delay', [mdl '/delay_theta'], ...
        'InitialCondition', 'single(0.0)', 'SampleTime', sprintf('%.6g', p.ts_odom_s), ...
        'Position', [655 360 690 394]);

    % Uscite
    add_typed_outport(mdl, 'x_m',       1, 'single', [1155 110 1185 124]);
    add_typed_outport(mdl, 'y_m',       2, 'single', [1155 200 1185 214]);
    add_typed_outport(mdl, 'theta_rad', 3, 'single', [1155 310 1185 324]);

    % Connessioni
    add_line(mdl, 'delta_ticks_R/1', 'cast_ticks_R/1',     'autorouting', 'on');
    add_line(mdl, 'delta_ticks_L/1', 'cast_ticks_L/1',     'autorouting', 'on');
    add_line(mdl, 'cast_ticks_R/1',  'gain_k_enc_R/1',     'autorouting', 'on');
    add_line(mdl, 'cast_ticks_L/1',  'gain_k_enc_L/1',     'autorouting', 'on');

    add_line(mdl, 'gain_k_enc_R/1',  'sum_ds/1',           'autorouting', 'on');
    add_line(mdl, 'gain_k_enc_L/1',  'sum_ds/2',           'autorouting', 'on');
    add_line(mdl, 'sum_ds/1',        'gain_half_ds/1',     'autorouting', 'on');

    add_line(mdl, 'gain_k_enc_R/1',  'diff_ds/1',          'autorouting', 'on');
    add_line(mdl, 'gain_k_enc_L/1',  'diff_ds/2',          'autorouting', 'on');
    add_line(mdl, 'diff_ds/1',       'gain_inv_b/1',       'autorouting', 'on');

    add_line(mdl, 'gain_inv_b/1',       'gain_half_dtheta/1', 'autorouting', 'on');
    add_line(mdl, 'delay_theta/1',      'sum_theta_mid/1',    'autorouting', 'on');
    add_line(mdl, 'gain_half_dtheta/1', 'sum_theta_mid/2',    'autorouting', 'on');

    add_line(mdl, 'sum_theta_mid/1', 'cos_mid/1',          'autorouting', 'on');
    add_line(mdl, 'sum_theta_mid/1', 'sin_mid/1',          'autorouting', 'on');

    add_line(mdl, 'gain_half_ds/1',  'prod_dx/1',          'autorouting', 'on');
    add_line(mdl, 'cos_mid/1',       'prod_dx/2',          'autorouting', 'on');
    add_line(mdl, 'gain_half_ds/1',  'prod_dy/1',          'autorouting', 'on');
    add_line(mdl, 'sin_mid/1',       'prod_dy/2',          'autorouting', 'on');

    add_line(mdl, 'delay_x/1',       'sum_x/1',            'autorouting', 'on');
    add_line(mdl, 'prod_dx/1',       'sum_x/2',            'autorouting', 'on');
    add_line(mdl, 'delay_y/1',       'sum_y/1',            'autorouting', 'on');
    add_line(mdl, 'prod_dy/1',       'sum_y/2',            'autorouting', 'on');

    add_line(mdl, 'delay_theta/1',   'sum_theta/1',        'autorouting', 'on');
    add_line(mdl, 'gain_inv_b/1',    'sum_theta/2',        'autorouting', 'on');
    add_line(mdl, 'sum_theta/1',     'normalize_angle/1',  'autorouting', 'on');

    % Reset switch -> uscite e feedback UnitDelay
    add_line(mdl, 'const_zero/1',      'sw_reset_x/1',     'autorouting', 'on');
    add_line(mdl, 'reset_pose/1',      'sw_reset_x/2',     'autorouting', 'on');
    add_line(mdl, 'sum_x/1',           'sw_reset_x/3',     'autorouting', 'on');

    add_line(mdl, 'const_zero/1',      'sw_reset_y/1',     'autorouting', 'on');
    add_line(mdl, 'reset_pose/1',      'sw_reset_y/2',     'autorouting', 'on');
    add_line(mdl, 'sum_y/1',           'sw_reset_y/3',     'autorouting', 'on');

    add_line(mdl, 'const_zero/1',      'sw_reset_theta/1', 'autorouting', 'on');
    add_line(mdl, 'reset_pose/1',      'sw_reset_theta/2', 'autorouting', 'on');
    add_line(mdl, 'normalize_angle/1', 'sw_reset_theta/3', 'autorouting', 'on');

    add_line(mdl, 'sw_reset_x/1',      'delay_x/1',        'autorouting', 'on');
    add_line(mdl, 'sw_reset_y/1',      'delay_y/1',        'autorouting', 'on');
    add_line(mdl, 'sw_reset_theta/1',  'delay_theta/1',    'autorouting', 'on');

    add_line(mdl, 'sw_reset_x/1',      'x_m/1',            'autorouting', 'on');
    add_line(mdl, 'sw_reset_y/1',      'y_m/1',            'autorouting', 'on');
    add_line(mdl, 'sw_reset_theta/1',  'theta_rad/1',      'autorouting', 'on');

    save_system(mdl, fullfile(out_dir, [mdl '.slx']));
    close_system(mdl, 0);
end
