function run_kinematics_codegen()
% RUN_KINEMATICS_CODEGEN Genera il codice C Embedded Coder (ERT, ARM Cortex-M, single)
% per rover_unicycle.slx e rover_odometry.slx in firmware/stm32_g0/EmbeddedCoder/
% ed esporta i vettori di riferimento Simulink per la verifica SIL su host.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    base_dir = fileparts(mfilename('fullpath'));
    repo_root = fileparts(fileparts(fileparts(base_dir)));
    ec_root   = fullfile(repo_root, 'firmware', 'stm32_g0', 'EmbeddedCoder');
    sil_dir   = fullfile(repo_root, 'tests', 'unit', 'sil_kinematics');

    if ~exist(sil_dir, 'dir')
        mkdir(sil_dir);
    end

    % Assicura che i modelli esistano
    if ~exist(fullfile(base_dir, 'rover_unicycle.slx'), 'file') || ...
       ~exist(fullfile(base_dir, 'rover_odometry.slx'), 'file')
        build_kinematics_models();
    end

    % Usa una directory temporanea in /tmp per non sporcare il repository con slprj/
    tmp_work = fullfile(tempdir, 'rover_kinematics_codegen');
    if exist(tmp_work, 'dir')
        rmdir(tmp_work, 's');
    end
    mkdir(tmp_work);

    orig_cfg = Simulink.fileGenControl('getConfig');
    cleanup_obj = onCleanup(@() restore_codegen_env(orig_cfg)); %#ok<NASGU>
    Simulink.fileGenControl('set', 'CacheFolder', tmp_work, 'CodeGenFolder', tmp_work, 'createDir', true);

    % 1. Generazione codice C per entrambi i modelli
    generate_one_model(base_dir, tmp_work, ec_root, 'rover_unicycle', 0.01);
    generate_one_model(base_dir, tmp_work, ec_root, 'rover_odometry', 0.02);

    % 2. Generazione vettori di riferimento Simulink per la verifica SIL
    export_sil_vectors(base_dir, fullfile(sil_dir, 'sil_vectors.h'));

    fprintf('\n[run_kinematics_codegen] COMPLETATO!\n');
    fprintf('  - Codice C generato: %s\n', ec_root);
    fprintf('  - Vettori SIL:       %s\n', fullfile(sil_dir, 'sil_vectors.h'));
end

function restore_codegen_env(orig_cfg)
    Simulink.fileGenControl('setConfig', 'config', orig_cfg);
end

function generate_one_model(base_dir, tmp_work, ec_root, mdl, ts_s)
    fprintf('\n[codegen] Generazione codice C per %s.slx...\n', mdl);
    load_system(fullfile(base_dir, [mdl '.slx']));

    slbuild(mdl);

    rtw_dir = fullfile(tmp_work, [mdl '_ert_rtw']);
    dst_dir = fullfile(ec_root, mdl);
    if exist(dst_dir, 'dir')
        rmdir(dst_dir, 's');
    end
    mkdir(dst_dir);

    % Copia solo i file .c e .h generati (escludendo ert_main.c se presente)
    c_files = dir(fullfile(rtw_dir, '*.c'));
    h_files = dir(fullfile(rtw_dir, '*.h'));
    copied = {};
    for i = 1:numel(c_files)
        if ~strcmp(c_files(i).name, 'ert_main.c')
            copyfile(fullfile(rtw_dir, c_files(i).name), fullfile(dst_dir, c_files(i).name));
            copied{end+1} = c_files(i).name; %#ok<AGROW>
        end
    end
    for i = 1:numel(h_files)
        copyfile(fullfile(rtw_dir, h_files(i).name), fullfile(dst_dir, h_files(i).name));
        copied{end+1} = h_files(i).name; %#ok<AGROW>
    end

    % Scrivi metadati di generazione (requisito esplicito ESD/EDC)
    ec_ver = ver('embeddedcoder');
    ec_str = 'Embedded Coder';
    if ~isempty(ec_ver)
        ec_str = sprintf('%s %s %s', ec_ver(1).Name, ec_ver(1).Version, ec_ver(1).Release);
    end

    fid = fopen(fullfile(dst_dir, 'GENERATED_INFO.md'), 'w');
    fprintf(fid, '# Codice C Auto-Generato – %s\n\n', mdl);
    fprintf(fid, '- **Modello sorgente:** `models/matlab_stateflow/kinematics/%s.slx`\n', mdl);
    fprintf(fid, '- **Script rigenerazione:** `models/matlab_stateflow/kinematics/run_kinematics_codegen.m`\n');
    fprintf(fid, '- **Strumento:** MATLAB %s + %s\n', version, ec_str);
    fprintf(fid, '- **Configurazione:** `ert.tlc`, `ARM Cortex-M`, `C99 (ISO)`, `single` (float32), `Fixed-step discrete %.3f s`, `DataTypeReplacement=CDataTypesFixedWidth`, `CastingMode=Standards`, `ParenthesesLevel=Maximum`, `SupportNonFinite=off`, `SupportAbsoluteTime=off`, `MatFileLogging=off`\n', ts_s);
    fprintf(fid, '- **Data generazione:** %s\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
    fprintf(fid, '- **File generati:** %s\n\n', strjoin(sort(copied), ', '));
    fprintf(fid, '**ATTENZIONE:** non modificare manualmente i file `.c`/`.h` in questa cartella. Aggiornare il modello Simulink e rigenerare.\n');
    fclose(fid);

    fprintf('[codegen] %s -> copiati %d file in %s\n', mdl, numel(copied), dst_dir);
    close_system(mdl, 0);
end

function export_sil_vectors(base_dir, out_header)
    fprintf('\n[SIL] Calcolo vettori di riferimento Simulink...\n');
    p = rover_kinematics_params();

    % ---------- 1. Vettori rover_unicycle (10 campioni, casi limite + saturazione) ----------
    load_system(fullfile(base_dir, 'rover_unicycle.slx'));
    N_u = 10;
    t_u = (0 : (N_u - 1))' * p.ts_kin_s;

    v_cmd_u = single([ 0.00;  0.25; -0.10;  0.00;  0.00;  0.20;  0.135;  0.135;  0.80; -0.90 ]);
    w_cmd_u = single([ 0.00;  0.00;  0.00;  2.00; -2.00;  0.40;  2.00;  -2.00;   5.00; -4.50 ]);
    wR_m_u  = single([ 0.00;  7.69; -3.08;  4.15; -4.15;  6.98;  8.31;   0.00;  10.00; -5.00 ]);
    wL_m_u  = single([ 0.00;  7.69; -3.08; -4.15;  4.15;  5.32;  0.00;   8.31;   2.00; -8.00 ]);

    ds_u = Simulink.SimulationData.Dataset;
    ds_u = ds_u.addElement(timeseries(v_cmd_u, t_u), 'v_cmd');
    ds_u = ds_u.addElement(timeseries(w_cmd_u, t_u), 'omega_cmd');
    ds_u = ds_u.addElement(timeseries(wR_m_u,  t_u), 'omega_R_meas');
    ds_u = ds_u.addElement(timeseries(wL_m_u,  t_u), 'omega_L_meas');

    simU = Simulink.SimulationInput('rover_unicycle');
    simU = simU.setModelParameter('StopTime', sprintf('%.6g', t_u(end)), ...
                                  'SaveOutput', 'on', 'SaveFormat', 'Dataset', 'OutputSaveName', 'yout');
    simU = simU.setExternalInput(ds_u);
    outU = sim(simU);

    u_wR_ref = single(outU.yout.getElement(1).Values.Data);
    u_wL_ref = single(outU.yout.getElement(2).Values.Data);
    u_vR_ref = single(outU.yout.getElement(3).Values.Data);
    u_vL_ref = single(outU.yout.getElement(4).Values.Data);
    u_v_meas = single(outU.yout.getElement(5).Values.Data);
    u_w_meas = single(outU.yout.getElement(6).Values.Data);
    close_system('rover_unicycle', 0);

    % ---------- 2. Vettori rover_odometry (250 campioni: arco + wrap +pi/-pi + reset + ruota bloccata) ----------
    load_system(fullfile(base_dir, 'rover_odometry.slx'));
    N_o = 250;
    t_o = (0 : (N_o - 1))' * p.ts_odom_s;

    dN_R = zeros(N_o, 1, 'int32');
    dN_L = zeros(N_o, 1, 'int32');
    rst  = false(N_o, 1);

    for k = 1:N_o
        if k <= 90
            % Arco antiorario fino oltre +pi (test wrap positivo)
            dN_R(k) = int32(22);
            dN_L(k) = int32(4);
        elseif k <= 170
            % Rotazione oraria fino sotto -pi (test wrap negativo)
            dN_R(k) = int32(-14);
            dN_L(k) = int32(14);
        elseif k == 171
            % Impulso reset con tick non nulli
            dN_R(k) = int32(10);
            dN_L(k) = int32(10);
            rst(k)  = true;
        else
            % Post-reset: rotazione attorno a ruota SX bloccata
            dN_R(k) = int32(15);
            dN_L(k) = int32(0);
        end
    end

    ds_o = Simulink.SimulationData.Dataset;
    ds_o = ds_o.addElement(timeseries(dN_R, t_o), 'delta_ticks_R');
    ds_o = ds_o.addElement(timeseries(dN_L, t_o), 'delta_ticks_L');
    ds_o = ds_o.addElement(timeseries(rst,  t_o), 'reset_pose');

    simO = Simulink.SimulationInput('rover_odometry');
    simO = simO.setModelParameter('StopTime', sprintf('%.6g', t_o(end)), ...
                                  'SaveOutput', 'on', 'SaveFormat', 'Dataset', 'OutputSaveName', 'yout');
    simO = simO.setExternalInput(ds_o);
    outO = sim(simO);

    o_x  = single(outO.yout.getElement(1).Values.Data);
    o_y  = single(outO.yout.getElement(2).Values.Data);
    o_th = single(outO.yout.getElement(3).Values.Data);
    close_system('rover_odometry', 0);

    % ---------- 3. Scrittura header C sil_vectors.h ----------
    fid = fopen(out_header, 'w');
    fprintf(fid, '/**\n');
    fprintf(fid, ' * @file sil_vectors.h\n');
    fprintf(fid, ' * @brief Vettori di riferimento Simulink auto-generati per verifica SIL.\n');
    fprintf(fid, ' *\n');
    fprintf(fid, ' * Generato da: models/matlab_stateflow/kinematics/run_kinematics_codegen.m\n');
    fprintf(fid, ' * SPDX-License-Identifier: GPL-3.0-or-later\n');
    fprintf(fid, ' */\n\n');
    fprintf(fid, '#ifndef SIL_VECTORS_H\n#define SIL_VECTORS_H\n\n');
    fprintf(fid, '#include <stdbool.h>\n#include <stdint.h>\n\n');

    fprintf(fid, '#define SIL_UNICYCLE_LEN (%dU)\n', N_u);
    fprintf(fid, '#define SIL_ODOMETRY_LEN (%dU)\n\n', N_o);

    fprintf(fid, 'typedef struct {\n');
    fprintf(fid, '    float v_cmd; float omega_cmd; float omega_R_meas; float omega_L_meas;\n');
    fprintf(fid, '    float exp_omega_R_ref; float exp_omega_L_ref; float exp_v_R_ref; float exp_v_L_ref;\n');
    fprintf(fid, '    float exp_v_meas; float exp_omega_meas;\n');
    fprintf(fid, '} sil_unicycle_vec_t;\n\n');

    fprintf(fid, 'static const sil_unicycle_vec_t k_sil_unicycle[SIL_UNICYCLE_LEN] = {\n');
    for i = 1:N_u
        comma = ',';
        if i == N_u, comma = ''; end
        fprintf(fid, '    { %.8eF, %.8eF, %.8eF, %.8eF, %.8eF, %.8eF, %.8eF, %.8eF, %.8eF, %.8eF }%s\n', ...
                v_cmd_u(i), w_cmd_u(i), wR_m_u(i), wL_m_u(i), ...
                u_wR_ref(i), u_wL_ref(i), u_vR_ref(i), u_vL_ref(i), ...
                u_v_meas(i), u_w_meas(i), comma);
    end
    fprintf(fid, '};\n\n');

    fprintf(fid, 'typedef struct {\n');
    fprintf(fid, '    int32_t dN_R; int32_t dN_L; bool reset_pose;\n');
    fprintf(fid, '    float exp_x_m; float exp_y_m; float exp_theta_rad;\n');
    fprintf(fid, '} sil_odometry_vec_t;\n\n');

    fprintf(fid, 'static const sil_odometry_vec_t k_sil_odometry[SIL_ODOMETRY_LEN] = {\n');
    for i = 1:N_o
        comma = ',';
        if i == N_o, comma = ''; end
        rst_str = 'false';
        if rst(i), rst_str = 'true'; end
        fprintf(fid, '    { %d, %d, %s, %.8eF, %.8eF, %.8eF }%s\n', ...
                dN_R(i), dN_L(i), rst_str, o_x(i), o_y(i), o_th(i), comma);
    end
    fprintf(fid, '};\n\n');

    fprintf(fid, '#endif /* SIL_VECTORS_H */\n');
    fclose(fid);
    fprintf('[SIL] Esportati %d campioni unicycle + %d campioni odometry.\n', N_u, N_o);
end
